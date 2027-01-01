"""PC A(`robot1`) · PC B(`robot2`) 사용자용 시간 단위 실시간 터미널 로그 모니터.

기능:
- 모든 출력 줄은 `[YYYY-MM-DD HH:MM:SS] [<my_robot>] ...` 형식으로 표시한다.
- `/amr_e2e/events` JSON을 받아 물건 발견 시 **우리 로봇이 찾았는지 / 다른 로봇이 찾았는지**
  명확히 구분해 출력하고, 역할 전환(현장 지킴 / 이용객 안내 / 순차 복귀)을 안내한다.
- E2E 시작 전·중·후 상시 `robot_pose`, `is_localized`, `odom`, `bt_navigator` 활성 상태,
  `coverage_status`를 주기 출력하고 이상 상태(미수신, 미정합, Nav2 비활성, 재시도/경고)를
  `[경고]` 태그로 즉시 기록한다.
- 터미널 출력과 동시에 로컬 로그 파일(`experiments/p1_coverage_e2e/logs/<시각>_<로봇>.log`)에 저장한다.
"""
import argparse  # 명령행 인자 파싱
from datetime import datetime  # 시각 접두사
import json  # 이벤트/커버리지 JSON 해석
import math  # 속도·yaw 계산
from pathlib import Path  # 로그 파일 경로
import sys  # 종료 코드
import time  # 단조 시각·주기 관리
from typing import Dict, Optional, Tuple  # 타입 표기

LIFECYCLE_STATE_ACTIVE = 3  # lifecycle_msgs/State.PRIMARY_STATE_ACTIVE


def _now_ts(now: Optional[datetime] = None) -> str:
    """로그 시각 문자열(`YYYY-MM-DD HH:MM:SS`)을 반환한다."""
    return (now or datetime.now()).strftime('%Y-%m-%d %H:%M:%S')  # 전달값이 없으면 현재 시각


def _yaw_from_quat(q) -> float:
    """쿼터니언에서 평면 yaw(rad)를 추출한다."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)  # yaw의 사인 성분
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)  # yaw의 코사인 성분
    return math.atan2(siny, cosy)  # 평면 회전각


def format_event_for_robot(my_robot: str, event: dict) -> str:
    """`/amr_e2e/events` JSON dict를 `my_robot` 관점 한 줄 한글 로그로 변환한다.

    필수 규칙:
    - `phase == 'FOUND'`일 때:
      - `finder == my_robot`이면 `[물건 발견 - 우리 로봇(robotN)]` + 구역·좌표·소요시간·현장 지킴 안내
      - `finder != my_robot`이면 `[물건 발견 - 다른 로봇(robotM)]` + 구역·좌표·소요시간·우리 로봇 안내 전환 안내
    - `level in ('WARN', 'ERROR')` 또는 `phase in ('RETRY', 'WARN')`이면 `[경고]` 태그 포함
    - 모든 줄은 `[YYYY-MM-DD HH:MM:SS] [<my_robot>] `로 시작
    """
    phase = str(event.get('phase') or '')  # 이벤트 단계
    parts = [f"[{event.get('timestamp') or _now_ts()}] [{my_robot}]"]  # 공통 접두사
    if phase in ('RETRY', 'WARN') or event.get('level') in ('WARN', 'ERROR'):  # 주의가 필요한 이벤트
        parts.append('[경고]')
    zone = event.get('zone') or '미지정'  # 구역 ID
    if phase == 'FOUND':  # 발견 이벤트는 누가 찾았는지 구분
        finder = str(event.get('finder') or '')  # 발견 로봇
        xy = event.get('item_xy_m')  # 물건 좌표
        xy_text = f'({float(xy[0]):.2f}, {float(xy[1]):.2f}) m' if xy else '미확인'
        sec = event.get('search_sec')  # 탐색 소요 시간
        sec_text = f'{float(sec):.1f}초' if sec is not None else '미측정'
        detail = f'구역 {zone}, 좌표 {xy_text}, 소요시간 {sec_text}'  # 공통 발견 정보
        if finder == my_robot:  # 우리 로봇이 찾음
            parts.append(f'[물건 발견 - 우리 로봇({my_robot})] {detail} → 현장 지킴 역할')
        else:  # 상대 로봇이 찾음
            parts.append(
                f'[물건 발견 - 다른 로봇({finder or "미확인"})] {detail} '
                f'→ 우리 로봇({my_robot}) 안내 역할 전환')
        return ' '.join(parts)
    parts.append(f'[{phase or "EVENT"}]')  # 일반 이벤트 단계 표시
    if event.get('zone'):  # 구역이 있을 때만 표시
        parts.append(f'구역 {zone}')
    if event.get('attempt') and event.get('max_attempts'):  # 재시도 횟수 표시
        parts.append(f"({event['attempt']}/{event['max_attempts']})")
    parts.append(str(event.get('message') or ''))  # 본문
    return ' '.join(parts).replace('\n', ' ')  # 반드시 한 줄로 만든다


def format_heartbeat_for_robot(
    my_robot: str,
    pose_info: Optional[Tuple[float, float, float, bool]],
    pose_age_sec: Optional[float],
    linear_vel: float,
    angular_vel: float,
    bt_state_id: Optional[int],
    coverage_ratio: Optional[float],
    robot_mode: str = '',
    locked_zone: str = '',
    pose_stale_sec: float = 3.0,
    now: Optional[datetime] = None,
) -> str:
    """현재 로봇 상태 요약을 시간 단위 한 줄 한글 로그로 변환한다.

    이상 조건(`pose_info is None`, `pose_age_sec > pose_stale_sec`, `not is_localized`,
    `bt_state_id is not None and bt_state_id != 3`)이면 `[경고]` 태그를 포함한다.
    """
    warning = False  # 이상 상태가 하나라도 있는지
    items = []  # 화면에 표시할 항목
    if pose_info is None or pose_age_sec is None:  # 위치를 한 번도 못 받음
        warning = True
        items.append('위치 미수신')
    else:
        x, y, yaw, localized = pose_info  # 최신 위치와 정합 여부
        if pose_age_sec > pose_stale_sec:  # 오래된 위치
            warning = True
            items.append(f'위치 지연({pose_age_sec:.1f}초)')
        items.append(f'위치 ({x:.2f}, {y:.2f}, yaw {yaw:.2f})')
        if localized:
            items.append('정합 완료')
        else:  # AMCL 초기 위치 미수렴
            warning = True
            items.append('미정합')
    items.append(f'속도 {linear_vel:.2f}m/s {angular_vel:.2f}rad/s')  # odom 속도
    if bt_state_id is None:  # 조회 불가
        items.append('Nav2 상태 미확인')
    elif bt_state_id == LIFECYCLE_STATE_ACTIVE:
        items.append('Nav2 활성')
    else:  # active가 아니면 주행 불가
        warning = True
        items.append(f'Nav2 비활성(state={bt_state_id})')
    items.append(  # 탐색 진행률
        f'탐색 {coverage_ratio * 100.0:.1f}%' if coverage_ratio is not None else '탐색 정보 없음')
    items.append(f'모드 {robot_mode or "-"}')  # 주행 모드
    items.append(f'잠금 구역 {locked_zone or "-"}')  # 배타 점유 구역
    tag = ' [경고]' if warning else ''  # 경고 태그
    return f'[{_now_ts(now)}] [{my_robot}]{tag} ' + ' | '.join(items)


def _default_log_file(robot: str) -> Path:
    """기본 로그 저장 경로(`experiments/p1_coverage_e2e/logs/<YYYYMMDD-HHMMSS>_<robot>.log`)를 만든다."""
    root = Path.cwd()  # 저장소를 못 찾으면 현재 작업 디렉터리 사용
    for parent in Path(__file__).resolve().parents:  # 상위 폴더에서 저장소 루트 탐색
        if (parent / 'ros2_ws').is_dir():  # 저장소 루트의 표식
            root = parent
            break
    folder = root / 'experiments' / 'p1_coverage_e2e' / 'logs'  # 로그 폴더
    folder.mkdir(parents=True, exist_ok=True)
    return folder / f'{datetime.now():%Y%m%d-%H%M%S}_{robot}.log'


def run_monitor(
    robot: str,
    interval_sec: float = 2.0,
    pose_stale_sec: float = 3.0,
    log_file: Optional[Path] = None,
) -> int:
    """ROS 2 구독 및 `bt_navigator/get_state` 비동기 조회 루프를 실행한다."""
    # 순수 포맷 함수는 ROS 2 없이도 쓸 수 있도록 여기서 불러온다.
    from lifecycle_msgs.srv import GetState  # Nav2 lifecycle 상태 조회
    from nav_msgs.msg import Odometry  # 속도
    import rclpy  # ROS 2 클라이언트
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy  # QoS
    from rclpy.signals import SignalHandlerOptions  # Ctrl+C를 파이썬 예외로 받기 위함
    from std_msgs.msg import String  # 이벤트·상태 JSON
    from trace_interfaces.msg import RobotPose  # 로봇 위치

    robot = robot.strip('/')  # 앞뒤 슬래시 제거
    other = 'robot2' if robot == 'robot1' else 'robot1'  # 상대 로봇
    path = Path(log_file) if log_file else _default_log_file(robot)  # 로그 파일 경로
    path.parent.mkdir(parents=True, exist_ok=True)
    state = {  # 콜백이 갱신하는 최신 상태
        'pose': None, 'pose_time': None, 'other': None, 'vel': (0.0, 0.0),
        'bt': None, 'ratio': None, 'mode': '', 'zone': '',
    }
    owns = not rclpy.ok()  # 직접 초기화하는지 여부
    if owns:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None  # 정리 대상 노드
    stream = None  # 정리 대상 파일

    def emit(line: str) -> None:
        """한 줄을 콘솔과 로그 파일에 즉시 기록한다."""
        print(line, flush=True)
        stream.write(line + '\n')
        stream.flush()

    def on_pose(msg) -> None:
        """우리 로봇 위치를 저장한다."""
        p = msg.map_pose.pose  # 지도상 자세
        state['pose'] = (
            p.position.x, p.position.y, _yaw_from_quat(p.orientation), bool(msg.is_localized))
        state['pose_time'] = time.monotonic()

    def on_other(msg) -> None:
        """상대 로봇 위치를 저장한다."""
        p = msg.map_pose.pose.position
        state['other'] = (p.x, p.y)

    def on_odom(msg) -> None:
        """선속도와 각속도를 저장한다."""
        state['vel'] = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_status(msg) -> None:
        """커버리지 진행률과 우리 로봇의 모드·잠금 구역을 저장한다."""
        try:
            data = json.loads(msg.data)
            mine = (data.get('robots') or {}).get(robot) or {}  # 우리 로봇 항목
            state['ratio'] = float(data['coverage_ratio'])
            state['mode'] = str(mine.get('mode') or mine.get('state') or '')
            state['zone'] = str(mine.get('locked_zone') or '')
        except (ValueError, KeyError, TypeError, AttributeError):  # 형식 오류는 무시
            return

    def on_event(msg) -> None:
        """E2E 이벤트를 우리 로봇 관점으로 즉시 출력한다."""
        try:
            event = json.loads(msg.data)
            emit(format_event_for_robot(robot, event))
        except (ValueError, TypeError, AttributeError, IndexError) as exc:
            emit(f'[{_now_ts()}] [{robot}] [경고] 이벤트 해석 실패: {exc}')

    try:
        stream = open(path, 'a', encoding='utf-8')  # 기존 로그를 덮어쓰지 않음
        node = rclpy.create_node(f'robot_log_monitor_{robot}')
        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(RobotPose, f'/{robot}/robot_pose', on_pose, best_effort)
        node.create_subscription(RobotPose, f'/{other}/robot_pose', on_other, best_effort)
        node.create_subscription(Odometry, f'/{robot}/odom', on_odom, qos_profile_sensor_data)
        node.create_subscription(String, '/navigation/coverage_status', on_status, 10)
        node.create_subscription(String, '/amr_e2e/events', on_event, 50)
        bt_client = node.create_client(GetState, f'/{robot}/bt_navigator/get_state')
        emit(f'[{_now_ts()}] [{robot}] 로그 모니터 시작 (저장 파일: {path.name})')
        pending = None  # 진행 중인 상태 조회 (future, 요청 시각)
        next_beat = time.monotonic() + interval_sec  # 다음 출력 시각
        next_query = time.monotonic()  # 다음 상태 조회 시각
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if pending is not None and pending[0].done():  # 조회 결과 반영
                result = pending[0].result()
                state['bt'] = int(result.current_state.id) if result else None
                pending = None
            elif pending is not None and now - pending[1] > 5.0:  # 응답이 없으면 포기
                bt_client.remove_pending_request(pending[0])
                state['bt'] = None
                pending = None
            if pending is None and now >= next_query:  # 새 조회 요청
                next_query = now + interval_sec
                if bt_client.service_is_ready():
                    pending = (bt_client.call_async(GetState.Request()), now)
                else:  # 서비스가 사라지면 이전 값을 쓰지 않음
                    state['bt'] = None
            if now >= next_beat:  # 주기 상태 출력
                next_beat = now + interval_sec
                age = None if state['pose_time'] is None else now - state['pose_time']
                line = format_heartbeat_for_robot(
                    robot, state['pose'], age, state['vel'][0], state['vel'][1], state['bt'],
                    state['ratio'], state['mode'], state['zone'], pose_stale_sec)
                if state['other'] is not None:  # 상대 로봇 위치도 함께 표시
                    line += f" | 상대({other}) ({state['other'][0]:.2f}, {state['other'][1]:.2f})"
                emit(line)
    except KeyboardInterrupt:
        pass  # Ctrl+C는 정상 종료
    finally:
        if node is not None:
            node.destroy_node()  # 구독·클라이언트 정리
        if stream is not None:
            stream.close()
        if owns:
            rclpy.try_shutdown()
    return 0


def parse_args(argv=None) -> argparse.Namespace:
    """모니터 CLI 인자를 파싱한다."""
    parser = argparse.ArgumentParser(description='로봇별 E2E 실시간 로그 모니터')
    parser.add_argument('--robot', default='robot1', help='robot1 또는 robot2')
    parser.add_argument('--interval-sec', type=float, default=2.0, help='상태 출력 주기(초)')
    parser.add_argument('--pose-stale-sec', type=float, default=3.0, help='위치 지연 경고 기준(초)')
    parser.add_argument('--log-file', type=Path, default=None, help='로그 저장 파일')
    return parser.parse_args(argv)


def main(argv=None) -> int:
    """CLI 진입점."""
    args = parse_args(argv)
    return run_monitor(args.robot, args.interval_sec, args.pose_stale_sec, args.log_file)


if __name__ == '__main__':
    sys.exit(main())
