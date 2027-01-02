"""Nav2 `NavigateToPose` · `Spin` 액션을 안전하게 호출하고 결과를 정규화한다.

기존 초안(`baeksewoong.html` 기록)에서 발생한 예외 결함(결과 미상 시 오재시도,
취소 거부/타임아웃 시 오보고, 통신 예외 미처리, 중복 목표 진입)을 구조적으로 차단한다.

주의:
- 이 모듈은 노드를 직접 생성하지 않고 상위 `TraceNavigationNode`가 넘겨준 노드를 사용한다.
- `send_goal()` / `spin_step()`은 완료까지 블로킹되므로 `MultiThreadedExecutor`가 필수다.
- 실물 `/robot1`에서 `/{ns}/odom`은 `RELIABLE + TRANSIENT_LOCAL`로 발행되므로
  `qos_profile_sensor_data` (`BEST_EFFORT`, `VOLATILE`) 구독이 호환된다.
"""
from dataclasses import dataclass
import math
import threading
import time
from typing import Callable, Optional, Tuple

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import JumpThreshold, ROSClock
from rclpy.duration import Duration as ClockDuration
from rclpy.qos import qos_profile_sensor_data
from unique_identifier_msgs.msg import UUID

from trace_navigation.goal_journal import GoalJournal, TERMINAL_GOAL_STATES
from trace_storage.safety_clock import RECEIPT_ORDER_MARGIN_NS, SafetyClock

# 상위 RouteExecutor와 공유하는 정규화 결과 코드
OUTCOME_SUCCEEDED = 'SUCCEEDED'  # 정상 도착 또는 회전 완료
OUTCOME_CANCELED = 'CANCELED'    # 취소 요청이 수락되고 정지 확인까지 끝남
OUTCOME_BLOCKED = 'BLOCKED'      # STATUS_ABORTED 재시도 한도 초과(경로 차단)
OUTCOME_FAILED = 'FAILED'        # 서버 미응답·거부·STATUS_UNKNOWN·취소 실패·통신 예외

# 설계 문서(04_detailed_design.md 7-2절) 기준 오류 코드
ERR_PATH_BLOCKED = 'ERR_PATH_BLOCKED'
ERR_NAV_FAILED = 'ERR_NAV_FAILED'

# 비동기 완료 대기 폴링 간격(초)
POLL_SEC = 0.05

# odom 정지 판정 기본 임계값 (선속도 m/s, 각속도 rad/s)
STOP_LINEAR_EPS = 0.02
STOP_ANGULAR_EPS = 0.05

# 정지 근거로 인정하는 odom의 최대 나이(초). 관제의 길안내 정지 판정(guide_freshness_sec=1.0)과 같은 값이다.
# 실물 odom 수신 간격을 재서 정한 값이 아니므로, 무선 환경에서 바꿀 때는 수신 간격을 측정하고 기록한다.
ODOM_FRESH_SEC = 1.0
# 발행자 오차와 두 비교 시점의 로컬 시계 오차를 합친 순서 여유(초)다.
ODOM_CLOCK_MARGIN_SEC = RECEIPT_ORDER_MARGIN_NS / 1e9


@dataclass
class NavCallResult:
    """단일 Nav2 액션 호출(`send_goal` 또는 `spin_step`)의 최종 결과."""

    outcome: str               # OUTCOME_* 상수 중 하나
    error_code: str = ''       # 성공·취소 시 빈 문자열, 차단·실패 시 ERR_* 코드
    message: str = ''          # 사람이 읽을 수 있는 한글 요약 메시지
    retry_count: int = 0       # 첫 시도를 제외한 재시도 횟수
    stop_confirmed: bool = True  # 취소·종료 시 실제 정지 확인 여부(미확인 시 False)


class NavClientWrapper:
    """단일 로봇의 Nav2 `navigate_to_pose` / `spin` 클라이언트 및 정지 감시기."""

    def __init__(
        self,
        node,
        retry_limit: int = 3,
        retry_wait_sec: float = 2.0,
        response_timeout_sec: float = 5.0,
        stop_confirm_timeout_sec: float = 1.5,
        verify_odom_stop: bool = True,
        nav_action_name: str = 'navigate_to_pose',
        spin_action_name: str = 'spin',
        odom_topic_name: str = 'odom',
        odom_fresh_sec: float = ODOM_FRESH_SEC,
        goal_journal_path: str = ':memory:',  # 실제 노드는 재시작에도 유지되는 파일 경로를 지정
    ):
        """Nav2 액션 클라이언트와 odom 속도 구독을 초기화한다.

        입력:
            node: 상위 ROS 2 노드(상대 토픽/액션 이름은 노드 네임스페이스를 자동 따른다).
            retry_limit: `STATUS_ABORTED` 시 최대 재시도 횟수(기본 3회).
            retry_wait_sec: 재시도 전 대기 시간(초, 기본 2.0초).
            response_timeout_sec: 서버 준비·목표 수락·취소 응답 제한 시간(초, 기본 5.0초).
            stop_confirm_timeout_sec: 취소 후 odom 속도 0 수렴 확인 제한 시간(초, 기본 1.5초).
            verify_odom_stop: True이면 최신 odom으로 실제 정지를 확인한다. False는 확인을 건너뛰는 시험용 설정이다.
            nav_action_name: 이동 액션 이름(네임스페이스 상대, 기본 'navigate_to_pose').
            spin_action_name: 회전 액션 이름(네임스페이스 상대, 기본 'spin').
            odom_topic_name: 오도메트리 토픽 이름(네임스페이스 상대, 기본 'odom').
            odom_fresh_sec: 정지 근거로 인정하는 odom의 최대 나이(초, 기본 1.0초). 양의 유한값이어야 한다.
            goal_journal_path: 전송 전에 UUID를 기록할 SQLite 경로. 메모리 방식은 시험용이다.
        """
        # 상위 노드 및 설정 저장
        self._node = node
        self._retry_limit = max(0, int(retry_limit))
        self._retry_wait_sec = max(0.0, float(retry_wait_sec))
        self._response_timeout_sec = max(0.1, float(response_timeout_sec))
        self._stop_confirm_timeout_sec = max(0.1, float(stop_confirm_timeout_sec))
        self._verify_odom_stop = bool(verify_odom_stop)
        self._odom_fresh_sec = float(odom_fresh_sec)
        if not math.isfinite(self._odom_fresh_sec) or self._odom_fresh_sec <= 0.0:
            raise ValueError('odom_fresh_sec는 0보다 큰 유한값이어야 합니다.')  # 잘못된 값으로 판정을 끄지 못하게 함
        if not self._verify_odom_stop:  # 안전 확인을 끈 사실을 숨기지 않음
            node.get_logger().warning(
                'verify_odom_stop=False: 실제 정지를 확인하지 않습니다. 실물 주행에는 쓰지 마세요.')

        # 블로킹 대기 중에도 액션/odom 콜백이 동시에 처리되도록 재진입 콜백 그룹 사용
        self._cb_group = ReentrantCallbackGroup()

        # 단일 로봇 동시 목표 진입(중복 Goal) 차단용 락과 상태 플래그
        self._flight_lock = threading.Lock()
        self._in_flight = False

        # 최신 odom 속도 스냅샷(스레드 안전 접근용 락)
        self._odom_lock = threading.Lock()
        self._odom_at: Optional[float] = None  # 마지막 odom을 받은 단조 시각(초). None이면 미수신
        # 실제 주행에서 역행 차단과 처음 잡은 시간 기준은 프로세스를 다시 켜도 남긴다.
        clock_path = None if goal_journal_path == ':memory:' else f'{goal_journal_path}.clock'
        self._odom_clock = SafetyClock(clock_path)
        clock = node.get_clock()
        if isinstance(clock, ROSClock):  # ROS 실행 중인 노드는 읽기 사이의 역행도 통지받는다.
            self._odom_clock_jump = clock.create_jump_callback(
                JumpThreshold(min_forward=None, min_backward=ClockDuration(nanoseconds=-1)),
                pre_callback=self._odom_clock.invalidate,
            )
        self._odom_clock.observe(clock.now().nanoseconds)  # 구독 시작 전 시간 기준을 저장한다.
        self._odom_stamp = 0.0  # 마지막 odom의 측정 시각(header.stamp, ROS 시각 초). 0이면 시각 없음
        self._last_vx = 0.0
        self._last_wz = 0.0

        self._goal_journal = GoalJournal(goal_journal_path)  # 전송 예외와 재시작에도 UUID를 보존
        self._late_send = None  # 같은 프로세스에서는 늦은 수락 응답도 STOP 기한까지 기다린다.

        # Nav2 기본 액션 클라이언트 생성 (네임스페이스 상대 이름 사용)
        self._nav_client = ActionClient(
            node,
            NavigateToPose,
            nav_action_name,
            callback_group=self._cb_group,
        )
        self._spin_client = ActionClient(
            node,
            Spin,
            spin_action_name,
            callback_group=self._cb_group,
        )

        # 재시작으로 GoalHandle이 없어도 공개 액션 서비스로 같은 UUID를 확인한다.
        self._goal_services = {}
        for client, action, name in (
            (self._nav_client, NavigateToPose, nav_action_name),
            (self._spin_client, Spin, spin_action_name),
        ):
            endpoint = node.resolve_topic_name(name)  # 로봇 네임스페이스를 포함해 저장한다.
            result_type = action.Impl.GetResultService
            result = node.create_client(result_type, f'{endpoint}/_action/get_result',
                                        callback_group=self._cb_group)
            cancel = node.create_client(CancelGoal, f'{endpoint}/_action/cancel_goal',
                                        callback_group=self._cb_group)
            self._goal_services[client] = (endpoint, result_type, result, cancel)

        # 실제 정지 확인을 위한 odom 구독 (BEST_EFFORT는 RELIABLE/TRANSIENT_LOCAL 발행과 호환)
        self._odom_sub = node.create_subscription(
            Odometry,
            odom_topic_name,
            self._on_odom,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )

    def _odom_ros_now_locked(self) -> Optional[float]:
        """연속성이 확인된 ROS 시각(초)을 반환한다. 불신 상태에서는 기존 odom도 무효다."""
        now_ns = self._node.get_clock().now().nanoseconds
        if not self._odom_clock.observe(now_ns):
            self._odom_at = None
            return None
        return now_ns / 1e9

    def _on_odom(self, msg: Odometry) -> None:
        """측정 시각이 유효하고 순서가 앞으로 가는 표본만 저장한다."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._odom_lock:
            ros_now = self._odom_ros_now_locked()
            if (ros_now is None or stamp <= 0.0 or stamp > ros_now
                    or ros_now - stamp + ODOM_CLOCK_MARGIN_SEC > self._odom_fresh_sec):
                self._odom_at = None  # 미래·오래된·무시각 표본은 정지 근거를 갱신하지 못한다.
                return
            if stamp <= self._odom_stamp:
                return  # 중복이나 뒤늦은 속도 0이 최신 움직임을 덮지 못한다.
            self._odom_at = time.monotonic()  # 대기와 수신 경과는 단조 시각으로 계산한다.
            self._odom_stamp = stamp
            self._last_vx = float(msg.twist.twist.linear.x)
            self._last_wz = float(msg.twist.twist.angular.z)

    def odom_stop_issue(self, since: Optional[Tuple[float, float]] = None) -> str:
        """정지 미확인 이유를 반환한다. since는 확인 시작의 단조 및 ROS 시각이다."""
        with self._odom_lock:
            ros_now = self._odom_ros_now_locked()
            if ros_now is None:
                return 'ROS 시계의 연속성을 확인할 수 없어 정지를 확인하지 못했습니다.'
            received_at, stamp = self._odom_at, self._odom_stamp
            vx, wz = self._last_vx, self._last_wz
        if received_at is None:
            return '유효한 시각의 odom을 받지 못했습니다.'
        if (time.monotonic() - received_at > self._odom_fresh_sec
                or ros_now - stamp + ODOM_CLOCK_MARGIN_SEC > self._odom_fresh_sec):
            return 'odom이 오래됐습니다.'
        if since is not None and (received_at < since[0] or stamp <= since[1] + ODOM_CLOCK_MARGIN_SEC):
            return '시계 오차를 포함하면 정지 확인 시작 뒤의 odom인지 알 수 없습니다.'
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return 'odom 속도 값이 올바르지 않습니다.'
        if abs(vx) > STOP_LINEAR_EPS or abs(wz) > STOP_ANGULAR_EPS:
            return f'로봇이 움직입니다(선속도 {vx:.2f}m/s, 각속도 {wz:.2f}rad/s).'
        return ''

    def is_odom_stopped(self) -> bool:
        """최신 odom이 정지를 나타낼 때만 True를 반환한다(미수신·오래됨은 False)."""
        return not self._verify_odom_stop or not self.odom_stop_issue()

    def wait_stopped(self) -> Tuple[bool, str]:
        """미확인 목표가 없고 지금부터 새로 받은 odom이 정지를 나타내는지 확인한다.

        출력: `(정지 확인 여부, 확인하지 못한 이유)`. 최대 `stop_confirm_timeout_sec` 동안 기다린다.
        """
        issue = self.goal_tracking_issue()
        if issue:
            return False, issue
        with self._odom_lock:
            started_ros = self._odom_ros_now_locked()
            if started_ros is None:
                return False, 'ROS 시계의 연속성을 확인할 수 없어 정지를 확인하지 못했습니다.'
            since = (time.monotonic(), started_ros)
        if not self._verify_odom_stop:  # 명시적으로 끈 시험 설정
            return True, ''
        if self._wait_until(
                lambda: not self.odom_stop_issue(since), self._stop_confirm_timeout_sec):
            return True, ''
        return False, self.odom_stop_issue(since) or '정지 확인 시간이 초과됐습니다.'

    def close_goal_journal(self) -> None:
        """콜백 종료 뒤 기록 파일을 닫는다. 미확인 목표는 그대로 남긴다."""
        self._goal_journal.close()

    def goal_tracking_issue(self) -> str:
        """미확인 목표 또는 저장소 오류가 있으면 신규 Goal 차단 이유를 반환한다."""
        try:
            if self._goal_journal.pending() is not None:
                return '이전 Nav2 목표의 종료를 확인하지 못했습니다.'
        except Exception as exc:
            return f'Nav2 목표 기록을 확인할 수 없습니다: {exc}'
        return ''

    def _send_tracked(self, client, goal, feedback_callback=None):
        """보내기 전에 UUID를 영속화한다. 전송 자체가 예외로 끝나도 기록을 남긴다."""
        goal_id = self._goal_journal.record(self._goal_services[client][0])
        return goal_id, client.send_goal_async(
            goal, feedback_callback=feedback_callback, goal_uuid=goal_id)

    def cancel_leftovers(self, timeout_sec: float) -> Tuple[bool, str]:
        """남은 UUID를 취소하고 종결 결과를 조회한다. UNKNOWN·미응답·예외는 보존한다."""
        try:
            deadline = time.monotonic() + timeout_sec
            pending = self._goal_journal.pending()
            if pending is None:
                return True, ''
            endpoint, saved_uuid = pending
            goal_id = UUID(uuid=list(saved_uuid))
            late = self._late_send  # 응답 전에는 서버가 이 UUID를 아직 모를 수 있다.
            if late is not None and late[0] == saved_uuid:
                if not self._wait_until(late[1].done, max(0.0, deadline - time.monotonic())):
                    return False, '이전 Nav2 목표의 수락 응답을 아직 확인하지 못했습니다.'
                if self._goal_journal.pending() is None:
                    return True, ''  # 늦은 거부 또는 종결 콜백이 확인했다.
            for client, (name, result_type, result, cancel) in self._goal_services.items():
                if name != endpoint:
                    continue  # 원래 보낸 액션의 결과만 인정한다.
                if not client.server_is_ready():
                    return False, 'Nav2에 연결되지 않아 이전 목표의 종료를 확인할 수 없습니다.'
                result_future = result.call_async(result_type.Request(goal_id=goal_id))
                cancel_future = None
                try:
                    request = CancelGoal.Request()
                    request.goal_info.goal_id = goal_id  # 다른 목표에는 취소를 보내지 않는다.
                    try:
                        cancel_future = cancel.call_async(request)
                    except Exception as exc:
                        self._node.get_logger().warning(f'이전 목표 취소 요청 실패: {exc}')
                    if self._wait_until(result_future.done, max(0.0, deadline - time.monotonic())):
                        if result_future.result().status in TERMINAL_GOAL_STATES:
                            self._goal_journal.forget(goal_id)
                finally:
                    result.remove_pending_request(result_future)  # 응답을 못 받아도 로컬 요청은 정리한다.
                    if cancel_future is not None:
                        cancel.remove_pending_request(cancel_future)
                break
            issue = self.goal_tracking_issue()
            return not issue, issue
        except Exception as exc:
            return False, f'이전 Nav2 목표의 종료 확인 실패: {exc}'

    def send_goal(
        self,
        pose: PoseStamped,
        should_cancel: Callable[[], bool] = lambda: False,
        on_feedback: Optional[Callable[[float, int], None]] = None,
    ) -> NavCallResult:
        """Nav2 `NavigateToPose`로 이동을 요청하고 결과를 정규화해 반환한다.

        불변조건:
        - 이미 실행 중인 호출이 있으면 즉시 OUTCOME_FAILED(중복 목표 거부) 반환.
        - `STATUS_ABORTED`일 때만 `retry_wait_sec` 대기 후 최대 `retry_limit`회 재시도한다.
        - `STATUS_UNKNOWN`, 목표 거부, 서버 미응답/끊김, 취소 거부/타임아웃, 통신 예외는
          절대 재시도하지 않고 즉시 `OUTCOME_FAILED`(`ERR_NAV_FAILED`)를 반환한다.
        - 취소 시 Cancel 응답 수락 + 최종 STATUS_CANCELED + (조건부) odom 정지 확인을 모두 통과해야
          `stop_confirmed=True` 및 `OUTCOME_CANCELED`를 반환한다.
        - 수락 대기 타임아웃 뒤 늦게 수락된 Goal은 콜백에서 즉시 취소 요청한다.
        """
        if not self._flight_lock.acquire(blocking=False):  # 다른 호출이 진행 중
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '이미 실행 중인 Nav2 호출이 있어 중복 목표를 거부했습니다.',
                stop_confirmed=False,  # 진행 중인 주행이 있어 정지로 볼 수 없음
            )
        retry_idx = 0  # 현재 시도 번호(0이 첫 시도)
        try:
            self._in_flight = True  # 실행 중 표시
            issue = self.goal_tracking_issue()
            if issue:  # 새 목표로 이전 미확인 동작을 덮지 않는다.
                return NavCallResult(OUTCOME_FAILED, ERR_NAV_FAILED, issue, stop_confirmed=False)
            for retry_idx in range(self._retry_limit + 1):  # 첫 시도 + 재시도
                if retry_idx > 0:  # ABORTED 뒤 재시도 전 대기
                    if self._wait_until(should_cancel, self._retry_wait_sec):
                        return self._canceled_without_goal(retry_idx - 1)
                result = self._try_navigate_once(
                    pose, should_cancel, on_feedback, retry_idx)
                if result is not None:  # None만 재시도 신호
                    return result
            stopped, issue = self.wait_stopped()  # 막혔다는 결과만으로는 정지를 알 수 없음
            return NavCallResult(  # 재시도 한도까지 모두 ABORTED
                OUTCOME_BLOCKED,
                ERR_PATH_BLOCKED,
                ('재시도 한도를 넘어 경로가 차단된 것으로 판단했습니다. ' + issue).strip(),
                retry_count=self._retry_limit,
                stop_confirmed=stopped,
            )
        except Exception as exc:  # rclpy 통신 예외는 재시도하지 않음
            self._node.get_logger().error(f'NavigateToPose 통신 예외: {exc}')
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                f'Nav2 통신 예외: {exc}',
                retry_count=retry_idx,
                stop_confirmed=False,
            )
        finally:
            self._in_flight = False  # 실행 중 표시 해제
            self._flight_lock.release()  # 다음 목표 허용

    def spin_step(
        self,
        target_yaw_rad: float,
        time_allowance_sec: float = 10.0,
        should_cancel: Callable[[], bool] = lambda: False,
    ) -> NavCallResult:
        """Nav2 `Spin` 액션으로 지정 각도(rad)만큼 제자리 회전을 요청한다.

        입력:
            target_yaw_rad: 상대 회전 각도(rad).
            time_allowance_sec: 회전 허용 시간(초).
            should_cancel: 중단 요청 여부를 반환하는 콜백.
        출력:
            NavCallResult (서버 미가용·거부·ABORTED 시 OUTCOME_FAILED/BLOCKED 반환,
            상위 RouteExecutor가 이를 받아 정지 관찰로 폴백한다).
        주의:
            회전 스캔은 재시도하지 않고 단일 시도 결과만 반환한다.
        """
        if not self._flight_lock.acquire(blocking=False):  # 이동·회전 중복 차단
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '이미 실행 중인 Nav2 호출이 있어 회전을 거부했습니다.',
                stop_confirmed=False,
            )
        try:
            self._in_flight = True  # 실행 중 표시
            issue = self.goal_tracking_issue()
            if issue:  # 이동 목표가 미확인이어도 회전을 시작하지 않는다.
                return NavCallResult(OUTCOME_FAILED, ERR_NAV_FAILED, issue, stop_confirmed=False)
            self._wait_until(  # 서버 준비 또는 취소 요청을 기다림
                lambda: should_cancel() or self._spin_client.server_is_ready(),
                self._response_timeout_sec,
            )
            if should_cancel():  # 전송 전에 취소되면 목표를 보내지 않음
                return self._canceled_without_goal(0)
            if not self._spin_client.server_is_ready():  # 서버 미가용
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 액션 서버를 사용할 수 없습니다.',
                    stop_confirmed=self.is_odom_stopped(),
                )
            goal = Spin.Goal()  # 회전 목표 생성
            goal.target_yaw = float(target_yaw_rad)  # 상대 회전 각도(rad)
            seconds = max(0.0, float(time_allowance_sec))  # 음수 방지
            goal.time_allowance = Duration(  # 초를 sec/nanosec으로 분리
                sec=int(seconds),
                nanosec=int((seconds - int(seconds)) * 1e9),
            )
            goal_id, send_future = self._send_tracked(self._spin_client, goal)  # 기록 뒤 전송
            if not self._wait_until(
                    send_future.done, self._response_timeout_sec):
                self._watch_unanswered(goal_id, send_future)
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 목표 수락 응답 시간이 초과됐습니다.',
                    stop_confirmed=False,
                )
            goal_handle = send_future.result()  # 수락 결과
            if not goal_handle.accepted:  # 명시적으로 거부된 UUID만 지운다.
                self._goal_journal.forget(goal_id)
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 목표가 거부됐습니다.',
                    stop_confirmed=self.is_odom_stopped(),
                )
            return self._wait_action_result(  # 완료·취소 대기(재시도 없음)
                self._spin_client, goal_id, goal_handle, should_cancel, False)
        except Exception as exc:  # 통신 예외 방어
            self._node.get_logger().error(f'Spin 통신 예외: {exc}')
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                f'Spin 통신 예외: {exc}',
                stop_confirmed=False,
            )
        finally:
            self._in_flight = False  # 실행 중 표시 해제
            self._flight_lock.release()  # 다음 목표 허용

    def _try_navigate_once(
        self,
        pose: PoseStamped,
        should_cancel: Callable[[], bool],
        on_feedback: Optional[Callable[[float, int], None]],
        retry_idx: int,
    ) -> Optional[NavCallResult]:
        """`NavigateToPose`를 1회 전송한다.

        반환값:
            `NavCallResult`: 최종 확정된 결과(성공·취소·실패).
            `None`: Nav2가 `STATUS_ABORTED`를 반환해 재시도가 필요한 경우에만 반환한다.
        """
        self._wait_until(  # 서버 준비 또는 취소 요청을 기다림
            lambda: should_cancel() or self._nav_client.server_is_ready(),
            self._response_timeout_sec,
        )
        if should_cancel():  # 전송 전에 취소되면 목표를 보내지 않음
            return self._canceled_without_goal(retry_idx)
        if not self._nav_client.server_is_ready():  # 서버 미가용은 재시도 금지
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                'NavigateToPose 액션 서버를 사용할 수 없습니다.',
                retry_count=retry_idx,
                stop_confirmed=self.is_odom_stopped(),
            )

        def _feedback(feedback_msg) -> None:
            """Nav2 피드백에서 남은 거리와 복구 횟수를 전달한다."""
            if on_feedback is not None:  # 수신자가 있을 때만 전달
                on_feedback(
                    float(feedback_msg.feedback.distance_remaining),
                    int(feedback_msg.feedback.number_of_recoveries),
                )

        goal = NavigateToPose.Goal()  # 이동 목표 생성
        goal.pose = pose  # map 좌표 목적지
        goal_id, send_future = self._send_tracked(self._nav_client, goal, _feedback)
        if not self._wait_until(send_future.done, self._response_timeout_sec):
            self._watch_unanswered(goal_id, send_future)  # 늦은 수락 취소
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '목표 수락 응답 시간이 초과됐습니다.',
                retry_count=retry_idx,
                stop_confirmed=False,
            )
        goal_handle = send_future.result()  # 수락 결과
        if not goal_handle.accepted:  # 명시적 거부는 재시도하지 않는다.
            self._goal_journal.forget(goal_id)
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                'Nav2가 목표를 거부했습니다.',
                retry_count=retry_idx,
                stop_confirmed=self.is_odom_stopped(),
            )
        result = self._wait_action_result(
            self._nav_client, goal_id, goal_handle, should_cancel, True)
        if result is not None:  # 확정 결과에는 재시도 횟수를 기록
            result.retry_count = retry_idx
        return result

    def _wait_action_result(
        self,
        client: ActionClient,
        goal_id: UUID,
        goal_handle,
        should_cancel: Callable[[], bool],
        is_navigate: bool,
    ) -> Optional[NavCallResult]:
        """수락된 Nav2 Goal의 완료를 기다리며 취소·연결 끊김·예외를 처리한다.

        반환값:
            `is_navigate=True`이고 최종 상태가 `STATUS_ABORTED`일 때만 `None`(재시도 신호)을 반환한다.
            그 외 상태(`SUCCEEDED`, `CANCELED`, `UNKNOWN`, 취소 거부/타임아웃, 서버 끊김, 예외)는
            모두 명시적 `NavCallResult`로 반환해 오재시도와 오보고를 차단한다.
        """
        def _failed(message: str) -> NavCallResult:
            """정지를 확인하지 못한 실패 결과를 만든다."""
            return NavCallResult(
                OUTCOME_FAILED, ERR_NAV_FAILED, message, stop_confirmed=False)

        def _canceled() -> NavCallResult:
            """취소된 목표의 실제 정지를 확인해 결과를 만든다."""
            stopped, issue = self.wait_stopped()  # 새로 받은 odom의 속도 0 확인
            if stopped:
                return NavCallResult(
                    OUTCOME_CANCELED, message='취소 후 정지했습니다.')
            return _failed(f'취소됐지만 odom 정지를 확인하지 못했습니다. {issue}')

        try:
            result_future = goal_handle.get_result_async()  # 최종 결과 요청
            cancel_future = None  # 취소 요청 future(1회만 전송)
            cancel_accepted = False  # 서버의 취소 수락 여부
            deadline = 0.0  # 취소 응답 또는 종결 제한 시각
            lost_since = None  # 서버 끊김이 시작된 시각
            while True:
                if result_future.cancelled():
                    raise RuntimeError('Nav2 결과 대기가 취소됐습니다.')  # 목표 종결은 확인하지 못함
                finished = result_future.done()  # 결과 도착 여부
                now = time.monotonic()  # 벽시계 변경에 영향받지 않는 시간
                if not finished and cancel_future is None and should_cancel():
                    cancel_future = goal_handle.cancel_goal_async()  # 취소 요청
                    deadline = now + self._response_timeout_sec
                if cancel_future is not None and not cancel_accepted:
                    if cancel_future.done():  # 취소 응답 확인
                        if cancel_future.result().goals_canceling:
                            cancel_accepted = True
                            deadline = now + self._response_timeout_sec
                        elif not result_future.done():  # 실행 중인데 거부됨
                            return _failed('Nav2가 취소 요청을 거부했습니다.')
                    elif now > deadline:
                        return _failed('취소 응답 시간이 초과됐습니다.')
                elif cancel_accepted and not finished and now > deadline:
                    return _failed('취소 수락 뒤 목표가 종료되지 않았습니다.')
                if finished and (
                    cancel_future is None
                    or cancel_accepted
                    or cancel_future.done()
                ):
                    break  # 결과와 취소 응답이 모두 정리됨
                if not finished:
                    if client.server_is_ready():  # 연결 정상
                        lost_since = None
                    elif lost_since is None:  # 끊김 시작
                        lost_since = now
                    elif now - lost_since >= self._response_timeout_sec:
                        if cancel_future is None:  # 남은 목표 취소 시도
                            goal_handle.cancel_goal_async()
                        return _failed('Nav2 서버 연결이 끊겼습니다.')
                time.sleep(POLL_SEC)
            status = result_future.result().status  # 예외·미확정 상태는 기록을 지우지 않는다.
            if status in TERMINAL_GOAL_STATES:
                self._goal_journal.forget(goal_id)
        except Exception:
            try:
                goal_handle.cancel_goal_async()  # 예외 시에도 주행 취소 시도
            except Exception as cancel_exc:
                self._node.get_logger().warning(f'예외 뒤 취소 실패: {cancel_exc}')
            raise  # 호출자가 OUTCOME_FAILED로 정규화

        if status == GoalStatus.STATUS_SUCCEEDED:  # 정상 완료
            return NavCallResult(OUTCOME_SUCCEEDED, message='목표를 완료했습니다.')
        if status == GoalStatus.STATUS_CANCELED:
            if not cancel_accepted:  # 우리가 수락받은 취소가 아님
                return _failed('취소 수락 없이 목표가 취소됐습니다.')
            return _canceled()
        if status == GoalStatus.STATUS_ABORTED:
            if cancel_future is not None:  # 취소 중 ABORTED는 재시도 금지
                return _canceled()
            if is_navigate:
                return None  # 유일한 재시도 신호
            stopped, issue = self.wait_stopped()  # 회전 중단 뒤에도 실제 정지를 확인
            return NavCallResult(
                OUTCOME_BLOCKED, ERR_PATH_BLOCKED, f'회전이 중단됐습니다. {issue}'.strip(),
                stop_confirmed=stopped)
        return _failed(f'Nav2 결과를 알 수 없습니다(status={status}).')

    def _watch_unanswered(self, goal_id: UUID, send_future) -> None:
        """수락 응답이 늦게 오면 취소한다. 증거가 없으면 저장된 UUID를 유지한다."""
        self._late_send = (bytes(goal_id.uuid), send_future)
        send_future.add_done_callback(lambda done: self._cancel_late_goal(goal_id, done))

    def _cancel_late_goal(self, goal_id: UUID, send_future) -> None:
        """늦은 거부 또는 종결 응답만 기록 해제에 쓴다. 취소 예외와 결과 확인은 분리한다."""
        def record_result(future) -> None:
            """늦은 목표의 종결 결과를 받으면 기록을 지운다."""
            try:
                if future.result().status in TERMINAL_GOAL_STATES:
                    self._goal_journal.forget(goal_id)
            except Exception as exc:
                self._node.get_logger().warning(f'늦은 목표의 종료 미확인: {exc}')

        try:
            goal_handle = send_future.result()
            if not goal_handle.accepted:
                self._goal_journal.forget(goal_id)
                return
            try:
                goal_handle.cancel_goal_async()
            finally:  # 취소 발행이 실패해도 결과 조회를 시도한다.
                goal_handle.get_result_async().add_done_callback(record_result)
        except Exception as exc:
            self._node.get_logger().warning(f'늦은 목표의 수락 또는 취소 미확인: {exc}')

    def _canceled_without_goal(self, retry_count: int) -> NavCallResult:
        """보낸 목표가 없는 상태의 취소 결과를 정지 확인 후 만든다."""
        stopped, issue = self.wait_stopped()  # 직전 주행이 멈췄는지 확인
        if stopped:
            return NavCallResult(
                OUTCOME_CANCELED,
                message='목표 전송 전에 취소됐습니다.',
                retry_count=retry_count,
            )
        return NavCallResult(
            OUTCOME_FAILED,
            ERR_NAV_FAILED,
            f'취소 요청 뒤 odom 정지를 확인하지 못했습니다. {issue}',
            retry_count=retry_count,
            stop_confirmed=False,
        )

    @staticmethod
    def _wait_until(
        condition: Callable[[], bool],
        timeout_sec: float,
    ) -> bool:
        """조건이 참이 되거나 제한 시간이 지날 때까지 `POLL_SEC` 간격으로 대기한다."""
        deadline = time.monotonic() + timeout_sec  # 제한 시각
        while True:
            if condition():  # 조건 충족
                return True
            if time.monotonic() >= deadline:  # 시간 초과
                return False
            time.sleep(POLL_SEC)
