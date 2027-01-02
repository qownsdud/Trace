"""공유 커버리지 격자 기반 동적 전역 바닥 탐색 오케스트레이터 노드(`coverage_search_node`).

기존 PC A(`/robot1`) · PC B(`/robot2`)의 `trace_navigation_node` 코드를 전혀 수정하지 않고,
기존 표준 인터페이스(`/robot1/map`, `/{ns}/global_costmap/costmap`, `/{ns}/robot_pose`,
`/{ns}/odom`, `/{ns}/execute_route`, `/{ns}/nav_control`)만으로 1대/2대/합류/동적 지시를 조율한다.

추가 동적 제어 토픽:
- `/clicked_point` (`geometry_msgs/PointStamped`): RViz `Publish Point`로 특정 좌표 긴급 확인 선점
- `/coverage/inspect_point` (`geometry_msgs/PointStamped`): 관제/외부 노드의 특정 좌표 긴급 확인
- `/coverage/command` (`std_msgs/String` JSON):
  - `{"cmd": "inspect", "points": [[x, y], ...], "robot": "auto"}`
  - `{"cmd": "set_priority", "zones": ["zone_c", "zone_a"], "preempt": true}`
  - `{"cmd": "reset_zone", "zones": ["zone_a"]}`
  - `{"cmd": "exclude_robot", "robot": "robot2"}` / `{"cmd": "include_robot", "robot": "robot2"}`
  - `{"cmd": "pause"}` / `{"cmd": "resume"}`

발행 토픽:
- `/navigation/coverage_map` (`nav_msgs/OccupancyGrid`): RViz 실시간 탐색 완료 오버레이
- `/navigation/coverage_ratio` (`std_msgs/Float32`): 전체 가시 바닥 완료율(0.0~1.0)
- `/navigation/coverage_status` (`std_msgs/String` JSON): 구역별 진행률·로봇 상태·미확인 목록
"""
from collections import deque  # 긴급 확인 대기열
from dataclasses import dataclass, field  # 상태 자료구조
import json  # 명령·상태 JSON 변환
import math  # 각도·거리 계산
import threading  # 콜백 간 상태 보호
import time  # 단조 시각
from typing import Deque, Dict, List, Optional, Tuple  # 타입 표기

from geometry_msgs.msg import PointStamped, PoseStamped  # 좌표·자세 메시지
from nav_msgs.msg import OccupancyGrid, Odometry  # 지도·속도 메시지
import rclpy  # ROS 2 파이썬 클라이언트
from rclpy.action import ActionClient  # ExecuteRoute 액션 클라이언트
from rclpy.callback_groups import ReentrantCallbackGroup  # 콜백 동시 실행 허용
from rclpy.executors import MultiThreadedExecutor  # 다중 스레드 실행기
from rclpy.node import Node  # 노드 기반 클래스
from rclpy.qos import (  # 토픽 QoS 설정
    DurabilityPolicy,
    HistoryPolicy,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Float32, String  # 완료율·명령/상태 메시지
from trace_interfaces.action import ExecuteRoute  # 경로 주행 액션
from trace_interfaces.msg import RobotPose  # 로봇 위치 메시지
from trace_interfaces.srv import NavControl  # 정지 제어 서비스
from trace_navigation.control_link import CONTROL_LINK_TOPIC  # 관제 상태 토픽
from trace_navigation.coverage_grid import CoverageGrid, SCORING_GAIN_RATE  # 격자 엔진
from trace_navigation.navigation_node import resolve_default_zones_file  # 구역 파일 자동 탐색
import yaml  # zones.yaml 읽기

# `coverage_params.yaml`과 같은 기본값 (priority_zones는 빈 목록이라 별도 선언)
_DEFAULT_PARAMS = {
    'robot_namespaces': ['robot1', 'robot2'],  # 대상 로봇
    'map_frame': 'map',  # 지도 프레임
    'zones_file': '',  # 비어 있으면 자동 탐색
    'include_lobby': True,  # 로비 탐색 여부
    'downsample_factor': 4,  # 격자 다운샘플 배율
    'min_clearance_m': 0.40,  # 기본 벽 여유
    'fallback_clearance_m': 0.30,  # 폴백 벽 여유
    'candidate_spacing_m': 0.40,  # 후보 간격 (0.20 m 격자 2칸, 좁은 방 교차 조준용)
    'candidate_yaw_steps': 8,  # 후보 방향 수
    'doorway_margin_m': 0.25,  # 문턱 여백
    'camera_fov_deg': 60.0,  # 수평 화각
    'camera_min_range_m': 0.70,  # 최소 관측 거리 (비전 6중 검증 하한 0.70 m 정합)
    'camera_max_range_m': 1.60,  # 최대 관측 거리
    'required_seen_sec': 1.5,  # 확정 누적 시간
    'max_linear_vel_mps': 0.30,  # 누적 허용 선속도
    'max_angular_vel_radps': 0.60,  # 누적 허용 각속도
    'nav_v_max_mps': 0.26,  # 시간 추정 선속도
    'nav_w_max_radps': 1.0,  # 시간 추정 각속도
    'dwell_sec': 1.5,  # 도착 후 관찰 시간
    'min_gain_cells': 3,  # 종료 기준 셀 수
    'scoring_mode': SCORING_GAIN_RATE,  # 점수 방식
    'exp_decay_lambda': 0.15,  # 비교용 감쇠 계수
    'min_robot_goal_sep_m': 0.80,  # 로봇 간 이격
    'blocked_radius_m': 0.60,  # 차단 반경
    'blocked_cooldown_sec': 20.0,  # 1차 쿨다운
    'blocked_max_retries': 2,  # 최대 재시도
    'vantage_min_range_m': 0.70,  # 긴급 확인 최소 거리 (비전 하한 0.70 m 정합)
    'vantage_max_range_m': 1.50,  # 긴급 확인 최대 거리 (camera_max_range_m 이내)
    'batch_size': 2,  # 한 번에 보낼 시점 수
    'robot_stale_sec': 5.0,  # 통신 두절 판정
    'route_task_type': 2,  # TASK_SPOT_VERIFY
    'control_period_sec': 0.5,  # 제어 주기
    'publish_period_sec': 1.0,  # 발행 주기
    # STOP 응답이 없을 때 다시 보내는 시간이며 정지로 간주하는 시간이 아니다. 주행 노드의 최대 처리 13.5초보다
    # 짧지만, 주행 노드는 겹친 STOP을 차례로 판정하므로 정지가 확인되는 대로 다시 보낸 STOP에 답이 온다.
    'preempt_stop_timeout_sec': 10.0,
}

# `CoverageGrid` 생성자에 그대로 전달하는 파라미터 이름
_GRID_PARAMS = (
    'min_clearance_m', 'fallback_clearance_m', 'candidate_spacing_m', 'candidate_yaw_steps',
    'doorway_margin_m', 'camera_fov_deg', 'camera_min_range_m', 'camera_max_range_m',
    'required_seen_sec', 'max_linear_vel_mps', 'max_angular_vel_radps', 'nav_v_max_mps',
    'nav_w_max_radps', 'dwell_sec', 'min_gain_cells', 'exp_decay_lambda',
    'min_robot_goal_sep_m', 'blocked_radius_m', 'blocked_cooldown_sec', 'blocked_max_retries',
    'vantage_min_range_m', 'vantage_max_range_m', 'include_lobby',
)

# 위치 수신 간격이 벌어졌을 때 한 번에 누적할 최대 시간(s): 관측하지 않은 공백은 인정하지 않음
_MAX_SEEN_DT_SEC = 0.5

# 정지 요청이 거부됐거나 서비스가 없을 때 STOP을 다시 보내는 간격(s). 제어 주기 0.5 s의 두 배로 정했으며 실측값은 아니다.
_STOP_RETRY_SEC = 1.0


@dataclass
class RobotTrackState:
    """단일 로봇의 실시간 위치·속도·주행 상태 및 선점 제어 추적 구조."""

    robot_ns: str                                     # 로봇 네임스페이스(예: robot1)
    pose: Optional[Tuple[float, float, float]] = None  # 최신 (x, y, yaw)
    is_localized: bool = False                        # AMCL 수렴 여부
    last_pose_sec: float = -1e9                       # 마지막 RobotPose 수신 시각(monotonic)
    linear_vel: float = 0.0                           # 최신 odom 선속도(m/s)
    angular_vel: float = 0.0                          # 최신 odom 각속도(rad/s)
    last_update_sec: Optional[float] = None           # 직전 seen_time 누적 시각
    excluded: bool = False                            # 운영자 수동 제외 여부
    locked_zone: str = ''                             # 현재 배타/잠금 구역 ID
    state: str = 'IDLE'                               # IDLE | SENDING | RUNNING | PREEMPTING
    current_mode: str = ''                            # 'COVERAGE' | 'SPOT_INSPECT'
    active_goals: List[Tuple[float, float, float, str]] = field(default_factory=list)
    goal_handle: object = None                        # 진행 중 ExecuteRoute goal_handle
    pending_inspect: Optional['SpotInspectTask'] = None  # 선점 완료 후 바로 실행할 긴급 확인 작업
    preempt_deadline_sec: float = 0.0                 # 선점 CMD_STOP 대기 마감 시각
    preempt_future: object = None                     # 비동기 NavControl 호출 Future
    next_stop_sec: float = 0.0                        # STOP을 다시 보낼 단조 시각
    stop_confirmed: bool = False                      # 이번 정지 요청의 성공 응답을 받았는지
    route_ended: bool = True                          # 마지막으로 보낸 경로의 종료를 확인했는지
    last_goal_sent_sec: float = 0.0                   # 최근 Goal 전송 시각


@dataclass
class SpotInspectTask:
    """특정 좌표 긴급 확인(`spot_inspect`) 요청 항목."""

    target_points: List[Tuple[float, float]]          # 확인할 목표 실좌표 목록
    preferred_robot: str = 'auto'                     # 'auto' 또는 특정 robot_ns
    zone_label: str = 'spot_inspect'                  # ExecuteRoute zone_id 라벨


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """쿼터니언에서 평면 yaw 각도(rad)를 추출한다."""
    siny_cosp = 2.0 * (w * z + x * y)  # yaw의 사인 성분
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)  # yaw의 코사인 성분
    return math.atan2(siny_cosp, cosy_cosp)  # 평면 회전각


class CoverageCoordinatorNode(Node):
    """공유 커버리지 격자를 유지하고 활성 로봇들에 동적 탐색 경로를 배정하는 ROS 2 노드."""

    def __init__(self, node_name: str = 'coverage_search_node', **kwargs):
        """파라미터 선언, 구독자·발행기·클라이언트 및 주기 타이머를 초기화한다."""
        super().__init__(node_name, **kwargs)  # 노드 생성
        for name, default in _DEFAULT_PARAMS.items():  # SSOT 파라미터 선언
            self.declare_parameter(name, default)
        self._params = {name: self.get_parameter(name).value for name in _DEFAULT_PARAMS}
        # 빈 목록 기본값은 타입 추론이 안 되므로 타입을 명시해 선언
        self.declare_parameter('priority_zones', rclpy.Parameter.Type.STRING_ARRAY)
        priority = self.get_parameter_or(  # 지정하지 않았으면 빈 목록 사용
            'priority_zones',
            rclpy.Parameter('priority_zones', rclpy.Parameter.Type.STRING_ARRAY, [])).value
        self._priority_zones: List[str] = [z for z in (priority or []) if z]  # 빈 문자열 제거

        self._map_frame = str(self._params['map_frame'])  # 좌표 기준 프레임
        self._zones_config = self._load_zones(str(self._params['zones_file']))  # 구역 설정
        self._lock = threading.RLock()  # 격자·로봇 상태 보호
        self._cb_group = ReentrantCallbackGroup()  # 응답 콜백 데드락 방지
        self._grid: Optional[CoverageGrid] = None  # 첫 지도를 받으면 생성
        self._costmaps: Dict[str, OccupancyGrid] = {}  # 지도보다 먼저 온 costmap 보관
        self._paused = False  # 전체 일시정지 여부
        self._central_present = False  # 중앙 관제(`/mission/ui_state` 발행 노드)가 있는지
        self._inspect_queue: Deque[SpotInspectTask] = deque()  # 긴급 확인 대기열
        self._failed_inspects: List[dict] = []  # 확인하지 못한 긴급 요청 기록
        self._completed_routes = 0  # 정상 완료한 탐색 경로 수
        self._completed_inspects = 0  # 정상 완료한 긴급 확인 수

        namespaces = [str(n).strip('/') for n in self._params['robot_namespaces']]  # 슬래시 제거
        self._tracks = {ns: RobotTrackState(ns) for ns in namespaces}  # 로봇별 상태
        self._goal_seq = {ns: 0 for ns in namespaces}  # 오래된 콜백 구분용 일련번호
        self._awaiting = {ns: False for ns in namespaces}  # Goal 결과 대기 여부
        self._feedback_index = {ns: 0 for ns in namespaces}  # 진행 중 웨이포인트 번호
        self._retry_after = {ns: 0.0 for ns in namespaces}  # 거절 후 재전송 가능 시각
        self._stale = {ns: False for ns in namespaces}  # 통신 두절 처리 여부
        self._inflight_task: Dict[str, SpotInspectTask] = {}  # 실행 중 긴급 확인
        self._action_clients = {}  # 로봇별 경로 액션 클라이언트
        self._control_clients = {}  # 로봇별 정지 서비스 클라이언트

        latched = QoSProfile(  # 정적 지도·costmap·커버리지 지도 QoS
            reliability=ReliabilityPolicy.RELIABLE,  # 유실 없이 전달
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # 늦게 구독해도 수신
            history=HistoryPolicy.KEEP_LAST,  # 최신 값만 보관
            depth=1,
        )
        pose_qos = QoSProfile(  # RobotPose QoS
            reliability=ReliabilityPolicy.BEST_EFFORT,  # 지연보다 최신성 우선
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        group = self._cb_group  # 모든 입출력이 같은 재진입 그룹 사용
        for ns in namespaces:  # 로봇마다 구독·클라이언트 연결
            self.create_subscription(  # 정적 지도
                OccupancyGrid, f'/{ns}/map',
                lambda msg, n=ns: self._on_static_map(n, msg), latched, callback_group=group)
            self.create_subscription(  # 실시간 장애물 지도
                OccupancyGrid, f'/{ns}/global_costmap/costmap',
                lambda msg, n=ns: self._on_costmap(n, msg), latched, callback_group=group)
            self.create_subscription(  # 로봇 위치
                RobotPose, f'/{ns}/robot_pose',
                lambda msg, n=ns: self._on_pose(n, msg), pose_qos, callback_group=group)
            self.create_subscription(  # 로봇 속도
                Odometry, f'/{ns}/odom',
                lambda msg, n=ns: self._on_odom(n, msg), qos_profile_sensor_data,
                callback_group=group)
            self._action_clients[ns] = ActionClient(  # 경로 전송
                self, ExecuteRoute, f'/{ns}/execute_route', callback_group=group)
            self._control_clients[ns] = self.create_client(  # 선점 정지
                NavControl, f'/{ns}/nav_control', callback_group=group)

        for topic in ('/clicked_point', '/coverage/inspect_point'):  # 긴급 확인 좌표 입력
            self.create_subscription(
                PointStamped, topic, self._on_inspect_point, 10, callback_group=group)
        self.create_subscription(  # 운영 명령 입력
            String, '/coverage/command', self._on_command, 10, callback_group=group)
        self._map_pub = self.create_publisher(  # 탐색 오버레이 지도
            OccupancyGrid, '/navigation/coverage_map', latched)
        self._ratio_pub = self.create_publisher(Float32, '/navigation/coverage_ratio', 10)
        self._status_pub = self.create_publisher(String, '/navigation/coverage_status', 10)
        self.create_timer(  # 배정·선점 처리 주기
            float(self._params['control_period_sec']), self._on_control_tick,
            callback_group=group)
        self.create_timer(  # 상태 발행 주기
            float(self._params['publish_period_sec']), self._on_publish_tick,
            callback_group=group)

    def _load_zones(self, zones_file: str) -> dict:
        """`zones.yaml`을 읽는다. 실패하면 빈 설정(전체 로비)으로 계속 동작한다."""
        path = zones_file or resolve_default_zones_file(__file__)  # 지정 없으면 자동 탐색
        try:
            with open(path, encoding='utf-8') as stream:
                return yaml.safe_load(stream) or {}  # 빈 파일도 빈 설정 처리
        except (OSError, yaml.YAMLError) as exc:  # 파일 없음·문법 오류
            self.get_logger().warning(f'구역 파일을 읽지 못해 전체를 로비로 탐색합니다: {exc}')
            return {}

    def _on_static_map(self, robot_ns: str, msg: OccupancyGrid) -> None:
        """정적 `map` 최초 수신 시 `CoverageGrid`를 초기화한다."""
        with self._lock:
            if self._grid is not None:
                return  # 최초 1회만 생성
            pose = self._tracks[robot_ns].pose  # 위치를 알면 연결 성분 시드로 사용
            try:
                grid = CoverageGrid.from_occupancy_grid(
                    msg, self._zones_config,
                    downsample_factor=int(self._params['downsample_factor']),
                    seed_xy=pose[:2] if pose else None,
                    **{name: self._params[name] for name in _GRID_PARAMS})
            except (KeyError, TypeError, ValueError) as exc:  # 지도·구역 형식 오류
                self.get_logger().error(f'커버리지 격자 생성 실패: {exc!r}')
                return
            for ns, costmap in self._costmaps.items():  # 먼저 받은 장애물 반영
                grid.update_costmap(ns, costmap)
            self._grid = grid  # 준비가 끝난 뒤 공개
            self.get_logger().info(f'커버리지 격자 생성 완료: {list(grid.zones)}')

    def _on_costmap(self, robot_ns: str, msg: OccupancyGrid) -> None:
        """로봇별 `global_costmap/costmap`을 `CoverageGrid`에 반영한다."""
        with self._lock:
            self._costmaps[robot_ns] = msg  # 격자 생성 전을 대비해 보관
            if self._grid is not None:
                self._grid.update_costmap(robot_ns, msg)  # 장애물 합집합 갱신

    def _on_pose(self, robot_ns: str, msg: RobotPose) -> None:
        """`RobotPose` 수신 시 위치·수렴 상태를 갱신하고 `seen_time`을 누적한다."""
        position = msg.map_pose.pose.position  # 지도상 위치
        q = msg.map_pose.pose.orientation  # 지도상 방향
        yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
        now = time.monotonic()  # 시계 변경에 영향받지 않는 시각
        with self._lock:
            track = self._tracks[robot_ns]
            track.pose = (position.x, position.y, yaw)
            track.is_localized = bool(msg.is_localized)
            track.last_pose_sec = now  # 두절 판정 기준
            previous, track.last_update_sec = track.last_update_sec, now
            if (self._grid is None or previous is None
                    or not track.is_localized or track.excluded):
                return  # 위치를 믿을 수 없거나 제외된 로봇은 누적하지 않음
            self._grid.mark_visible(  # 직전 수신 이후 시간만큼 관측 누적
                position.x, position.y, yaw, min(now - previous, _MAX_SEEN_DT_SEC),
                track.linear_vel, track.angular_vel)

    def _on_odom(self, robot_ns: str, msg: Odometry) -> None:
        """최신 선속도·각속도를 갱신한다."""
        with self._lock:
            track = self._tracks[robot_ns]
            track.linear_vel = msg.twist.twist.linear.x  # 모션 블러 판정용
            track.angular_vel = msg.twist.twist.angular.z

    def _on_inspect_point(self, msg: PointStamped) -> None:
        """좌표(`/clicked_point`, `/coverage/inspect_point`)를 긴급 확인 큐에 추가한다."""
        if msg.header.frame_id not in ('', self._map_frame):  # 다른 좌표계는 변환하지 않음
            self.get_logger().warning(
                f'{self._map_frame} 프레임이 아닌 좌표는 무시합니다: {msg.header.frame_id}')
            return
        if not (math.isfinite(msg.point.x) and math.isfinite(msg.point.y)):  # NaN·무한대 차단
            self.get_logger().warning('유한하지 않은 좌표는 무시합니다.')
            return
        with self._lock:
            self._inspect_queue.append(SpotInspectTask([(msg.point.x, msg.point.y)]))

    def _on_command(self, msg: String) -> None:
        """JSON 제어 명령을 처리한다.

        명령: `inspect`, `set_priority`, `reset_zone`, `exclude_robot`, `include_robot`,
        `pause`, `resume`.
        """
        try:
            data = json.loads(msg.data)  # 명령 해석
            cmd = data['cmd']
            zones = [str(z) for z in data.get('zones') or []]
            points = [(float(p[0]), float(p[1])) for p in data.get('points') or []]
        except (ValueError, KeyError, TypeError, IndexError, AttributeError) as exc:
            self.get_logger().warning(f'명령 형식 오류: {exc!r}')
            return
        robot = str(data.get('robot') or 'auto').strip('/')  # 대상 로봇
        with self._lock:
            if cmd == 'inspect':  # 좌표 긴급 확인
                if (not points or (robot != 'auto' and robot not in self._tracks)
                        or not all(math.isfinite(v) for p in points for v in p)):
                    self.get_logger().warning('inspect 명령의 좌표 또는 로봇이 올바르지 않습니다.')
                    return
                self._inspect_queue.append(SpotInspectTask(points, robot))
            elif cmd == 'set_priority':  # 우선 구역 변경
                self._priority_zones = zones
                if data.get('preempt'):  # 진행 중인 탐색을 바로 바꿈
                    for track in self._tracks.values():  # 탐색 중인 로봇만 선점
                        if track.current_mode != 'SPOT_INSPECT':
                            track.locked_zone = ''
                            if track.state in ('SENDING', 'RUNNING'):
                                self._request_preempt(track)
                            elif self._grid is not None:
                                self._grid.release_robot(track.robot_ns)
            elif cmd == 'reset_zone':  # 구역 재탐색
                if self._grid is not None:
                    self._grid.reset_zones(zones or None)  # 구역 생략 시 전체
            elif cmd in ('exclude_robot', 'include_robot'):  # 로봇 제외·복귀
                track = self._tracks.get(robot)
                if track is None:
                    self.get_logger().warning(f'알 수 없는 로봇입니다: {robot}')
                    return
                track.excluded = cmd == 'exclude_robot'
                if track.excluded:
                    self._interrupt(track)  # 주행 정지 및 작업 인계
                    track.locked_zone = ''
                    if self._grid is not None:  # 실제 위치 점유는 pose로 계속 판정
                        self._grid.release_robot(track.robot_ns)
            elif cmd == 'pause':  # 전체 일시정지
                self._paused = True
                for track in self._tracks.values():
                    self._interrupt(track)
            elif cmd == 'resume':  # 탐색 재개
                if self._central_present:  # 관제가 로봇을 맡고 있음
                    self.get_logger().warning('중앙 관제가 실행 중이라 커버리지 탐색을 재개하지 않습니다.')
                    return
                self._paused = False
            else:
                self.get_logger().warning(f'알 수 없는 명령입니다: {cmd}')

    def _check_central(self) -> None:
        """중앙 관제가 나타나면 자기 경로를 멈추고 로봇을 관제에 넘긴다(`self._lock`을 잡고 호출).

        주의: 두 노드가 같은 `nav_control`·`execute_route`를 쓰고 요청에 보낸 쪽 구분이 없어, 함께 움직이면
              서로의 경로를 멈추거나 관제가 정지시킨 로봇을 출발시킬 수 있다. 그래서 `/mission/ui_state`를
              발행하는 노드가 있으면 커버리지가 물러난다. 관제가 사라져도 운영자의 `resume` 전에는 출발하지 않는다.
        """
        present = self.count_publishers(CONTROL_LINK_TOPIC) > 0
        if present and not self._central_present:
            self.get_logger().warning('중앙 관제를 발견해 커버리지 탐색을 일시정지하고 자기 경로를 멈춥니다.')
            self._paused = True
            for track in self._tracks.values():
                self._interrupt(track)
        self._central_present = present

    def _interrupt(self, track: RobotTrackState) -> None:
        """진행·대기 중인 긴급 확인을 큐 앞에 되돌리고 주행 중이면 정지시킨다."""
        ns = track.robot_ns
        for task in (track.pending_inspect, self._inflight_task.pop(ns, None)):
            if task is not None:
                self._inspect_queue.appendleft(task)  # 먼저 요청된 작업 우선
        track.pending_inspect = None
        if track.state in ('SENDING', 'RUNNING'):
            self._request_preempt(track)

    def _request_preempt(
        self, track: RobotTrackState, inspect_task: Optional[SpotInspectTask] = None,
    ) -> None:
        """진행 중인 로봇에 비동기 `NavControl(CMD_STOP)`을 보내 선점 정지를 요청한다."""
        with self._lock:
            ns = track.robot_ns
            track.pending_inspect = inspect_task  # 정지 후 실행할 작업
            track.state = 'PREEMPTING'
            track.preempt_deadline_sec = (  # 정지 확인 마감 시각
                time.monotonic() + float(self._params['preempt_stop_timeout_sec']))
            if self._grid is not None:  # 방 안에 있을 수 있으므로 방 잠금은 유지
                self._grid.release_robot(ns, keep_zone_lock=True)
            self._send_stop(track)
            if track.goal_handle is not None:  # 서비스가 없어도 Goal 취소는 시도
                track.goal_handle.cancel_goal_async()

    def _send_stop(self, track: RobotTrackState) -> None:
        """`CMD_STOP`을 한 번 보내고 다음 재시도 시각을 정한다(`self._lock`을 잡고 호출).

        주의: 이전 요청의 성공 여부는 버린다. 가장 최근에 보낸 STOP의 성공만 정지 근거로 쓴다.
        """
        ns = track.robot_ns
        client = self._control_clients[ns]
        if track.preempt_future is not None:  # 답이 없는 이전 요청을 정리
            client.remove_pending_request(track.preempt_future)
        track.preempt_future = None
        track.stop_confirmed = False
        now = time.monotonic()
        track.next_stop_sec = now + _STOP_RETRY_SEC
        if not client.service_is_ready():  # 서비스가 없는 것은 정지한 근거가 아님
            self.get_logger().warning(f'{ns} 정지 서비스가 없어 새 경로를 보내지 않고 다시 시도합니다.')
            return
        request = NavControl.Request()
        request.command = NavControl.Request.CMD_STOP
        request.reason = 'coverage preempt'
        track.next_stop_sec = now + float(self._params['preempt_stop_timeout_sec'])  # 무응답 제한 시간
        track.preempt_future = client.call_async(request)  # 콜백을 막지 않음
        track.preempt_future.add_done_callback(
            lambda _, t=track: self._try_finish_preempt(t))

    def _read_stop_reply(self, track: RobotTrackState) -> None:
        """도착한 STOP 응답을 반영한다. 거부와 예외는 정지 미확인으로 남긴다(`self._lock`을 잡고 호출)."""
        future = track.preempt_future
        if future is None or not future.done():
            return
        track.preempt_future = None
        try:
            reply = future.result()
            track.stop_confirmed = reply is not None and bool(reply.success)
            issue = '응답 없음' if reply is None else reply.message
        except Exception as exc:  # 통신 예외
            issue = f'응답 예외: {exc}'
        if not track.stop_confirmed:
            track.next_stop_sec = time.monotonic() + _STOP_RETRY_SEC
            self.get_logger().error(
                f'{track.robot_ns} 정지를 확인하지 못해 새 경로를 보내지 않습니다: {issue}')

    def _try_finish_preempt(self, track: RobotTrackState) -> None:
        """STOP 성공과 이전 Goal 종료를 모두 확인한 뒤에만 다음 경로를 보낸다.

        주의: 거부·무응답·예외·서비스 미준비는 시간이 지나도 정지로 보지 않고 STOP을 다시 보낸다.
        """
        with self._lock:
            if track.state != 'PREEMPTING':
                return  # 이미 처리된 선점
            ns = track.robot_ns
            self._read_stop_reply(track)
            now = time.monotonic()
            if not track.stop_confirmed:
                if self._central_present and track.route_ended:
                    return  # 내 경로는 끝났다. STOP을 더 보내면 관제의 경로를 멈추므로 관제가 떠난 뒤 확인한다.
                if now >= track.next_stop_sec:  # 재시도 시각 또는 무응답 제한 시간
                    self._send_stop(track)
                return
            if self._awaiting[ns]:
                # 수락 여부를 모르는 Goal은 STOP 뒤에 출발할 수 있으므로 계속 기다린다.
                if track.goal_handle is None or now < track.preempt_deadline_sec:
                    return
                # 수락을 안 뒤에 보낸 STOP이 성공했으면 경로는 끝났다. 결과 메시지만 유실된 것으로 본다.
                self.get_logger().warning(f'{ns} 정지는 확인했지만 경로 결과가 오지 않았습니다.')
                self._goal_seq[ns] += 1  # 늦게 오는 콜백 무시
                self._awaiting[ns] = False
                track.route_ended = True  # 수락을 안 뒤의 STOP 성공으로 종료를 확인함
            self._reset_track(track)
            task, track.pending_inspect = track.pending_inspect, None  # 대기 작업 꺼내기
            if task is not None and (self._paused or track.excluded):
                self._inspect_queue.appendleft(task)  # 지금은 실행할 수 없어 보관
            elif task is not None:
                self._start_inspect(track, task)  # 긴급 확인 즉시 시작
            elif not self._paused and not track.excluded and self._is_active(track):
                self._assign_coverage(track)  # 새 우선순위로 즉시 배정

    def _reset_track(self, track: RobotTrackState) -> None:
        """주행 관련 상태를 대기 상태로 되돌린다."""
        track.state = 'IDLE'  # 새 배정 가능
        track.current_mode = ''
        track.active_goals = []
        track.goal_handle = None
        track.preempt_future = None
        track.stop_confirmed = False

    def _send_route(
        self,
        track: RobotTrackState,
        poses: List[Tuple[float, float, float, str]],
        mode: str,
    ) -> None:
        """`ExecuteRoute` Goal을 비동기로 전송하고 응답·결과 콜백을 연결한다.

        주의:
        - 기본 `route_task_type`은 `TASK_SPOT_VERIFY(2)`로 PC A/B 무수정 상태에서도 360도 중복 회전을 막는다.
        """
        ns = track.robot_ns
        client = self._action_clients[ns]
        if not poses or not client.server_is_ready():  # 보낼 수 없으면 예약 정리
            self._abandon(track, time.monotonic())
            return
        goal = ExecuteRoute.Goal()
        goal.task_type = int(self._params['route_task_type'])
        for x, y, yaw, zone_id in poses:  # 시점마다 웨이포인트 생성
            pose = PoseStamped()
            pose.header.frame_id = self._map_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.0)  # yaw를 쿼터니언으로 변환
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.waypoints.append(pose)
            goal.zone_ids.append(zone_id)
        self._goal_seq[ns] += 1  # 이번 요청 번호
        seq = self._goal_seq[ns]
        self._awaiting[ns] = True
        self._feedback_index[ns] = 0
        track.state = 'SENDING'
        track.current_mode = mode
        track.active_goals = list(poses)  # 차단 위치 확인용 사본
        track.goal_handle = None
        track.route_ended = False  # 결과를 받기 전까지 주행 중일 수 있음
        track.last_goal_sent_sec = time.monotonic()
        future = client.send_goal_async(  # 비동기 전송
            goal, feedback_callback=lambda fb: self._on_feedback(ns, seq, fb))
        future.add_done_callback(lambda done: self._on_goal_response(track, seq, done))

    def _abandon(self, track: RobotTrackState, now: float) -> None:
        """전송 실패·거절 시 예약을 풀고 잠시 뒤 다시 시도하도록 정리한다."""
        ns = track.robot_ns
        self._retry_after[ns] = now + float(self._params['robot_stale_sec'])  # 연속 재전송 방지
        self._awaiting[ns] = False
        task = self._inflight_task.pop(ns, None)
        if task is not None:
            self._inspect_queue.appendleft(task)  # 긴급 요청은 버리지 않음
        if self._grid is not None:
            self._grid.release_robot(ns, keep_zone_lock=bool(track.locked_zone))
        if track.state != 'PREEMPTING':  # 선점 중이면 선점 절차가 마무리
            self._reset_track(track)

    def _on_feedback(self, robot_ns: str, seq: int, feedback_msg) -> None:
        """차단 위치를 알 수 있도록 진행 중인 웨이포인트 번호를 저장한다."""
        with self._lock:
            if seq == self._goal_seq[robot_ns]:  # 현재 요청의 피드백만 사용
                self._feedback_index[robot_ns] = feedback_msg.feedback.current_waypoint_index

    def _on_goal_response(self, track: RobotTrackState, seq: int, future) -> None:
        """Goal 수락 여부를 처리하고 결과 콜백을 연결한다."""
        with self._lock:
            try:
                goal_handle = future.result()
            except Exception as exc:  # 수락 여부를 모르므로 출발했다고 보고 정지를 확인
                self.get_logger().error(f'{track.robot_ns} 경로 수락 응답 예외: {exc}')
                if seq == self._goal_seq[track.robot_ns]:
                    self._awaiting[track.robot_ns] = False  # 더 올 결과가 없음
                    if track.state == 'PREEMPTING':
                        self._send_stop(track)  # 이 응답 전에 받은 STOP 성공은 근거가 아님
                    self._interrupt(track)
                return
            if seq != self._goal_seq[track.robot_ns]:  # 이미 포기한 요청이면 취소
                if goal_handle is not None and goal_handle.accepted:
                    goal_handle.cancel_goal_async()
                return
            if goal_handle is None or not goal_handle.accepted:  # 로봇이 거절
                self.get_logger().warning(f'{track.robot_ns} 경로 요청이 거절됐습니다.')
                track.route_ended = True  # 거절된 경로는 출발하지 않음
                self._abandon(track, time.monotonic())
                self._try_finish_preempt(track)
                return
            track.goal_handle = goal_handle
            if track.state == 'PREEMPTING':  # 수락 전에 선점된 경우
                goal_handle.cancel_goal_async()
                self._send_stop(track)  # 수락 전에 받은 STOP 성공은 이 경로의 정지 근거가 아님
            else:
                track.state = 'RUNNING'
            goal_handle.get_result_async().add_done_callback(
                lambda done: self._on_result(track, seq, done))

    def _on_result(self, track: RobotTrackState, seq: int, future) -> None:
        """주행 결과에 따라 차단 기록·예약 해제·긴급 확인 결과를 처리한다."""
        with self._lock:
            ns = track.robot_ns
            if seq != self._goal_seq[ns]:
                return  # 오래된 결과
            self._awaiting[ns] = False
            track.goal_handle = None
            try:
                future.result()
                track.route_ended = True
            except Exception:  # 결과를 받지 못했으면 끝났는지 모름
                track.route_ended = False
            if track.state == 'PREEMPTING':  # 선점으로 끝난 주행은 실패로 보지 않음
                self._try_finish_preempt(track)
                return
            try:
                status = future.result().result.status
            except Exception as exc:  # 결과를 모르면 주행 실패로 처리
                self.get_logger().error(f'{ns} 경로 결과 예외: {exc}')
                status = ExecuteRoute.Result.STATUS_FAILED
            task = self._inflight_task.pop(ns, None)  # 긴급 확인이었는지 확인
            now = time.monotonic()
            if status == ExecuteRoute.Result.STATUS_COMPLETED:
                if task is None:
                    self._completed_routes += 1
                    if self._grid is not None:  # 도착한 모든 시점은 재선택에서 제외
                        for gx, gy, gyaw, _ in track.active_goals:
                            self._grid.mark_viewpoint_visited(gx, gy, gyaw)
                else:
                    self._completed_inspects += 1
            elif status == ExecuteRoute.Result.STATUS_BLOCKED:
                index = self._feedback_index[ns]  # 물리 차단으로 멈춘 웨이포인트 번호
                if index < len(track.active_goals) and self._grid is not None:
                    x, y = track.active_goals[index][:2]  # 차단된 목표 좌표
                    self._grid.mark_temporarily_blocked(x, y, now)  # 공유 지도 쿨다운 등록
                    self.get_logger().warning(
                        f'{ns} 경로 차단(STATUS_BLOCKED): wp={index}, '
                        f'xy=({x:.2f}, {y:.2f}) 쿨다운 등록')
                else:
                    self.get_logger().warning(
                        f'{ns} 경로 차단(STATUS_BLOCKED): wp={index}')
                if task is None and self._grid is not None:  # 멈추기 전에 끝낸 시점만 기록
                    for gx, gy, gyaw, _ in track.active_goals[:index]:
                        self._grid.mark_viewpoint_visited(gx, gy, gyaw)
                if task is not None:  # 같은 시점을 즉시 반복하지 않고 실패로 기록
                    self._failed_inspects.append(
                        {'points': task.target_points, 'reason': f'status={status}'})
            elif status == ExecuteRoute.Result.STATUS_FAILED:
                index = self._feedback_index[ns]  # 실패 시점 웨이포인트 번호
                # 한 로봇의 Nav2 비활성 등이 공유 지도 후보를 오염시키지 않도록 쿨다운 대신 재시도 대기만 건다.
                backoff = float(self._params['robot_stale_sec'])
                self._retry_after[ns] = now + backoff
                self.get_logger().warning(
                    f'{ns} 주행 실패(STATUS_FAILED): wp={index}, '
                    f'{backoff:.1f}초 후 재시도 (Nav2 bt_navigator 활성 상태 확인 필요)')
                if task is None and self._grid is not None:  # 실패 전 완료된 선행 시점만 기록
                    for gx, gy, gyaw, _ in track.active_goals[:index]:
                        self._grid.mark_viewpoint_visited(gx, gy, gyaw)
                if task is not None:  # 같은 시점을 즉시 반복하지 않고 실패로 기록
                    self._failed_inspects.append(
                        {'points': task.target_points, 'reason': f'status={status}'})
            else:  # 외부 관제의 취소: 바로 덮어쓰지 않고 잠시 대기
                self._retry_after[ns] = now + float(self._params['robot_stale_sec'])
                if task is not None:
                    self._inspect_queue.appendleft(task)
            if self._grid is not None:  # 예약 시야 해제(방 잠금은 유지)
                self._grid.release_robot(ns, keep_zone_lock=bool(track.locked_zone))
            if status in (ExecuteRoute.Result.STATUS_FAILED, ExecuteRoute.Result.STATUS_BLOCKED):
                self._request_preempt(track)  # 비정상 종료는 정지를 확인하기 전까지 새 경로를 보내지 않음
            else:
                self._reset_track(track)

    def _is_active(self, track: RobotTrackState) -> bool:
        """위치가 최신이고 수렴했으며 제외되지 않은 로봇인지 반환한다."""
        return (track.pose is not None and track.is_localized and not track.excluded
                and time.monotonic() - track.last_pose_sec
                <= float(self._params['robot_stale_sec']))

    def _other_poses(self, robot_ns: str) -> Dict[str, Tuple[float, float, float]]:
        """다른 로봇의 마지막 위치를 반환한다(제외·두절 로봇도 물리적으로는 그곳에 있음)."""
        return {ns: t.pose for ns, t in self._tracks.items()
                if ns != robot_ns and t.pose is not None}

    def _assign_coverage(self, track: RobotTrackState) -> None:
        """대기 중인 로봇에 다음 탐색 배치를 배정한다."""
        now = time.monotonic()
        if (self._grid is None or track.state != 'IDLE'
                or now < self._retry_after[track.robot_ns]
                or not self._action_clients[track.robot_ns].server_is_ready()):
            return  # 배정할 수 없는 상태
        batch, locked = self._grid.select_next_batch(  # 격자 엔진이 시점 선택·예약
            track.robot_ns, track.pose, self._other_poses(track.robot_ns),
            self._priority_zones, track.locked_zone, now,
            int(self._params['batch_size']), str(self._params['scoring_mode']))
        track.locked_zone = locked  # 방이면 잠금 ID, 아니면 빈 문자열
        if batch:
            self._send_route(track, batch, 'COVERAGE')

    def _plan_inspect(
        self, track: RobotTrackState, task: SpotInspectTask,
    ) -> Tuple[List[Tuple[float, float, float, str]], str, float]:
        """로봇 기준 안전 관측 경로, 잠글 방 ID, 예상 경로 거리를 계산한다(불가하면 빈 경로)."""
        x, y = track.pose[:2]  # 현재 위치에서 출발
        others = self._other_poses(track.robot_ns)
        poses, room, length = [], '', 0.0
        for target_x, target_y in task.target_points:  # 목표마다 관측 시점 계산
            vantage = self._grid.compute_vantage_pose(target_x, target_y, x, y)
            if vantage is None:
                continue  # 볼 수 없는 목표는 건너뜀
            zone_id = self._grid.zone_at(vantage[0], vantage[1])
            if self._grid.is_zone_occupied_by_other(zone_id, track.robot_ns, others):
                return [], 'occupied', math.inf  # 다른 로봇이 있는 방은 대기
            if not self._grid.zones[zone_id].allow_multi_robot:
                room = zone_id  # 잠글 방
            length += math.hypot(vantage[0] - x, vantage[1] - y)  # 로봇 선택용 직선거리 합
            x, y = vantage[:2]
            poses.append((*vantage, task.zone_label))
        return poses, room, length

    def _start_inspect(self, track: RobotTrackState, task: SpotInspectTask) -> None:
        """긴급 확인 경로를 계산해 즉시 전송한다(불가하면 큐로 되돌린다)."""
        if self._grid is None or not self._is_active(track):
            self._inspect_queue.appendleft(task)
            return
        poses, room, _ = self._plan_inspect(track, task)
        if not poses:
            self._inspect_queue.append(task)  # 다음 주기에 다시 판단
            return
        track.locked_zone = room
        self._grid.reserve_viewpoints(track.robot_ns, [p[:3] for p in poses], room)
        self._inflight_task[track.robot_ns] = task  # 결과 처리용 기록
        self._send_route(track, poses, 'SPOT_INSPECT')

    def _dispatch_inspects(self) -> None:
        """대기 중인 긴급 확인을 가장 가까운 가용 로봇에 배정한다."""
        for _ in range(len(self._inspect_queue)):  # 이번 주기에 있던 작업만 한 번씩 처리
            task = self._inspect_queue.popleft()
            now = time.monotonic()
            candidates = [  # 지금 받을 수 있는 로봇
                t for ns, t in self._tracks.items()
                if task.preferred_robot in ('auto', ns) and self._is_active(t)
                and t.state != 'PREEMPTING' and t.current_mode != 'SPOT_INSPECT'
                and now >= self._retry_after[ns]
                and self._action_clients[ns].server_is_ready()]
            plans = [(self._plan_inspect(t, task), t) for t in candidates]
            usable = [(plan[2], t.robot_ns, t) for plan, t in plans if plan[0]]  # 거리순 비교용
            if usable:
                track = min(usable)[2]  # 가장 가까운 로봇
                if track.state == 'IDLE':
                    self._start_inspect(track, task)
                else:
                    self._request_preempt(track, task)  # 탐색 중이면 선점
            elif plans and all(plan[1] != 'occupied' for plan, _ in plans):
                self.get_logger().warning(f'안전 관측 위치가 없습니다: {task.target_points}')
                self._failed_inspects.append(
                    {'points': task.target_points, 'reason': 'no_vantage'})
            else:
                self._inspect_queue.append(task)  # 로봇·방이 비면 다시 시도

    def _on_control_tick(self) -> None:
        """활성 로봇 감지, 두절 로봇 예약 해제(방 안 정지 시 잠금 유지), 긴급 확인 선점, 커버리지 배치 배정을 수행한다."""
        with self._lock:
            self._check_central()  # 관제가 있으면 새 경로를 보내지 않음
            if self._grid is None:
                return  # 지도 수신 전
            now = time.monotonic()
            for ns, track in self._tracks.items():
                stale = (track.pose is not None
                         and now - track.last_pose_sec > float(self._params['robot_stale_sec']))
                if stale and not self._stale[ns]:  # 두절로 바뀐 순간에 한 번만
                    self._on_stale(track)
                self._stale[ns] = stale
                if track.state == 'PREEMPTING':
                    self._try_finish_preempt(track)  # 시간 초과 확인
            if self._paused:
                return
            self._dispatch_inspects()  # 긴급 확인 우선
            for track in self._tracks.values():
                if track.state == 'IDLE' and self._is_active(track):
                    self._assign_coverage(track)

    def _on_stale(self, track: RobotTrackState) -> None:
        """통신이 끊긴 로봇의 예약을 풀되, 방 안에 있을 수 있으면 배타 잠금을 유지한다."""
        ns = track.robot_ns
        self.get_logger().warning(f'{ns} 위치 수신이 끊겨 예약을 해제합니다.')
        spec = self._grid.zones.get(track.locked_zone)
        keep = spec is not None and not spec.allow_multi_robot  # 방 잠금 유지 여부
        if not keep:
            track.locked_zone = ''
        for task in (track.pending_inspect, self._inflight_task.pop(ns, None)):
            if task is not None:
                self._inspect_queue.appendleft(task)  # 다른 로봇에 인계
        track.pending_inspect = None
        if track.state in ('SENDING', 'RUNNING'):  # 위치가 안 보여도 주행 중일 수 있으므로 정지부터 확인
            self._request_preempt(track)
        self._grid.release_robot(ns, keep_zone_lock=keep)

    def _on_publish_tick(self) -> None:
        """`/navigation/coverage_map`·`coverage_ratio`·`coverage_status`를 발행한다."""
        with self._lock:
            status = self.build_status_dict()
            grid_msg = None
            if self._grid is not None:
                grid_msg = self._grid.to_occupancy_grid(
                    self._map_frame, self.get_clock().now().to_msg())
        if grid_msg is not None:  # 발행은 잠금 밖에서 수행
            self._map_pub.publish(grid_msg)
            self._ratio_pub.publish(Float32(data=float(status['coverage_ratio'])))
        self._status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def build_status_dict(self) -> dict:
        """현재 커버리지 진행률, 구역별 상태, 로봇 상태, 대기 큐를 요약 dict로 반환한다."""
        with self._lock:
            grid = self._grid
            zones = grid.get_zone_stats() if grid else {}  # 지도 전에는 빈 값
            return {
                'ready': grid is not None,  # 격자 생성 여부
                'paused': self._paused,
                'coverage_ratio': grid.coverage_ratio() if grid else 0.0,
                'zones': zones,
                'unfinished_zones': [z for z, s in zones.items() if s['ratio'] < 1.0],
                'priority_zones': list(self._priority_zones),
                'robots': {  # 로봇별 요약
                    ns: {
                        'state': t.state,
                        'mode': t.current_mode,
                        'locked_zone': t.locked_zone,
                        'active': self._is_active(t),
                        'excluded': t.excluded,
                        'localized': t.is_localized,
                        'pose': list(t.pose) if t.pose else None,
                        'goals': [list(g) for g in t.active_goals],
                    } for ns, t in self._tracks.items()},
                'inspect_queue': [t.target_points for t in self._inspect_queue],
                'failed_inspects': list(self._failed_inspects),
                'completed_routes': self._completed_routes,
                'completed_inspects': self._completed_inspects,
            }

    def destroy_node(self):
        """액션 클라이언트를 먼저 해제한 뒤 노드를 파괴한다."""
        for client in self._action_clients.values():
            client.destroy()  # 액션 클라이언트는 따로 해제해야 함
        self._action_clients = {}  # 중복 해제 방지
        return super().destroy_node()


def main(argv=None) -> int:
    """ROS 2 노드 실행 진입점 (`MultiThreadedExecutor(num_threads=4)`)."""
    rclpy.init(args=argv)  # ROS 초기화
    node = CoverageCoordinatorNode()
    executor = MultiThreadedExecutor(num_threads=4)  # 콜백 병렬 처리
    executor.add_node(node)
    try:
        executor.spin()  # 종료 신호까지 실행
    except KeyboardInterrupt:
        pass  # Ctrl+C는 정상 종료
    finally:
        executor.shutdown(timeout_sec=3.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
