"""TRACE 중앙 관제 노드(trace_coordinator_node) 구현 모듈이다.

설계 문서와 1차 통합 관제 규약에 따라 아래 기능을 담당한다.
- `/mission/ui_state` (`RELIABLE + TRANSIENT_LOCAL`) 주기·이벤트 발행(로봇 위치·역할·미션 결과 포함)
- `/ui/` 서비스 4종 처리: 신고 접수, 후보 확인, 출발 확인, 미션 제어(`ABORT` / `FINISH` / `RESUME`)
- `selected_zones` 수신 순서를 유지한 R1·R2 비겹침 구역 분배 및 `ExecuteRoute`·`SetPerceptionMode` 연동
- 후보 발견 시 두 로봇 `CMD_PAUSE` → 거절 시 `CMD_RESUME`, 수락 시 `CMD_STOP` 후 대칭 `GUARD`/`GUIDE` 전환
- `ABORT` 시 두 로봇 즉시 정지(`CMD_STOP`) 및 `ABORT → FINISH` 연속 명령 지원
- `trace_storage.PatrolStore`로 후보 관측 등록(`record_observation`), 인계 완료 삭제(`remove_observation`),
  중단 미해결 기록(`add_unresolved`) 관리
"""

from __future__ import annotations

import os  # 환경변수(TRACE_PATROL_DB) 기본값을 읽는다.
import sys  # 프로세스 종료 코드를 돌려준다.
import threading  # 다중 스레드 콜백 간 SSOT 상태를 안전하게 보호한다.
import time  # 로봇 위치·비전 상태 수신 시각(단조 시계)을 기록한다.
import uuid  # 고유 미션 ID와 기본 신고 ID를 생성한다.

from geometry_msgs.msg import Point, PoseStamped  # 거절 좌표와 로봇·목표 위치 메시지다.
import rclpy  # ROS 2 Python 클라이언트 라이브러리다.
from rclpy.action import ActionClient  # 주행 경로 실행 액션 클라이언트다.
from rclpy.callback_groups import ReentrantCallbackGroup  # 서비스·타이머·구독 콜백을 병렬 처리한다.
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # 다중 스레드 실행기다.
from rclpy.node import Node  # ROS 2 기본 노드 클래스다.
from rclpy.qos import (  # 계약에 맞는 QoS 프로필을 구성한다.
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from trace_interfaces.action import ExecuteRoute  # 두 로봇 경로 주행 액션이다.
from trace_interfaces.msg import (  # 관제가 구독·발행하는 공통 메시지다.
    DetectionEvent,
    GuardAlert,
    MissionUiState,
    PerceptionStatus,
    RobotPose,
    SystemHealth,
)
from trace_interfaces.srv import (  # 관제가 제공·호출하는 공통 서비스다.
    ConfirmCandidate,
    ConfirmDeparture,
    ControlMission,
    NavControl,
    SetPerceptionMode,
    SubmitLostItem,
)
from trace_storage import PatrolStore  # 팀 공용 순찰 관측·미해결 SQLite 저장소다.

from trace_coordinator.zone_loader import (  # zones.yaml 로딩과 순서 분배 유틸리티다.
    load_zones_config,
    make_pose_stamped,
    resolve_zones_file,
    split_zones_in_order,
)

# 관제가 함께 제어하는 로봇 두 대의 네임스페이스 목록이다.
ROBOTS: tuple[str, str] = ('robot1', 'robot2')
# 준비(READY) 판정 시 최근 로봇 위치·비전 상태 신호를 유효로 보는 제한 시간(초)이다.
READY_FRESH_SEC = 3.0
# 기본 PatrolStore DB 파일 상대 경로다(UI의 TRACE_PATROL_DB와 동일 규칙).
DEFAULT_PATROL_DB_PATH = 'runtime/logs/trace-ui-verification/patrol.sqlite3'


# 기능: 두 로봇의 탐색·후보 확인·역할 전환·안내·정지·DB 기록을 총괄하는 ROS 2 관제 노드다.
# 입력: ROS 파라미터(zones_file, patrol_db_path, require_departure_confirm 등).
# 출력: /mission/ui_state 토픽, /ui/* 서비스 4종, 각 로봇 주행·비전 명령.
# 주의: 모든 콜백은 MultiThreadedExecutor에서 병렬 실행되므로, 상태 변경은 self._lock 안에서 수행하고
#       외부 서비스·액션 호출은 데드락 방지를 위해 Lock 밖에서 비동기로 보낸다.
class TraceCoordinatorNode(Node):
    """TRACE 중앙 관제 노드(SSOT)."""

    # 기능: 파라미터 선언, zones.yaml/PatrolStore 초기화, ROS 2 통신 채널을 구성한다.
    # 입력: 없음(ROS 파라미터로 설정값을 받는다). 출력: 없음.
    def __init__(self) -> None:
        # central_system.launch.py의 CENTRAL_NODES['use_coordinator']['name']과 정확히 일치시킨다.
        super().__init__('trace_coordinator_node')
        # 서비스 처리 중에도 구독·액션 응답 콜백이 멈추지 않도록 ReentrantCallbackGroup을 쓴다.
        self.cb_group = ReentrantCallbackGroup()
        # 관제 SSOT 상태를 여러 스레드에서 안전하게 읽고 쓰기 위한 잠금 객체다.
        self._lock = threading.Lock()

        # --- 1) ROS 2 파라미터 선언 및 읽기 ---
        # launch에서 주입하는 구역 좌표 YAML 경로(기본값: trace_bringup의 zones.yaml).
        self.declare_parameter('zones_file', 'zones.yaml')
        # UI의 TRACE_PATROL_DB와 같은 파일을 쓰기 위한 SQLite DB 경로 파라미터다.
        default_db = os.environ.get('TRACE_PATROL_DB', DEFAULT_PATROL_DB_PATH)
        self.declare_parameter('patrol_db_path', default_db)
        # trace_params.yaml과 호환되는 관제 옵션 파라미터들이다.
        self.declare_parameter('require_staff_approval', False)
        self.declare_parameter('require_departure_confirm', True)
        self.declare_parameter('use_health_monitor', False)
        self.declare_parameter('require_ready_before_submit', True)
        # UI 관리자 화면에서 로봇 실시간 위치를 갱신할 발행 주기(Hz)다.
        self.declare_parameter('ui_state_publish_hz', 4.0)

        # 구역 좌표 설정 파일을 찾아 메모리에 적재한다.
        zones_param = str(self.get_parameter('zones_file').value or '')
        self.zones_file_path = resolve_zones_file(zones_param)
        self.zones_config = load_zones_config(self.zones_file_path)
        self.map_frame: str = self.zones_config['map_frame']

        # 공용 PatrolStore(쓰기 가능)를 연다. 경로가 비어 있으면 환경변수·기본 경로를 쓴다.
        db_param = str(self.get_parameter('patrol_db_path').value or '').strip()
        self.patrol_db_path = db_param or default_db
        self.store = PatrolStore(self.patrol_db_path, read_only=False)

        # 주요 동작 옵션을 보관한다.
        self.require_staff_approval = bool(self.get_parameter('require_staff_approval').value)
        self.require_departure_confirm = bool(self.get_parameter('require_departure_confirm').value)
        self.use_health_monitor = bool(self.get_parameter('use_health_monitor').value)
        self.require_ready_before_submit = bool(self.get_parameter('require_ready_before_submit').value)
        ui_hz = max(0.5, float(self.get_parameter('ui_state_publish_hz').value))

        # --- 2) 관제 SSOT 상태 변수 초기화 ---
        # 상태 목록: BOOT, IDLE, SEARCHING, WAITING_USER_CONFIRM,
        #           ROLE_SWITCHING, GUIDING_AND_GUARDING, ARRIVED_HANDOFF, ABORTED
        self.state = 'BOOT' if self.require_ready_before_submit else 'IDLE'
        self.fc_stage = 'FC-01'
        self.mission_id = ''
        self.report_id = ''
        self.request_item_type = ''
        self.request_color = ''
        self.request_features = ''
        self.raw_query_ko = ''
        self.selected_zones: list[str] = []
        self.user_wait_pose = PoseStamped()

        # 로봇별 탐색 배정 구역과 경로 완료 여부를 추적한다.
        self.robot_assigned_zones: dict[str, list[str]] = {robot: [] for robot in ROBOTS}
        self.robot_route_done: dict[str, bool] = {robot: True for robot in ROBOTS}

        # 후보 확인·거절 좌표·역할 전환·DB 관측 ID를 관리한다.
        self.rejected_points: list[Point] = []
        self.pending_candidate: DetectionEvent | None = None
        self.current_observation_id: str | None = None
        self.accepted_zone_id = ''
        self.guard_robot = ''
        self.guide_robot = ''
        self.guard_missing = False
        self.waiting_departure_confirm = False
        self.mission_result = MissionUiState.RESULT_NONE
        self.blocked_retry_count = 0
        self.status_message = (
            '로봇 위치와 비전 준비 신호를 기다리는 중입니다.'
            if self.state == 'BOOT'
            else '탐색 요청을 기다립니다.'
        )

        # 두 로봇의 최신 위치·역할·준비 상태 타임스탬프다.
        self.robot_roles: dict[str, int] = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
        self.robot_poses: dict[str, PoseStamped] = {
            robot: self._initial_robot_pose(robot) for robot in ROBOTS
        }
        self.robot_localized: dict[str, bool] = {robot: False for robot in ROBOTS}
        self.last_pose_time: dict[str, float] = {robot: 0.0 for robot in ROBOTS}
        self.last_perc_time: dict[str, float] = {robot: 0.0 for robot in ROBOTS}
        self.monitor_ready = False

        # --- 3) Publisher: /mission/ui_state (RELIABLE + TRANSIENT_LOCAL) ---
        ui_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,  # 상태 누락을 막는다.
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # 늦게 붙은 UI도 최근 상태를 바로 받는다.
            history=HistoryPolicy.KEEP_LAST,  # 최근 메시지 중심으로 보관한다.
            depth=10,  # UI Gateway(ros_bridge.py)의 depth=10과 일치시킨다.
        )
        self.ui_state_pub = self.create_publisher(MissionUiState, '/mission/ui_state', ui_qos)

        # --- 4) Subscriptions: RobotPose, DetectionEvent, GuardAlert, PerceptionStatus, SystemHealth ---
        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        event_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        for robot in ROBOTS:
            self.create_subscription(
                RobotPose,
                f'/{robot}/robot_pose',
                lambda msg, r=robot: self._on_robot_pose(r, msg),
                pose_qos,
                callback_group=self.cb_group,
            )
            self.create_subscription(
                DetectionEvent,
                f'/{robot}/perception/detections',
                lambda msg, r=robot: self._on_detection(r, msg),
                event_qos,
                callback_group=self.cb_group,
            )
            self.create_subscription(
                GuardAlert,
                f'/{robot}/perception/guard_alert',
                lambda msg, r=robot: self._on_guard_alert(r, msg),
                event_qos,
                callback_group=self.cb_group,
            )
            self.create_subscription(
                PerceptionStatus,
                f'/{robot}/perception/status',
                lambda msg, r=robot: self._on_perception_status(r, msg),
                status_qos,
                callback_group=self.cb_group,
            )
        self.create_subscription(
            SystemHealth,
            '/system/health_status',
            self._on_system_health,
            ui_qos,
            callback_group=self.cb_group,
        )

        # --- 5) Service Servers: UI/Gateway 연동 서비스 4종 ---
        self.create_service(
            SubmitLostItem,
            '/ui/submit_request',
            self._srv_submit,
            callback_group=self.cb_group,
        )
        self.create_service(
            ConfirmCandidate,
            '/ui/confirm_candidate',
            self._srv_confirm_candidate,
            callback_group=self.cb_group,
        )
        self.create_service(
            ConfirmDeparture,
            '/ui/confirm_departure',
            self._srv_confirm_departure,
            callback_group=self.cb_group,
        )
        self.create_service(
            ControlMission,
            '/ui/control_mission',
            self._srv_control_mission,
            callback_group=self.cb_group,
        )

        # --- 6) Service & Action Clients: Part 1 주행 / Part 2 비전 ---
        self.perc_mode_cli = {
            robot: self.create_client(
                SetPerceptionMode,
                f'/{robot}/set_perception_mode',
                callback_group=self.cb_group,
            )
            for robot in ROBOTS
        }
        self.nav_ctrl_cli = {
            robot: self.create_client(
                NavControl,
                f'/{robot}/nav_control',
                callback_group=self.cb_group,
            )
            for robot in ROBOTS
        }
        self.route_cli = {
            robot: ActionClient(
                self,
                ExecuteRoute,
                f'/{robot}/execute_route',
                callback_group=self.cb_group,
            )
            for robot in ROBOTS
        }

        # --- 7) 주기 타이머: READY 확인 + UI 관리자 화면용 상태 주기 발행 ---
        self.create_timer(0.5, self._watchdog_tick, callback_group=self.cb_group)
        self.create_timer(1.0 / ui_hz, self._publish_ui_state_tick, callback_group=self.cb_group)

        # 기동 직후 초기 상태를 한 번 발행해 TRANSIENT_LOCAL 캐시를 채운다.
        with self._lock:
            self._publish_ui_state_locked()
        self.get_logger().info(
            f'[관제] trace_coordinator_node 시작 '
            f'(zones={self.zones_file_path}, patrol_db={self.patrol_db_path})'
        )

    # 기능: 로봇의 위치 수신 전 기본 표시 좌표를 zones.yaml의 도크 앞 위치로 준비한다.
    # 입력: robot_id('robot1' 또는 'robot2'). 출력: PoseStamped 메시지.
    def _initial_robot_pose(self, robot_id: str) -> PoseStamped:
        dock = self.zones_config['dock_approach_poses'].get(robot_id)
        if dock is not None:
            return make_pose_stamped(dock, frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())
        return make_pose_stamped({'x': 0.0, 'y': 0.0, 'yaw': 0.0}, frame_id=self.map_frame)

    # 기능: 현재 관제 SSOT 상태를 MissionUiState 메시지로 만들어 발행한다(self._lock 안에서 호출).
    # 입력: 없음. 출력: 없음(/mission/ui_state 토픽 발행).
    # 주의: robot1_pose/robot2_pose와 역할, mission_result를 항상 최신 상태로 담는다.
    def _publish_ui_state_locked(self) -> None:
        msg = MissionUiState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.mission_id = self.mission_id
        msg.fc_stage = self.fc_stage
        msg.robot1_role = self.robot_roles['robot1']
        msg.robot2_role = self.robot_roles['robot2']
        msg.robot1_pose = self.robot_poses['robot1']
        msg.robot2_pose = self.robot_poses['robot2']
        msg.has_pending_candidate = self.pending_candidate is not None
        if self.pending_candidate is not None:
            msg.pending_candidate = self.pending_candidate
        msg.waiting_departure_confirm = self.waiting_departure_confirm
        msg.guard_missing = self.guard_missing
        msg.mission_result = self.mission_result
        msg.blocked_retry_count = self.blocked_retry_count
        msg.status_message = self.status_message
        self.ui_state_pub.publish(msg)

    # 기능: 타이머 주기에 맞춰 최신 로봇 위치와 미션 상태를 UI로 발행한다.
    # 입력: 없음(타이머 콜백). 출력: 없음.
    def _publish_ui_state_tick(self) -> None:
        with self._lock:
            self._publish_ui_state_locked()

    # 기능: 두 로봇의 RobotPose(is_localized)와 PerceptionStatus 수신 여부를 보고 BOOT -> IDLE 전환한다.
    # 입력: 없음(self._lock 안에서 호출). 출력: 없음.
    def _check_ready_locked(self) -> None:
        if self.state != 'BOOT':
            return
        now = time.monotonic()
        poses_ready = all(
            (now - self.last_pose_time[r] <= READY_FRESH_SEC) and self.robot_localized[r]
            for r in ROBOTS
        )
        perc_ready = all((now - self.last_perc_time[r] <= READY_FRESH_SEC) for r in ROBOTS)
        monitor_ok = self.monitor_ready if self.use_health_monitor else True
        if poses_ready and perc_ready and monitor_ok:
            self.state = 'IDLE'
            self.fc_stage = 'FC-01'
            self.status_message = '탐색 요청을 기다립니다.'
            self._publish_ui_state_locked()
            self.get_logger().info('[관제] FC-01 READY 달성 -> IDLE 대기 상태 진입')

    # 기능: 0.5초마다 준비 상태를 재확인하는 워치독 타이머 콜백이다.
    # 입력: 없음. 출력: 없음.
    def _watchdog_tick(self) -> None:
        with self._lock:
            self._check_ready_locked()

    # -----------------------------------------------------------------
    # 비동기 외부 명령 헬퍼 (데드락 방지를 위해 Lock 밖에서 호출)
    # -----------------------------------------------------------------

    # 기능: 특정 로봇의 비전 노드에 모드 변경 서비스(SetPerceptionMode)를 비동기로 호출한다.
    # 입력: robot_id, mode, mission_id, raw_query_ko, text_prompts, active_zones, rejected_points, target_point.
    # 출력: 없음.
    def _call_set_perception_mode(
        self,
        robot_id: str,
        mode: int,
        mission_id: str = '',
        raw_query_ko: str = '',
        text_prompts: list[str] | None = None,
        active_zones: list[str] | None = None,
        rejected_points: list[Point] | None = None,
        target_point: Point | None = None,
    ) -> None:
        cli = self.perc_mode_cli[robot_id]
        if not cli.service_is_ready():
            self.get_logger().warn(f'[관제] /{robot_id}/set_perception_mode 서비스 미준비')
            return
        req = SetPerceptionMode.Request()
        req.mode = mode
        req.mission_id = mission_id
        req.raw_query_ko = raw_query_ko
        req.text_prompts = list(text_prompts or [])
        req.active_zones = list(active_zones or [])
        req.rejected_points = list(rejected_points or [])
        if target_point is not None:
            req.target_point = target_point
        cli.call_async(req)

    # 기능: 특정 로봇의 주행 노드에 일시정지·재개·정지(NavControl) 서비스를 비동기로 호출한다.
    # 입력: robot_id, command(CMD_PAUSE/RESUME/STOP), reason, on_done(응답 완료 후 실행할 선택 콜백).
    # 출력: 없음.
    # 주의: CMD_STOP 응답 완료 뒤 새 ExecuteRoute Goal을 보내면 RouteExecutor의 STATE_IDLE 보장과
    #       맞물려 기존 경로 취소와의 경합을 막을 수 있다.
    def _call_nav_control(
        self,
        robot_id: str,
        command: int,
        reason: str,
        on_done=None,
    ) -> None:
        cli = self.nav_ctrl_cli[robot_id]
        if not cli.service_is_ready():
            self.get_logger().warn(f'[관제] /{robot_id}/nav_control 서비스 미준비 (cmd={command})')
            if on_done is not None:
                on_done()
            return
        req = NavControl.Request()
        req.command = command
        req.reason = reason
        fut = cli.call_async(req)

        def _after_nav(done_future) -> None:
            try:
                resp = done_future.result()
                if resp is not None and not resp.success:
                    self.get_logger().warn(
                        f'[관제] /{robot_id}/nav_control(cmd={command}) 응답 실패: {resp.message}'
                    )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'[관제] /{robot_id}/nav_control 호출 예외: {exc}')
            if on_done is not None:
                on_done()

        fut.add_done_callback(_after_nav)

    # 기능: 특정 로봇의 주행 노드에 ExecuteRoute 액션 목표를 비동기로 전송한다.
    # 입력: robot_id, goal_mission_id, task_type, waypoints(PoseStamped 목록), zone_ids(문자열 목록).
    # 출력: 없음.
    # 주의: 모든 waypoint의 frame_id가 map이고 waypoints와 zone_ids 길이가 같아야 수락된다.
    def _send_route_goal(
        self,
        robot_id: str,
        goal_mission_id: str,
        task_type: int,
        waypoints: list[PoseStamped],
        zone_ids: list[str],
    ) -> None:
        cli = self.route_cli[robot_id]
        if not cli.server_is_ready():
            self.get_logger().warn(f'[관제] /{robot_id}/execute_route 액션 서버 미준비')
            return
        goal = ExecuteRoute.Goal()
        goal.mission_id = goal_mission_id
        goal.task_type = task_type
        goal.waypoints = waypoints
        goal.zone_ids = zone_ids
        with self._lock:
            self.robot_route_done[robot_id] = False
        fut = cli.send_goal_async(goal)
        fut.add_done_callback(
            lambda f, r=robot_id, mid=goal_mission_id, t=task_type: self._on_goal_response(r, mid, t, f)
        )

    # 기능: ExecuteRoute Goal 수락 여부를 확인하고 결과 콜백을 등록한다.
    # 입력: robot_id, goal_mission_id, task_type, send_goal_async Future. 출력: 없음.
    def _on_goal_response(self, robot_id: str, goal_mission_id: str, task_type: int, fut) -> None:
        try:
            goal_handle = fut.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] {robot_id} ExecuteRoute 전송 예외: {exc}')
            with self._lock:
                self.robot_route_done[robot_id] = True
            return
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(
                f'[관제] {robot_id} ExecuteRoute Goal 거절됨 (task_type={task_type}, mission={goal_mission_id})'
            )
            with self._lock:
                self.robot_route_done[robot_id] = True
            return
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(
            lambda f, r=robot_id, mid=goal_mission_id, t=task_type: self._on_route_result(r, mid, t, f)
        )

    # 기능: 두 로봇 모두 즉시 주행 정지(CMD_STOP)와 비전 대기(MODE_IDLE)를 내린다.
    # 입력: reason(정지 사유 문자열). 출력: 없음.
    def _stop_both_robots(self, reason: str) -> None:
        for robot in ROBOTS:
            self._call_nav_control(robot, NavControl.Request.CMD_STOP, reason)
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)

    # 기능: 특정 구역 목록에 대한 탐색 웨이포인트와 구역 ID 배열을 zones.yaml에서 조립한다.
    # 입력: zone_ids(구역 ID 순서 목록). 출력: (waypoints, expanded_zone_ids) 튜플.
    def _build_search_waypoints(self, zone_ids: list[str]) -> tuple[list[PoseStamped], list[str]]:
        stamp = self.get_clock().now().to_msg()
        waypoints: list[PoseStamped] = []
        expanded_zone_ids: list[str] = []
        for zone_id in zone_ids:
            zone = self.zones_config['zones'][zone_id]
            for wp in zone['search_waypoints']:
                waypoints.append(make_pose_stamped(wp, frame_id=self.map_frame, stamp=stamp))
                expanded_zone_ids.append(zone_id)
        return waypoints, expanded_zone_ids

    # 기능: 안내(GUIDE) 2차 에스코트 주행을 목적지 구역의 safe_arrival_pose로 출발시킨다.
    # 입력: guide_robot, mission_id, target_zone_id. 출력: 없음.
    def _start_escort_move(self, guide_robot: str, mission_id: str, target_zone_id: str) -> None:
        zones = self.zones_config['zones']
        # 발견된 구역이 zones.yaml에 있으면 해당 구역의 방 밖 안전 도착 지점을, 없으면 첫 구역을 사용한다.
        zone_key = target_zone_id if target_zone_id in zones else self.zones_config['zone_order'][0]
        safe_pose = make_pose_stamped(
            zones[zone_key]['safe_arrival_pose'],
            frame_id=self.map_frame,
            stamp=self.get_clock().now().to_msg(),
        )
        self._send_route_goal(
            guide_robot,
            mission_id,
            ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
            [safe_pose],
            [zone_key],
        )

    # -----------------------------------------------------------------
    # 구독 콜백: RobotPose, PerceptionStatus, SystemHealth, DetectionEvent, GuardAlert
    # -----------------------------------------------------------------

    # 기능: 각 로봇의 최신 지도 위치(RobotPose)를 저장하고 READY 조건을 확인한다.
    # 입력: robot_id, RobotPose 메시지. 출력: 없음.
    def _on_robot_pose(self, robot_id: str, msg: RobotPose) -> None:
        with self._lock:
            self.robot_poses[robot_id] = msg.map_pose
            self.robot_localized[robot_id] = bool(msg.is_localized)
            self.last_pose_time[robot_id] = time.monotonic()
            self._check_ready_locked()

    # 기능: 각 로봇의 비전 상태(1Hz)를 받아 READY 조건을 갱신한다.
    # 입력: robot_id, PerceptionStatus 메시지. 출력: 없음.
    def _on_perception_status(self, robot_id: str, _msg: PerceptionStatus) -> None:
        with self._lock:
            self.last_perc_time[robot_id] = time.monotonic()
            self._check_ready_locked()

    # 기능: 선택 기능인 모니터링 노드의 준비 상태(SystemHealth)를 기록한다.
    # 입력: SystemHealth 메시지. 출력: 없음.
    def _on_system_health(self, msg: SystemHealth) -> None:
        with self._lock:
            if msg.robot_id == '':
                self.monitor_ready = bool(msg.is_ready)
                self._check_ready_locked()

    # 기능: 탐색 중 후보(DetectionEvent)를 수신하면 DB에 관측을 저장하고 두 로봇을 일시 정지시킨다.
    # 입력: robot_id, DetectionEvent 메시지. 출력: 없음.
    # 주의: 단일 Lock으로 동시 후보 수신을 1건만 수락해 UI 팝업 충돌을 막는다.
    def _on_detection(self, robot_id: str, msg: DetectionEvent) -> None:
        with self._lock:
            # 활성 탐색 중이고 아직 확인 대기 중인 후보가 없을 때만 현재 미션의 후보를 수락한다.
            if self.state != 'SEARCHING' or self.pending_candidate is not None:
                return
            if msg.mission_id != self.mission_id:
                return

            # PatrolStore 제약 조건(label 비공백, confidence 0~1)을 안전하게 맞춘다.
            label = (msg.label or '').strip() or self.request_item_type or 'unknown'
            confidence = max(0.0, min(1.0, float(msg.confidence)))
            image_uri = f'/snapshots/{self.mission_id}/{msg.candidate_id}.jpg'
            try:
                obs_id, record_status = self.store.record_observation(
                    event_id=msg.candidate_id,
                    label=label,
                    zone_id=msg.zone_id or 'unknown',
                    x=float(msg.object_pose.x),
                    y=float(msg.object_pose.y),
                    confidence=confidence,
                    robot_id=robot_id,
                    z=float(msg.object_pose.z),
                    image_uri=image_uri,
                )
                self.current_observation_id = obs_id
                self.get_logger().info(
                    f'[관제] PatrolStore.record_observation 완료 '
                    f'(obs_id={obs_id}, status={record_status}, label={label})'
                )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'[관제] PatrolStore.record_observation 실패: {exc}')
                self.current_observation_id = None

            # 후보 확인 대기 상태로 전환하고 UI에 즉시 팝업 정보를 발행한다.
            self.state = 'WAITING_USER_CONFIRM'
            self.fc_stage = 'FC-06'
            self.pending_candidate = msg
            self.status_message = f'{robot_id}가 후보({label})를 발견했습니다. 사진을 확인해 주세요.'
            self._publish_ui_state_locked()

        # Lock 밖에서 두 로봇 모두 즉시 일시 정지(CMD_PAUSE)하고 비전을 대기(MODE_IDLE)로 전환한다.
        for robot in ROBOTS:
            self._call_nav_control(robot, NavControl.Request.CMD_PAUSE, '후보 확인 대기 일시 정지')
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        self.get_logger().info(
            f'[관제] 후보 수신({msg.candidate_id}, {robot_id}) -> 두 로봇 CMD_PAUSE 및 UI 팝업 발행'
        )

    # 기능: 지킴이(GUARD) 로봇의 물품 미확인 알림(GuardAlert)을 UI 상태로 반영한다.
    # 입력: robot_id, GuardAlert 메시지. 출력: 없음.
    def _on_guard_alert(self, robot_id: str, msg: GuardAlert) -> None:
        with self._lock:
            if self.state not in ('ROLE_SWITCHING', 'GUIDING_AND_GUARDING'):
                return
            if msg.mission_id and msg.mission_id != self.mission_id:
                return
            self.guard_missing = bool(msg.is_missing)
            self.status_message = (
                f'지킴이 로봇({robot_id})에서 물품이 보이지 않습니다. 안내는 계속 진행합니다.'
                if msg.is_missing
                else f'지킴이 로봇({robot_id})이 물품을 다시 확인했습니다.'
            )
            self._publish_ui_state_locked()

    # -----------------------------------------------------------------
    # ExecuteRoute 액션 결과 콜백 (픽업 도착 / 안내 완료)
    # -----------------------------------------------------------------

    # 기능: ExecuteRoute 완료 결과를 받아 픽업 도착·안내 완료 상태로 전이한다.
    # 입력: robot_id, goal_mission_id, task_type, get_result_async Future. 출력: 없음.
    # 주의: 이전 미션이나 중단된 미션의 뒤늦은 콜백은 goal_mission_id 비교로 무시한다.
    def _on_route_result(self, robot_id: str, goal_mission_id: str, task_type: int, fut) -> None:
        try:
            wrapped = fut.result()
            result: ExecuteRoute.Result = wrapped.result
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] {robot_id} ExecuteRoute 결과 수신 예외: {exc}')
            return

        start_escort_args: tuple[str, str, str] | None = None
        set_both_idle = False

        with self._lock:
            # 이미 끝났거나 다른 미션의 결과라면 무시한다.
            if goal_mission_id != self.mission_id:
                return
            self.robot_route_done[robot_id] = True

            # 취소된 경로 결과(예: GUARD/GUIDE 전환 시 기존 탐색 종료)는 정상 흐름이므로 무시한다.
            if result.status == ExecuteRoute.Result.STATUS_CANCELED:
                return

            # 1) GUIDE 1차 픽업(대기 지점 도착) 완료 -> 출발 확인 대기 또는 즉시 안내 시작
            if (
                task_type == ExecuteRoute.Goal.TASK_GUIDE_PICKUP
                and result.status == ExecuteRoute.Result.STATUS_COMPLETED
                and self.state == 'ROLE_SWITCHING'
                and robot_id == self.guide_robot
            ):
                if self.require_departure_confirm:
                    self.waiting_departure_confirm = True
                    self.fc_stage = 'FC-07'
                    self.status_message = '안내 로봇이 도착했습니다. 출발을 확인해 주세요.'
                    self._publish_ui_state_locked()
                    self.get_logger().info(f'[관제] {robot_id} 픽업 도착 -> 이용객 출발 확인 대기')
                else:
                    self.waiting_departure_confirm = False
                    self.state = 'GUIDING_AND_GUARDING'
                    self.fc_stage = 'FC-07'
                    self.status_message = '안내 로봇이 물품 위치로 안내 중입니다.'
                    self._publish_ui_state_locked()
                    start_escort_args = (self.guide_robot, self.mission_id, self.accepted_zone_id)

            # 2) GUIDE 2차 에스코트(안전 도착 지점 도착) 완료 -> mission_result=1 발행 후 FINISH 대기
            elif (
                task_type == ExecuteRoute.Goal.TASK_GUIDE_ESCORT
                and result.status == ExecuteRoute.Result.STATUS_COMPLETED
                and self.state == 'GUIDING_AND_GUARDING'
                and robot_id == self.guide_robot
            ):
                self.state = 'ARRIVED_HANDOFF'
                self.fc_stage = 'FC-07'
                # 대기로 돌아가기 전에 mission_result=RESULT_COMPLETED(1)을 반드시 발행한다.
                self.mission_result = MissionUiState.RESULT_COMPLETED
                self.guard_missing = False
                self.robot_roles = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
                self.status_message = '안내를 완료했습니다. 물품 확인 후 종료를 눌러 주세요.'
                self._publish_ui_state_locked()
                set_both_idle = True
                self.get_logger().info('[관제] 안내 완료 -> mission_result=1 발행 및 FINISH 대기')

        # Lock 밖에서 후속 비동기 명령을 보낸다.
        if start_escort_args is not None:
            self._start_escort_move(*start_escort_args)
        if set_both_idle:
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)

    # -----------------------------------------------------------------
    # UI 서비스 서버 4종 (/ui/submit_request, confirm_candidate, confirm_departure, control_mission)
    # -----------------------------------------------------------------

    # 기능: 분실물 신고를 받아 selected_zones 순서대로 두 로봇에 탐색 경로와 비전 모드를 내린다.
    # 입력: SubmitLostItem.Request. 출력: SubmitLostItem.Response.
    def _srv_submit(
        self,
        req: SubmitLostItem.Request,
        res: SubmitLostItem.Response,
    ) -> SubmitLostItem.Response:
        robot_tasks: list[tuple[str, list[str], list[PoseStamped], list[str]]] = []
        mission_id = ''
        raw_query_ko = ''
        text_prompts: list[str] = []

        with self._lock:
            # 준비 완료 전이면 안내 문구와 함께 거절한다.
            if self.state == 'BOOT':
                res.accepted = False
                res.mission_id = ''
                res.message = '로봇 위치와 비전 상태가 아직 준비되지 않았습니다.'
                return res
            # 이미 활성 미션이 진행 중이면 중복 접수를 막는다.
            if self.state != 'IDLE':
                res.accepted = False
                res.mission_id = self.mission_id
                res.message = f'이미 진행 중인 미션이 있습니다({self.state}).'
                return res

            # 요청 구역 순서를 그대로 유지해 두 로봇에 겹치지 않게 분배한다.
            assignments = split_zones_in_order(
                list(req.selected_zones),
                self.zones_config['zone_order'],
                ROBOTS,
            )
            if not any(assignments.values()):
                res.accepted = False
                res.mission_id = ''
                res.message = '유효한 탐색 구역이 없습니다.'
                return res

            # 새 미션 정보를 SSOT에 기록한다.
            mission_id = f'MIS-{uuid.uuid4().hex[:8].upper()}'
            self.mission_id = mission_id
            self.report_id = (req.report_id or '').strip() or f'REP-{uuid.uuid4().hex[:8].upper()}'
            self.request_item_type = (req.item_type or '').strip() or 'lost_item'
            self.request_color = (req.color or '').strip()
            self.request_features = (req.features or '').strip()
            raw_query_ko = ' '.join(
                part for part in (self.request_color, self.request_item_type, self.request_features) if part
            )
            self.raw_query_ko = raw_query_ko
            text_prompts = [raw_query_ko] if raw_query_ko else [self.request_item_type]

            # 실제로 배정된 순서 목록을 보관한다(미해결 DB 기록용).
            ordered_assigned = [
                z for z in (list(req.selected_zones) or self.zones_config['zone_order'])
                if z in self.zones_config['zones']
            ]
            self.selected_zones = list(dict.fromkeys(ordered_assigned))

            # 이용객 대기 지점이 요청에 들어 있으면 그대로 쓰고, 비어 있으면 zones.yaml의 첫 대기 지점을 쓴다.
            if req.user_wait_pose.header.frame_id:
                self.user_wait_pose = req.user_wait_pose
            elif self.zones_config['wait_zone_order']:
                wait_key = self.zones_config['wait_zone_order'][0]
                self.user_wait_pose = make_pose_stamped(
                    self.zones_config['user_wait_zones'][wait_key],
                    frame_id=self.map_frame,
                    stamp=self.get_clock().now().to_msg(),
                )
            else:
                self.user_wait_pose = make_pose_stamped(
                    {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
                    frame_id=self.map_frame,
                )

            # 탐색 시작 상태로 초기화한다.
            self.state = 'SEARCHING'
            self.fc_stage = 'FC-04'
            self.robot_assigned_zones = assignments
            self.rejected_points = []
            self.pending_candidate = None
            self.current_observation_id = None
            self.accepted_zone_id = ''
            self.guard_robot = ''
            self.guide_robot = ''
            self.guard_missing = False
            self.waiting_departure_confirm = False
            self.mission_result = MissionUiState.RESULT_NONE
            self.status_message = '두 로봇이 구역을 나누어 탐색 중입니다.'

            # 배정된 로봇만 탐색 역할과 웨이포인트 작업을 준비한다.
            for robot in ROBOTS:
                zones = assignments[robot]
                if zones:
                    self.robot_roles[robot] = MissionUiState.ROLE_SEARCH
                    self.robot_route_done[robot] = False
                    waypoints, zone_ids = self._build_search_waypoints(zones)
                    robot_tasks.append((robot, zones, waypoints, zone_ids))
                else:
                    self.robot_roles[robot] = MissionUiState.ROLE_IDLE
                    self.robot_route_done[robot] = True

            # 탐색 시작 상태를 UI에 즉시 발행한다.
            self._publish_ui_state_locked()

        # Lock 밖에서 배정된 로봇에 비전 ACTIVE_SEARCH(3)와 주행 TASK_SEARCH(1)를 내린다.
        for robot, zones, waypoints, zone_ids in robot_tasks:
            self._call_set_perception_mode(
                robot,
                SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                mission_id=mission_id,
                raw_query_ko=raw_query_ko,
                text_prompts=text_prompts,
                active_zones=zones,
                rejected_points=[],
            )
            self._send_route_goal(
                robot,
                mission_id,
                ExecuteRoute.Goal.TASK_SEARCH,
                waypoints,
                zone_ids,
            )

        self.get_logger().info(
            f'[관제] 미션 접수({mission_id}, report={self.report_id}) -> 배정: '
            f'robot1={assignments["robot1"]}, robot2={assignments["robot2"]}'
        )
        res.accepted = True
        res.mission_id = mission_id
        res.message = '분실물 탐색을 시작했습니다.'
        return res

    # 기능: 후보 확인 팝업 응답(수락/거절)을 처리해 재개(RESUME) 또는 역할 전환(GUARD/GUIDE)을 수행한다.
    # 입력: ConfirmCandidate.Request. 출력: ConfirmCandidate.Response.
    def _srv_confirm_candidate(
        self,
        req: ConfirmCandidate.Request,
        res: ConfirmCandidate.Response,
    ) -> ConfirmCandidate.Response:
        resume_robots: list[tuple[str, list[str]]] = []
        rejected_copy: list[Point] = []
        mission_id = ''
        raw_query_ko = ''
        text_prompts: list[str] = []
        accept_action: tuple[str, str, Point, PoseStamped, str] | None = None

        with self._lock:
            # 후보 확인 대기 중이며 미션·후보 ID가 일치하는 요청만 처리한다.
            if self.state != 'WAITING_USER_CONFIRM' or self.pending_candidate is None:
                res.processed = False
                res.message = '확인 대기 중인 후보가 없습니다.'
                return res
            if req.mission_id != self.mission_id or req.candidate_id != self.pending_candidate.candidate_id:
                res.processed = False
                res.message = '만료되었거나 일치하지 않는 후보입니다.'
                return res

            cand = self.pending_candidate
            self.pending_candidate = None
            mission_id = self.mission_id
            raw_query_ko = self.raw_query_ko
            text_prompts = [raw_query_ko] if raw_query_ko else [self.request_item_type]

            if not req.accept:
                # 거절: 60cm 거절 좌표 목록에 추가하고, 관측 DB 기록은 남긴 채 연결만 해제한다.
                self.rejected_points.append(cand.object_pose)
                rejected_copy = list(self.rejected_points)
                self.current_observation_id = None
                self.state = 'SEARCHING'
                self.fc_stage = 'FC-04'
                self.status_message = '후보를 제외하고 남은 구역 탐색을 재개합니다.'
                for robot in ROBOTS:
                    if self.robot_assigned_zones[robot] and not self.robot_route_done[robot]:
                        resume_robots.append((robot, list(self.robot_assigned_zones[robot])))
                self._publish_ui_state_locked()
            else:
                # 수락: 발견 로봇 = GUARD, 반대 로봇 = GUIDE(픽업 이동)로 대칭 역할을 배정한다.
                guard_robot = cand.robot_id
                guide_robot = 'robot2' if guard_robot == 'robot1' else 'robot1'
                self.guard_robot = guard_robot
                self.guide_robot = guide_robot
                self.accepted_zone_id = cand.zone_id
                self.state = 'ROLE_SWITCHING'
                self.fc_stage = 'FC-07'
                self.robot_roles[guard_robot] = MissionUiState.ROLE_GUARD
                self.robot_roles[guide_robot] = MissionUiState.ROLE_GUIDE
                self.waiting_departure_confirm = False
                self.guard_missing = False
                self.status_message = '안내 로봇이 대기 지점으로 이동 중입니다.'
                self._publish_ui_state_locked()

                # GUIDE 1차 픽업 목표 좌표를 준비한다(map frame 보장).
                pickup_pose = PoseStamped()
                pickup_pose.header.frame_id = self.user_wait_pose.header.frame_id or self.map_frame
                pickup_pose.header.stamp = self.get_clock().now().to_msg()
                pickup_pose.pose = self.user_wait_pose.pose
                wait_zone_id = (
                    self.zones_config['wait_zone_order'][0]
                    if self.zones_config['wait_zone_order']
                    else 'wait_desk'
                )
                accept_action = (guard_robot, guide_robot, cand.object_pose, pickup_pose, wait_zone_id)

        # Lock 밖에서 거절 재개 또는 수락 역할 전환 명령을 보낸다.
        if accept_action is None:
            for robot, zones in resume_robots:
                self._call_set_perception_mode(
                    robot,
                    SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                    mission_id=mission_id,
                    raw_query_ko=raw_query_ko,
                    text_prompts=text_prompts,
                    active_zones=zones,
                    rejected_points=rejected_copy,
                )
                self._call_nav_control(robot, NavControl.Request.CMD_RESUME, '후보 거절 후 탐색 재개')
            self.get_logger().info(f'[관제] 후보 거절({req.candidate_id}) -> 탐색 재개(CMD_RESUME)')
            res.processed = True
            res.message = '후보를 거절하고 탐색을 재개했습니다.'
            return res

        guard_robot, guide_robot, target_point, pickup_pose, wait_zone_id = accept_action
        # 발견 로봇(GUARD)은 기존 탐색을 STOP으로 정리하고 지키기 모드(MODE_GUARD=5)를 켠다.
        self._call_nav_control(guard_robot, NavControl.Request.CMD_STOP, 'GUARD 전환: 기존 탐색 정지')
        self._call_set_perception_mode(
            guard_robot,
            SetPerceptionMode.Request.MODE_GUARD,
            mission_id=mission_id,
            raw_query_ko=raw_query_ko,
            text_prompts=text_prompts,
            target_point=target_point,
        )
        # 반대 로봇(GUIDE)은 비전을 끄고 기존 탐색 STOP 완료 뒤 픽업 경로(TASK_GUIDE_PICKUP=3)를 보낸다.
        self._call_set_perception_mode(guide_robot, SetPerceptionMode.Request.MODE_IDLE)

        def _send_pickup_after_stop() -> None:
            with self._lock:
                # 정지 대기 중 미션이 중단·종료됐으면 픽업 이동을 보내지 않는다.
                if self.mission_id != mission_id or self.state != 'ROLE_SWITCHING':
                    return
            self._send_route_goal(
                guide_robot,
                mission_id,
                ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
                [pickup_pose],
                [wait_zone_id],
            )

        self._call_nav_control(
            guide_robot,
            NavControl.Request.CMD_STOP,
            'GUIDE 전환: 기존 탐색 정지 후 픽업 출발',
            on_done=_send_pickup_after_stop,
        )
        self.get_logger().info(
            f'[관제] 후보 수락({req.candidate_id}) -> {guard_robot}=GUARD, {guide_robot}=GUIDE(픽업 이동)'
        )
        res.processed = True
        res.message = '후보를 수락하고 안내 로봇을 호출했습니다.'
        return res

    # 기능: 이용객의 출발 확인을 받아 GUIDE 로봇을 물품 구역의 안전 도착 지점으로 안내 출발시킨다.
    # 입력: ConfirmDeparture.Request. 출력: ConfirmDeparture.Response.
    def _srv_confirm_departure(
        self,
        req: ConfirmDeparture.Request,
        res: ConfirmDeparture.Response,
    ) -> ConfirmDeparture.Response:
        escort_args: tuple[str, str, str] | None = None

        with self._lock:
            if (
                not req.confirmed
                or req.mission_id != self.mission_id
                or self.state != 'ROLE_SWITCHING'
                or not self.waiting_departure_confirm
            ):
                res.started = False
                res.message = '출발 확인을 기다리는 미션이 아닙니다.'
                return res
            self.waiting_departure_confirm = False
            self.state = 'GUIDING_AND_GUARDING'
            self.fc_stage = 'FC-07'
            self.status_message = '안내 중입니다.'
            self._publish_ui_state_locked()
            escort_args = (self.guide_robot, self.mission_id, self.accepted_zone_id)

        # Lock 밖에서 GUIDE 2차 에스코트(TASK_GUIDE_ESCORT=4)를 전송한다.
        self._start_escort_move(*escort_args)
        self.get_logger().info(
            f'[관제] 출발 확인({req.mission_id}) -> {escort_args[0]} 안전 도착 지점({escort_args[2]}) 안내 시작'
        )
        res.started = True
        res.message = '안내를 시작합니다.'
        return res

    # 기능: 미션 제어 명령(CMD_ABORT / CMD_FINISH / CMD_RESUME)을 처리한다.
    # 입력: ControlMission.Request. 출력: ControlMission.Response.
    # 주의: UI "물건이 없어요"는 ABORT 다음에 FINISH를 연속으로 보낸다.
    #       따라서 ABORT 시 두 로봇을 즉시 정지하고 mission_result=3을 발행한 채 mission_id를 유지해
    #       뒤따라오는 FINISH까지 정상 수락한 뒤 IDLE로 복귀한다.
    def _srv_control_mission(
        self,
        req: ControlMission.Request,
        res: ControlMission.Response,
    ) -> ControlMission.Response:
        need_stop_both = False
        stop_reason = (req.reason or '').strip()

        with self._lock:
            # 활성 미션이 없거나 다른 미션 ID면 거절한다.
            if not self.mission_id or req.mission_id != self.mission_id:
                res.success = False
                res.message = '활성 미션이 없거나 mission_id가 다릅니다.'
                return res

            # 1) CMD_ABORT(1): 두 로봇 즉시 정지 + 미해결 DB 기록 + mission_result=3 발행(FINISH 대기)
            if req.command == ControlMission.Request.CMD_ABORT:
                if self.state in ('BOOT', 'IDLE', 'ABORTED'):
                    res.success = False
                    res.message = '현재 상태에서는 중단할 수 없습니다.'
                    return res
                try:
                    self.store.add_unresolved(
                        mission_id=self.mission_id,
                        item_type=self.request_item_type or 'lost_item',
                        reason='ABORTED',
                        color=self.request_color,
                        features=self.request_features,
                        selected_zones=self.selected_zones,
                    )
                    self.get_logger().info(
                        f'[관제] PatrolStore.add_unresolved 완료 (mission_id={self.mission_id}, reason=ABORTED)'
                    )
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error(f'[관제] PatrolStore.add_unresolved 실패: {exc}')

                self.state = 'ABORTED'
                self.fc_stage = 'FC-09'
                # 대기로 돌아가기 전에 mission_result=RESULT_ABORTED(3)을 반드시 발행한다.
                self.mission_result = MissionUiState.RESULT_ABORTED
                self.pending_candidate = None
                self.waiting_departure_confirm = False
                self.guard_missing = False
                self.robot_roles = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
                self.status_message = '미션을 중단했습니다. 종료 확인을 기다립니다.'
                self._publish_ui_state_locked()
                need_stop_both = True
                stop_reason = stop_reason or '미션 중단(CMD_ABORT)'
                res.success = True
                res.message = '미션을 중단하고 두 로봇을 정지했습니다.'

            # 2) CMD_FINISH(2): 안내 완료 시 관측 DB 삭제 후 IDLE 복귀
            elif req.command == ControlMission.Request.CMD_FINISH:
                if self.state not in ('ARRIVED_HANDOFF', 'ABORTED'):
                    res.success = False
                    res.message = '종료할 수 있는 상태가 아닙니다.'
                    return res
                # 안내 완료 뒤 정상 종료일 때만 찾아간 물품의 관측 기록을 지운다.
                if self.state == 'ARRIVED_HANDOFF' and self.current_observation_id:
                    try:
                        removed = self.store.remove_observation(self.current_observation_id)
                        self.get_logger().info(
                            f'[관제] PatrolStore.remove_observation 완료 '
                            f'(obs_id={self.current_observation_id}, removed={removed})'
                        )
                    except Exception as exc:  # noqa: BLE001
                        self.get_logger().error(f'[관제] PatrolStore.remove_observation 실패: {exc}')

                # 미션 상태를 완전히 정리하고 IDLE로 돌아간다.
                finished_id = self.mission_id
                self._reset_to_idle_locked()
                self._publish_ui_state_locked()
                need_stop_both = True
                stop_reason = stop_reason or f'미션 종료({finished_id})'
                res.success = True
                res.message = '미션을 종료하고 대기 상태로 복귀했습니다.'

            # 3) CMD_RESUME(0): 이번 1차 범위에서는 장애 일시 정지 복구를 쓰지 않는다.
            else:
                res.success = False
                res.message = '현재 상태에서 사용할 수 없는 제어 명령입니다.'
                return res

        # Lock 밖에서 두 로봇에 정지 및 비전 IDLE 명령을 확실히 전달한다.
        if need_stop_both:
            self._stop_both_robots(stop_reason)
            self.get_logger().info(f'[관제] 제어 명령({req.command}) 처리 완료 -> 두 로봇 정지({stop_reason})')
        return res

    # 기능: 활성 미션 변수를 모두 비우고 대기(IDLE) 상태로 되돌린다(self._lock 안에서 호출).
    # 입력: 없음. 출력: 없음.
    def _reset_to_idle_locked(self) -> None:
        self.state = 'IDLE'
        self.fc_stage = 'FC-01'
        self.mission_id = ''
        self.report_id = ''
        self.request_item_type = ''
        self.request_color = ''
        self.request_features = ''
        self.raw_query_ko = ''
        self.selected_zones = []
        self.robot_assigned_zones = {robot: [] for robot in ROBOTS}
        self.robot_route_done = {robot: True for robot in ROBOTS}
        self.rejected_points = []
        self.pending_candidate = None
        self.current_observation_id = None
        self.accepted_zone_id = ''
        self.guard_robot = ''
        self.guide_robot = ''
        self.guard_missing = False
        self.waiting_departure_confirm = False
        self.mission_result = MissionUiState.RESULT_NONE
        self.robot_roles = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
        self.status_message = '탐색 요청을 기다립니다.'


# 기능: trace_coordinator_node 실행 진입점이다.
# 입력: args(선택 명령행 인자). 출력: 종료 코드(0 정상).
def main(args=None) -> int:
    rclpy.init(args=args)
    node = TraceCoordinatorNode()
    # 서비스·구독·액션·타이머 콜백이 서로 막히지 않도록 다중 스레드 실행기를 쓴다.
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


# 스크립트를 직접 실행했을 때만 노드를 켠다.
if __name__ == '__main__':
    sys.exit(main())
