"""TRACE 중앙 관제 노드(trace_coordinator_node) 구현 모듈이다.

설계 문서와 1차 통합 관제 규약에 따라 아래 기능을 담당한다.
- `/mission/ui_state` (`RELIABLE + TRANSIENT_LOCAL`) 주기·이벤트 발행(로봇 위치·역할·미션 결과 포함)
- `/ui/` 서비스 4종 처리: 신고 접수, 후보 확인, 출발 확인, 미션 제어(`ABORT` / `FINISH` / `RESUME`)
- `selected_zones` 수신 순서를 유지한 R1·R2 비겹침 구역 분배 및 `ExecuteRoute`·`SetPerceptionMode` 연동
- 후보 발견 시 두 로봇 `CMD_PAUSE` → 거절 시 `CMD_RESUME`, 수락 시 `CMD_STOP` 후 대칭 `GUARD`/`GUIDE` 전환
- `ABORT` 시 두 로봇 즉시 정지(`CMD_STOP`) 및 `ABORT → FINISH` 연속 명령 지원
- 미션 중 위치·비전·모니터 장애 시 두 로봇 정지(`PAUSED_FAULT`), 신호 안정화 후 `CMD_RESUME`으로 복구
- 미션 종료나 경로 실패 뒤 정지·위치·통신을 확인하고 두 로봇을 한 대씩 도크 앞으로 복귀(도킹은 하지 않음)
- `trace_storage.PatrolStore`로 후보 관측 등록(`record_observation`), 인계 완료 삭제(`remove_observation`),
  중단·미발견 미해결 기록(`add_unresolved`) 관리
- 신고와 맞는 과거 관측(`find_observations`)이 있으면 로봇 1대로 현장 재확인, 실패하면 일반 탐색
"""

from __future__ import annotations

from collections.abc import Callable  # 잠금 해제 후 실행할 콜백 등록 함수의 타입이다.
from dataclasses import dataclass, field  # 두 로봇 정지 요청의 진행 상태를 묶는다.
from datetime import datetime, timezone  # 장애 기록 시각과 과거 기록의 경과 시간에 쓴다.
from functools import partial  # 잠금 밖에서 실행할 후속 동작을 만든다.
import math  # 정지 응답 제한 시간이 유한한지 검사한다.
import os  # 환경변수(TRACE_PATROL_DB) 기본값을 읽는다.
import sys  # 프로세스 종료 코드를 돌려준다.
import threading  # 다중 스레드 콜백 간 SSOT 상태를 안전하게 보호한다.
import time  # 로봇 위치·비전 상태 수신 시각(단조 시계)을 기록한다.
import uuid  # 고유 미션 ID와 기본 신고 ID를 생성한다.

from action_msgs.msg import GoalStatus  # 주행 액션 자체의 종료 상태다.
from nav_msgs.msg import Odometry  # GUIDE 재개 전 정지 증거다.
from geometry_msgs.msg import Point, PoseStamped  # 거절 좌표와 로봇·목표 위치 메시지다.
import rclpy  # ROS 2 Python 클라이언트 라이브러리다.
from rclpy.action import ActionClient  # 주행 경로 실행 액션 클라이언트다.
from rclpy.callback_groups import ReentrantCallbackGroup  # 서비스·타이머·구독 콜백을 병렬 처리한다.
from rclpy.clock import Clock, ClockType  # 시뮬레이션이 멈춰도 정지 응답 기한을 검사한다.
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # 다중 스레드 실행기다.
from rclpy.node import Node  # ROS 2 기본 노드 클래스다.
from rclpy.task import Future  # 비전 모드 서비스의 응답을 기다릴 때 쓴다.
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
    GuideKioskAuthorized,
    GuideTrackingStatus,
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

from trace_coordinator.detection_zone import (  # 임시 범위를 읽고 탐지 구역을 판정한다.
    load_detection_areas,
    resolve_detection_zone,
)
from trace_coordinator.fault_recovery import (  # 미션 중 장애 판정과 복구 상태다.
    CandidateHold,
    paused_vision_action,
    RecoveryState,
    runtime_issues,
    unverified_zones,
)
from trace_coordinator.guide_tracking import GuideTracking, TrackingSample
from trace_coordinator.readiness import robot_signal_issues  # 준비 신호를 판정한다.
from trace_coordinator.return_dock import (  # 도크 앞 복귀의 상태와 판정이다.
    DEFAULT_RETURN_TIMEOUT_SEC,
    DOCK_ZONE_ID,
    MAX_ATTEMPTS,
    ReturnJob,
    return_signal_issues,
)
from trace_coordinator.search_plan import apply_route_zones, remaining_zones  # 탐색 구역을 계산한다.
from trace_coordinator.spot_verify import (  # 과거 기록에서 현장 재확인 대상을 고른다.
    facing_yaw,
    nearest_robot,
    query_words,
    select_record,
    swap_for_spot_robot,
)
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
# 주행 노드가 STOP 하나를 처리하는 최대 시간(초)이다. navigation_node 기본값
# stop_wait_timeout_sec 12.0(경로·Nav2 목표 종료) + stop_confirm_timeout_sec 1.5(odom 정지 확인)의 합이다.
# 관제가 이보다 짧게 기다리면 정상 응답을 시간 초과로 잘못 판단한다.
NAV_STOP_MAX_SEC = 13.5
# 장애 감시 대상인, 로봇이 움직이거나 다시 움직일 수 있는 미션 상태다.
MONITORED_STATES = ('SEARCHING', 'WAITING_USER_CONFIRM', 'ROLE_SWITCHING', 'GUIDING_AND_GUARDING')
# 기본 PatrolStore DB 파일 상대 경로다(UI의 TRACE_PATROL_DB와 동일 규칙).
DEFAULT_PATROL_DB_PATH = 'runtime/logs/trace-ui-verification/patrol.sqlite3'


# 기능: 한 번의 두 로봇 정지 요청을 식별하고 응답 및 후속 픽업 정보를 보관한다.
# 입력: 단조 시계 기준 마감 시각과 선택적 픽업 인자. 관제 잠금 안에서만 수정한다.
@dataclass
class StopBatch:
    deadline: float
    pickup: tuple[str, str, list[PoseStamped], list[str]] | None = None
    replies: dict[str, str] = field(default_factory=dict)  # 빈 사유는 정지 성공이다.
    futures: dict = field(default_factory=dict)  # 응답 기한이 지나면 클라이언트에서 제거한다.
    goal_overlap_error: str = ''  # 정지 도중 이전 Goal의 수락 또는 응답 오류를 기록한다.
    # 복귀나 순찰을 멈춘 뒤 시작할 신고의 구역 배정과 원래 물품 종류다.
    handover: tuple[dict[str, list[str]], str] | None = None
    patrol: bool = False  # 순찰 종료 또는 신고 전환에 사용한 정지다.
    patrol_late_accept: bool = False  # 정지와 겹친 순찰 수락 뒤에는 새 STOP이 필요하다.
    resume_return: bool = False  # 정지를 확인한 뒤 같은 로봇의 복귀를 다시 시도한다.
    report_stopped: bool = False  # 끝난 미션에 STOP을 다시 보냈으면 성공도 화면에 알린다.
    search: dict[str, list[str]] | None = None  # 정지 확인 뒤 시작할 일반 탐색의 배정이다.


# 기능: 진행 중인 현장 재확인을 보관한다. 관제 잠금 안에서만 수정한다.
# 입력: 재확인 로봇, 재확인에 실패하면 보낼 일반 탐색 배정, 단조 시계 기준 마감 시각,
#       재확인의 근거가 된 원본 관측 기록(장애 뒤 재개할 때 같은 경로를 다시 보낸다).
# 주의: 장애 일시 중단 중에는 지우지 않는다.
@dataclass
class SpotCheck:
    robot: str
    assignments: dict[str, list[str]]
    deadline: float
    record: dict


# 기능: 신고와 별개인 한 번의 순찰을 보관한다. 잠금 안에서만 수정한다.
# 입력: 구역 배정, 관측 시작 시각(ns), 단조 시계 기준 주행 마감 시각.
@dataclass
class PatrolRun:
    assignments: dict[str, list[str]]
    started_ns: int
    deadline: float
    mode_replies: dict[str, Future | None] = field(default_factory=dict)  # 비전 모드가 확인된 뒤 경로를 보낸다.




# 기능: 정지 응답에서 실패 사유를 꺼낸다. 정상 응답만 빈 문자열을 반환한다.
def stop_error(response) -> str:
    if response is None:
        return '빈 정지 응답'
    return '' if response.success else (response.message or '주행 노드가 정지를 확인하지 못했습니다.')


# 기능: 두 로봇의 탐색·후보 확인·역할 전환·안내·정지·DB 기록을 총괄하는 ROS 2 관제 노드다.
# 입력: ROS 파라미터(zones_file, patrol_db_path, require_departure_confirm 등).
# 출력: /mission/ui_state 토픽, /ui/* 서비스 4종, 각 로봇 주행·비전 명령.
# 주의: 모든 콜백은 MultiThreadedExecutor에서 병렬 실행되므로, 상태 변경은 self._lock 안에서 수행하고
#       비동기 요청 전송과 상태 검사는 필요할 때 같은 잠금으로 보호하며 응답은 기다리지 않는다.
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
        # 주행 노드의 최대 STOP 처리 13.5초(NAV_STOP_MAX_SEC)에 응답 전달 여유 1.5초를 둔 값이다.
        self.stop_response_timeout_sec = self.declare_parameter(
            'stop_response_timeout_sec', 15.0,
        ).value
        if not math.isfinite(self.stop_response_timeout_sec) or self.stop_response_timeout_sec <= NAV_STOP_MAX_SEC:
            raise ValueError(f'stop_response_timeout_sec는 {NAV_STOP_MAX_SEC:g}초보다 큰 유한한 값이어야 합니다.')
        # 장애 뒤 재개를 허용하기 전에 모든 신호가 정상이어야 하는 시간(초)이다.
        # 1Hz 비전 상태를 3번 이상 받는 값이며 실측으로 정한 값은 아니다.
        self.recovery_stable_sec = self.declare_parameter('recovery_stable_sec', 3.0).value
        if not math.isfinite(self.recovery_stable_sec) or self.recovery_stable_sec <= 0.0:
            raise ValueError('recovery_stable_sec는 0보다 큰 유한한 값이어야 합니다.')
        # Monitor 활성화 시 /system/health_status(1Hz) 수신 중단 및 오래된 캐시를 걸러내는 제한 시간(초)이다.
        self.health_timeout_sec = self.declare_parameter('health_timeout_sec', 6.0).value
        if not math.isfinite(self.health_timeout_sec) or self.health_timeout_sec <= 0.0:
            raise ValueError('health_timeout_sec는 0보다 큰 유한한 값이어야 합니다.')
        # 로봇 한 대의 도크 복귀 시도를 기다리는 최대 시간이다.
        self.return_timeout_sec = self.declare_parameter(
            'return_timeout_sec', DEFAULT_RETURN_TIMEOUT_SEC,
        ).value
        if not math.isfinite(self.return_timeout_sec) or self.return_timeout_sec <= 0.0:
            raise ValueError('return_timeout_sec는 0보다 큰 유한한 값이어야 합니다.')

        # 현장 재확인 시간 설정(초)이다. 모두 실측 전 임시값이며 근거는 README에 적는다.
        for name, default in (
            ('spot_verify_max_age_sec', 3600.0),  # 이보다 오래된 기록은 쓰지 않는다.
            ('spot_verify_timeout_sec', 90.0),  # 이동을 포함한 재확인 전체 제한 시간이다.
            ('spot_verify_observe_sec', 10.0),  # 도착한 뒤 재검출을 기다리는 시간이다.
        ):
            value = self.declare_parameter(name, default).value
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name}는 0보다 큰 유한한 값이어야 합니다.')
            setattr(self, name, value)

        # FC-02의 기본 주기는 1시간이며 0은 순찰을 끈다.
        self.patrol_interval_sec = self.declare_parameter('patrol_interval_sec', 3600.0).value
        # 장시간 결과가 없는 주행을 끝내기 위한 운영 제한이다. 실측값은 아니다.
        self.patrol_timeout_sec = self.declare_parameter('patrol_timeout_sec', 900.0).value
        if not math.isfinite(self.patrol_interval_sec) or self.patrol_interval_sec < 0.0:
            raise ValueError('patrol_interval_sec는 0 이상의 유한한 값이어야 합니다.')
        if not math.isfinite(self.patrol_timeout_sec) or self.patrol_timeout_sec <= 0.0:
            raise ValueError('patrol_timeout_sec는 0보다 큰 유한한 값이어야 합니다.')
        self._next_patrol_at = time.monotonic() + self.patrol_interval_sec  # 첫 실행 기한이다.
        self._patrol: PatrolRun | None = None  # 순찰 시작부터 정지를 요청하기 전까지만 보관한다.

        # 구역 좌표 설정 파일을 찾아 메모리에 적재한다.
        zones_param = str(self.get_parameter('zones_file').value or '')
        self.zones_file_path = resolve_zones_file(zones_param)
        self.zones_config = load_zones_config(self.zones_file_path)
        self.map_frame: str = self.zones_config['map_frame']
        self._detection_areas = load_detection_areas()  # 지도 기준 임시 구역 범위다.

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

        # 후방 추적은 명시적으로 켠 미션에서만 주행에 관여한다.
        self.guide_tracking_enabled = self.declare_parameter('guide_tracking_enabled', False).value
        guide_limits = [
            self.declare_parameter(name, default).value
            for name, default in (
                ('guide_freshness_sec', 1.0), ('guide_loss_delay_sec', 0.75),
                ('guide_stable_sec', 0.5), ('guide_long_loss_sec', 15.0),
            )
        ]
        if any(not math.isfinite(value) or value <= 0 for value in guide_limits):
            raise ValueError('GUIDE 시간 설정은 양의 유한한 초여야 합니다.')
        if guide_limits[3] <= guide_limits[1]:
            raise ValueError('GUIDE 장기 유실 시간은 PAUSE 유예보다 길어야 합니다.')
        self._guide_linear_stop = self.declare_parameter('guide_linear_stop_mps', 0.01).value
        self._guide_angular_stop = self.declare_parameter('guide_angular_stop_radps', 0.01).value
        if any(not math.isfinite(value) or value <= 0 for value in (
            self._guide_linear_stop, self._guide_angular_stop,
        )):
            raise ValueError('GUIDE odom 정지 임계값은 양의 유한한 값이어야 합니다.')
        self._guide_tracking = GuideTracking(*guide_limits)
        self._guide_request = None  # (Future, 단조 시각 기한, 명령). 응답 전에는 새 목표 금지.
        self._guide_pickup_arrived_at = None  # 픽업 도착 전 인증의 지연 도착을 차단한다.
        self._guide_odom = {}  # GUIDE 로봇별 최근 odom 증거다.

        # --- 2) 관제 SSOT 상태 변수 초기화 ---
        # 상태 목록: BOOT, IDLE, SEARCHING, WAITING_USER_CONFIRM,
        #           ROLE_SWITCHING, GUIDING_AND_GUARDING, ARRIVED_HANDOFF, ABORTED, STOP_FAILED
        self.state = 'BOOT' if self.require_ready_before_submit else 'IDLE'
        self.fc_stage = 'FC-01'
        self.mission_id = ''
        # 미션 중 같은 로봇의 이전 경로도 구별하고 수락 대기 중인 목표를 추적한다.
        self._route_tokens: dict[str, object | None] = dict.fromkeys(ROBOTS)
        self._search_zones = dict.fromkeys(ROBOTS, '')  # 현재 탐색 경로의 로봇별 피드백이다.
        self._pending_goals: dict[object, float] = {}  # Goal별 수락 대기 마감 시각이다.
        self._stop_batch: StopBatch | None = None
        self._finish_requested = False
        self.recovery = RecoveryState()  # 장애 정지와 재개에 필요한 미션 상태다.
        self._return_job: ReturnJob | None = None  # 진행 중인 도크 복귀다. 한 번에 하나만 있다.
        self._return_used = False  # 이번 미션에서 복귀를 이미 시작했거나 취소했는지 나타낸다.
        # 복귀 Goal 수락 응답을 기다리는 새 신고의 구역 배정과 물품 종류다.
        self._handover: tuple[dict[str, list[str]], str] | None = None
        self._stop_unconfirmed = False  # 복귀를 멈춘 STOP을 아직 확인하지 못했는지 나타낸다.
        self._unconfirmed_mission_id = ''  # 정지를 확인하지 못한 복귀를 시작했던 미션이다.
        self._spot: SpotCheck | None = None  # 현장 재확인 중일 때만 값이 있다.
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
        # 지정 구역 미발견 뒤 한 번만 보낼 구역과, 지도 전체 구역의 확인 상태다.
        self.expansion_zones: list[str] = []
        self.search_expanded = False
        self.verified_zones: list[str] = []
        self.unverified_zones: list[str] = []

        # 후보 확인·거절 좌표·역할 전환·DB 관측 ID를 관리한다.
        self.rejected_points: list[Point] = []
        self.spot_rejected_points = []  # 현장 재확인에서 거절한 좌표다.
        self.pending_candidate: DetectionEvent | None = None
        self.current_observation_id: str | None = None
        self.spot_source_id: str | None = None  # 재확인 후보의 원본 관측 ID다.
        self.accepted_zone_id = ''
        self.guard_robot = ''
        self.guide_robot = ''
        self.guard_missing = False
        self.waiting_departure_confirm = False
        self.mission_result = MissionUiState.RESULT_NONE
        self.blocked_retry_count = 0
        self.end_reason = ''  # 경로 실패·미발견의 최초 종료 사유다. 정지 실패 문구는 담지 않는다.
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
        self.last_pose_time: dict[str, float | None] = dict.fromkeys(ROBOTS)  # 첫 위치 수신 전이다.
        self.last_perc_time: dict[str, float | None] = dict.fromkeys(ROBOTS)  # 첫 비전 수신 전이다.
        self.perception_error_code: dict[str, str] = dict.fromkeys(ROBOTS, '')  # 최신 비전 오류다.
        self.monitor_ready = False
        self.last_health_time: float | None = None  # 마지막 유효 SystemHealth 수신 단조 시각이다.
        self.health_faults: dict[str, str] = {}  # 모니터가 CRITICAL로 알린 대상과 오류 코드다.
        self._health_stamps: dict[str, tuple[int, bool]] = {}  # 대상별로 적용한 (발행 시각 ns, CRITICAL 여부)다.
        # 발행 시각이 없는 CRITICAL을 받은 관제 시각(ns)이다. 이보다 나중에 발행된 정상만 장애를 푼다.
        self._health_unstamped: dict[str, int] = {}
        # 시각 없는 CRITICAL 뒤에 시각 없는 정상만 받은 대상이다. 순서를 알 수 없어 운영자의 재개 요청으로만 푼다.
        self._health_reconfirm: set[str] = set()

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
            if self.guide_tracking_enabled:
                self.create_subscription(
                    GuideTrackingStatus, f'/{robot}/guide_tracking/status',
                    lambda msg, r=robot: self._on_guide_tracking(r, msg),
                    status_qos, callback_group=self.cb_group,
                )
                self.create_subscription(
                    Odometry, f'/{robot}/odom', lambda msg, r=robot: self._on_guide_odom(r, msg),
                    pose_qos, callback_group=self.cb_group,
                )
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
        if self.guide_tracking_enabled:
            self.create_subscription(
                GuideKioskAuthorized, '/ui/guide_kiosk_authorized',
                self._on_guide_kiosk_authorized, status_qos, callback_group=self.cb_group,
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
        self.create_timer(
            0.5, self._watchdog_tick, callback_group=self.cb_group,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.create_timer(
            0.5, self._fault_tick, callback_group=self.cb_group,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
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
        paused = self.state == 'PAUSED_FAULT'  # 장애 중에는 처리할 수 없는 사용자 버튼을 숨긴다.
        msg.has_pending_candidate = self.pending_candidate is not None and not paused
        if msg.has_pending_candidate:
            msg.pending_candidate = self.pending_candidate
        msg.waiting_departure_confirm = self.waiting_departure_confirm and not paused
        msg.guard_missing = self.guard_missing
        # 장애 화면에서 종료한 미션은 결과를 내지 않는다. 결과 3은 웹에서 길 막힘으로 보일 수 있다.
        msg.mission_result = (
            MissionUiState.RESULT_NONE if self.recovery.hide_result else self.mission_result
        )
        msg.blocked_retry_count = self.blocked_retry_count
        msg.status_message = self.status_message
        self.ui_state_pub.publish(msg)

    # 기능: 타이머 주기에 맞춰 최신 로봇 위치와 미션 상태를 UI로 발행한다.
    # 입력: 없음(타이머 콜백). 출력: 없음.
    def _publish_ui_state_tick(self) -> None:
        with self._lock:
            self._publish_ui_state_locked()

    # 기능: 같은 시각을 기준으로 두 로봇과 선택적 모니터의 준비 신호를 검사한다.
    # 입력: 없음(self._lock 안에서 호출). 출력: 로봇 이름 또는 모니터를 포함한 사유 목록.
    def _ready_signal_issues_locked(self) -> list[str]:
        now = time.monotonic()  # 메시지 발행 시계 대신 관제에서의 수신 시각을 사용한다.
        issues = []
        for robot in ROBOTS:
            reasons = robot_signal_issues(
                now, READY_FRESH_SEC, self.last_pose_time[robot],
                self.robot_localized[robot], self.last_perc_time[robot],
                self.perception_error_code[robot],
            )
            issues.extend(f'{robot}: {reason}' for reason in reasons)
        if self.use_health_monitor and not self.monitor_ready:
            issues.append('시스템 모니터 준비 미확인')
        return issues + self._health_fault_issues_locked()

    # 기능: 모니터 활성화 상태에서 마지막 SystemHealth 수신이 기한을 넘겼는지 확인한다.
    # 입력: 단조 시계 기준 현재 시각. 출력: 기한 초과 시 True.
    def _monitor_stale_locked(self, now: float) -> bool:
        last_health = getattr(self, 'last_health_time', None)
        timeout = float(getattr(self, 'health_timeout_sec', 6.0))
        return bool(self.use_health_monitor and last_health is not None and (now - last_health > timeout))

    # 기능: 모니터가 이미 알린 중대 장애 및 모니터 응답 단절을 사유 목록으로 만든다.
    # 입력: 없음(잠금 안에서 호출). 출력: 사유 목록. 모니터를 쓰지 않으면 빈 목록이다.
    def _health_fault_issues_locked(self) -> list[str]:
        if not self.use_health_monitor:
            return []
        now = time.monotonic()
        extra = ['시스템 모니터 응답 시간 초과'] if self._monitor_stale_locked(now) else []
        return extra + runtime_issues(now, READY_FRESH_SEC, {}, self.health_faults)

    # 기능: 두 로봇의 주행·비전 서버 가용성을 현재 ROS 그래프에서 확인한다.
    # 입력: 없음. 출력: 준비되지 않은 서비스·액션 이름 목록. 요청을 보내거나 응답을 기다리지 않는다.
    def _ready_server_issues(self) -> list[str]:
        issues = []
        for robot in ROBOTS:  # 이번 신고에서 구역을 받지 않는 로봇도 검사한다.
            if not self.nav_ctrl_cli[robot].service_is_ready():
                issues.append(f'/{robot}/nav_control 서비스 미준비')
            if not self.perc_mode_cli[robot].service_is_ready():
                issues.append(f'/{robot}/set_perception_mode 서비스 미준비')
            if not self.route_cli[robot].server_is_ready():
                issues.append(f'/{robot}/execute_route 액션 서버 미준비')
        return issues

    # 기능: 두 로봇의 위치와 비전 준비 신호가 정상이면 BOOT에서 IDLE로 전환한다.
    # 입력: 없음(self._lock 안에서 호출). 출력: 없음.
    def _check_ready_locked(self) -> None:
        if self.state != 'BOOT':
            return
        if not self._ready_signal_issues_locked():
            self.state = 'IDLE'
            self.fc_stage = 'FC-01'
            self.status_message = '탐색 요청을 기다립니다.'
            self._publish_ui_state_locked()
            self.get_logger().info('[관제] FC-01 READY 달성 -> IDLE 대기 상태 진입')

    # 기능: 준비 상태, STOP 응답 기한, 도크 복귀·재확인·순찰·후보 확인 정지 조건을 0.5초마다 확인한다.
    # 입력: 없음. 출력: 없음.
    def _watchdog_tick(self) -> None:
        followup = None
        with self._lock:
            self._check_ready_locked()
            batch = self._stop_batch
            if batch is not None and time.monotonic() >= batch.deadline:
                self._expire_stop_locked(batch)
            followup = self._check_return_locked()  # 복귀 안전 정지가 필요하면 먼저 처리한다.
            if followup is None:
                followup = self._check_patrol_stop_locked()
            # 후보 확인 중에는 이용객의 응답을 기다리므로 시간 초과로 넘기지 않는다.
            if (
                followup is None
                and self._spot is not None
                and self.state == 'SEARCHING'
                and time.monotonic() >= self._spot.deadline
            ):
                followup = self._fallback_to_search_locked(
                    '과거 기록 위치에서 물품을 다시 찾지 못해 일반 탐색을 시작합니다.',
                )
            if followup is None:
                followup = self._patrol_tick_locked()
        if followup is not None:
            followup()  # STOP 전송과 Goal 응답 연결은 잠금 밖에서 한다.
        self._replay_late_detection()  # 앞선 주기까지 재개를 마쳤을 때만 처리한다.
        self._run_holds(tick=True)  # 후보 확인 중 정지·재개 실패와 무응답을 처리한다.

    # 기능: 재개 확인 중 보관한 완료 로봇의 후보를, 탐색으로 돌아온 뒤 방금 받은 후보처럼 처리한다.
    # 입력: 없음. 출력: 없음. 감시 주기에서 잠금 밖에서 호출한다.
    # 주의: 미션·모드·거절 반경 검사와 두 로봇 PAUSE는 _on_detection이 그대로 수행한다.
    def _replay_late_detection(self) -> None:
        with self._lock:
            late = self.recovery.late_detection
            if late is None or self.state != 'SEARCHING':
                return
        self._on_detection(*late)  # 처리하는 사이 미발견으로 끝나지 않도록 아직 지우지 않는다.
        with self._lock:
            if self.recovery.late_detection is late:  # 거절 위치의 중복처럼 받지 않은 후보다.
                self.recovery.late_detection = None
            # 후보를 받지 않았다면 미뤄 둔 탐색 완료를 판단한다.
            followup = self._check_search_complete_locked()
        if followup is not None:
            followup()

    # 기능: 양쪽 STOP 뒤에도 순찰 Goal 수락이 늦었으면 수락 이후 다시 정지한다.
    # 출력: 잠금 밖에서 실행할 STOP 또는 확인을 마친 신고의 후속 함수.
    def _check_patrol_stop_locked(self) -> Callable[[], None] | None:
        batch = self._stop_batch
        if (
            batch is None or not batch.patrol or len(batch.replies) != len(ROBOTS)
            or self._pending_goals
        ):
            return None
        if not batch.patrol_late_accept or batch.goal_overlap_error:
            return self._complete_stop_locked(batch)
        retry = self._begin_stop_locked()
        retry.patrol, retry.handover = True, batch.handover
        return partial(self._stop_both_robots, retry, '늦게 수락한 순찰 Goal 정지 재확인')

    # 기능: 순찰 기한과 준비 상태를 확인한다. 출력: 잠금 밖에서 실행할 후속 함수.
    def _patrol_tick_locked(self) -> Callable[[], None] | None:
        if self._guide_request is not None:
            return None
        now = time.monotonic()  # ROS 시계가 멈춰도 안전 기한은 진행한다.
        if self._stop_batch is not None:
            return None  # 두 로봇의 정지 확인이 끝날 때까지 다음 이동을 금지한다.
        if self.state == 'PATROL':
            return self._advance_patrol_locked(now)
        if (
            self.state != 'IDLE' or self.mission_id or self._return_job is not None
            or self._stop_unconfirmed or self._pending_goals
            or not getattr(self, 'patrol_interval_sec', 0.0) or now < self._next_patrol_at
            or self._ready_server_issues() or self._ready_signal_issues_locked()
        ):
            return None
        assignments = split_zones_in_order([], self.zones_config['zone_order'], ROBOTS)
        if not any(assignments.values()):
            return None  # 주행 가능한 구역이 없다.
        self._patrol = PatrolRun(
            assignments, self.get_clock().now().nanoseconds, now + self.stop_response_timeout_sec,
        )
        self.state, self.fc_stage = 'PATROL', 'FC-02'
        self.status_message = '정기 순찰 중입니다.'
        for robot, zones in assignments.items():
            self.robot_route_done[robot] = not zones  # 구역을 받지 않은 로봇은 계속 대기한다.
            if zones:
                self.robot_roles[robot] = MissionUiState.ROLE_PATROL
                self._search_zones[robot] = ''  # 이전 경로의 피드백은 재사용하지 않는다.
                self._patrol.mode_replies[robot] = self._call_set_perception_mode(
                    robot, SetPerceptionMode.Request.MODE_PATROL, active_zones=zones,
                )
        self._publish_ui_state_locked()
        return None

    # 기능: 비전 확인 후 순찰 경로를 한 번만 보내고 주행 중 장애와 기한을 확인한다.
    # 입력: 단조 시계 기준 현재 시각. 출력: 잠금 밖에서 실행할 후속 함수.
    def _advance_patrol_locked(self, now: float) -> Callable[[], None] | None:
        patrol = self._patrol
        issues = self._ready_signal_issues_locked() + self._ready_server_issues()
        if issues:
            return self._stop_patrol_locked('순찰 장애: ' + ' / '.join(issues))
        if now >= patrol.deadline or any(now >= end for end in self._pending_goals.values()):
            return self._stop_patrol_locked('순찰 응답 시간 초과')
        if not patrol.mode_replies:
            return None  # 이미 주행을 시작했다.
        for future in patrol.mode_replies.values():
            if future is None:
                return self._stop_patrol_locked('순찰 비전 모드 전송 실패')
            if not future.done():
                return None  # 비전 응답을 기다리는 동안 이동하지 않는다.
            try:
                if not future.result().success:
                    return self._stop_patrol_locked('순찰 비전 모드 거절')
            except Exception as exc:  # noqa: BLE001
                return self._stop_patrol_locked(f'순찰 비전 모드 응답 실패: {exc}')
        patrol.mode_replies.clear()  # 같은 주기에 비전이나 경로 명령을 다시 보내지 않는다.
        patrol.deadline = now + self.patrol_timeout_sec
        followups = []
        for robot, zones in patrol.assignments.items():
            if not zones:
                continue
            waypoints, zone_ids = self._build_search_waypoints(zones)
            followup = self._send_route_goal_locked(
                robot, '', ExecuteRoute.Goal.TASK_PATROL, waypoints, zone_ids,
            )
            if followup is not None:
                followups.append(followup)
            if self._patrol is None:  # 전송 실패로 정지를 시작했다면 다른 로봇은 출발시키지 않는다.
                break
        return partial(self._run_followups, followups)

    # 기능: 순찰 관측과 비전 모드를 종료하고 다음 주기를 예약한다. 잠금 안에서 호출한다.
    def _clear_patrol_locked(self) -> None:
        self._patrol = None
        self._next_patrol_at = time.monotonic() + self.patrol_interval_sec
        for robot in ROBOTS:
            self.robot_roles[robot] = MissionUiState.ROLE_IDLE
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)

    # 기능: 순찰 경로를 무효화하고 두 로봇에 STOP을 보낼 함수를 반환한다.
    # 입력: 정지 사유. 정지 배치가 응답을 확인하는 동안 새 이동을 막는다.
    def _stop_patrol_locked(self, reason: str) -> Callable[[], None]:
        pending = tuple(self._pending_goals)  # 정지 후에도 미확인 순찰 Goal을 추적한다.
        self._clear_patrol_locked()
        batch = self._begin_stop_locked()
        # 미확인 순찰 Goal은 신고 ID가 바뀌어도 늦은 수락을 확인할 때까지 이동을 막는다.
        self._pending_goals.update(dict.fromkeys(pending, math.inf))
        batch.patrol = True
        self.status_message = f'{reason}. 두 로봇의 정지를 확인하고 있습니다.'
        self._publish_ui_state_locked()
        return partial(self._stop_both_robots, batch, reason)

    # 기능: 현재 순찰의 지도 좌표 관측을 공용 DB에 쓰며 후보 팝업은 만들지 않는다.
    # 입력: 구독 로봇과 탐지 이벤트. 중복 candidate_id는 PatrolStore가 한 번만 반영한다.
    def _record_patrol_detection_locked(self, robot_id: str, msg: DetectionEvent) -> None:
        patrol = self._patrol
        if (
            patrol is None or self.robot_route_done[robot_id]
            or self._route_tokens[robot_id] is None
            or msg.mission_id or msg.robot_id != robot_id or msg.header.frame_id != self.map_frame
            or not msg.candidate_id.strip() or not msg.label.strip()
        ):
            return
        stamp = msg.header.stamp
        if stamp.sec * 1_000_000_000 + stamp.nanosec < patrol.started_ns:
            return  # 비동기 전송으로 늦게 도착한 이전 순찰 관측이다.
        point = msg.object_pose
        if not all(math.isfinite(value) for value in (point.x, point.y, point.z, msg.confidence)):
            return
        zone = resolve_detection_zone(
            msg.zone_id, (point.x, point.y), self._search_zones[robot_id],
            self.zones_config['zones'], self._detection_areas,
        )
        if zone not in patrol.assignments[robot_id]:
            return  # 이 로봇이 순찰하도록 배정받은 구역만 기록한다.
        try:
            self.store.record_observation(
                event_id=msg.candidate_id, label=msg.label, zone_id=zone, robot_id=robot_id,
                x=point.x, y=point.y, z=point.z, confidence=max(0.0, min(1.0, msg.confidence)),
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] 순찰 관측 저장 실패 ({msg.candidate_id}): {exc}')

    # -----------------------------------------------------------------
    # 미션 중 장애 감시, 안전 정지, 재개
    # -----------------------------------------------------------------

    # 기능: 장애 감지·정지·복구 시각을 한 줄 로그로 남긴다.
    # 입력: 사건 이름과 설명. 출력: 없음. 시각은 관제 PC의 실제 시각이다.
    def _record_fault_event_locked(self, event: str, detail: str = '') -> None:
        at = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.get_logger().info(
            f'[장애기록] mission={self.mission_id} event={event} at={at} {detail}'
        )

    # 기능: 현재 신호의 장애 사유를 구하고 안정화 시작 시각을 갱신한다.
    # 입력: 없음(잠금 안에서 호출). 출력: 사유 목록.
    # 주의: 일시 중단 중에는 '재확인 필요' 장애를 사유에서 빼고 안정화 시간을 센다. 이 상태는 운영자의 재개
    #       요청으로만 벗어나므로 그 요청을 명시적 재확인으로 쓴다. 다른 상태에서는 장애로 본다.
    def _runtime_issues_locked(self) -> list[str]:
        now = time.monotonic()
        faults = self.health_faults if self.use_health_monitor else {}
        if self.state == 'PAUSED_FAULT':
            waiting = self.__dict__.get('_health_reconfirm', ())
            faults = {robot: code for robot, code in faults.items() if robot not in waiting}
        issues = runtime_issues(
            now,
            READY_FRESH_SEC,
            {
                robot: (
                    self.last_pose_time[robot], self.robot_localized[robot],
                    self.last_perc_time[robot], self.perception_error_code[robot],
                )
                for robot in ROBOTS
            },
            faults,
        )
        if self._monitor_stale_locked(now):
            issues.append('시스템: 모니터 응답 시간 초과')
        if issues:
            self.recovery.stable_since = None
            self.recovery.stable_logged = False
            self.recovery.stop_retried = False
        elif self.recovery.stable_since is None:
            self.recovery.stable_since = now
        return issues

    # 기능: 신호를 평가해 새 장애면 일시 중단하고, 중단 중이면 복구 여부를 갱신한다.
    # 출력: STOP을 보내야 하면 잠금 밖에서 호출할 함수, 아니면 None.
    def _evaluate_faults_locked(self) -> Callable[[], None] | None:
        if self.state not in MONITORED_STATES and self.state != 'PAUSED_FAULT':
            return None
        issues = self._runtime_issues_locked()
        if self.state != 'PAUSED_FAULT':
            return self._pause_for_fault_locked(issues) if issues else None

        recovery = self.recovery
        if issues:
            if issues != recovery.reasons:  # 같은 원인의 반복 수신은 다시 발행하지 않는다.
                recovery.reasons = issues
                self._show_fault_status_locked()
            return None
        stable = time.monotonic() - recovery.stable_since >= self.recovery_stable_sec
        if stable and not recovery.stable_logged:
            recovery.stable_logged = True
            recovery.reasons = []
            self._record_fault_event_locked('STABLE')
            self._show_fault_status_locked()
        # 정지를 확인하지 못한 로봇은 신호가 돌아오면 STOP을 한 번 더 보낸다.
        if not (recovery.stop_confirmed or recovery.stop_retried) and self._stop_batch is None:
            recovery.stop_retried = True  # 신호가 다시 끊기기 전에는 자동으로 반복하지 않는다.
            batch = self._begin_stop_locked()
            return lambda: self._stop_both_robots(batch, '장애 신호 복귀 후 정지 재확인')
        return None

    # 기능: 일시 중단 중 탐지 오류가 남은 로봇은 추론하게 하고, 오류가 풀리면 다시 쉬게 한다.
    # 입력: 로봇과 방금 받은 PerceptionStatus. 출력: 없음. 잠금 안에서 호출한다.
    # 주의: 로봇은 정지해 있고 이때의 탐지 이벤트는 _on_detection이 무시한다.
    def _adjust_paused_vision_locked(self, robot_id: str, msg: PerceptionStatus) -> None:
        action = paused_vision_action(
            msg.error_code, msg.mode == SetPerceptionMode.Request.MODE_IDLE,
        )
        if action == 'infer':
            self._call_set_perception_mode(
                robot_id, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
            )
        elif action == 'idle':
            self._call_set_perception_mode(robot_id, SetPerceptionMode.Request.MODE_IDLE)

    # 기능: 진행 상황을 보존하고 두 로봇의 정지를 시작한다.
    # 입력: 장애 사유 목록. 출력: 잠금 밖에서 STOP을 보낼 함수.
    def _pause_for_fault_locked(self, issues: list[str]) -> Callable[[], None]:
        recovery = self.recovery
        # 복귀 정지를 기다리던 새 신고는 아직 탐색 Goal이 없으므로 배정을 미션에 남겨 재개 때 보낸다.
        handover = self._handover
        if handover is None and self._stop_batch is not None:
            handover = self._stop_batch.handover
        if handover is not None:
            self._adopt_handover_locked(handover[0])  # 장애 뒤에는 배정된 구역 탐색을 재개한다.
        recovery.prev_state = self.state
        recovery.prev_fc_stage = self.fc_stage
        recovery.prev_status = self.status_message
        if recovery.resuming:  # 이미 거절한 후보이므로 확인 대기가 아니라 탐색으로 돌아간다.
            recovery.prev_state = 'SEARCHING'
            recovery.prev_fc_stage = 'FC-05' if self.search_expanded else 'FC-04'
            recovery.prev_status = '후보를 제외하고 남은 구역 탐색을 재개합니다.'
        self._clear_holds_locked()  # 아래의 STOP이 일시 정지를 대신한다.
        recovery.reasons = issues
        recovery.stop_confirmed = False
        recovery.routes_stopped = True
        for robot in ROBOTS:  # 확인을 마친 앞 구역은 다시 탐색하지 않는다.
            before = recovery.remaining_zones.get(robot, self.robot_assigned_zones[robot])
            after = unverified_zones(before, self._search_zones[robot])
            recovery.remaining_zones[robot] = after
            if not self.robot_route_done[robot]:
                # 피드백이 다음 구역으로 넘어갔으면 앞 구역은 확인을 마친 것이다.
                # 다시 보낸 경로의 결과에는 이 구역이 없으므로 여기서 확인 목록에 남긴다.
                passed = before[:len(before) - len(after)]
                self.verified_zones, self.unverified_zones, _ = apply_route_zones(
                    self.verified_zones, self.unverified_zones, passed, passed, [],
                )
        self.state = 'PAUSED_FAULT'
        self.fc_stage = 'FC-09'
        self._record_fault_event_locked(
            'DETECTED', f'stage={recovery.prev_state} ' + ' / '.join(issues),
        )

        previous = self._stop_batch
        batch = self._begin_stop_locked()  # 기존 경로의 콜백을 무효화하고 픽업 예약을 없앤다.
        if previous is not None:
            batch.goal_overlap_error = previous.goal_overlap_error
            if previous.patrol_late_accept:
                batch.goal_overlap_error = '순찰 수락이 이전 정지 확인과 겹쳤습니다.'
            # 재확인 뒤 일반 탐색을 위한 정지 중이었으면 재개할 때 그 배정을 쓴다.
            recovery.pending_search = previous.search
            for robot, future in previous.futures.items():
                if robot not in previous.replies:
                    self.nav_ctrl_cli[robot].remove_pending_request(future)
        handles, recovery.goal_handles = recovery.goal_handles, {}
        for robot in ROBOTS:
            # 탐지 오류는 추론에 성공해야 해제되므로 해당 로봇은 비전 모드를 바꾸지 않는다.
            if self.perception_error_code[robot] != 'ERR_DETECTOR_FAILURE':
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        self._show_fault_status_locked()

        # 기능: STOP을 먼저 보낸 뒤 수락된 Goal의 취소를 함께 요청한다. 응답은 기다리지 않는다.
        def stop_and_cancel() -> None:
            self._stop_both_robots(batch, '장애 안전 정지: ' + ' / '.join(issues))
            for robot, handle in handles.items():
                try:
                    handle.cancel_goal_async()
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error(f'[관제] {robot} Goal 취소 요청 실패: {exc}')

        return stop_and_cancel

    # 기능: 장애로 끊긴 새 탐색 인계를 미션의 배정으로 옮기고 남은 복귀를 버린다.
    # 입력: 로봇별 탐색 구역. 출력: 없음. 잠금 안에서 호출한다.
    def _adopt_handover_locked(self, assignments: dict[str, list[str]]) -> None:
        self._return_job = None  # 새 미션이 접수됐으므로 이전 복귀는 다시 하지 않는다.
        self._handover = None
        self.robot_assigned_zones = assignments
        for robot in ROBOTS:
            self.robot_route_done[robot] = not assignments[robot]
            self.robot_roles[robot] = (
                MissionUiState.ROLE_SEARCH if assignments[robot] else MissionUiState.ROLE_IDLE
            )
        if self.fc_stage == 'FC-02':
            self.fc_stage = 'FC-04'  # 순찰 인계 중 장애가 나면 재개는 일반 탐색부터 한다.
        self.status_message = '두 로봇이 구역을 나누어 탐색 중입니다.'  # 재개 뒤에 보일 문구다.

    # 기능: 장애 원인, 정지 확인 여부와 다음 조치를 화면에 발행한다.
    # 입력: 선택적 정지 실패 사유. 출력: 없음.
    def _show_fault_status_locked(self, failure: str = '') -> None:
        recovery = self.recovery
        if failure:
            stop_text = f'정지 확인 실패. 이동을 금지합니다({failure}).'
        elif recovery.stop_confirmed:
            stop_text = '두 로봇 정지를 확인했습니다.'
        elif self._stop_batch is not None:
            stop_text = '두 로봇의 정지를 확인하고 있습니다.'
        else:
            stop_text = '정지 확인 실패. 이동을 금지합니다.'
        cause = ' / '.join(recovery.reasons) if recovery.reasons else '신호가 안정됐습니다'
        if not recovery.reasons and self.__dict__.get('_health_reconfirm'):
            cause = '시각 없는 정상 신호만 받았습니다. 장애가 해소됐는지 직접 확인해 주세요'
        self.status_message = (
            f'장애로 일시 중단했습니다({cause}). {stop_text} 조치 후 재개 또는 중단해 주세요.'
        )
        self._publish_ui_state_locked()

    # 기능: 장애 정지의 양쪽 응답 결과를 반영한다. 실패하면 재개를 막는다.
    # 입력: 실패 사유 목록. 출력: 없음.
    def _finish_fault_stop_locked(self, failures: list[str]) -> None:
        self.recovery.stop_confirmed = not failures
        detail = ' / '.join(failures)
        self._record_fault_event_locked('STOP_FAILED' if failures else 'STOPPED', detail)
        self._show_fault_status_locked(detail)

    # 기능: 0.5초마다 신호 끊김과 복구를 확인한다.
    # 입력과 출력 없음.
    def _fault_tick(self) -> None:
        with self._lock:
            action = self._evaluate_faults_locked()
            if action is None and self.guide_tracking_enabled:
                action = self._guide_tick_locked()
        if action is not None:
            action()

    # Gateway 제안 이벤트는 현재 미션의 키오스크 도착 뒤에만 수락한다.
    def _on_guide_kiosk_authorized(self, msg):
        with self._lock:
            stamp = self._guide_stamp(msg.header.stamp)
            if (
                not self.mission_id or msg.mission_id != self.mission_id
                or self.state != 'ROLE_SWITCHING' or not self.waiting_departure_confirm
                or self._guide_pickup_arrived_at is None or stamp <= self._guide_pickup_arrived_at
            ):
                return
            self._guide_tracking.authorize(stamp, self.get_clock().now().nanoseconds / 1e9)

    # 입력: 로봇별 상태 메시지. 현재 GUIDE의 출발 대기·안내·복구 중에만 수락한다.
    def _on_guide_tracking(self, robot, msg):
        with self._lock:
            tracking_window = (
                self.waiting_departure_confirm and self.state == 'ROLE_SWITCHING'
                or self.state == 'GUIDING_AND_GUARDING'
                or self.state == 'PAUSED_FAULT'
                and self.recovery.prev_state in ('ROLE_SWITCHING', 'GUIDING_AND_GUARDING')
                and (self.waiting_departure_confirm or self._guide_tracking.subject)
            )
            if (
                not tracking_window or robot != self.guide_robot or msg.robot_id != robot
                or not self.mission_id or msg.mission_id != self.mission_id
            ):
                return
            sample = TrackingSample(
                msg.session_id, msg.sequence, self._guide_stamp(msg.header.stamp),
                self._guide_stamp(msg.capture_stamp), self._guide_stamp(msg.inference_stamp),
                msg.active, msg.stream_ok, msg.inference_ok, msg.subject_selected,
                msg.subject_token, msg.subject_visible, msg.same_subject,
            )
            now = time.monotonic()
            if self._guide_tracking.subject:
                self._guide_tracking.latch_long_loss(now)
            previous_loss = self._guide_tracking.loss_since
            self._guide_tracking.accept(sample, now, self.get_clock().now().nanoseconds / 1e9)
            if previous_loss is None and self._guide_tracking.loss_since is not None:
                self.get_logger().info(f'GUIDE user_lost robot={robot} mission={self.mission_id} mono={now:.9f}')

    # 메시지의 ROS 시각을 초로 변환한다. 단조 시각과 직접 비교하지 않는다.
    @staticmethod
    def _guide_stamp(stamp):
        return stamp.sec + stamp.nanosec / 1e9

    # 정지 응답 뒤 생성된 odom만 재개 증거로 사용한다.
    def _on_guide_odom(self, robot, msg):
        with self._lock:
            stamp = self._guide_stamp(msg.header.stamp)
            previous = self._guide_odom.get(robot)
            if previous is not None and stamp <= previous[0]:
                return
            twist = msg.twist.twist
            self._guide_odom[robot] = (
                stamp, time.monotonic(),
                math.hypot(twist.linear.x, twist.linear.y) <= self._guide_linear_stop
                and abs(twist.angular.z) <= self._guide_angular_stop,
            )

    # 최초 출발과 기존 장애 복구에 사용하는 동일한 후방 추적 게이트다.
    def _guide_ready_locked(self):
        return self._guide_tracking.ready(
            time.monotonic(), self.get_clock().now().nanoseconds / 1e9,
        )

    # 현재 경로에만 NavControl을 보내고, 응답 콜백 등록은 잠금 밖에서 수행한다.
    def _guide_tick_locked(self):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds / 1e9
        tracking = self._guide_tracking
        robot = self.guide_robot
        if self.state != 'GUIDING_AND_GUARDING' or self._stop_batch is not None:
            return None
        token = self._route_tokens[robot]
        if self._guide_request is not None:
            if (
                self._guide_request[2] == NavControl.Request.CMD_RESUME
                and tracking.holds(now, ros_now)
            ):
                tracking.failure = 'GUIDE 재개 응답 대기 중 추적이 중단됐습니다.'
                return self._pause_for_fault_locked([tracking.failure])
            if now >= self._guide_request[1]:
                tracking.failure = 'GUIDE 제어 응답 시간 초과. 정지를 확인해 주세요.'
                return self._pause_for_fault_locked([tracking.failure])
            return None
        if token is None or self.robot_route_done[robot]:
            return None
        tracking.latch_long_loss(now)
        if tracking.paused:
            ack_mono, ack_ros = tracking.pause_ack
            stamp, received, stopped = self._guide_odom.get(robot, (0.0, 0.0, False))
            stop_confirmed = (
                stopped and stamp > ack_ros and received > ack_mono
                and 0 <= ros_now - stamp <= tracking.freshness
                and now - received <= tracking.freshness
            )
            if not stop_confirmed and now - ack_mono >= self.stop_response_timeout_sec:
                tracking.failure = 'GUIDE PAUSE 뒤 최신 odom 정지 미확인.'
                return self._pause_for_fault_locked([tracking.failure])
            if not stop_confirmed or not self._guide_ready_locked() or self._runtime_issues_locked():
                if tracking.failure and self.status_message != tracking.failure:
                    self.status_message = tracking.failure
                    self._publish_ui_state_locked()
                return None
            command = NavControl.Request.CMD_RESUME
        elif tracking.failure or tracking.should_pause(now, ros_now):
            command = NavControl.Request.CMD_PAUSE
        else:
            return None
        cli = self.nav_ctrl_cli[robot]
        try:
            if not cli.service_is_ready():
                raise RuntimeError('nav_control 서비스 미준비')
            req = NavControl.Request()
            req.command = command
            req.reason = (
                'GUIDE 추적 보류: ' + ', '.join(tracking.holds(now, ros_now))
                if command == NavControl.Request.CMD_PAUSE else 'GUIDE 동일 이용객 재획득'
            )
            future = cli.call_async(req)
        except Exception as exc:  # 서비스 전송 오류도 기존 STOP 경로에서 처리한다.
            tracking.failure = f'GUIDE 제어 전송 실패: {exc}'
            return self._pause_for_fault_locked([tracking.failure])
        self._guide_request = (future, now + self.stop_response_timeout_sec, command)
        mission_id = self.mission_id
        self.get_logger().info(f'GUIDE nav_control robot={robot} command={command} mission={mission_id} mono={now:.9f}')
        return lambda: future.add_done_callback(
            lambda done: self._on_guide_nav_reply(robot, mission_id, token, command, done),
        )

    # 이전 미션·경로의 응답은 제어 송신 차단만 해제하고 현재 상태는 변경하지 않는다.
    def _on_guide_nav_reply(self, robot, mission_id, token, command, future):
        action = None
        with self._lock:
            if self._guide_request is None or self._guide_request[0] is not future:
                return
            _, deadline, _ = self._guide_request
            self._guide_request = None
            if not self._is_current_route_locked(robot, mission_id, token):
                return
            try:
                error = stop_error(future.result())
            except Exception as exc:
                error = str(exc) or type(exc).__name__
            now = time.monotonic()
            if error or now >= deadline:
                self._guide_tracking.failure = error or 'GUIDE 제어 응답 시간 초과'
                action = self._pause_for_fault_locked([self._guide_tracking.failure])
            else:
                paused = command == NavControl.Request.CMD_PAUSE
                self._guide_tracking.paused = paused
                self._guide_tracking.pause_ack = (
                    now, self.get_clock().now().nanoseconds / 1e9,
                ) if paused else None
                self.status_message = (
                    '안내 일시 정지. 이용객과 정지 상태를 확인 중입니다.'
                    if paused else '안내를 재개했습니다.'
                )
                self._publish_ui_state_locked()
            self.get_logger().info(
                f'GUIDE nav_reply robot={robot} command={command} mission={mission_id} mono={now:.9f} error={error!r}',
            )
        if action is not None:
            action()

    # 기능: 정지 확인과 신호 안정화를 검사하고 장애 직전 단계로 돌아간다.
    # 입력: 서비스 응답. 출력: 잠금 밖에서 실행할 함수 목록. 잠금 안에서 호출한다.
    def _resume_from_fault_locked(self, res) -> list[Callable[[], None]]:
        res.success = False
        recovery = self.recovery
        if self.state != 'PAUSED_FAULT':
            res.message = '재개할 장애 정지 상태가 아닙니다.'
            return []
        issues = self._runtime_issues_locked()
        if issues:
            res.message = '신호가 정상이 아닙니다: ' + ', '.join(issues)
            return []
        if time.monotonic() - recovery.stable_since < self.recovery_stable_sec:
            res.message = f'신호 안정화 중입니다({self.recovery_stable_sec:g}초 필요).'
            return []
        if self._stop_batch is not None:
            res.message = '두 로봇의 정지를 확인하고 있습니다. 잠시 뒤 다시 요청해 주세요.'
            return []
        if not recovery.stop_confirmed:
            batch = self._begin_stop_locked()
            res.message = '정지를 확인하지 못해 STOP을 다시 보냅니다. 확인 뒤 다시 요청해 주세요.'
            return [lambda: self._stop_both_robots(batch, '재개 전 정지 재확인')]
        server_issues = self._ready_server_issues()
        if server_issues:
            res.message = '서버가 준비되지 않았습니다: ' + ', '.join(server_issues)
            return []

        if self.guide_tracking_enabled and recovery.prev_state == 'GUIDING_AND_GUARDING':
            if self._guide_request is not None or not self._guide_ready_locked():
                res.message = '안내 이용객 또는 주행 정지 상태를 다시 확인해 주세요.'
                return []
            self._guide_tracking.paused = False  # STOP으로 취소된 경로는 기존 복구 절차가 다시 보낸다.
        if not recovery.stable_logged:  # 감시 주기보다 재개 요청이 먼저 와도 안정화 기록을 남긴다.
            recovery.stable_logged = True
            self._record_fault_event_locked('STABLE')
        for robot in self.__dict__.get('_health_reconfirm', set()).copy():  # 운영자가 장애 해소를 확인했다.
            self._health_reconfirm.discard(robot)
            self._health_unstamped.pop(robot, None)
            self.health_faults.pop(robot, None)
            self._record_fault_event_locked('RECONFIRMED', f'target={robot or "시스템"}')
        self.state = recovery.prev_state
        self.fc_stage = recovery.prev_fc_stage
        self.status_message = recovery.prev_status
        self._record_fault_event_locked('RESUMED', f'stage={self.state}')
        actions: list[Callable[[], None]] = []
        if self.state == 'SEARCHING' and self._spot is not None:
            spot = self._spot  # 같은 로봇에 재확인 경로를 다시 보내고 제한 시간을 새로 잰다.
            actions = self._start_spot_check_locked(spot.record, spot.robot, spot.assignments)
        elif self.state == 'SEARCHING' and recovery.pending_search is not None:
            assignments, recovery.pending_search = recovery.pending_search, None
            actions = [self._begin_search_locked(
                assignments, '과거 기록 위치에서 확인하지 못해 일반 탐색을 시작합니다.',
            )]
        elif self.state == 'SEARCHING':
            followup = self._check_search_complete_locked()  # 확대 탐색 또는 미발견 처리다.
            actions = [followup] if followup is not None else self._resend_search_locked()
        elif self.state in ('ROLE_SWITCHING', 'GUIDING_AND_GUARDING'):
            self._call_set_perception_mode(
                self.guard_robot, SetPerceptionMode.Request.MODE_GUARD,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
                target_point=recovery.guard_target,
            )
            self._call_set_perception_mode(self.guide_robot, SetPerceptionMode.Request.MODE_IDLE)
            if self.state == 'GUIDING_AND_GUARDING':
                escort = (self.guide_robot, self.mission_id, self.accepted_zone_id)
                actions = [lambda: self._start_escort_move(*escort)]
            elif not self.waiting_departure_confirm:
                pickup = recovery.pickup
                self.status_message = '안내 로봇이 대기 지점으로 이동 중입니다.'
                actions = [lambda: self._start_pickup(*pickup)]
        if self.state == 'ROUTE_FAILED':  # 경로를 다시 보내지 못하면 실패 사유를 돌려준다.
            res.message = self.status_message
            return actions
        self._publish_ui_state_locked()
        res.success = True
        res.message = '장애 직전 단계로 재개합니다.'
        return actions

    # 기능: STOP으로 취소된 탐색 경로를 미확인 구역부터 다시 보낸다.
    # 출력: 잠금 밖에서 실행할 수락 콜백 연결 또는 실패 후 정지 함수 목록. 잠금 안에서 호출한다.
    def _resend_search_locked(self) -> list[Callable[[], None]]:
        self.recovery.routes_stopped = False
        actions = []
        for robot in ROBOTS:
            if not self.robot_assigned_zones[robot] or self.robot_route_done[robot]:
                continue
            zones = self.recovery.remaining_zones[robot]
            waypoints, zone_ids = self._build_search_waypoints(zones)
            action = self._send_route_goal_locked(
                robot, self.mission_id, ExecuteRoute.Goal.TASK_SEARCH, waypoints, zone_ids,
            )
            if action is not None:
                actions.append(action)
            if self.state != 'SEARCHING':
                break  # 전송 실패 뒤에는 추가 탐색이나 비전 활성화를 막는다.
            self._call_set_perception_mode(
                robot, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
                active_zones=zones, rejected_points=list(self.rejected_points),
            )
        return actions

    # -----------------------------------------------------------------
    # 비동기 외부 명령 헬퍼
    # -----------------------------------------------------------------

    # 기능: 특정 로봇의 비전 노드에 모드 변경 서비스(SetPerceptionMode)를 비동기로 호출한다.
    # 입력: robot_id, mode, mission_id, raw_query_ko, text_prompts, active_zones, rejected_points, target_point.
    # 출력: 서비스 응답 Future. 요청을 보내지 못하면 None.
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
    ) -> Future | None:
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
        try:
            return cli.call_async(req)  # 순찰 시작 시에만 모드 응답을 확인한다.
        except Exception as exc:  # noqa: BLE001
            # 비전 전송 오류가 같은 전이의 주행 정지 요청을 막지 않게 한다.
            self.get_logger().warn(f'[관제] {robot_id} 비전 모드 전송 예외: {exc}')
            return None

    # 기능: 주행 제어를 비동기로 전송하고 STOP 결과를 해당 정지 요청에 반영한다.
    # 입력: 로봇, 명령, 사유, STOP 요청 묶음 또는 PAUSE/RESUME을 보낼 후보 확인 정지 상태.
    def _call_nav_control(
        self, robot_id: str, command: int, reason: str, *,
        batch: StopBatch | None = None, hold: CandidateHold | None = None,
    ) -> None:
        cli = self.nav_ctrl_cli[robot_id]
        error = ''
        future = None
        with self._lock:
            if batch is not None:
                if batch is not self._stop_batch:
                    return
                if time.monotonic() >= batch.deadline:
                    self._expire_stop_locked(batch)
                    return
            elif (  # 그사이 후보·미션이 바뀌었거나 경로가 끝났으면 보내지 않는다.
                self.state != 'WAITING_USER_CONFIRM'
                or self.recovery.holds.get(robot_id) is not hold
            ):
                return
            try:
                if cli.service_is_ready():
                    req = NavControl.Request()
                    req.command = command
                    req.reason = reason
                    future = cli.call_async(req)
                    if batch is not None:
                        batch.futures[robot_id] = future
                    else:
                        hold.future = future
                else:
                    error = 'nav_control 서비스 미준비'
            except Exception as exc:  # noqa: BLE001
                error = f'nav_control 전송 예외: {exc}'
            if hold is not None:
                hold.unsent = error  # 보내지 못한 것도 실패로 세어 다시 보내거나 정지한다.

        # 응답 접수 즉시 실행될 수도 있으므로 완료 콜백은 잠금 밖에서 연결한다.
        # 기능: 실패를 기록하고, STOP 결과를 반영하거나 후보 확인 정지의 다음 단계를 진행한다.
        def report(error: str) -> None:
            if error:
                self.get_logger().warn(f'[관제] {robot_id} nav_control(cmd={command}): {error}')
            if batch is not None:
                self._on_stop_reply(batch, robot_id, error)
            else:
                self._run_holds()

        # 기능: 완료된 Future에서 응답이나 예외를 꺼낸다. 응답을 기다리지 않는다.
        def after_nav(done_future) -> None:
            try:
                error = stop_error(done_future.result())
            except Exception as exc:  # noqa: BLE001
                error = f'nav_control 응답 예외: {exc}'
            report(error)

        if future is None:
            report(error)
        else:
            future.add_done_callback(after_nav)

    # 기능: 후보 확인 정지·재개 상태를 비우고 응답 대기 중인 요청을 정리한다. 잠금 안에서 호출한다.
    def _clear_holds_locked(self) -> None:
        for robot, hold in self.recovery.holds.items():
            if hold.future is not None and not hold.future.done():
                self.nav_ctrl_cli[robot].remove_pending_request(hold.future)
        self.recovery.holds = {}
        self.recovery.resuming = False
        self.recovery.late_detection = None  # 장애·중단·새 후보가 오면 보관한 후보도 버린다.

    # 기능: 후보 확인 정지의 다음 단계를 더 진행할 일이 없을 때까지 실행한다. 잠금 밖에서 호출한다.
    # 입력: 0.5초 감시 주기에서 호출했는지 여부. 출력: 없음. 응답은 기다리지 않는다.
    def _run_holds(self, tick: bool = False) -> None:
        while True:
            with self._lock:
                action = self._advance_holds_locked(tick)
            if action is None:
                return
            action()
            tick = False  # 한 감시 주기에 같은 실패를 두 번 재시도하지 않는다.

    # 기능: 보낸 PAUSE·RESUME의 결과를 로봇 상태에 반영한다. 잠금 안에서 호출한다.
    # 입력: 로봇과 정지 상태. 출력: 없음. 응답이 아직 없으면 아무것도 바꾸지 않는다.
    def _read_hold_reply_locked(self, robot_id: str, hold: CandidateHold) -> None:
        error = hold.unsent
        if hold.command is None or (
            not error and (hold.future is None or not hold.future.done())
        ):
            return
        if not error:
            try:
                error = stop_error(hold.future.result())
            except Exception as exc:  # noqa: BLE001
                error = f'nav_control 응답 예외: {exc}'
        if not error and time.monotonic() >= hold.deadline:
            return  # STOP과 같이 기한에 닿은 응답은 성공으로 보지 않는다. 호출자가 시간 초과로 처리한다.
        command, hold.command = hold.command, None
        if error:  # 로봇이 주행 중인지 멈췄는지 알 수 없으므로 정지부터 다시 확인한다.
            hold.failures += 1
            hold.paused = False
        elif command == NavControl.Request.CMD_PAUSE:
            hold.paused = True
        elif not self.recovery.resuming:  # 재개하는 사이 새 후보가 왔으므로 이어서 정지를 보낸다.
            hold.paused = False
        else:
            hold.resumed = True  # 재개를 확인한 로봇만 비전 탐색을 다시 켠다.
            self._call_set_perception_mode(
                robot_id, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
                active_zones=self.robot_assigned_zones[robot_id],
                rejected_points=list(self.rejected_points),
            )

    # 기능: 후보 확인 중 정지를 확인하고, 거절 뒤에는 정지한 로봇부터 재개해 탐색 상태로 돌아간다.
    # 입력: 감시 주기 여부. 출력: 잠금 밖에서 실행할 전송·정지 함수, 할 일이 없으면 None.
    # 주의: 잠금 안에서 호출한다. 실패는 감시 주기에서 한 번만 다시 시도하고, 두 번째 실패나 기한 초과는
    #       두 로봇을 STOP으로 멈춘다. 한 번 기다리는 이유는 막 끝난 경로도 PAUSE를 거부하기 때문이다.
    def _advance_holds_locked(self, tick: bool) -> Callable[[], None] | None:
        recovery = self.recovery
        if self.state != 'WAITING_USER_CONFIRM' or self._stop_batch is not None:
            return None
        now = time.monotonic()
        issues, sends = [], []
        for robot, hold in list(recovery.holds.items()):
            if hold.command is not None and hold.future is None and not hold.unsent:
                continue  # 다른 스레드가 이 요청을 보내는 중이다.
            if self._route_tokens[robot] is not hold.token or self.robot_route_done[robot]:
                del recovery.holds[robot]  # 경로가 끝난 로봇은 정지나 재개를 확인할 필요가 없다.
                continue
            failures = hold.failures
            self._read_hold_reply_locked(robot, hold)
            step = '재개' if hold.paused else '정지'
            if hold.command is not None:  # 앞선 요청의 응답을 먼저 기다린다.
                if now >= hold.deadline:
                    issues.append(f'{robot}: 후보 확인 중 {step} 응답 시간 초과')
                    if hold.future is not None:
                        self.nav_ctrl_cli[robot].remove_pending_request(hold.future)
                continue
            if hold.resumed or (hold.paused and not recovery.resuming):
                continue  # 재개를 마쳤거나 이용객의 응답을 기다린다.
            if not hold.paused and hold.failures:
                if not tick or hold.failures != failures:
                    continue  # 방금 안 실패는 경로 완료 결과가 도착할 수 있게 다음 주기에 처리한다.
                if hold.failures >= 2:
                    issues.append(f'{robot}: 후보 확인 중 로봇 정지 미확인')
                    continue
            hold.future, hold.unsent = None, ''
            hold.deadline = now + self.stop_response_timeout_sec
            if hold.paused:
                hold.command = NavControl.Request.CMD_RESUME
                reason = '후보 거절 후 탐색 재개'
            else:
                hold.command = NavControl.Request.CMD_PAUSE
                reason = '후보 확인 정지 재확인'
            sends.append(partial(self._call_nav_control, robot, hold.command, reason, hold=hold))
        if issues:
            return self._pause_for_fault_locked(issues)
        if recovery.resuming and all(hold.resumed for hold in recovery.holds.values()):
            recovery.resuming = False
            recovery.holds = {}
            self.state = 'SEARCHING'
            self.fc_stage = 'FC-05' if self.search_expanded else 'FC-04'
            self.status_message = '후보를 제외하고 남은 구역 탐색을 재개합니다.'
            followup = self._check_search_complete_locked()  # 그사이 남은 경로가 모두 끝났을 수 있다.
            if followup is None:
                self._publish_ui_state_locked()
            return followup
        return partial(self._run_followups, sends) if sends else None

    # 기능: 경로 실패 또는 탐색 미발견을 확정하고 비전을 대기로 전환한다.
    # 입력: 종료 상태와 표시 사유. 출력: 잠금 밖에서 두 로봇에 STOP을 보낼 함수.
    def _end_route_locked(self, state: str, reason: str) -> Callable[[], None]:
        searching = self.state in ('SEARCHING', 'WAITING_USER_CONFIRM')  # 후보 확인 중에도 탐색 중이다.
        if searching and state == 'ROUTE_FAILED' and self.unverified_zones:
            reason += ' 미확인 구역: ' + ', '.join(self.unverified_zones)
        self.state = state
        self.fc_stage = 'FC-09'
        self.mission_result = (
            MissionUiState.RESULT_NOT_FOUND if state == 'NOT_FOUND'
            else MissionUiState.RESULT_ABORTED
        )
        self.pending_candidate = None  # 종료 뒤 후보나 출발을 확인할 수 없게 한다.
        self.waiting_departure_confirm = False
        self.guard_missing = False
        self.robot_roles = dict.fromkeys(ROBOTS, MissionUiState.ROLE_IDLE)
        batch = self._begin_stop_locked()  # 기존 경로 콜백과 추가 이동을 차단한다.
        for robot in ROBOTS:
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        self.end_reason = reason
        self.status_message = reason
        self._publish_ui_state_locked()
        return lambda: self._stop_both_robots(batch, reason)

    # 기능: 후보 확인 중에는 기다리고, 배정된 탐색이 모두 정상 완료되면 확대하거나 미발견을 저장한다.
    # 출력: 확대 또는 미발견이면 잠금 밖에서 실행할 함수, 현재 탐색을 계속하면 None.
    def _check_search_complete_locked(self) -> Callable[[], None] | None:
        if self.state != 'SEARCHING' or self.recovery.late_detection is not None:
            return None  # 보관한 후보를 먼저 처리해야 미발견이나 확대로 잘못 넘어가지 않는다.
        assigned = [robot for robot in ROBOTS if self.robot_assigned_zones[robot]]
        # 배정된 경로의 done은 정상 완료에만 기록한다. 실패는 바로 종료한다.
        if not assigned or not all(self.robot_route_done[robot] for robot in assigned):
            return None
        if self.expansion_zones:
            return self._expand_search_locked()
        reason = '배정된 구역을 모두 탐색했지만 물품을 찾지 못했습니다. 종료를 눌러 주세요.'
        try:
            self.store.add_unresolved(
                mission_id=self.mission_id,
                item_type=self.request_item_type,
                reason='NOT_FOUND',
                color=self.request_color,
                features=self.request_features,
                selected_zones=self.selected_zones,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] PatrolStore.add_unresolved 실패: {exc}')
            reason += ' 미해결 요청을 저장하지 못했습니다.'
        return self._end_route_locked('NOT_FOUND', reason)

    # 기능: 남은 구역을 두 로봇에 겹치지 않게 나눠 한 번만 탐색시킨다.
    # 출력: 잠금 밖에서 실행할 수락 콜백 연결(전송 실패 시 정지 요청) 함수. 잠금 안에서 호출한다.
    def _expand_search_locked(self) -> Callable[[], None]:
        assignments = split_zones_in_order(
            self.expansion_zones, self.zones_config['zone_order'], ROBOTS,
        )
        self.expansion_zones = []  # 비워 두어야 확대 탐색 뒤에 다시 확대하지 않는다.
        self.search_expanded = True
        self.fc_stage = 'FC-05'
        self.status_message = '지정 구역에서 찾지 못해 남은 구역까지 탐색합니다.'
        followups = self._start_search_locked(assignments)
        if self.state == 'SEARCHING':  # 전송 실패는 종료 상태를 이미 발행했다.
            self._publish_ui_state_locked()
        return partial(self._run_followups, followups)

    # 기능: 모아 둔 후속 동작을 순서대로 실행한다. 잠금 밖에서 호출한다.
    def _run_followups(self, followups: list[Callable[[], None]]) -> None:
        for followup in followups:
            followup()

    # 기능: 새 신고를 재확인 또는 일반 탐색으로 시작한다. 잠금 안에서 호출한다.
    # 입력: 일반 탐색 구역 배정과 원래 물품 종류. 출력: 잠금 밖에서 실행할 함수 목록.
    # 주의: 복귀·순찰 중 신고는 두 로봇의 정지가 확인된 뒤에만 이 함수에 도달한다.
    def _start_request_locked(
        self, assignments: dict[str, list[str]], item_type: str,
    ) -> list[Callable[[], None]]:
        spot_plan = self._plan_spot_check_locked(self.request_color, item_type)
        if spot_plan is None:  # 유효한 기록이나 준비된 로봇이 없으면 배정 구역을 탐색한다.
            return self._start_search_locked(assignments)
        return self._start_spot_check_locked(*spot_plan, assignments)

    # 기능: 신고와 맞는 과거 기록과 재확인할 로봇을 고른다. 잠금 안에서 호출한다.
    # 입력: 신고의 색상과 종류. 출력: (기록, 로봇) 또는 일반 탐색을 해야 하면 None.
    def _plan_spot_check_locked(self, color: str, item_type: str):
        words = query_words(color, item_type)
        if not words:  # 종류가 없으면 모든 기록이 검색되므로 조회하지 않는다.
            return None
        try:
            record = select_record(
                self.store.find_observations(words=words), datetime.now(timezone.utc),
                self.spot_verify_max_age_sec, self.selected_zones, self._detection_areas,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] 과거 관측 조회 실패, 일반 탐색: {exc}')
            return None
        if record is None:
            return None
        positions = {  # 주행·비전 서버가 모두 준비된 로봇만 후보로 둔다.
            robot: (self.robot_poses[robot].pose.position.x, self.robot_poses[robot].pose.position.y)
            for robot in ROBOTS
            if self.route_cli[robot].server_is_ready()
            and self.nav_ctrl_cli[robot].service_is_ready()
            and self.perc_mode_cli[robot].service_is_ready()
        }
        robot = nearest_robot(positions, (record['x'], record['y']))
        return None if robot is None else (record, robot)

    # 기능: 로봇 1대를 기록의 구역으로 보내고 비전을 현장 재확인 모드로 바꾼다.
    # 입력: 관측 기록, 로봇, 실패 시 사용할 일반 탐색 배정. 출력: 잠금 밖에서 실행할 함수 목록.
    def _start_spot_check_locked(
        self, record, robot_id: str, assignments: dict[str, list[str]],
    ) -> list[Callable[[], None]]:
        zone_id = record['zone_id']
        target = Point(x=float(record['x']), y=float(record['y']), z=float(record['z']))
        self.fc_stage = 'FC-03'
        self.status_message = '과거 관측 위치를 현장에서 다시 확인하는 중입니다.'
        self.robot_roles = dict.fromkeys(ROBOTS, MissionUiState.ROLE_IDLE)
        self.robot_roles[robot_id] = MissionUiState.ROLE_SEARCH
        self.robot_assigned_zones = {robot: [] for robot in ROBOTS}  # 구역 탐색은 아직 없다.
        self.robot_route_done = dict.fromkeys(ROBOTS, True)
        # 재확인에는 구역 피드백이 없으므로 보낸 구역을 탐지 구역 판정의 대체값으로 둔다.
        self._search_zones[robot_id] = zone_id
        self._spot = SpotCheck(
            robot_id, assignments, time.monotonic() + self.spot_verify_timeout_sec, record,
        )
        # 장애 뒤 다시 보낼 때 이전 탐색의 복구 정보가 남지 않게 한다.
        self.recovery.remaining_zones = {}
        self.recovery.routes_stopped = False
        # 실측한 탐색 지점을 그대로 쓰고, 마지막 지점의 방향만 물품 쪽으로 돌린다.
        points = [dict(point) for point in self.zones_config['zones'][zone_id]['search_waypoints']]
        points[-1]['yaw'] = facing_yaw(points[-1], (target.x, target.y))
        stamp = self.get_clock().now().to_msg()
        self.get_logger().info(
            f'[관제] 과거 관측({record["observation_id"]}, {zone_id}) -> {robot_id} 현장 재확인'
        )
        followup = self._send_route_goal_locked(
            robot_id, self.mission_id, ExecuteRoute.Goal.TASK_SPOT_VERIFY,
            [make_pose_stamped(point, frame_id=self.map_frame, stamp=stamp) for point in points],
            [zone_id] * len(points),
        )
        if self.state == 'SEARCHING':  # 전송에 실패했으면 비전을 켜지 않는다.
            self._call_set_perception_mode(
                robot_id, SetPerceptionMode.Request.MODE_SPOT_VERIFY,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
                active_zones=[zone_id], target_point=target,
            )
        return [] if followup is None else [followup]

    # 기능: 현장 재확인을 끝내고 일반 탐색으로 넘어간다. 잠금 안에서 호출한다.
    # 출력: 잠금 밖에서 실행할 함수.
    # 주의: 재확인 경로가 남아 있으면 두 로봇의 정지를 확인한 뒤에 탐색 Goal을 보낸다.
    def _fallback_to_search_locked(self, reason: str) -> Callable[[], None]:
        spot, self._spot = self._spot, None  # 이후의 재확인 탐지는 받지 않는다.
        self._search_zones[spot.robot] = ''  # 재확인 구역을 일반 탐색의 대체값으로 쓰지 않는다.
        self._call_set_perception_mode(spot.robot, SetPerceptionMode.Request.MODE_IDLE)
        # 재확인 로봇이 서 있는 구역으로 다른 로봇을 보내지 않는다.
        assignments = swap_for_spot_robot(spot.assignments, spot.robot, spot.record['zone_id'])
        if self.robot_route_done[spot.robot]:
            return self._begin_search_locked(assignments, reason)
        batch = self._begin_stop_locked()
        batch.search = assignments
        self.status_message = '현장 재확인을 멈추고 일반 탐색을 위해 정지를 확인하고 있습니다.'
        self._publish_ui_state_locked()
        return lambda: self._stop_both_robots(batch, '현장 재확인 종료: 일반 탐색 전환')

    # 기능: 현장 재확인 뒤의 일반 탐색을 시작한다. 잠금 안에서 호출한다.
    # 입력: 로봇별 구역과 표시 문구. 출력: 잠금 밖에서 실행할 함수.
    def _begin_search_locked(
        self, assignments: dict[str, list[str]], message: str,
    ) -> Callable[[], None]:
        self.fc_stage = 'FC-04'
        self.status_message = message
        followups = self._start_search_locked(assignments)
        if self.state == 'SEARCHING':  # 전송 실패는 종료 상태를 이미 발행했다.
            self._publish_ui_state_locked()
        return partial(self._run_followups, followups)

    # 기능: 로봇별 배정 구역의 탐색 Goal과 비전 모드를 전송한다.
    # 입력: 로봇별 구역 목록. 출력: 잠금 밖에서 실행할 함수 목록.
    # 주의: 잠금 안에서 호출한다. 구역이 없는 로봇은 역할(확대 탐색에서는 비전도)을 대기로 둔다.
    def _start_search_locked(
        self, assignments: dict[str, list[str]],
    ) -> list[Callable[[], None]]:
        followups: list[Callable[[], None]] = []
        # 이전 경로의 복구 정보는 새 경로에 쓰지 않는다. 새 Goal은 다시 보낼 대상도 아니다.
        self._clear_holds_locked()
        self.recovery.remaining_zones = {}
        self.recovery.routes_stopped = False
        self.robot_assigned_zones = assignments
        for robot in ROBOTS:
            zones = assignments[robot]
            if not zones:
                self.robot_roles[robot] = MissionUiState.ROLE_IDLE
                self.robot_route_done[robot] = True
                if self.search_expanded:  # 지정 구역 탐색에서 켠 비전을 끈다.
                    self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
                continue
            self.robot_roles[robot] = MissionUiState.ROLE_SEARCH
            self.robot_route_done[robot] = False
            waypoints, zone_ids = self._build_search_waypoints(zones)
            followup = self._send_route_goal_locked(
                robot, self.mission_id, ExecuteRoute.Goal.TASK_SEARCH, waypoints, zone_ids,
            )
            if followup is not None:
                followups.append(followup)
            if self.state != 'SEARCHING':
                break  # 한 로봇의 전송 실패 뒤 추가 탐색이나 비전 활성화를 막는다.
            self._call_set_perception_mode(
                robot, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                mission_id=self.mission_id, raw_query_ko=self.raw_query_ko,
                text_prompts=[self.raw_query_ko or self.request_item_type],
                active_zones=zones, rejected_points=list(self.rejected_points),
            )
        return followups

    # 기능: 두 로봇에 대한 정지 요청을 시작하고 현재 경로의 콜백을 무효화한다.
    # 입력: 선택적 픽업 인자. 출력: 외부 전송에 사용할 요청 묶음. 잠금 안에서 호출한다.
    def _begin_stop_locked(self, pickup=None, *, handover: bool = False) -> StopBatch:
        self._clear_holds_locked()  # STOP으로 전환하면 이전 후보 정지·재개 대기를 종료한다.
        self._route_tokens = dict.fromkeys(ROBOTS)  # 뒤늦게 수락된 경로는 취소한다.
        if self.state != 'PAUSED_FAULT':  # 장애 일시 중단은 재개할 수 있어 재확인을 보관한다.
            self._spot = None  # 중단·수락·종료 뒤에는 재확인 마감이 동작하지 않는다.
        now = time.monotonic()
        stopping = (
            'IDLE', 'ABORTED', 'ARRIVED_HANDOFF', 'ROUTE_FAILED', 'NOT_FOUND', 'PAUSED_FAULT',
        )
        if handover or self.state in stopping:
            # 새 종료·복귀 정지·인계용 STOP을 보내기 전에 기한이 지난 수락 대기만 정리한다.
            # 액션 Future의 콜백은 남겨 두어 늦은 수락도 취소한다.
            self._pending_goals = {
                token: deadline for token, deadline in self._pending_goals.items()
                if now < deadline
            }
        self._stop_batch = StopBatch(now + self.stop_response_timeout_sec, pickup)
        return self._stop_batch

    # 기능: 양쪽 정지 요청을 전송한다. 이미 만료된 요청은 전송 단계에서 걸러진다.
    def _stop_both_robots(self, batch: StopBatch, reason: str) -> None:
        for robot in ROBOTS:
            self._call_nav_control(robot, NavControl.Request.CMD_STOP, reason, batch=batch)

    # 기능: 현재 STOP 요청의 기한 내 응답만 반영하고, 두 응답이 모이면 후속 동작을 결정한다.
    def _on_stop_reply(self, batch: StopBatch, robot_id: str, error: str) -> None:
        with self._lock:
            if batch is not self._stop_batch or robot_id in batch.replies:
                return
            if time.monotonic() >= batch.deadline:
                self._expire_stop_locked(batch)
                return
            batch.replies[robot_id] = error
            if len(batch.replies) != len(ROBOTS):
                return
            if batch.patrol and not any(batch.replies.values()) and (
                self._pending_goals or batch.patrol_late_accept
            ):
                return  # 기한 내 수락 여부를 확인하고 필요하면 새 STOP을 보낸다.
            followup = self._complete_stop_locked(batch)
        if followup is not None:
            followup()

    # 기능: 응답이 없는 로봇의 STOP을 실패로 확정한다. 잠금 안에서 호출한다.
    def _expire_stop_locked(self, batch: StopBatch) -> None:
        if batch.patrol and len(batch.replies) == len(ROBOTS):
            batch.goal_overlap_error = '정지 기한 내에 순찰 Goal 수락 여부를 확인하지 못했습니다.'
        for robot in ROBOTS:
            if robot in batch.replies:
                continue
            batch.replies[robot] = f'정지 응답 시간 초과 ({self.stop_response_timeout_sec:g}초)'
            if robot in batch.futures:
                self.nav_ctrl_cli[robot].remove_pending_request(batch.futures[robot])
        self._complete_stop_locked(batch)

    # 기능: 양쪽 정지 결과로 종료, 픽업, 탐색, 복귀 또는 이동 금지 상태를 결정한다.
    # 출력: 이동이 허용되면 잠금 밖에서 실행할 함수. 정지 실패면 None. 잠금 안에서 호출한다.
    def _complete_stop_locked(self, batch: StopBatch) -> Callable[[], None] | None:
        self._stop_batch = None
        finish = self._finish_requested
        self._finish_requested = False
        failures = [f'{robot}: {error}' for robot, error in batch.replies.items() if error]
        if self._pending_goals:
            failures.append('이전 경로의 수락 응답을 아직 확인하지 못했습니다.')
        if batch.goal_overlap_error:
            failures.append(batch.goal_overlap_error)
        if batch.patrol_late_accept:
            failures.append('늦게 수락한 순찰 Goal의 정지를 확인하지 못했습니다.')
        if batch.patrol and batch.handover is not None and not failures:
            failures.extend(self._ready_signal_issues_locked() + self._ready_server_issues())
        if batch.patrol and self.state == 'PATROL':
            self.state, self.fc_stage = 'IDLE', 'FC-01'  # 신고 없는 순찰의 안전 정지가 끝났다.
            if not failures:
                self.status_message = '순찰을 정지했습니다. 탐색 요청을 기다립니다.'
                self._publish_ui_state_locked()
        if batch.patrol and failures:
            self._stop_unconfirmed = True  # 정지 재확인 전에는 순찰과 신고 모두 이동할 수 없다.
            self._unconfirmed_mission_id = ''
        if self.state == 'PAUSED_FAULT':
            if not failures:  # 장애 정지로 확인해도 앞서 확인하지 못한 복귀 정지가 풀린다.
                self._stop_unconfirmed = False
            self._finish_fault_stop_locked(failures)
            return None
        if failures:
            if batch.resume_return:  # 정지를 확인하지 못하면 재시도하지 않는다.
                if self._return_job is not None:
                    self._unconfirmed_mission_id = self._return_job.mission_id
                self._return_job = None
                self._stop_unconfirmed = True
            if batch.handover is not None and self.state == 'SEARCHING':
                # 복귀하던 로봇의 정지를 모르면 탐색 Goal을 보내지 않고 종료 대기로 둔다.
                self.state = 'ROUTE_FAILED'
                self.fc_stage = 'FC-09'
                self.mission_result = MissionUiState.RESULT_ABORTED
                self.robot_roles = dict.fromkeys(ROBOTS, MissionUiState.ROLE_IDLE)
                previous_task = '순찰을' if batch.patrol else '도크 복귀를'
                self.end_reason = f'{previous_task} 멈추지 못해 탐색을 시작하지 않았습니다. 종료를 눌러 주세요.'
            # 정지 뒤 이동을 이어 가려던 전환이 실패하면 중단과 종료만 허용한다.
            if self.state == 'ROLE_SWITCHING' or (
                self.state == 'SEARCHING' and batch.search is not None
            ):
                self.state = 'STOP_FAILED'
            retry = (
                '미션을 중단한 뒤 종료해 주세요.'
                if self.state == 'STOP_FAILED'
                else '종료를 다시 요청해 주세요.'
            )
            message = f'정지 확인 실패. 이동을 금지합니다. {retry} ' + ' / '.join(failures)
            if self.state in ('ROUTE_FAILED', 'NOT_FOUND'):
                message = f'{self.end_reason} {message}'  # 최초 종료 사유와 이번 실패만 표시한다.
            if self.state == 'IDLE':  # 끝난 미션의 복귀를 멈추던 중이라 종료할 미션이 없다.
                message = '정지 확인 실패. 로봇 상태를 확인해 주세요. ' + ' / '.join(failures)
            self.status_message = message
            self._publish_ui_state_locked()
            return None
        self._stop_unconfirmed = False
        if batch.report_stopped and self.state == 'IDLE':
            self.status_message = '두 로봇의 정지를 확인했습니다. 탐색 요청을 기다립니다.'
            self._publish_ui_state_locked()
        if finish:
            return self._finish_mission_locked()
        if batch.handover is not None and self.state == 'SEARCHING':
            return self._start_handover_locked(*batch.handover)
        if batch.resume_return and self._return_job is not None:
            return self._send_return_goal_locked()
        if self.state == 'ROUTE_FAILED' and not self._return_used:
            return self._start_return_locked(self.mission_id)
        if self.state == 'ABORTED':
            self.status_message = '두 로봇이 정지했습니다. 종료 확인을 기다립니다.'
            self._publish_ui_state_locked()
        elif self.state == 'ROLE_SWITCHING':
            self.status_message = '안내 로봇이 대기 지점으로 이동 중입니다.'
            self._publish_ui_state_locked()
            return partial(self._start_pickup, *batch.pickup)
        elif self.state == 'SEARCHING' and batch.search is not None:
            return self._begin_search_locked(
                batch.search, '과거 기록 위치에서 확인하지 못해 일반 탐색을 시작합니다.',
            )
        return None

    # 기능: 양쪽 정지를 확인한 현재 미션의 픽업 이동을 보낸다.
    def _start_pickup(
        self, robot_id: str, mission_id: str, waypoints: list[PoseStamped], zone_ids: list[str],
    ) -> None:
        self._send_route_goal(
            robot_id, mission_id, ExecuteRoute.Goal.TASK_GUIDE_PICKUP, waypoints, zone_ids,
        )

    # -----------------------------------------------------------------
    # 도크 앞 복귀. 도킹은 하지 않는다. 이름이 _locked로 끝나는 함수는 잠금 안에서 호출한다.
    # -----------------------------------------------------------------

    # 기능: 지금 로봇을 도크로 움직이면 안 되는 사유를 모두 찾는다.
    # 출력: 위치·통신·서버·좌표 사유 목록. 빈 목록이면 이동할 수 있다.
    def _return_issues_locked(self) -> list[str]:
        issues = return_signal_issues(
            time.monotonic(), READY_FRESH_SEC, self.last_pose_time, self.robot_localized,
            self.use_health_monitor, self.monitor_ready,
        )
        issues += self._health_fault_issues_locked()  # 모니터가 알린 중대 장애 중에는 움직이지 않는다.
        for robot in ROBOTS:
            if not self.nav_ctrl_cli[robot].service_is_ready():
                issues.append(f'{robot}: nav_control 서비스 미준비')
            if not self.route_cli[robot].server_is_ready():
                issues.append(f'{robot}: execute_route 액션 서버 미준비')
            if robot not in self.zones_config.get('dock_approach_poses', {}):
                issues.append(f'{robot}: 도크 앞 좌표 없음')
        return issues

    # 기능: 복귀 상황을 화면에 표시한다. 새 미션의 문구는 덮어쓰지 않는다.
    def _set_return_status_locked(self, message: str) -> None:
        if self.state == 'ROUTE_FAILED':
            self.status_message = f'{self.end_reason} {message}'
        elif self.state == 'IDLE':
            self.status_message = message
        else:
            return
        self._publish_ui_state_locked()

    # 기능: 두 로봇의 정지를 확인한 직후 복귀를 시작한다. 조건이 안 되면 움직이지 않는다.
    # 입력: 복귀를 시작하게 한 미션 ID. 출력: 잠금 밖에서 실행할 함수 또는 None.
    def _start_return_locked(
        self, mission_id: str, *, robots: tuple[str, ...] = ROBOTS,
    ) -> Callable[[], None] | None:
        if self._return_job is not None:  # 중복 복귀 명령을 만들지 않는다.
            return None
        issues = self._return_issues_locked()
        if issues:
            self._set_return_status_locked('도크 앞으로 복귀하지 않습니다: ' + ', '.join(issues))
            return None
        self._return_used = True
        self._return_job = ReturnJob(mission_id, list(robots))
        return self._send_return_goal_locked()

    # 기능: 현재 순서의 로봇 한 대에 도크 앞 복귀 Goal을 보낸다.
    # 출력: 잠금 밖에서 실행할 함수.
    def _send_return_goal_locked(self) -> Callable[[], None]:
        if self._guide_request is not None:
            return self._end_return_locked('이전 GUIDE 제어 응답 미확인으로 복귀를 중단합니다.')
        job = self._return_job
        issues = self._return_issues_locked()  # 앞 로봇이 이동하는 동안 바뀌었을 수 있다.
        if issues:
            return self._end_return_locked('도크 복귀를 중단합니다: ' + ', '.join(issues))
        robot = job.robots[0]
        goal = ExecuteRoute.Goal()
        goal.mission_id = job.mission_id
        goal.task_type = ExecuteRoute.Goal.TASK_RETURN_DOCK
        goal.waypoints = [make_pose_stamped(
            self.zones_config['dock_approach_poses'][robot],
            frame_id=self.map_frame, stamp=self.get_clock().now().to_msg(),
        )]
        goal.zone_ids = [DOCK_ZONE_ID]
        token = object()
        try:
            future = self.route_cli[robot].send_goal_async(goal)
        except Exception as exc:  # noqa: BLE001
            return self._end_return_locked(f'도크 복귀 실패: {robot} 전송 오류 ({exc})')
        now = time.monotonic()
        job.attempts += 1
        job.token = token
        job.awaiting_accept = True
        job.deadline = now + self.return_timeout_sec
        self._route_tokens[robot] = token  # 이후의 STOP 요청이 이 Goal을 무효화한다.
        self._pending_goals[token] = now + self.stop_response_timeout_sec
        self._set_return_status_locked(f'{robot} 로봇이 도크 앞으로 복귀 중입니다.')

        # 완료 콜백은 잠금 해제 뒤에 연결한다.
        def register_response() -> None:
            future.add_done_callback(lambda f: self._on_return_response(robot, token, f))

        return register_response

    # 기능: 복귀 Goal의 수락 응답을 반영한다. 무효가 된 Goal은 취소한다.
    def _on_return_response(self, robot_id: str, token: object, fut) -> None:
        error = ''
        try:
            goal_handle = fut.result()
        except Exception as exc:  # noqa: BLE001
            error = f'{robot_id} 복귀 수락 응답 오류 ({exc})'
            self.get_logger().error(f'[관제] {error}')
            goal_handle = None
        accepted = goal_handle is not None and goal_handle.accepted
        followup = None
        with self._lock:
            self._pending_goals.pop(token, None)
            job = self._return_job
            if job is None or job.token is not token or self._route_tokens[robot_id] is not token:
                if self._stop_batch is not None and (accepted or error):
                    self._stop_batch.goal_overlap_error = (
                        error or '이전 경로의 수락 응답이 정지 확인과 겹쳤습니다.'
                    )
                if accepted:
                    if self.state == 'PAUSED_FAULT':  # STOP 뒤의 수락은 다시 정지를 확인한다.
                        self.recovery.stop_confirmed = False
                    try:
                        goal_handle.cancel_goal_async()
                    except Exception as exc:  # noqa: BLE001
                        self.get_logger().error(f'[관제] {robot_id} 복귀 Goal 취소 요청 실패: {exc}')
                return
            job.awaiting_accept = False
            if self._handover is not None:  # 새 신고가 기다리므로 수락된 복귀를 바로 정지한다.
                followup = self._begin_handover_stop_locked()
            elif error:  # 수락 여부를 모르면 다시 보내지 않는다.
                followup = self._end_return_locked(f'도크 복귀 실패: {error}')
            elif not accepted:
                followup = self._retry_return_locked(f'{robot_id} 복귀 Goal 거절')
        if followup is not None:
            followup()
            return
        try:
            result_future = goal_handle.get_result_async()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] {robot_id} 복귀 결과 요청 실패: {exc}')
            with self._lock:
                if self._return_job is None or self._return_job.token is not token:
                    return
                followup = self._end_return_locked(f'도크 복귀 실패: {robot_id} 결과 요청 오류')
            followup()
            return
        result_future.add_done_callback(lambda f: self._on_return_result(robot_id, token, f))

    # 기능: 복귀 결과에 따라 다음 로봇, 재시도, 중단, 완료를 결정한다.
    def _on_return_result(self, robot_id: str, token: object, fut) -> None:
        status = None  # 결과를 받지 못하면 None이다.
        completed = False
        try:
            wrapped = fut.result()
            status = wrapped.result.status
            completed = (
                status == ExecuteRoute.Result.STATUS_COMPLETED
                and wrapped.status == GoalStatus.STATUS_SUCCEEDED
                and not wrapped.result.unverified_zones
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] {robot_id} 복귀 결과 수신 실패: {exc}')
        with self._lock:
            job = self._return_job
            if job is None or job.token is not token or self._route_tokens[robot_id] is not token:
                return  # 취소·시간 초과·새 신고로 무효가 된 결과다.
            if completed:
                job.robots.pop(0)
                job.attempts = 0
                followup = (
                    self._send_return_goal_locked() if job.robots
                    else self._complete_return_locked()
                )
            elif status == ExecuteRoute.Result.STATUS_FAILED:
                followup = self._retry_return_locked(f'{robot_id} 주행에 실패했습니다')
            else:
                reason = {
                    ExecuteRoute.Result.STATUS_BLOCKED: '복귀 길이 막혔습니다',
                    ExecuteRoute.Result.STATUS_CANCELED: '복귀 경로가 취소됐습니다',
                }.get(status, '복귀 결과를 확인하지 못했습니다')
                followup = self._end_return_locked(f'도크 복귀 실패: {robot_id} {reason}')
        if followup is not None:
            followup()

    # 기능: 시도 횟수가 남으면 정지를 다시 확인한 뒤 재시도하고, 아니면 중단한다.
    def _retry_return_locked(self, reason: str) -> Callable[[], None]:
        job = self._return_job
        if job.attempts >= MAX_ATTEMPTS:
            return self._end_return_locked(f'도크 복귀 실패: {reason}')
        job.token = None
        batch = self._begin_stop_locked()
        batch.resume_return = True
        self._set_return_status_locked(f'{reason}. 정지를 확인한 뒤 다시 시도합니다.')
        return lambda: self._stop_both_robots(batch, '도크 복귀 재시도 전 정지')

    # 기능: 복귀를 포기하고 두 로봇을 현 위치에 정지시킨다.
    # 출력: 잠금 밖에서 STOP을 보낼 함수.
    def _end_return_locked(self, reason: str) -> Callable[[], None]:
        self._unconfirmed_mission_id = self._return_job.mission_id
        self._return_job = None
        self._stop_unconfirmed = True
        batch = self._begin_stop_locked()
        self.get_logger().warn(f'[관제] {reason}')
        self._set_return_status_locked(reason)
        return lambda: self._stop_both_robots(batch, reason)

    # 기능: 두 로봇의 도착을 확정한다. 경로 실패 미션은 직원 조작 없이 대기로 돌린다.
    # 출력: 없음. 후속 요청이 없다.
    def _complete_return_locked(self) -> None:
        job = self._return_job
        self._return_job = None
        if self.state == 'ROUTE_FAILED' and self.mission_id == job.mission_id:
            self._reset_to_idle_locked()
        self._set_return_status_locked('도크 앞 복귀 완료. 탐색 요청을 기다립니다.')

    # 기능: 이동 중인 복귀의 제한 시간과 안전 조건을 확인한다.
    # 출력: 멈춰야 하면 잠금 밖에서 실행할 함수.
    def _check_return_locked(self) -> Callable[[], None] | None:
        job = self._return_job
        if job is None or job.token is None:
            return None
        expired = time.monotonic() >= job.deadline
        issues = self._return_issues_locked()
        if not expired and not issues:
            return None
        if self._handover is not None:  # 새 신고가 기다리는 중이면 정지 뒤 결과로 판단한다.
            return self._begin_handover_stop_locked()
        cause = f'시간 초과 ({self.return_timeout_sec:g}초)' if expired else ', '.join(issues)
        return self._end_return_locked(f'도크 복귀를 중단합니다: {job.robots[0]} {cause}')

    # 기능: 새 신고의 탐색 전에 복귀를 끝내고 두 로봇의 정지를 요청한다.
    def _begin_handover_stop_locked(self) -> Callable[[], None]:
        self._return_job = None
        batch = self._begin_stop_locked(handover=True)
        batch.handover, self._handover = self._handover, None
        return lambda: self._stop_both_robots(batch, '새 탐색 전 도크 복귀 정지')

    # 기능: 복귀 또는 순찰 정지를 확인한 새 신고의 첫 이동을 시작한다. 잠금 안에서 호출한다.
    # 입력: 구역 배정과 신고의 물품 종류. 출력: 잠금 밖에서 실행할 함수.
    def _start_handover_locked(
        self, assignments: dict[str, list[str]], item_type: str,
    ) -> Callable[[], None]:
        self.fc_stage = 'FC-04'  # 기록이 맞으면 _start_request_locked에서 FC-03으로 전환한다.
        self.status_message = '두 로봇이 구역을 나누어 탐색 중입니다.'  # 일반 탐색의 기본 문구다.
        followups = self._start_request_locked(assignments, item_type)
        if self.state == 'SEARCHING':  # 전송 실패 시에는 실패 화면이 이미 발행됐다.
            self._publish_ui_state_locked()
        return partial(self._run_followups, followups)  # Goal 수락 콜백은 잠금 밖에서 연결한다.

    # 기능: 현재 단계의 주행 Goal을 보내고 잠금을 푼 뒤 수락 콜백을 연결한다.
    # 입력: 로봇·미션·작업과 경로. 출력: 없음.
    def _send_route_goal(
        self, robot_id: str, goal_mission_id: str, task_type: int,
        waypoints: list[PoseStamped], zone_ids: list[str],
    ) -> None:
        with self._lock:
            register_response = self._send_route_goal_locked(
                robot_id, goal_mission_id, task_type, waypoints, zone_ids,
            )
        if register_response is not None:
            register_response()

    # 기능: 현재 미션과 단계에 맞으면 주행 Goal을 전송한다.
    # 입력: 로봇·미션·작업과 경로. 출력: 수락 콜백 연결 또는 실패 후 정지 요청 함수.
    # 주의: 잠금 안에서 요청만 전송한다. 반환한 함수는 잠금 밖에서 호출한다.
    def _send_route_goal_locked(
        self, robot_id: str, goal_mission_id: str, task_type: int,
        waypoints: list[PoseStamped], zone_ids: list[str],
    ) -> Callable[[], None] | None:
        patrol = task_type == ExecuteRoute.Goal.TASK_PATROL
        expected_state = {
            ExecuteRoute.Goal.TASK_PATROL: 'PATROL',
            ExecuteRoute.Goal.TASK_SEARCH: 'SEARCHING',
            ExecuteRoute.Goal.TASK_SPOT_VERIFY: 'SEARCHING',
            ExecuteRoute.Goal.TASK_GUIDE_PICKUP: 'ROLE_SWITCHING',
            ExecuteRoute.Goal.TASK_GUIDE_ESCORT: 'GUIDING_AND_GUARDING',
        }[task_type]
        if (
            goal_mission_id != self.mission_id
            or self.state != expected_state
            or self._stop_batch is not None
        ):
            return None
        if self._guide_request is not None:
            return None  # 늦은 NavControl이 다른 경로에 적용되는 것을 방지한다.
        if self.guide_tracking_enabled and task_type == ExecuteRoute.Goal.TASK_GUIDE_ESCORT:
            if not self._guide_ready_locked() or self._runtime_issues_locked():
                return self._pause_for_fault_locked(['GUIDE 출발 직전 추적 또는 건강 상태 변경'])
        cli = self.route_cli[robot_id]
        if not cli.server_is_ready():
            if patrol:
                return self._stop_patrol_locked(f'{robot_id} 순찰 액션 서버 미준비')
            return self._end_route_locked(
                'ROUTE_FAILED', f'{robot_id} ExecuteRoute 액션 서버 미준비. 종료를 눌러 주세요.',
            )

        # 현재 미션의 경로 메시지를 구성한다.
        goal = ExecuteRoute.Goal()
        goal.mission_id = goal_mission_id
        goal.task_type = task_type
        goal.waypoints = waypoints
        goal.zone_ids = zone_ids
        token = object()  # 미션과 작업 종류가 같아도 경로마다 새 값을 쓴다.
        self.recovery.goal_handles.pop(robot_id, None)  # 이전 경로의 Goal은 더 취소하지 않는다.
        self._route_tokens[robot_id] = token
        self.robot_route_done[robot_id] = False
        try:
            if patrol or task_type == ExecuteRoute.Goal.TASK_SEARCH:
                self._search_zones[robot_id] = ''  # 새 탐색은 첫 피드백을 기다린다.
                future = cli.send_goal_async(
                    goal,
                    feedback_callback=lambda msg: self._on_search_feedback(
                        robot_id, goal_mission_id, token, msg.feedback.current_zone_id,
                    ),
                )
            else:
                future = cli.send_goal_async(goal)  # 안내 경로의 피드백은 구역 판정에 쓰지 않는다.
        except Exception as exc:  # noqa: BLE001
            if patrol:
                return self._stop_patrol_locked(f'{robot_id} 순찰 Goal 전송 실패: {exc}')
            return self._end_route_locked(
                'ROUTE_FAILED', f'{robot_id} ExecuteRoute 전송 실패: {exc}. 종료를 눌러 주세요.',
            )
        # 응답이 유실돼도 종료용 STOP 재시도를 계속 막지 않도록 대기 기한을 둔다.
        self._pending_goals[token] = time.monotonic() + self.stop_response_timeout_sec

        # 완료된 Future는 콜백을 즉시 실행할 수 있으므로 잠금 해제 후에 연결한다.
        def register_response() -> None:
            future.add_done_callback(
                lambda f: self._on_goal_response(robot_id, goal_mission_id, task_type, token, f)
            )

        return register_response

    # 기능: 응답이 여전히 해당 로봇의 현재 미션 및 경로에 속하는지 확인한다.
    def _is_current_route_locked(self, robot_id: str, mission_id: str, token: object) -> bool:
        return mission_id == self.mission_id and token is self._route_tokens[robot_id]

    # 기능: 진행 중인 탐색 경로의 최근 구역을 저장한다.
    # 입력: 로봇·미션·경로 식별자와 피드백 구역. 출력: 없음.
    def _on_search_feedback(self, robot_id: str, mission_id: str, token: object, zone_id: str) -> None:
        with self._lock:
            if (
                self._is_current_route_locked(robot_id, mission_id, token)
                and not self.robot_route_done[robot_id]
            ):
                self._search_zones[robot_id] = zone_id  # 유효한 등록 구역인지는 판정할 때 확인한다.

    # 기능: 이전 Goal이 뒤늦게 수락되면 취소하고 현재 Goal의 결과만 구독한다.
    def _on_goal_response(self, robot_id: str, goal_mission_id: str, task_type: int, token, fut) -> None:
        response_error = ''  # 수락 거절과 응답 오류를 구별한다.
        try:
            goal_handle = fut.result()
        except Exception as exc:  # noqa: BLE001
            response_error = f'{robot_id} Goal 수락 응답 오류 ({exc})'
            self.get_logger().error(f'[관제] {response_error}')
            goal_handle = None
        accepted = goal_handle is not None and goal_handle.accepted
        with self._lock:
            self._pending_goals.pop(token, None)  # 종료용 STOP에서 이미 정리됐을 수 있다.
            if not self._is_current_route_locked(robot_id, goal_mission_id, token):
                patrol = task_type == ExecuteRoute.Goal.TASK_PATROL  # 순찰 Goal의 미션 ID는 비어 있다.
                # 같은 미션의 늦은 수락과 수락 여부를 모르는 응답 오류는 새 STOP 확인이 필요하다.
                if self._stop_batch is not None and (patrol or goal_mission_id == self.mission_id):
                    if response_error:
                        self._stop_batch.goal_overlap_error = response_error
                    elif accepted and self._stop_batch.patrol and patrol:
                        self._stop_batch.patrol_late_accept = True  # 수락 뒤에 새 STOP을 보내야 한다.
                    elif accepted:
                        self._stop_batch.goal_overlap_error = '이전 경로의 수락 응답이 정지 확인과 겹쳤습니다.'
                if accepted:
                    if self.state == 'PAUSED_FAULT' and (patrol or goal_mission_id == self.mission_id):
                        self.recovery.stop_confirmed = False  # STOP 뒤의 수락은 다시 정지를 확인한다.
                    try:
                        goal_handle.cancel_goal_async()
                    except Exception as exc:  # noqa: BLE001
                        self.get_logger().error(f'[관제] {robot_id} 이전 Goal 취소 요청 실패: {exc}')
                return
            if not accepted:
                reason = response_error or f'{robot_id} ExecuteRoute Goal 거절'
                stop = (
                    self._stop_patrol_locked(reason) if task_type == ExecuteRoute.Goal.TASK_PATROL
                    else self._end_route_locked('ROUTE_FAILED', f'{reason}. 종료를 눌러 주세요.')
                )
            else:
                self.recovery.goal_handles[robot_id] = goal_handle
        if not accepted:
            stop()  # 정지 응답 콜백은 잠금 밖에서 연결한다.
            return
        try:
            res_fut = goal_handle.get_result_async()
        except Exception as exc:  # noqa: BLE001
            # 결과 요청 자체가 실패해도 동일한 경로 실패 처리를 사용한다.
            self._fail_route(robot_id, goal_mission_id, token, f'결과 요청 실패: {exc}')
            return
        res_fut.add_done_callback(
            lambda f: self._on_route_result(robot_id, goal_mission_id, task_type, token, f)
        )

    # 기능: 현재 경로의 실패만 화면에 표시하고 두 로봇을 정지한다.
    # 입력: 로봇, 미션, 경로 식별자와 실패 사유. 출력: 없음.
    def _fail_route(self, robot_id: str, mission_id: str, token: object, reason: str) -> None:
        with self._lock:
            if not self._is_current_route_locked(robot_id, mission_id, token):
                return  # 후보 수락과 중단으로 무효화한 경로는 건드리지 않는다.
            stop = (
                self._stop_patrol_locked(f'{robot_id} {reason}') if self.state == 'PATROL'
                else self._end_route_locked('ROUTE_FAILED', f'{robot_id} {reason}. 종료를 눌러 주세요.')
            )
        stop()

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
        if target_zone_id not in zones:
            return  # 구역을 판정하지 못한 후보는 수락 단계에서 사유를 표시한다.
        safe_pose = make_pose_stamped(
            zones[target_zone_id]['safe_arrival_pose'],
            frame_id=self.map_frame,
            stamp=self.get_clock().now().to_msg(),
        )
        self._send_route_goal(
            guide_robot,
            mission_id,
            ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
            [safe_pose],
            [target_zone_id],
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
            action = self._evaluate_faults_locked()
        if action is not None:
            action()

    # 기능: 각 로봇의 비전 상태(1Hz)를 받아 READY 조건을 갱신한다.
    # 입력: robot_id, PerceptionStatus 메시지. 출력: 없음.
    def _on_perception_status(self, robot_id: str, msg: PerceptionStatus) -> None:
        with self._lock:
            self.last_perc_time[robot_id] = time.monotonic()  # 오류 메시지도 받은 시각을 갱신한다.
            self.perception_error_code[robot_id] = msg.error_code  # 빈 코드가 오면 이전 오류를 해제한다.
            if self.state == 'PAUSED_FAULT':  # 이번 메시지로 중단되는 경우는 다음 상태부터 본다.
                self._adjust_paused_vision_locked(robot_id, msg)
            self._check_ready_locked()
            action = self._evaluate_faults_locked()
        if action is not None:
            action()

    # 기능: 선택 기능인 모니터링 노드의 준비 상태와 중대 장애(SystemHealth)를 기록한다.
    # 입력: SystemHealth 메시지. 출력: 없음.
    # 주의: TRANSIENT_LOCAL 캐시에 남은 오래된 과거 메시지는 header.stamp 기준으로 무시한다.
    #       같은 대상에 이미 적용한 것보다 먼저 발행된 메시지도 무시해 늦게 온 OK가 CRITICAL을 풀지 못하게 한다.
    def _on_system_health(self, msg: SystemHealth) -> None:
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp_ns > 0 and hasattr(self, 'get_clock'):
            now_ns = self.get_clock().now().nanoseconds
            timeout_ns = int(float(getattr(self, 'health_timeout_sec', 6.0)) * 1_000_000_000)
            if now_ns > 0 and (now_ns - stamp_ns) > timeout_ns:
                return
        action = None
        with self._lock:
            if not self._accept_health_order_locked(msg, stamp_ns):
                return
            self.last_health_time = time.monotonic()
            if msg.robot_id == '':
                self.monitor_ready = bool(msg.is_ready)
                self._check_ready_locked()
            if self.use_health_monitor:
                # message 문구는 보지 않는다. UNKNOWN은 이전 판단을 유지한다.
                if msg.severity == SystemHealth.SEVERITY_CRITICAL:
                    self.health_faults[msg.robot_id] = msg.error_code
                elif msg.severity in (SystemHealth.SEVERITY_OK, SystemHealth.SEVERITY_WARN):
                    self.health_faults.pop(msg.robot_id, None)
                action = self._evaluate_faults_locked()
        if action is not None:
            action()

    # 기능: 같은 대상의 SystemHealth가 발행 순서대로 왔는지 확인하고 적용한 시각을 기록한다.
    # 입력: SystemHealth 메시지와 그 발행 시각(ns, 없으면 0). 출력: 적용해도 되면 True.
    # 주의: 잠금 안에서 호출한다. 순서를 알 수 없으면 CRITICAL만 받아 안전한 쪽으로 판단한다.
    #       시각 없는 CRITICAL은 받은 시각을 따로 기억한다. 그 뒤에 발행된 OK·WARN만 이 기록을 지우며,
    #       먼저 발행된 메시지와 시각 없는 메시지는 몇 번이 와도 장애를 풀지 못한다.
    #       시각을 전혀 쓰지 않는 발행자의 정상은 장애를 남긴 채 '재확인 필요'로만 표시한다.
    def _accept_health_order_locked(self, msg: SystemHealth, stamp_ns: int) -> bool:
        critical = msg.severity == SystemHealth.SEVERITY_CRITICAL
        normal = msg.severity in (SystemHealth.SEVERITY_OK, SystemHealth.SEVERITY_WARN)
        stamps = self.__dict__.setdefault('_health_stamps', {})  # __init__을 거치지 않는 시험 객체도 쓴다.
        unstamped = self.__dict__.setdefault('_health_unstamped', {})
        reconfirm = self.__dict__.setdefault('_health_reconfirm', set())
        if critical:
            reconfirm.discard(msg.robot_id)  # 새 장애이므로 앞선 정상은 근거가 아니다.
        if stamp_ns <= 0 and critical:
            # 발행 시각을 모르므로 받은 시각까지의 정상은 모두 믿지 않는다.
            unstamped[msg.robot_id] = self.get_clock().now().nanoseconds if hasattr(self, 'get_clock') else 0
            return True
        received_ns = unstamped.get(msg.robot_id)
        if received_ns is not None and stamp_ns <= 0:
            if msg.robot_id not in stamps:  # 시각을 쓰지 않는 발행자다.
                self.last_health_time = time.monotonic()  # 장애는 못 풀지만 모니터가 살아 있다는 근거는 된다.
                if normal:
                    reconfirm.add(msg.robot_id)
            return False  # 순서를 알 수 없다.
        if received_ns is not None and not critical:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns < received_ns:  # 시계가 뒤로 바뀌었으면 지금부터 다시 세어 영원히 막히지 않게 한다.
                unstamped[msg.robot_id] = received_ns = now_ns
            if stamp_ns <= received_ns:
                return False  # 장애보다 먼저 발행됐다.
        last_ns, last_critical = stamps.get(msg.robot_id, (0, False))
        if stamp_ns <= 0:  # 시각이 없는 메시지는 순서를 비교할 수 없다.
            return critical or last_ns == 0
        if last_ns > 0 and hasattr(self, 'get_clock'):
            ahead_ns = last_ns - self.get_clock().now().nanoseconds
            if ahead_ns > int(float(getattr(self, 'health_timeout_sec', 6.0)) * 1_000_000_000):
                last_ns = 0  # 시계가 뒤로 바뀌어 기준이 먼 미래가 됐으므로 새로 시작한다.
        if stamp_ns < last_ns or (stamp_ns == last_ns and last_critical and not critical):
            return False  # 늦게 온 과거 메시지이거나, 같은 시각이면 CRITICAL을 우선한다.
        stamps[msg.robot_id] = (stamp_ns, critical)
        if normal:  # 장애 이후의 새 정상 관측이다. UNKNOWN은 정상이 아니다.
            unstamped.pop(msg.robot_id, None)
            reconfirm.discard(msg.robot_id)
        return True

    # 기능: 탐색 중 후보(DetectionEvent)를 수신하면 DB에 관측을 저장하고 두 로봇을 일시 정지시킨다.
    # 입력: robot_id, DetectionEvent 메시지. 출력: 없음.
    # 주의: 단일 Lock으로 동시 후보 수신을 1건만 수락해 UI 팝업 충돌을 막는다.
    def _on_detection(self, robot_id: str, msg: DetectionEvent) -> None:
        with self._lock:
            if self.state == 'PATROL':
                if msg.mode == SetPerceptionMode.Request.MODE_PATROL:
                    self._record_patrol_detection_locked(robot_id, msg)
                return
            # 활성 탐색 중이고 아직 확인 대기 중인 후보가 없을 때만 현재 미션의 후보를 수락한다.
            # 거절 뒤 재개 확인 중에는 이미 재개해 탐색하는 로봇의 후보도 놓치지 않는다.
            hold = self.recovery.holds.get(robot_id)
            searching = self.state == 'SEARCHING' or (
                self.state == 'WAITING_USER_CONFIRM' and self.recovery.resuming
                and hold is not None and hold.resumed
            )
            if not searching or self.pending_candidate is not None:
                # 재개 확인 중에는 수락하지 않는다. 경로를 마친 로봇은 다시 보낼 기회가 없어 첫 후보만 보관한다.
                if (
                    self.state == 'WAITING_USER_CONFIRM' and self.recovery.resuming
                    and self.recovery.late_detection is None
                    and msg.mission_id == self.mission_id
                    and msg.mode == SetPerceptionMode.Request.MODE_ACTIVE_SEARCH
                    and self.robot_assigned_zones[robot_id] and self.robot_route_done[robot_id]
                ):
                    self.recovery.late_detection = (robot_id, msg)
                return
            if msg.mission_id != self.mission_id:
                return
            if msg.mode == SetPerceptionMode.Request.MODE_PATROL:
                return  # 늦게 온 순찰 관측은 신고 후보가 될 수 없다.
            # 재확인 중에는 재확인 로봇의 재확인 탐지만, 그 밖에는 재확인이 아닌 탐지만 받는다.
            verifying = msg.mode == SetPerceptionMode.Request.MODE_SPOT_VERIFY
            if verifying != (self._spot is not None) or (verifying and robot_id != self._spot.robot):
                return

            # 메시지의 좌표계가 지도일 때만 물품 좌표를 구역 범위와 비교한다.
            map_xy = (
                (msg.object_pose.x, msg.object_pose.y)
                if msg.header.frame_id == self.map_frame else None
            )
            # 이미 거절한 후보 반경(0.6m) 안에 뒤늦게 도착한 중복 DetectionEvent 레이스를 차단한다.
            # 현장 재확인에서 거절한 좌표는 제외한다. 그때의 늦은 중복은 위의 mode 검사가 이미 버리며,
            # 일반 탐색의 반경 억제는 rejected_points를 전달받는 비전이 맡는다.
            spot_points = getattr(self, 'spot_rejected_points', ())
            if map_xy is not None and any(
                math.hypot(map_xy[0] - pt.x, map_xy[1] - pt.y) <= 0.6
                for pt in getattr(self, 'rejected_points', ())
                if not any(pt is spot_pt for spot_pt in spot_points)
            ):
                return
            msg.zone_id = resolve_detection_zone(
                msg.zone_id, map_xy, self._search_zones[robot_id],
                self.zones_config['zones'], self._detection_areas,
            )  # 판정값을 후보에 보관해 관측 저장과 안내에 함께 쓴다.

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
            # 재검출 기록은 원본과 따로 저장될 수 있다. 수락 때 _spot이 지워지므로 여기서 보관한다.
            if verifying:
                self.spot_source_id = self._spot.record['observation_id']

            # 후보 확인 대기 상태로 전환하고 UI에 즉시 팝업 정보를 발행한다.
            self.state = 'WAITING_USER_CONFIRM'
            self.fc_stage = 'FC-06'
            self.pending_candidate = msg
            # 이전 후보의 정지·재개 확인을 버리고, 아래에서 보낼 PAUSE의 응답을 기다린다.
            # 기한은 주행의 최대 정지 대기 12초보다 긴 기존 정지 응답 제한 시간을 쓴다.
            # 답을 기다리는 RESUME이 있는 로봇은 그 응답 뒤에 PAUSE를 보낸다. 함께 보내면 도착 순서가
            # 바뀌어 관제는 정지로 알지만 로봇은 주행할 수 있다. RESUME의 원래 기한은 늘리지 않는다.
            resuming = {
                robot: hold for robot, hold in self.recovery.holds.items()
                if hold.command == NavControl.Request.CMD_RESUME and hold.future is not None
                and self._route_tokens[robot] is hold.token
            }
            for robot in resuming:
                del self.recovery.holds[robot]  # 아래 정리에서 응답 대기를 취소하지 않게 한다.
            self._clear_holds_locked()
            deadline = time.monotonic() + self.stop_response_timeout_sec
            holds = {
                robot: resuming.get(robot) or CandidateHold(
                    self._route_tokens[robot], deadline, NavControl.Request.CMD_PAUSE,
                ) for robot in ROBOTS
            }
            self.recovery.holds = dict(holds)
            self.status_message = f'{robot_id}가 후보({label})를 발견했습니다. 사진을 확인해 주세요.'
            if not msg.zone_id:
                self.status_message += ' 물품 구역을 확인할 수 없어 안내할 수 없습니다.'
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
            self._publish_ui_state_locked()

        # 일시 정지는 현재 미션이 계속 후보 확인 대기 중일 때만 보낸다.
        for robot in ROBOTS:
            if robot not in resuming:
                self._call_nav_control(
                    robot, NavControl.Request.CMD_PAUSE, '후보 확인 대기 일시 정지', hold=holds[robot],
                )
        if resuming:
            self._run_holds()  # 그사이 도착한 재개 응답이 있으면 바로 정지를 보낸다.
        self.get_logger().info(
            f'[관제] 후보 수신({msg.candidate_id}, {robot_id}) -> 두 로봇 CMD_PAUSE 및 UI 팝업 발행'
        )

    # 기능: 지킴이(GUARD) 로봇의 물품 미확인 알림(GuardAlert)을 UI 상태로 반영한다.
    # 입력: robot_id, GuardAlert 메시지. 출력: 없음.
    def _on_guard_alert(self, robot_id: str, msg: GuardAlert) -> None:
        with self._lock:
            # 지킴이는 정지 응답을 기다리는 동안에도 관찰하므로 이때 들어온 알림도 반영한다.
            if self.state not in ('ROLE_SWITCHING', 'GUIDING_AND_GUARDING'):
                return
            if msg.mission_id != self.mission_id or robot_id != self.guard_robot:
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

    # 기능: ExecuteRoute 결과로 탐색 종료와 픽업·안내 상태를 결정한다.
    # 입력: robot_id, goal_mission_id, task_type, get_result_async Future. 출력: 없음.
    # 주의: 미션과 경로 식별자가 모두 일치해야 상태를 바꾼다.
    def _on_route_result(self, robot_id: str, goal_mission_id: str, task_type: int, token, fut) -> None:
        try:
            wrapped = fut.result()
            result: ExecuteRoute.Result = wrapped.result
        except Exception as exc:  # noqa: BLE001
            self._fail_route(robot_id, goal_mission_id, token, f'경로 결과 수신 실패: {exc}')
            return

        if task_type == ExecuteRoute.Goal.TASK_PATROL:
            self._on_patrol_result(robot_id, token, wrapped)
            return

        stop = None
        start_escort_args: tuple[str, str, str] | None = None

        with self._lock:
            # 이미 끝났거나 다른 미션의 결과라면 무시한다.
            if not self._is_current_route_locked(robot_id, goal_mission_id, token):
                return
            # 현재 경로만 판정한다. 정지로 무효화한 이전 경로의 결과는 위에서 걸러진다.
            completed = (
                result.status == ExecuteRoute.Result.STATUS_COMPLETED
                and wrapped.status == GoalStatus.STATUS_SUCCEEDED  # 중단된 액션의 기본 Result 값도 0이다.
                and not result.unverified_zones
            )
            if task_type == ExecuteRoute.Goal.TASK_SEARCH:
                # 완료 코드만 믿지 않고 배정 구역이 모두 확인 목록에 있는지 본다.
                self.verified_zones, self.unverified_zones, all_verified = apply_route_zones(
                    self.verified_zones, self.unverified_zones,
                    self.robot_assigned_zones[robot_id],
                    [*self.verified_zones, *result.verified_zones],  # 장애 전 확인분을 포함한다.
                    result.unverified_zones,
                )
                completed = completed and all_verified
            if completed:
                self.robot_route_done[robot_id] = True
            if completed and task_type == ExecuteRoute.Goal.TASK_SPOT_VERIFY:
                # 도착했으므로 남은 마감 시간을 관찰 시간 이하로 줄인다.
                if self._spot is not None:
                    self._spot.deadline = min(
                        self._spot.deadline, time.monotonic() + self.spot_verify_observe_sec,
                    )
            elif not completed:
                reason = {
                    ExecuteRoute.Result.STATUS_BLOCKED: '경로가 막혔습니다',
                    ExecuteRoute.Result.STATUS_FAILED: '주행에 실패했습니다',
                    ExecuteRoute.Result.STATUS_CANCELED: '현재 경로가 취소됐습니다',
                }.get(result.status, '확인하지 못한 경로가 있습니다')
                if (
                    result.status == ExecuteRoute.Result.STATUS_COMPLETED
                    and wrapped.status != GoalStatus.STATUS_SUCCEEDED
                ):
                    # 결과 필드가 정상 완료여도 액션 자체가 실패했다면 그 사유를 표시한다.
                    reason = f'주행 액션이 정상 종료되지 않았습니다 (액션 상태 {wrapped.status})'
                # 탐색의 미확인 구역은 종료 처리에서 미션 전체 기준으로 붙인다.
                if result.unverified_zones and task_type != ExecuteRoute.Goal.TASK_SEARCH:
                    reason += ' (미확인 구역: ' + ', '.join(result.unverified_zones) + ')'
                if result.message:
                    reason += f' ({result.message})'
                stop = self._end_route_locked(
                    'ROUTE_FAILED', f'{robot_id} {reason}. 종료를 눌러 주세요.',
                )

            # 후보 확인 중에도 완료 여부는 보관하고 화면 전이는 보류한다.
            elif task_type == ExecuteRoute.Goal.TASK_SEARCH:
                stop = self._check_search_complete_locked()

            # 1) GUIDE 1차 픽업(대기 지점 도착) 완료 -> 출발 확인 대기 또는 즉시 안내 시작
            elif (
                task_type == ExecuteRoute.Goal.TASK_GUIDE_PICKUP
                and self.state == 'ROLE_SWITCHING'
                and robot_id == self.guide_robot
            ):
                if self.guide_tracking_enabled:
                    self._guide_tracking.reset()  # 픽업 중·이전 미션의 인증과 추적을 버린다.
                    self._guide_pickup_arrived_at = self.get_clock().now().nanoseconds / 1e9
                if self.require_departure_confirm or self.guide_tracking_enabled:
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
                and self.state == 'GUIDING_AND_GUARDING'
                and robot_id == self.guide_robot
            ):
                self._guide_tracking.reset()
                self.state = 'ARRIVED_HANDOFF'
                self.fc_stage = 'FC-07'
                # 대기로 돌아가기 전에 mission_result=RESULT_COMPLETED(1)을 반드시 발행한다.
                self.mission_result = MissionUiState.RESULT_COMPLETED
                self.guard_missing = False
                self.robot_roles = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
                self.status_message = '안내를 완료했습니다. 물품 확인 후 종료를 눌러 주세요.'
                self._publish_ui_state_locked()
                for robot in ROBOTS:
                    self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
                self.get_logger().info('[관제] 안내 완료 -> mission_result=1 발행 및 FINISH 대기')

        # Lock 밖에서 후속 비동기 명령을 보낸다.
        if stop is not None:
            stop()
        if start_escort_args is not None:
            self._start_escort_move(*start_escort_args)

    # -----------------------------------------------------------------
    # UI 서비스 서버 4종 (/ui/submit_request, confirm_candidate, confirm_departure, control_mission)
    # -----------------------------------------------------------------

    # 기능: 현재 순찰의 경로 결과를 판정하고 마지막 완료 또는 첫 실패를 처리한다.
    # 입력: 로봇, 경로 토큰, ROS 액션 결과. 실패 시 잠금 밖에서 안전 정지를 요청한다.
    def _on_patrol_result(self, robot_id: str, token: object, wrapped) -> None:
        stop = None
        with self._lock:
            if self.state != 'PATROL' or not self._is_current_route_locked(robot_id, '', token):
                return  # 신고 인계나 순찰 중단으로 무효화된 결과다.
            result = wrapped.result
            assigned = self._patrol.assignments[robot_id]
            if (
                wrapped.status != GoalStatus.STATUS_SUCCEEDED
                or result.status != ExecuteRoute.Result.STATUS_COMPLETED
                or result.unverified_zones or not set(assigned).issubset(result.verified_zones)
            ):
                stop = self._stop_patrol_locked(f'{robot_id} 순찰 경로 실패: {result.message}')
            else:
                self._route_tokens[robot_id] = None  # 같은 결과를 두 번 처리하지 않는다.
                self.recovery.goal_handles.pop(robot_id, None)
                self.robot_route_done[robot_id] = True
                self.robot_roles[robot_id] = MissionUiState.ROLE_IDLE
                if all(self.robot_route_done.values()):
                    self._clear_patrol_locked()
                    self.state, self.fc_stage = 'IDLE', 'FC-01'
                    self.status_message = '정기 순찰 완료. 탐색 요청을 기다립니다.'
                self._publish_ui_state_locked()
        if stop is not None:
            stop()

    # 기능: 분실물 신고를 받아 selected_zones 순서대로 두 로봇에 탐색 경로와 비전 모드를 내린다.
    # 입력: SubmitLostItem.Request. 출력: SubmitLostItem.Response.
    def _srv_submit(
        self,
        req: SubmitLostItem.Request,
        res: SubmitLostItem.Response,
    ) -> SubmitLostItem.Response:
        mission_id = ''

        with self._lock:
            if self._guide_request is not None:
                res.accepted = False
                res.message = '이전 안내 제어의 응답을 기다립니다.'
                return res
            # 이미 활성 미션이 진행 중이면 중복 접수를 막는다.
            if self.state not in ('BOOT', 'IDLE', 'PATROL'):
                res.accepted = False
                res.mission_id = self.mission_id
                res.message = f'이미 진행 중인 미션이 있습니다({self.state}).'
                return res

            # 이전 READY 이력과 별개로 신고를 접수하기 전에 두 로봇을 다시 확인한다.
            if self.require_ready_before_submit:
                issues = self._ready_server_issues()  # 즉시 조회만 하므로 잠금 안에서 수행한다.
                issues.extend(self._ready_signal_issues_locked())  # 서버 조회 후 최신성을 판정한다.
                if issues:
                    res.accepted = False  # 미션을 만들거나 탐색 명령을 보내기 전에 거절한다.
                    res.mission_id = ''
                    res.message = '로봇 준비 미완료: ' + ', '.join(issues)
                    return res
            # 준비 검사를 꺼도 이미 알고 있는 중대 장애 중에는 로봇을 출발시키지 않는다.
            elif faults := self._health_fault_issues_locked():
                res.accepted = False
                res.mission_id = ''
                res.message = '시스템 모니터 장애: ' + ', '.join(faults)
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

            patrol_handover = self.state == 'PATROL'
            patrol_stop = None
            if patrol_handover and self._stop_batch is None:
                patrol_stop = self._stop_patrol_locked('신고 접수로 순찰을 중단합니다')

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
            self.expansion_zones = remaining_zones(
                self.zones_config['zone_order'], self.selected_zones,
            )
            self.search_expanded = False
            self.verified_zones = []
            self.unverified_zones = list(self.zones_config['zone_order'])
            self.recovery = RecoveryState()  # 이전 미션의 복구 정보를 지운다.
            self._search_zones = dict.fromkeys(ROBOTS, '')  # 이전 미션의 피드백을 지운다.
            self.rejected_points = []
            self.spot_rejected_points = []  # 현장 재확인에서 거절한 좌표다.
            self.pending_candidate = None
            self.current_observation_id = None
            self.spot_source_id = None
            self.accepted_zone_id = ''
            self.guard_robot = ''
            self.guide_robot = ''
            self.guard_missing = False
            self.waiting_departure_confirm = False
            self.mission_result = MissionUiState.RESULT_NONE
            self.status_message = '두 로봇이 구역을 나누어 탐색 중입니다.'

            self._return_used = False  # 새 미션은 끝날 때 한 번 복귀할 수 있다.
            item_type = (req.item_type or '').strip()  # 빈 종류는 과거 기록을 조회하지 않는다.
            handover = patrol_handover or self._return_job is not None or self._stop_unconfirmed
            if patrol_handover:
                # 이미 순찰 실패 정지가 진행 중이면 동일한 배치에 신고를 연결한다.
                self._stop_batch.handover = (assignments, item_type)
                self.fc_stage = 'FC-02'  # 양쪽 정지를 확인할 때까지 순찰 종료 단계로 표시한다.
                self.status_message = '순찰 정지를 확인한 뒤 탐색을 시작합니다.'
                register_responses = [patrol_stop] if patrol_stop is not None else []
            elif handover:
                # 복귀 중이거나 정지를 모르면 STOP을 확인한 뒤에 탐색 Goal을 보낸다.
                self._handover = (assignments, item_type)
                self.status_message = '도크 복귀를 멈춘 뒤 탐색을 시작합니다.'
                job = self._return_job
                register_responses = (
                    [] if job is not None and job.awaiting_accept  # 수락 응답 뒤에 정지한다.
                    else [self._begin_handover_stop_locked()]
                )
            else:
                register_responses = self._start_request_locked(assignments, item_type)

            # 전송 중 실패했으면 종료 상태가 이미 발행됐다.
            if self.state == 'SEARCHING':
                self._publish_ui_state_locked()
            res.message = (
                '분실물 탐색을 시작했습니다.'
                if self.state == 'SEARCHING' and not handover
                else self.status_message
            )

        # 응답이 이미 도착했더라도 수락 콜백은 잠금 밖에서 실행되도록 연결한다.
        for register_response in register_responses:
            register_response()

        self.get_logger().info(
            f'[관제] 미션 접수({mission_id}, report={self.report_id}) -> 배정: '
            f'robot1={assignments["robot1"]}, robot2={assignments["robot2"]}'
        )
        res.accepted = True
        res.mission_id = mission_id
        return res

    # 기능: 후보 확인 팝업 응답(수락/거절)을 처리해 재개(RESUME) 또는 역할 전환(GUARD/GUIDE)을 수행한다.
    # 입력: ConfirmCandidate.Request. 출력: ConfirmCandidate.Response.
    def _srv_confirm_candidate(
        self,
        req: ConfirmCandidate.Request,
        res: ConfirmCandidate.Response,
    ) -> ConfirmCandidate.Response:
        resuming = False  # 일시 정지한 경로의 재개 확인을 시작했는지 나타낸다.
        mission_id = ''
        raw_query_ko = ''
        text_prompts: list[str] = []
        accept_action: StopBatch | None = None
        followup = None  # 후보 거절 시 남은 탐색이 없으면 확대하거나 STOP을 보낸다.
        expanded = False  # 거절 직후 확대 Goal을 보냈는지 응답 문구에 쓴다.
        resend: list[Callable[[], None]] = []  # 장애 정지로 취소된 탐색을 다시 보낸 콜백이다.
        spot_rejected = False  # 현장 재확인 후보를 거절했는지 응답 문구에 쓴다.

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
            if req.accept and not cand.zone_id:
                # 출발 확인 여부와 관계없이 목적지를 알 수 없는 후보는 픽업도 시작하지 않는다.
                res.processed = False
                res.message = '물품 구역을 확인할 수 없어 안내할 수 없습니다.'
                self.status_message = res.message
                self._publish_ui_state_locked()
                return res  # 후보를 유지하므로 거절하거나 미션을 중단할 수 있다.
            self.pending_candidate = None
            mission_id = self.mission_id
            raw_query_ko = self.raw_query_ko
            text_prompts = [raw_query_ko] if raw_query_ko else [self.request_item_type]

            if not req.accept:
                # 거절: 60cm 거절 좌표 목록에 추가하고, 관측 DB 기록은 남긴 채 연결만 해제한다.
                self.rejected_points.append(cand.object_pose)
                self.current_observation_id = None
                self.spot_source_id = None  # 거절한 후보의 원본 기록은 남긴다.
                self.state = 'SEARCHING'
                self.fc_stage = 'FC-05' if self.search_expanded else 'FC-04'
                self.status_message = '후보를 제외하고 남은 구역 탐색을 재개합니다.'
                spot_rejected = self._spot is not None
                if spot_rejected:  # 재확인 후보를 거절하면 재개하지 않고 일반 탐색한다.
                    # 비전에는 계속 전달하되, 관제의 늦은 중복 가드에서는 뺄 좌표로 표시한다.
                    self.spot_rejected_points = [
                        *getattr(self, 'spot_rejected_points', ()), cand.object_pose,
                    ]
                    followup = self._fallback_to_search_locked(
                        '후보를 제외하고 일반 탐색을 시작합니다.',
                    )
                else:
                    followup = self._check_search_complete_locked()
                expanded = followup is not None and self.state == 'SEARCHING'
                if followup is None and self.recovery.routes_stopped:
                    resend = self._resend_search_locked()  # 멈춘 경로가 없어 RESUME할 수 없다.
                    if self.state == 'SEARCHING':
                        self._publish_ui_state_locked()
                elif followup is None:  # 아직 진행 중인 로봇만 탐색을 재개한다.
                    # 재개를 확인할 때까지 탐색 중으로 표시하거나 비전을 켜지 않는다.
                    resuming = True
                    self.state, self.fc_stage = 'WAITING_USER_CONFIRM', 'FC-06'
                    self.status_message = '후보를 제외했습니다. 로봇의 정지와 재개를 확인하고 있습니다.'
                    self.recovery.resuming = True
                    deadline = time.monotonic() + self.stop_response_timeout_sec
                    self.recovery.holds = {  # 정지를 요청한 기록이 없는 로봇은 PAUSE부터 확인한다.
                        robot: self.recovery.holds.get(robot)
                        or CandidateHold(self._route_tokens[robot], deadline)
                        for robot in ROBOTS
                        if self.robot_assigned_zones[robot] and not self.robot_route_done[robot]
                    }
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
                self.status_message = '역할을 전환하기 전에 두 로봇의 정지를 확인하고 있습니다.'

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
                self.recovery.pickup = (guide_robot, mission_id, [pickup_pose], [wait_zone_id])
                self.recovery.guard_target = cand.object_pose
                accept_action = self._begin_stop_locked(pickup=self.recovery.pickup)
                # 중단 명령이 뒤따르면 MODE_IDLE이 이 모드 변경보다 뒤에 발행되도록 한다.
                self._call_set_perception_mode(
                    guard_robot, SetPerceptionMode.Request.MODE_GUARD,
                    mission_id=mission_id, raw_query_ko=raw_query_ko,
                    text_prompts=text_prompts, target_point=cand.object_pose,
                )
                self._call_set_perception_mode(guide_robot, SetPerceptionMode.Request.MODE_IDLE)
                self._publish_ui_state_locked()

        # 남은 경로가 없으면 재개 대신 확대 탐색 또는 종료 정지를 처리한다.
        if followup is not None:
            followup()
            res.processed = True
            res.message = (
                '후보를 거절했습니다. 일반 탐색으로 전환합니다.' if spot_rejected
                else '후보를 거절했습니다. 남은 구역으로 탐색을 확대합니다.' if expanded
                else '후보를 거절했습니다. 남은 탐색 경로가 없습니다.'
            )
            return res

        for action in resend:
            action()

        # Lock 밖에서 거절 재개 또는 수락 역할 전환 명령을 보낸다.
        if accept_action is None:
            if resuming:
                self._run_holds()  # 이미 정지를 확인한 로봇에는 바로 CMD_RESUME을 보낸다.
            self.get_logger().info(f'[관제] 후보 거절({req.candidate_id}) -> 탐색 재개 절차 시작')
            res.processed = True
            res.message = (
                '후보를 거절했습니다. 정지를 확인한 로봇부터 탐색을 재개합니다.' if resuming
                else '후보를 거절했습니다. 남은 탐색 경로를 다시 보냅니다.'
            )
            return res

        # 두 로봇 모두 정지를 확인한 뒤에만 픽업 경로를 보낸다.
        self._stop_both_robots(accept_action, 'GUARD/GUIDE 전환: 기존 탐색 정지')
        res.processed = True
        res.message = '후보를 수락했습니다. 두 로봇의 정지를 확인하고 있습니다.'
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
            if self.guide_tracking_enabled:
                if self._guide_tracking.authorized_at is None:
                    res.started = False
                    res.message = '이 미션의 키오스크 인증을 기다립니다.'
                    return res
                if not self._guide_ready_locked() or self._runtime_issues_locked():
                    res.started = False
                    res.message = '후방 영상에서 안내 이용객과 로봇 상태를 확인 중입니다.'
                    return res
                self._guide_tracking.subject = self._guide_tracking.sample.subject
            self.waiting_departure_confirm = False
            self.state = 'GUIDING_AND_GUARDING'
            self.fc_stage = 'FC-07'
            self.status_message = '안내 중입니다.'
            self._publish_ui_state_locked()
            escort_args = (self.guide_robot, self.mission_id, self.accepted_zone_id)

        # Lock 밖에서 GUIDE 2차 에스코트(TASK_GUIDE_ESCORT=4)를 전송한다.
        self._start_escort_move(*escort_args)
        with self._lock:
            # 전송 중 실패나 중단으로 안내 상태를 벗어났으면 성공으로 응답하지 않는다.
            if (
                req.mission_id != self.mission_id
                or self.state not in ('GUIDING_AND_GUARDING', 'ARRIVED_HANDOFF')
            ):
                res.started = False
                res.message = self.status_message
                return res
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
        batch_to_send = None
        actions: list[Callable[[], None]] = []  # 재개 때 잠금 밖에서 실행한다.
        stop_reason = (req.reason or '').strip()

        with self._lock:
            job = self._return_job
            # 미션이 이미 끝난 뒤의 복귀는 빈 ID나 끝난 미션 ID의 CMD_ABORT로 취소한다.
            cancel_return = None
            resend_stop = False  # 끝난 미션에 STOP만 다시 보내는 요청인지 나타낸다.
            if (
                req.command == ControlMission.Request.CMD_ABORT
                and self.state == 'PATROL' and not req.mission_id
            ):
                if self._stop_batch is None:
                    actions.append(self._stop_patrol_locked('정기 순찰을 중단합니다'))
                res.success = True
                res.message = self.status_message
                resend_stop = True  # 중복 중단은 이미 진행 중인 STOP을 그대로 쓴다.
            elif (
                req.command == ControlMission.Request.CMD_ABORT
                and job is not None
                and not self.mission_id
                and req.mission_id in ('', job.mission_id)
            ):
                cancel_return = self._end_return_locked('도크 복귀를 취소했습니다. 두 로봇을 정지합니다.')
                res.success = True
                res.message = '도크 복귀를 취소했습니다. 두 로봇의 정지를 확인하고 있습니다.'
            # 끝난 미션의 복귀 정지를 확인하지 못했으면 같은 명령으로 STOP을 다시 보낸다.
            elif (
                req.command == ControlMission.Request.CMD_ABORT
                and self._stop_unconfirmed
                and not self.mission_id
                and req.mission_id in ('', self._unconfirmed_mission_id)
            ):
                previous = self._stop_batch
                # 응답을 기다리는 STOP에 실패가 없으면 새로 보내지 않고 그대로 쓴다.
                if previous is None or any(previous.replies.values()):
                    batch_to_send = self._begin_stop_locked()
                    if previous is not None:
                        # 이전 Goal의 수락 문제는 유지하고 교체한 요청의 응답은 버린다.
                        batch_to_send.goal_overlap_error = previous.goal_overlap_error
                        for robot, future in previous.futures.items():
                            if robot not in previous.replies:
                                self.nav_ctrl_cli[robot].remove_pending_request(future)
                self._stop_batch.report_stopped = True
                self.status_message = '두 로봇의 정지를 다시 확인하고 있습니다.'
                self._publish_ui_state_locked()
                stop_reason = stop_reason or '이전 경로 정지 재확인'
                res.success = True
                res.message = self.status_message
                resend_stop = True
            # 활성 미션이 없거나 다른 미션 ID면 거절한다.
            elif not self.mission_id or req.mission_id != self.mission_id:
                res.success = False
                res.message = '활성 미션이 없거나 mission_id가 다릅니다.'
                return res

            # 1) CMD_ABORT(1): 두 로봇 즉시 정지 + 미해결 DB 기록 + mission_result=3 발행(FINISH 대기)
            if cancel_return is not None or resend_stop:
                pass  # 복귀 취소와 STOP 재전송은 위에서 처리했다. STOP은 잠금 밖에서 보낸다.
            elif req.command == ControlMission.Request.CMD_ABORT:
                if self.state in ('BOOT', 'IDLE', 'ABORTED'):
                    res.success = False
                    res.message = '현재 상태에서는 중단할 수 없습니다.'
                    return res
                # 이 미션의 자동 복귀를 중단한 경우에만 다시 시작하지 않는다.
                # 새 신고가 기다리던 이전 미션의 복귀라면 새 미션은 종료 뒤 복귀한다.
                if self._return_job is not None and self._return_job.mission_id == self.mission_id:
                    self._return_used = True
                self._return_job = None  # 중단하면 진행 중인 복귀를 이어 가지 않는다.
                self._handover = None  # 수락 응답을 기다리던 새 탐색도 시작하지 않는다.
                not_found = self.state == 'NOT_FOUND'
                batch_to_send = self._abort_mission_locked()
                stop_reason = stop_reason or '미션 중단(CMD_ABORT)'
                res.success = True
                res.message = (
                    '두 로봇의 정지를 다시 확인하고 있습니다.' if not_found
                    else '미션을 중단했습니다. 두 로봇의 정지를 확인하고 있습니다.'
                )

            # 2) CMD_FINISH(2): 진행 중인 중단 정지를 공유하거나 새 정지 요청을 보낸다.
            elif req.command == ControlMission.Request.CMD_FINISH:
                if self.state not in (
                    'ARRIVED_HANDOFF', 'ABORTED', 'ROUTE_FAILED', 'NOT_FOUND', 'PAUSED_FAULT',
                ):
                    res.success = False
                    res.message = '종료할 수 있는 상태가 아닙니다.'
                    return res
                if self.state == 'PAUSED_FAULT':  # 장애 정지의 종료는 중단 기록을 남긴 뒤 진행한다.
                    self.recovery.hide_result = True  # 아래 발행부터 화면에 결과를 내지 않는다.
                    batch_to_send = self._abort_mission_locked()
                if self._return_job is not None:
                    # 복귀 중인 실패 미션은 바로 닫고 복귀는 계속한다.
                    self._reset_to_idle_locked()
                    self._set_return_status_locked('도크 앞으로 복귀 중입니다.')
                    res.success = True
                    res.message = '미션을 종료했습니다. 도크 앞 복귀는 계속합니다.'
                    return res
                self._finish_requested = True
                if self._stop_batch is None:
                    batch_to_send = self._begin_stop_locked()
                    for robot in ROBOTS:
                        self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
                self.status_message = (
                    self.end_reason  # 이전 정지 실패 문구 없이 최초 종료 사유를 다시 표시한다.
                    if self.state in ('ROUTE_FAILED', 'NOT_FOUND')
                    else '미션 종료를 위해 두 로봇의 정지를 확인하고 있습니다.'
                )
                self._publish_ui_state_locked()
                stop_reason = stop_reason or f'미션 종료({self.mission_id})'
                res.success = True
                res.message = '종료 요청을 접수했습니다. 두 로봇의 정지를 확인하고 있습니다.'

            # 3) CMD_RESUME(0): 장애 일시 정지를 확인된 정지와 안정된 신호에서만 푼다.
            elif req.command == ControlMission.Request.CMD_RESUME:
                actions = self._resume_from_fault_locked(res)

            else:
                res.success = False
                res.message = '현재 상태에서 사용할 수 없는 제어 명령입니다.'
                return res

        # 응답은 서비스 처리 스레드에서 기다리지 않는다.
        if cancel_return is not None:
            cancel_return()
        if batch_to_send is not None:
            self._stop_both_robots(batch_to_send, stop_reason)
        for action in actions:
            action()
        return res

    # 기능: 미션을 중단 상태로 바꿔 미해결 기록을 남기고 두 로봇의 정지를 준비한다.
    # 입력: 없음(잠금 안에서 호출). 출력: 새로 보낼 정지 요청, 진행 중인 요청을 함께 쓰면 None.
    def _abort_mission_locked(self) -> StopBatch | None:
        self._guide_tracking.reset()  # 지연된 응답의 전송 차단은 별도 Future에 유지한다.
        self._guide_pickup_arrived_at = None
        # 미발견은 이미 저장했으므로 결과와 DB 기록을 바꾸지 않고 STOP만 다시 보낸다.
        if self.state == 'NOT_FOUND':
            self.status_message = self.end_reason  # 이전 정지 실패 문구를 지운다.
        else:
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
                    f'[관제] PatrolStore.add_unresolved 완료 '
                    f'(mission_id={self.mission_id}, reason=ABORTED)'
                )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'[관제] PatrolStore.add_unresolved 실패: {exc}')

            self.spot_source_id = None  # 중단하면 원본 기록은 남긴다.
            self._spot = None  # 장애 중 중단은 진행 중인 정지를 함께 써서 여기서 지워야 한다.
            self.state = 'ABORTED'
            self.fc_stage = 'FC-09'
            # 대기로 돌아가기 전에 mission_result=RESULT_ABORTED(3)을 반드시 발행한다.
            self.mission_result = MissionUiState.RESULT_ABORTED
            self.pending_candidate = None
            self.waiting_departure_confirm = False
            self.guard_missing = False
            self.robot_roles = {robot: MissionUiState.ROLE_IDLE for robot in ROBOTS}
            self.status_message = '미션을 중단했습니다. 두 로봇의 정지를 확인하고 있습니다.'
        batch = None
        previous_batch = self._stop_batch
        # 실패한 로봇도 즉시 다시 정지시키고 이미 접수된 종료 요청은 유지한다.
        if previous_batch is None or any(previous_batch.replies.values()):
            batch = self._begin_stop_locked()
            if previous_batch is not None:
                # 이전 경로의 수락 문제는 STOP 요청을 교체해도 유지한다.
                batch.goal_overlap_error = previous_batch.goal_overlap_error
                # 교체된 요청은 더 이상 관제의 정지 확인에 쓰지 않는다.
                for robot, future in previous_batch.futures.items():
                    if robot not in previous_batch.replies:
                        self.nav_ctrl_cli[robot].remove_pending_request(future)
        for robot in ROBOTS:
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        self._publish_ui_state_locked()
        return batch

    # 기능: 두 로봇이 정지한 뒤 정상 인계의 관측을 정리하고 신규 신고를 허용하며 복귀를 시작한다.
    # 출력: 복귀를 시작하면 잠금 밖에서 실행할 함수. 관제 잠금 안에서 호출한다.
    def _finish_mission_locked(self) -> Callable[[], None] | None:
        if self.state == 'ARRIVED_HANDOFF':
            # 인계한 물품의 이번 관측과 재확인 원본을 지운다. 두 ID가 같으면 한 번만 지운다.
            for obs_id in dict.fromkeys((self.current_observation_id, self.spot_source_id)):
                if not obs_id:
                    continue
                try:  # 한 건의 삭제 실패가 다른 건의 삭제를 막지 않게 한다.
                    removed = self.store.remove_observation(obs_id)
                    self.get_logger().info(
                        f'[관제] PatrolStore.remove_observation 완료 '
                        f'(obs_id={obs_id}, removed={removed})'
                    )
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error(
                        f'[관제] PatrolStore.remove_observation 실패(obs_id={obs_id}): {exc}'
                    )
        mission_id = self.mission_id  # 초기화 전에 복귀 Goal에 쓸 미션 ID를 보관한다.
        robots = ROBOTS
        # 정상 인계 후에만 역할 순서를 적용한다. 상태 초기화 뒤에는 역할을 읽을 수 없다.
        if self.state == 'ARRIVED_HANDOFF' and {self.guide_robot, self.guard_robot} == set(ROBOTS):
            robots = (self.guide_robot, self.guard_robot)
        self._reset_to_idle_locked()
        self._publish_ui_state_locked()
        return None if self._return_used else self._start_return_locked(mission_id, robots=robots)

    # 기능: 활성 미션 변수를 모두 비우고 대기(IDLE) 상태로 되돌린다(self._lock 안에서 호출).
    # 입력: 없음. 출력: 없음.
    def _reset_to_idle_locked(self) -> None:
        self._guide_tracking.reset()
        self._guide_pickup_arrived_at = None
        self.state = 'IDLE'
        self.fc_stage = 'FC-01'
        self.mission_id = ''
        self.recovery = RecoveryState()
        self.report_id = ''
        self.request_item_type = ''
        self.request_color = ''
        self.request_features = ''
        self.raw_query_ko = ''
        self.selected_zones = []
        self.robot_assigned_zones = {robot: [] for robot in ROBOTS}
        self._search_zones = dict.fromkeys(ROBOTS, '')  # 끝난 미션의 피드백을 지운다.
        self.robot_route_done = {robot: True for robot in ROBOTS}
        self.expansion_zones = []
        self.search_expanded = False
        self.verified_zones = []
        self.unverified_zones = []
        self.rejected_points = []
        self.spot_rejected_points = []  # 현장 재확인에서 거절한 좌표다.
        self.pending_candidate = None
        self.current_observation_id = None
        self.spot_source_id = None
        self.accepted_zone_id = ''
        self.guard_robot = ''
        self.guide_robot = ''
        self.guard_missing = False
        self.waiting_departure_confirm = False
        self.mission_result = MissionUiState.RESULT_NONE
        self.end_reason = ''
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
