"""Nav2·AMCL에 직접 연결되는 멀티 로봇 바닥 커버리지 탐색 노드.

흐름: 첫 지도로 격자 생성 → 관측 누적(10 Hz) → 목표 배정 → 액션 결과 처리 → 지도·상태 발행.
로봇 PC는 `robot_nav_stack.launch.py`만 실행, 표준 메시지만 사용(`trace_interfaces` 미사용).
"""
from collections import deque  # 양끝 삽입·삭제 O(1) 큐
from dataclasses import dataclass  # 필드 선언으로 __init__ 자동 생성
from functools import partial  # 앞쪽 인자를 미리 고정한 함수 생성
import json  # 명령·상태를 String에 담는 형식
import math  # 직선거리·유한값 검사
import os  # 상대 경로 조합
from pathlib import Path  # 파일 확인·상위 폴더 순회
import threading  # 콜백 간 공유 상태 잠금
import time  # monotonic: 역행 없는 경과 시간 측정
from typing import Dict, List, Optional, Tuple  # 타입 힌트

from action_msgs.msg import GoalStatus  # 액션 종료 상태 상수
from ament_index_python.packages import get_package_share_directory  # 패키지 share 경로
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped  # 점·자세·공분산
from nav2_msgs.action import NavigateToPose  # 지정 자세 이동 액션
from nav_msgs.msg import OccupancyGrid, Odometry  # 점유 격자·주행 거리계
from rcl_interfaces.msg import ParameterDescriptor  # 파라미터 타입 규칙
import rclpy  # ROS 2 파이썬 클라이언트
from rclpy.action import ActionClient  # 비동기 액션 요청 객체
from rclpy.callback_groups import ReentrantCallbackGroup  # 콜백 동시 실행 허용
from rclpy.executors import MultiThreadedExecutor  # 스레드 풀 콜백 실행기
from rclpy.node import Node  # 노드 기반 클래스
# QoS: 통신 품질 설정, 송수신 측 비호환 시 수신 불가
from rclpy.qos import (
    DurabilityPolicy,  # 늦은 구독자용 과거 값 보관 여부
    HistoryPolicy,  # 큐 보관 방식
    QoSProfile,  # QoS 정책 묶음
    ReliabilityPolicy,  # 유실 시 재전송 여부
    qos_profile_sensor_data,  # 센서용: BEST_EFFORT, depth 5
)
from rclpy.time import Time  # ROS 시각
from std_msgs.msg import String  # 문자열 메시지
from tf2_msgs.msg import TFMessage  # 좌표 변환 목록
import tf2_ros  # 좌표 변환의 시간순 저장·합성
from tf_transformations import euler_from_quaternion, quaternion_from_euler  # 쿼터니언↔오일러
import yaml  # 구역 파일 해석

from trace_navigation.coverage_grid import CoverageGrid  # 격자 누적·시점 선택 (통신 무관)

# 실물 AMCL의 약 +1 s 미래 stamp, PC 간 시계 차 허용 하한
MIN_TF_AGE_SEC = -2.0  # 미래 스탬프 허용 하한(s)
POSE_TICK_HZ = 10.0  # 위치 갱신·관측 누적 주파수 (Hz)
RETRY_BACKOFF_SEC = 2.0  # 목표 실패 로봇의 재배정 대기 (s)
# 격자 생성자에 그대로 전달할 파라미터 (인자명 일치 필수)
_GRID_PARAM_NAMES = (
    # 로비·벽 여유·후보 간격
    'include_lobby', 'min_clearance_m', 'fallback_clearance_m', 'candidate_spacing_m',
    # 방향 수·문턱·카메라 화각·최소 거리
    'candidate_yaw_steps', 'doorway_margin_m', 'camera_fov_deg', 'camera_min_range_m',
    # 최대 거리·관측 시간·속도 상한
    'camera_max_range_m', 'required_seen_sec', 'max_linear_vel_mps', 'max_angular_vel_radps',
    # 시간 추정 속도·정지·이득·로봇 간격
    'nav_v_max_mps', 'nav_w_max_radps', 'dwell_sec', 'min_gain_cells', 'min_robot_goal_sep_m',
    # 실패 위치 차단·긴급 확인 최소 거리
    'blocked_radius_m', 'blocked_cooldown_sec', 'blocked_max_retries', 'vantage_min_range_m',
    'vantage_max_range_m',  # 긴급 확인 최대 거리
)


def resolve_default_zones_file(anchor_file: str = __file__) -> str:
    """`zones.yaml`을 `trace_bringup` share, 저장소 순으로 탐색.

    입력: `anchor_file` - 저장소 탐색 시작 파일.
    출력: 파일 경로, 없으면 `''`.
    """
    try:
        share = Path(get_package_share_directory('trace_bringup')) / 'config' / 'zones.yaml'  # 설치본
        if share.is_file():  # 패키지만 있고 파일 미설치인 경우 제외
            return str(share)  # 설치본 우선
    except (LookupError, ValueError):  # 패키지 없음·이름 오류
        pass  # 소스 트리 탐색으로 진행
    for parent in Path(anchor_file).resolve().parents:  # 가까운 상위 폴더부터
        for prefix in (os.path.join('ros2_ws', 'src'), 'src'):  # 저장소·워크스페이스 구조
            candidate = parent / prefix / 'trace_bringup' / 'config' / 'zones.yaml'  # 후보 경로
            if candidate.is_file():  # 처음 발견 = 가장 가까운 파일
                return str(candidate)  # 소스 트리 파일
    return ''  # 미발견: 이후 로비 단일 구역


def yaw_from_quat(q) -> float:
    """쿼터니언에서 평면 yaw(rad) 추출.

    입력: `q` - `x, y, z, w` 속성 객체.
    출력: [-pi, pi], 반시계 양수. roll·pitch 무시.
    """
    return float(euler_from_quaternion([q.x, q.y, q.z, q.w])[2])  # (roll, pitch, yaw) 중 yaw


def make_pose_stamped(
    x: float,  # X (m)
    y: float,  # Y (m)
    yaw: float = 0.0,  # 방향 (rad), 0 = +X
    frame_id: str = 'map',  # 좌표 기준 프레임
    stamp=None,  # 헤더 시각
) -> PoseStamped:
    """평면 좌표로 `PoseStamped` 생성.

    입력: 위치·방향·프레임·시각 (`stamp=None`이면 시각 0).
    출력: z=0인 `PoseStamped`.
    """
    pose = PoseStamped()  # 전 필드 0인 빈 메시지
    pose.header.frame_id = frame_id  # 좌표 해석 기준
    if stamp is not None:  # 시각 지정 시에만
        pose.header.stamp = stamp  # 헤더 시각 기록
    pose.pose.position.x = float(x)  # 메시지 필드는 int 거부
    pose.pose.position.y = float(y)  # Y 위치
    qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, float(yaw))  # 평면: roll=pitch=0
    pose.pose.orientation.x = float(qx)  # numpy 값 → float
    pose.pose.orientation.y = float(qy)  # 방향 y
    pose.pose.orientation.z = float(qz)  # 방향 z
    pose.pose.orientation.w = float(qw)  # 방향 w
    return pose  # 완성 메시지


@dataclass
class RobotState:
    """로봇 1대의 위치·정합·주행·예약 상태.

    흐름: IDLE → SENDING → MOVING → DWELLING → IDLE (실패·취소 시 바로 IDLE).
    주의: 시각 필드는 단조 시계(s), `vx`·`wz` 외 갱신은 `_lock` 안에서.
    """

    ns: str  # 로봇 네임스페이스 (토픽 접두사)
    tf_buffer: tf2_ros.Buffer  # 로봇별 분리: 동일 프레임명 혼합 방지
    pose: Optional[Tuple[float, float, float]] = None  # map (x, y, yaw), 미정합 시 마지막 값
    last_pose_mono: float = 0.0  # 마지막 정합 시각, 0은 이력 없음
    has_amcl: bool = False  # 유효한 AMCL 수신 이력
    amcl_cov: float = -1.0  # X·Y 분산 최댓값 (m^2), 음수는 무효
    localized: bool = False  # 직전 틱의 정합 여부
    vx: float = 0.0  # 선속도 (m/s)
    wz: float = 0.0  # 각속도 (rad/s)
    state: str = 'IDLE'  # 주행 상태, 'CANCELING'은 미사용
    locked_zone: str = ''  # 독점 탐색 중인 방 ID, ''은 없음
    goal: Optional[Tuple[float, float, float, str]] = None  # (x, y, yaw, zone_id)
    is_inspect: bool = False  # 긴급 확인 목표 여부
    goal_handle: object = None  # 수락된 목표의 취소·결과 조회 핸들
    send_since: float = 0.0  # 목표 전송 시각 (수락 타임아웃 기준)
    dwell_until: float = 0.0  # 정지 관찰 종료 시각
    retry_after: float = 0.0  # 재배정 허용 시각
    seq: int = 0  # 목표 세대 번호 (증가만), 지연 응답 식별


@dataclass
class InspectRequest:
    """긴급 확인 요청 1건.

    흐름: 대기열 → 수행 → 삭제, 중단 시 대기열 앞으로 복귀.
    """

    x: float  # map X (m)
    y: float  # map Y (m)
    stamp_mono: float  # 접수 시각 (만료 판정에는 미사용)


# (이름, 기본값): 기본값 타입이 파라미터 타입, 시작 때 1회 읽음
_DEFAULT_PARAMS = (
    ('robot_namespaces', ['robot1', 'robot2']),  # 참여 로봇
    ('map_frame', 'map'),  # 전역 프레임
    ('base_frame', 'base_link'),  # 로봇 몸체 프레임
    ('zones_file', ''),  # 빈 값은 자동 탐색
    ('priority_zones', []),  # 우선 탐색 구역 ID
    ('include_lobby', True),  # 로비 탐색 여부
    ('auto_start', True),  # False면 start/resume 대기
    ('max_amcl_cov', 0.5),  # 정합 분산 상한 (m^2)
    ('tf_stale_sec', 5.0),  # TF 허용 나이 (s)
    ('goal_accept_timeout_sec', 10.0),  # 수락 대기 한도 (s)
    ('downsample_factor', 4),  # 지도 축소 배율 (계산량 절감)
    ('min_clearance_m', 0.40),  # 후보 위치의 벽 여유 (m)
    ('fallback_clearance_m', 0.30),  # 부족 시 대체 벽 여유 (m)
    ('candidate_spacing_m', 0.40),  # 후보 간격 (m)
    ('candidate_yaw_steps', 8),  # 후보당 방향 수
    ('doorway_margin_m', 0.25),  # 문턱 여백 (m)
    ('camera_fov_deg', 60.0),  # 수평 화각 (도)
    ('camera_min_range_m', 0.70),  # 최소 관측 거리 (m)
    ('camera_max_range_m', 1.60),  # 최대 관측 거리 (m)
    ('required_seen_sec', 1.5),  # 셀 확정 누적 시간 (s)
    ('max_linear_vel_mps', 0.30),  # 블러 방지 선속도 상한 (m/s)
    ('max_angular_vel_radps', 0.60),  # 블러 방지 각속도 상한 (rad/s)
    ('nav_v_max_mps', 0.26),  # 이동 시간 추정용, 속도 제한 아님
    ('nav_w_max_radps', 1.0),  # 회전 시간 추정용 (rad/s)
    ('dwell_sec', 1.5),  # 도착 후 정지 관찰 (s)
    ('min_gain_cells', 3),  # 방문 최소 신규 셀 수
    ('min_robot_goal_sep_m', 0.80),  # 로봇 간 목표 이격 (m)
    ('blocked_radius_m', 0.60),  # 실패 위치 제외 반경 (m)
    ('blocked_cooldown_sec', 20.0),  # 첫 차단 시간 (s)
    ('blocked_max_retries', 2),  # 차단 후 최대 재시도
    ('vantage_min_range_m', 0.70),  # 긴급 확인 최소 거리 (m)
    ('vantage_max_range_m', 1.50),  # 긴급 확인 최대 거리 (m)
    ('robot_stale_sec', 5.0),  # 정합 두절 판정 (s)
    ('control_period_sec', 0.5),  # 배정 주기 (s)
    ('publish_period_sec', 1.0),  # 발행 주기 (s)
)


class CoverageNode(Node):
    """위치 추적·관측 누적·목표 배정을 담당하는 커버리지 노드.

    주의: 공유 상태는 `_lock` 보호 (`_on_odom` 속도 대입 제외).
    불변: IDLE이면 목표·핸들 None, 목표 폐기 시 `seq` 증가.
    """

    def __init__(self, node_name: str = 'coverage_search_node', **kwargs):
        """파라미터·통신 객체·타이머 구성.

        입력: `node_name`, `Node`에 전달할 `**kwargs`.
        주의: 격자는 첫 지도 수신 후 생성, 콜백은 spin 이후 실행.
        """
        super().__init__(node_name, **kwargs)  # Node API 사용 전 초기화
        for name, default in _DEFAULT_PARAMS:  # 선언한 파라미터만 조회 가능
            # 빈 [] BYTE_ARRAY 오추론 방지
            descriptor = ParameterDescriptor(dynamic_typing=default == [])  # 빈 목록은 동적 타입 허용
            self.declare_parameter(name, default, descriptor)  # 실행 인자가 기본값보다 우선

        def value(name):
            """파라미터 값 조회 단축 헬퍼.

            입력: 선언된 이름 (미선언 시 예외). 출력: 파이썬 값.
            """
            return self.get_parameter(name).value  # 메타정보 제외 값만

        self._map_frame = str(value('map_frame'))  # YAML 값 타입 통일
        self._base_frame = str(value('base_frame'))  # 몸체 프레임
        self._max_amcl_cov = float(value('max_amcl_cov'))  # 분산 상한
        self._tf_stale_sec = float(value('tf_stale_sec'))  # TF 허용 나이
        self._accept_timeout_sec = float(value('goal_accept_timeout_sec'))  # 수락 한도
        self._robot_stale_sec = float(value('robot_stale_sec'))  # 두절 기준
        self._dwell_sec = float(value('dwell_sec'))  # 관찰 시간
        self._downsample_factor = int(value('downsample_factor'))  # 축소 배율
        self._grid_params = {name: value(name) for name in _GRID_PARAM_NAMES}  # 격자용 인자 모음
        self._zones_config = self._load_zones(str(value('zones_file')))  # 구역 정의

        self._lock = threading.RLock()  # 재진입 허용: 중첩 획득 데드락 방지
        self._cb_group = ReentrantCallbackGroup()  # 지도·타이머 처리와 병행 (기본 그룹은 순차)
        self._grid: Optional[CoverageGrid] = None  # 공유 격자, 첫 지도 전 None
        self._tracks: Dict[str, RobotState] = {}  # ns → 로봇 상태
        self._nav_clients: Dict[str, ActionClient] = {}  # ns → 액션 클라이언트
        self._costmaps: Dict[str, OccupancyGrid] = {}  # ns → 최신 costmap (격자 전 수신 대비)
        self._inspect_queue = deque()  # 긴급 확인 FIFO
        self._active_inspects: Dict[str, InspectRequest] = {}  # ns → 수행 중 요청
        # None은 빈 목록, 원소는 str 통일
        self._priority_zones: List[str] = [str(z) for z in (value('priority_zones') or [])]  # 우선 탐색 구역 목록
        self._paused = not bool(value('auto_start'))  # 자동 시작 아니면 정지
        self._completed_goals = 0  # 탐색 완료 수
        self._completed_inspects = 0  # 긴급 확인 완료 수
        self._failed_inspects = 0  # 긴급 확인 실패 수
        self._all_done = False  # 직전 틱에 배정거리 없음
        self._last_pose_tick_mono = 0.0  # 직전 위치 틱 시각, 0은 첫 틱 전

        # latched: 마지막 1개 보관, 늦게 켜도 드문 메시지 수신
        latched = QoSProfile(  # 정적 지도·AMCL·커버리지 지도용 QoS
            history=HistoryPolicy.KEEP_LAST, depth=1,  # 최신 값만 유효
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 재전송+과거분 보관
        # 동적 TF: 고빈도라 큐 100, 과거 값 불필요
        tf_qos = QoSProfile(  # /{ns}/tf 구독용 QoS
            history=HistoryPolicy.KEEP_LAST, depth=100,  # 여러 변환 연속 수신 여유
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)  # 실시간 전송만
        # 정적 TF: 1회 발행이라 TRANSIENT_LOCAL 필수
        tf_static_qos = QoSProfile(  # /{ns}/tf_static 구독용 QoS
            history=HistoryPolicy.KEEP_LAST, depth=100,  # 센서 장착 변환 다수 대비
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 과거 장착 변환 수신

        # 커버리지 지도: RViz를 늦게 켜도 표시
        self._map_pub = self.create_publisher(OccupancyGrid, '/navigation/coverage_map', latched)  # RViz 탐색 현황 지도 발행
        # 상태 발행, 정수는 큐 depth
        self._status_pub = self.create_publisher(String, '/navigation/coverage_status', 10)  # 관제용 JSON 상태 발행

        for raw in value('robot_namespaces'):  # 로봇별 상태·액션·구독 생성
            ns = str(raw).strip('/')  # 토픽명 '//' 방지
            self._tracks[ns] = RobotState(ns=ns, tf_buffer=tf2_ros.Buffer())  # 초기 상태
            # Nav2 이동 액션, 응답·결과도 병행 그룹에서 처리
            self._nav_clients[ns] = ActionClient(
                self, NavigateToPose, f'/{ns}/navigate_to_pose', callback_group=self._cb_group)
            self.create_subscription(  # 정적 지도
                OccupancyGrid, f'/{ns}/map', partial(self._on_static_map, ns), latched)  # ns 고정
            # 지도 밖 장애물까지 담긴 비용 지도
            self.create_subscription(
                OccupancyGrid, f'/{ns}/global_costmap/costmap',  # 전역 costmap
                partial(self._on_costmap, ns), latched)  # 로봇별 반영
            # AMCL: 공분산(추정 불확실도)만 사용
            self.create_subscription(
                PoseWithCovarianceStamped, f'/{ns}/amcl_pose',  # 추정 자세
                partial(self._on_amcl_pose, ns), latched, callback_group=self._cb_group)  # 병행 수신
            # 로봇별 TF 토픽이라 TransformListener 대신 직접 구독
            self.create_subscription(
                TFMessage, f'/{ns}/tf', partial(self._on_tf, ns), tf_qos,  # 동적 TF
                callback_group=self._cb_group)  # 병행 수신
            self.create_subscription(  # 정적 TF
                TFMessage, f'/{ns}/tf_static', partial(self._on_tf, ns, static=True),  # 정적 저장
                tf_static_qos, callback_group=self._cb_group)  # 과거 발행분 수신
            self.create_subscription(  # 속도: 최신 값 우선, 재전송 불필요
                # 주행 거리계 입력
                Odometry, f'/{ns}/odom', partial(self._on_odom, ns), qos_profile_sensor_data,
                callback_group=self._cb_group)  # 병행 수신

        self.create_subscription(String, '/coverage/command', self._on_command, 10)  # 운용 명령
        for topic in ('/clicked_point', '/coverage/inspect_point'):  # RViz 클릭·외부 요청
            self.create_subscription(PointStamped, topic, self._on_inspect_point, 10)  # 공통 콜백

        self.create_timer(1.0 / POSE_TICK_HZ, self._on_pose_tick)  # 위치·관측 (주기 s)
        self.create_timer(float(value('control_period_sec')), self._on_control_tick)  # 배정
        self.create_timer(float(value('publish_period_sec')), self._on_publish_tick)  # 발행

    def _load_zones(self, zones_file: str) -> dict:
        """구역 YAML 읽기.

        입력: 경로 (`''`은 자동 탐색).
        출력: dict, 실패 시 경고 후 `{}` (로비 단일 구역).
        """
        path = zones_file or resolve_default_zones_file(__file__)  # 지정 경로 우선
        try:
            with open(path, encoding='utf-8') as stream:  # 블록 종료 시 자동 닫힘
                config = yaml.safe_load(stream)  # 임의 객체 생성 차단
            if isinstance(config, dict):  # 빈 파일(None)·목록 거부
                return config  # 정상 설정
            reason = '최상위 값이 dict가 아님'  # 형식 오류 사유
        except (OSError, UnicodeError, yaml.YAMLError) as error:  # 열기·인코딩·문법 오류
            reason = str(error)  # 예외 사유
        self.get_logger().warning(f'구역 파일을 읽지 못해 로비 단일 구역 사용 ({path!r}): {reason}')  # !r: 빈 경로 표시
        return {}  # 대체 설정

    def _on_static_map(self, ns: str, msg: OccupancyGrid) -> None:
        """첫 정적 지도로 공유 격자 1회 생성.

        입력: `ns`, 지도 (0~100 점유, -1 미지).
        주의: 전 로봇이 같은 map 좌표계라고 가정.
        """
        with self._lock:  # 중복 생성 방지
            if self._grid is not None:  # 이미 생성됨
                return  # 후속 지도 무시
            # 주행 가능 영역의 시작점: 첫 정합 로봇의 (x, y), 없으면 None
            seed = next(
                (t.pose[:2] for t in self._tracks.values() if t.localized and t.pose), None)
            # 재시도 대비: 구역 설정 외 인자 고정
            build = partial(
                CoverageGrid.from_occupancy_grid, msg,  # 지도 기반 생성자
                downsample_factor=self._downsample_factor, seed_xy=seed, **self._grid_params)
            try:
                grid = build(zones_config=self._zones_config)  # 구역 적용
            except (KeyError, TypeError, ValueError) as error:  # 구역 항목 형식 오류
                self.get_logger().warning(f'구역 설정 오류로 로비 단일 구역 사용: {error!r}')  # 원인 기록
                grid = build(zones_config={})  # 구역 없이 재생성
            for robot_ns, costmap in self._costmaps.items():  # 먼저 받은 costmap
                grid.update_costmap(robot_ns, costmap)  # 뒤늦게 반영
            self._grid = grid  # 완성 후 공개
            self.get_logger().info(f'/{ns}/map으로 커버리지 격자 초기화: {list(grid.zones)}')  # 구역 목록

    def _on_costmap(self, ns: str, msg: OccupancyGrid) -> None:
        """costmap의 LETHAL 장애물을 격자에 반영.

        입력: `ns`, 비용 지도.
        """
        with self._lock:  # 격자 생성과 경합 방지
            self._costmaps[ns] = msg  # 로봇당 최신 1개 보관
            if self._grid is not None:  # 격자 준비됨
                self._grid.update_costmap(ns, msg)  # 로봇별 구분 반영

    def _on_amcl_pose(self, ns: str, msg: PoseWithCovarianceStamped) -> None:
        """AMCL 위치 불확실도 갱신 (위치 자체는 TF 사용).

        입력: `ns`, 공분산 포함 자세.
        """
        cov_x = float(msg.pose.covariance[0])  # var(x), 6x6 행렬의 1차원 배열
        cov_y = float(msg.pose.covariance[7])  # var(y)
        with self._lock:  # 상태 보호
            track = self._tracks[ns]  # 해당 로봇
            if math.isfinite(cov_x) and math.isfinite(cov_y):  # NaN은 max() 왜곡
                track.has_amcl = True  # 이후 계속 유지
                track.amcl_cov = max(cov_x, cov_y)  # 더 불확실한 축
            else:
                track.amcl_cov = -1.0  # 정합 탈락 표시

    def _on_tf(self, ns: str, msg: TFMessage, static: bool = False) -> None:
        """로봇별 TF 버퍼에 변환 저장.

        입력: `ns`, 변환 목록, `static` 여부.
        """
        buffer = self._tracks[ns].tf_buffer  # 해당 로봇 버퍼
        store = buffer.set_transform_static if static else buffer.set_transform  # 저장 메서드 선택
        for transform in msg.transforms:  # 변환별 처리
            try:
                store(transform, f'{ns}_tf')  # 둘째 인자: 디버깅용 발신자명
            except Exception as error:  # 1건 오류가 나머지를 막지 않게
                self.get_logger().warning(f'{ns} TF 무시: {error}')  # 건너뜀 기록

    def _on_odom(self, ns: str, msg: Odometry) -> None:
        """블러 판단용 속도 기록.

        주의: 무잠금, `vx`·`wz`가 잠깐 다른 메시지 값일 수 있음.
        """
        track = self._tracks[ns]  # 해당 로봇
        track.vx = float(msg.twist.twist.linear.x)  # 몸체 기준 전진 속도, 후진 음수
        track.wz = float(msg.twist.twist.angular.z)  # 회전 속도

    def _on_inspect_point(self, msg: PointStamped) -> None:
        """긴급 확인 접수, 필요 시 최근접 로봇의 탐색 선점.

        입력: map 좌표 점 (z·frame_id 무시).
        """
        x, y = float(msg.point.x), float(msg.point.y)  # 평면 좌표 (m)
        if not (math.isfinite(x) and math.isfinite(y)):  # NaN·inf의 거리·경로 오염 차단
            self.get_logger().warning('유한하지 않은 긴급 확인 좌표 무시')  # 거부 기록
            return  # 접수 안 함
        with self._lock:  # 대기열·상태 보호
            now = time.monotonic()  # 접수 시각
            self._inspect_queue.append(InspectRequest(x, y, now))  # 대기열 뒤
            if self._paused:  # 정지 중
                return  # 접수만, 배정은 재개 후
            ready = [t for t in self._tracks.values() if t.localized and t.pose]  # 위치 확인된 로봇
            if any(t.state == 'IDLE' and now >= t.retry_after for t in ready):  # 배정 가능 로봇 존재
                return  # 선점 불필요
            busy = [t for t in ready if t.state != 'IDLE' and not t.is_inspect]  # 일반 탐색 중
            if busy:  # 선점 대상 있음
                # 직선거리 최소 로봇 (벽 미고려)
                nearest = min(busy, key=lambda t: math.hypot(t.pose[0] - x, t.pose[1] - y))
                self._cancel_robot(nearest)  # 비워서 다음 틱에 배정

    def _on_command(self, msg: String) -> None:
        """`{"cmd": ...}` JSON: start·pause·stop·resume·set_priority·reset.

        선택: `zones`/`priority_zones`(list), `reset`(start), `preempt`(set_priority).
        주의: pause는 수행 중 긴급 확인 복귀, stop은 폐기, 대기분은 둘 다 유지.
        """
        try:
            data = json.loads(msg.data)  # 문자열 → 객체
            command = data['cmd']  # 필수 명령명
        except (ValueError, KeyError, TypeError) as error:  # 문법 오류·cmd 없음·객체 아님
            self.get_logger().warning(f'명령 JSON 해석 실패: {error!r}')  # 원인 기록
            return  # 명령 무시
        zones = data.get('zones', data.get('priority_zones'))  # 두 키 모두 허용
        zones = [str(z) for z in zones] if isinstance(zones, list) else None  # None 미지정, [] 비우기
        with self._lock:  # 명령 적용 원자화
            if command == 'start':  # 시작
                if zones is not None:  # 구역 지정 시
                    self._priority_zones = zones  # 우선순위 교체
                if data.get('reset') is True:  # "true"·1은 제외
                    if self._grid is not None:  # 격자 있을 때만
                        self._grid.reset_zones(None)  # None = 전 구역
                    self._completed_goals = 0  # 카운터 초기화
                    self._completed_inspects = 0  # 긴급 완료
                    self._failed_inspects = 0  # 긴급 실패
                self._paused = False  # 배정 허용
            elif command in ('pause', 'stop'):  # 정지 계열
                self._paused = True  # 새 배정 먼저 차단
                for track in self._tracks.values():  # 전 로봇
                    if track.state != 'IDLE':  # 작업 중
                        if command == 'pause':  # 재개 대비
                            self._requeue_inspect(track)  # 취소 전에 요청 보존
                        self._cancel_robot(track)  # 목표 취소
            elif command == 'resume':  # 재개
                self._paused = False  # 배정 허용
            elif command == 'set_priority' and zones is not None:  # 구역 필수
                self._priority_zones = zones  # 우선순위 교체
                if data.get('preempt') is True:  # 즉시 전환
                    for track in self._tracks.values():  # 전 로봇
                        if track.state != 'IDLE':  # 작업 중
                            self._requeue_inspect(track)  # 긴급 요청 보존
                            self._cancel_robot(track)  # 재배정 유도
            elif command == 'reset':  # 관측 기록만, 카운터 유지
                if self._grid is not None:  # 격자 있을 때만
                    self._grid.reset_zones(zones)  # 지정 구역, None은 전체
            else:
                self.get_logger().warning(f'지원하지 않는 명령 무시: {msg.data}')  # 원문 기록
                return  # 완료 판정 유지
            self._all_done = False  # 다음 틱에 완료 재판정

    def _requeue_inspect(self, track: RobotState) -> None:
        """중단된 긴급 확인을 대기열 앞에 복귀.

        주의: `_lock` 안에서, `_reset_track()`보다 먼저 호출.
        """
        request = self._active_inspects.pop(track.ns, None)  # 없으면 None (일반 탐색)
        if request is not None:  # 긴급 수행 중이었음
            self._inspect_queue.appendleft(request)  # 먼저 접수분 우선

    def _reset_track(self, track: RobotState, keep_zone_lock: bool = False) -> None:
        """목표 정보를 비우고 IDLE 복귀.

        입력: `keep_zone_lock` - 방 잠금 유지.
        주의: `_lock` 안에서 호출, Nav2 취소·`seq` 증가 없음.
        """
        if self._grid is not None:  # 격자 예약 존재 가능
            self._grid.release_robot(track.ns, keep_zone_lock=keep_zone_lock)  # 목표 예약 해제
        if not keep_zone_lock:  # 잠금까지 해제
            track.locked_zone = ''  # 로봇 측 잠금 제거
        self._active_inspects.pop(track.ns, None)  # 긴급 요청 제거
        track.goal_handle = None  # 핸들 폐기
        track.goal = None  # 목표 폐기
        track.is_inspect = False  # 일반 상태
        track.state = 'IDLE'  # 배정 가능

    def _cancel_robot(self, track: RobotState, keep_zone_lock: bool = False) -> None:
        """목표 취소 요청 후 즉시 IDLE.

        입력: `keep_zone_lock` - 방 잠금 유지.
        주의: 취소 완료를 안 기다려 실물은 잠깐 더 움직일 수 있음.
        """
        with self._lock:  # 상태 전이 보호
            track.seq += 1  # 기존 콜백 전부 무효화
            if track.goal_handle is not None:  # SENDING은 응답 콜백에서 취소
                try:
                    track.goal_handle.cancel_goal_async()  # 비동기: 콜백 멈춤 방지
                except Exception as error:  # 서버 소실·종료 중
                    self.get_logger().warning(f'{track.ns} 목표 취소 요청 실패: {error}')  # 정리는 계속
            self._reset_track(track, keep_zone_lock)  # 로컬 상태 정리

    def _send_goal(
        self,
        track: RobotState,  # 대상 로봇
        goal: Tuple[float, float, float, str],  # (x, y, yaw, zone_id)
        is_inspect: bool = False,  # 긴급 확인 여부
    ) -> None:
        """이동 목표 비동기 전송, SENDING 전환.

        흐름: 전송 → `_on_goal_response` → `_on_result`.
        주의: 서버 미준비 시 방 잠금 해제 후 백오프.
        """
        with self._lock:  # 상태 전이 보호
            track.seq += 1  # 새 목표 세대
            track.state = 'SENDING'  # 수락 대기
            track.goal = goal  # 목표 기록
            track.is_inspect = is_inspect  # 종류 기록
            track.send_since = time.monotonic()  # 타임아웃 시작
            track.goal_handle = None  # 수락 전
            client = self._nav_clients[track.ns]  # 해당 로봇 클라이언트
            if not client.server_is_ready():  # 비차단 확인 (대기 함수는 스레드 점유)
                self.get_logger().warning(f'{track.ns} navigate_to_pose 서버 미준비')  # 미연결
                track.retry_after = track.send_since + RETRY_BACKOFF_SEC  # 잠시 제외
                self._requeue_inspect(track)  # 긴급 요청 보존
                self._reset_track(track)  # IDLE 복귀
                return  # 전송 안 함
            request = NavigateToPose.Goal()  # 액션 목표 메시지
            # zone_id 제외, stamp는 ROS 시계 (시뮬 시각 호환)
            request.pose = make_pose_stamped(
                goal[0], goal[1], goal[2], self._map_frame,  # x, y, yaw
                stamp=self.get_clock().now().to_msg())  # 현재 시각
            # future: 응답 도착 시 콜백, 현재 seq 고정 전달
            client.send_goal_async(request).add_done_callback(
                partial(self._on_goal_response, track, track.seq))

    def _on_goal_response(self, track: RobotState, seq: int, future) -> None:
        """목표 수락·거부 처리.

        입력: 전송 당시 `seq`, 핸들 future.
        주의: 거부·전송 실패한 긴급 확인은 재시도 없이 실패 집계.
        """
        try:
            goal_handle = future.result()  # 저장된 예외는 여기서 발생
        except Exception as error:  # 전송 실패
            self.get_logger().warning(f'{track.ns} 목표 전송 실패: {error}')  # 원인 기록
            goal_handle = None  # 거부와 동일 처리
        accepted = goal_handle is not None and goal_handle.accepted  # 서버 수락 여부
        with self._lock:  # 상태 전이 보호
            if seq != track.seq:  # 취소·선점·초과된 이전 목표의 지연 응답
                if accepted:  # 뒤늦게 수락됨
                    goal_handle.cancel_goal_async()  # 폐기 목표 주행 방지
                return  # 현재 상태 유지
            if not accepted:  # 거부·실패
                self.get_logger().warning(f'{track.ns} 목표 거부')  # 거부 기록
                track.retry_after = time.monotonic() + RETRY_BACKOFF_SEC  # 백오프
                if track.is_inspect:  # 긴급 확인이면
                    self._failed_inspects += 1  # 실패 집계
                self._reset_track(track)  # IDLE 복귀
                return  # 결과 대기 없음
            track.goal_handle = goal_handle  # 취소용 핸들
            track.state = 'MOVING'  # 주행 중
            # 수락 ≠ 도착: 최종 결과는 별도 수신
            goal_handle.get_result_async().add_done_callback(
                partial(self._on_result, track, seq))

    def _on_result(self, track: RobotState, seq: int, future) -> None:
        """주행 결과별 상태 전이.

        성공 → DWELLING, ABORTED → 차단/긴급 실패, CANCELED → IDLE, 기타 → 백오프.
        """
        with self._lock:  # 상태 전이 보호
            if seq != track.seq:  # 이전 목표 결과
                return  # 무시
            try:
                status = future.result().status  # GoalStatus 값
            except Exception as error:  # 결과 수신 실패
                self.get_logger().warning(f'{track.ns} 결과 수신 실패: {error}')  # 원인 기록
                status = None  # 알 수 없음 처리
            now = time.monotonic()  # 판정 시각
            if status == GoalStatus.STATUS_SUCCEEDED:  # 도착
                track.state = 'DWELLING'  # 정지 관찰
                track.dwell_until = now + self._dwell_sec  # 종료 시각
                track.goal_handle = None  # 액션 종료
            elif status == GoalStatus.STATUS_ABORTED:  # Nav2 도달 불가 판단
                keep = bool(track.locked_zone) and not track.is_inspect  # 일반 탐색만 방 유지
                if track.is_inspect:  # 긴급 확인
                    self._failed_inspects += 1  # 재시도·차단 없음
                    self.get_logger().warning(f'{track.ns} 긴급 확인 STATUS_ABORTED')  # 실패 기록
                else:
                    # 목표 (x, y) 차단: 전 로봇 회피
                    self._grid.mark_temporarily_blocked(track.goal[0], track.goal[1], now)
                    self.get_logger().warning(f'{track.ns} STATUS_ABORTED 차단 쿨다운')  # 차단 기록
                self._reset_track(track, keep)  # IDLE 복귀
            elif status == GoalStatus.STATUS_CANCELED:  # 외부 취소 (자체 취소는 seq에서 제외)
                self._reset_track(track)  # 잠금까지 해제
            else:
                self.get_logger().warning(f'{track.ns} 알 수 없는 결과 상태: {status}')  # 통신·서버 문제 가능
                track.retry_after = now + RETRY_BACKOFF_SEC  # 위치 차단 없이 로봇만 대기
                self._requeue_inspect(track)  # 긴급 요청 보존
                self._reset_track(track)  # IDLE 복귀

    def _on_pose_tick(self) -> None:
        """정합 판정·관측 누적·두절 처리 (10 Hz).

        주의: 정지 중 누적 없음.
        """
        with self._lock:  # 상태·격자 보호
            now_mono = time.monotonic()  # 이번 틱 시각
            last = self._last_pose_tick_mono  # 직전 틱 시각
            dt = max(0.0, now_mono - last) if last > 0.0 else 0.0  # 실제 간격 (s), 첫 틱 0
            self._last_pose_tick_mono = now_mono  # 다음 기준
            now_ros = self.get_clock().now().nanoseconds * 1e-9  # TF 비교용 ROS 시각 (s)
            for track in self._tracks.values():  # 로봇별
                track.localized = False  # 매 틱 재판정
                try:
                    # map→odom→base_link 합성, Time()은 최신 (현재 시각은 외삽 예외)
                    transform = track.tf_buffer.lookup_transform(
                        self._map_frame, self._base_frame, Time())
                except tf2_ros.TransformException:  # 시작 직후 미연결은 정상
                    pass  # 미정합 유지
                else:
                    stamp = transform.header.stamp  # 최신 공통 시각
                    age = now_ros - (stamp.sec + stamp.nanosec * 1e-9)  # TF 나이 (s), 음수는 미래
                    # 신선도·AMCL 이력·분산 (Time() 조회는 낡은 TF도 반환)
                    if (MIN_TF_AGE_SEC <= age <= self._tf_stale_sec and track.has_amcl
                            and 0.0 <= track.amcl_cov <= self._max_amcl_cov):  # 무효(-1) 제외
                        position = transform.transform.translation  # map 위치
                        track.pose = (float(position.x), float(position.y),  # x, y
                                      yaw_from_quat(transform.transform.rotation))  # yaw
                        track.localized = True  # 정합 성공
                        track.last_pose_mono = now_mono  # 두절 판정 기준
                if (self._grid is not None and not self._paused  # 격자 준비·운용 중
                        and track.localized and track.pose is not None):  # 정합 로봇만
                    self._grid.mark_visible(*track.pose, dt, track.vx, track.wz)  # 속도 판정은 격자
                if (track.last_pose_mono > 0.0  # 정합 이력 있음
                        and now_mono - track.last_pose_mono > self._robot_stale_sec):  # 장기 미정합
                    if track.state != 'IDLE':  # 작업 중 두절
                        self._requeue_inspect(track)  # 다른 로봇에 인계
                        self._cancel_robot(track, keep_zone_lock=True)  # 멈춘 방 진입 충돌 방지
                    elif self._grid is not None:  # 대기 중 두절
                        self._grid.release_robot(  # 예약 해제, 방 잠금 유지
                            track.ns, keep_zone_lock=bool(track.locked_zone))

    def _on_control_tick(self) -> None:
        """타임아웃·관찰 종료 정리 후 목표 배정 (긴급 우선).

        주의: 정리는 정지 중에도 수행.
        """
        with self._lock:  # 배정 원자화
            now = time.monotonic()  # 판정 시각
            self._all_done = False  # 매 틱 재판정
            for track in self._tracks.values():  # 1단계: 만료 상태 정리
                # 응답 유실 시 SENDING 고착 방지
                if track.state == 'SENDING' and now - track.send_since > self._accept_timeout_sec:
                    track.seq += 1  # 늦은 수락은 취소됨
                    self.get_logger().warning(f'{track.ns} 목표 수락 시간 초과')  # 초과 기록
                    track.retry_after = now + RETRY_BACKOFF_SEC  # 백오프
                    self._requeue_inspect(track)  # 긴급 요청 보존
                    self._reset_track(track)  # IDLE 복귀
                elif track.state == 'DWELLING' and now >= track.dwell_until:  # 관찰 종료
                    if track.is_inspect:  # 긴급 확인
                        self._completed_inspects += 1  # 완료 집계
                    else:
                        self._grid.mark_viewpoint_visited(*track.goal[:3])  # 동일 시점 재선택 방지
                        self._completed_goals += 1  # 완료 집계
                    self._reset_track(  # 일반 탐색은 방 이어보기
                        track, bool(track.locked_zone and not track.is_inspect))
            if self._grid is None or self._paused:  # 배정 불가
                return  # 정리만 수행
            evaluated, assigned, waiting = 0, 0, False  # 검토 수·배정 수·백오프 존재
            for track in self._tracks.values():  # 2단계: 배정
                if not (track.localized and track.state == 'IDLE'):  # 정합·대기 로봇만
                    continue  # 다음 로봇
                if now < track.retry_after:  # 백오프 중
                    waiting = True  # 완료 판정 보류
                    continue  # 다음 로봇
                evaluated += 1  # 검토 집계
                if self._inspect_queue:  # 긴급 요청 우선
                    request = self._inspect_queue.popleft()  # 가장 앞 요청
                    # 대상이 보이는 안전 (x, y, yaw), 로봇 위치 기준
                    vantage = self._grid.compute_vantage_pose(
                        request.x, request.y, track.pose[0], track.pose[1])
                    if vantage is None:  # 시점 없음
                        self._failed_inspects += 1  # 요청 폐기
                        self.get_logger().warning(  # 실패 좌표 기록
                            f'안전 관측 시점 없음: ({request.x:.2f}, {request.y:.2f})')
                        continue  # 로봇은 다음 틱에 재검토
                    self._reset_track(track)  # 타 방 이동 대비 잠금 해제
                    self._active_inspects[track.ns] = request  # 수행 등록
                    zone_id = self._grid.zone_at(request.x, request.y)  # 대상 구역
                    assigned += 1  # 배정 집계
                    self._send_goal(track, (*vantage, zone_id), is_inspect=True)  # 긴급 출발
                    continue  # 다음 로봇
                others = {ns: t.pose for ns, t in self._tracks.items()  # 목표 겹침 방지용
                          if ns != track.ns and t.pose is not None}  # 타 로봇 위치
                # 목표 1개씩: 최신 관측 반영, (목록, 잠글 방) 반환
                batch, locked = self._grid.select_next_batch(
                    track.ns, track.pose, others, self._priority_zones,  # 위치·우선순위
                    current_locked_zone=track.locked_zone, now_sec=now, batch_size=1)  # 방 유지
                if batch:  # 볼 곳 있음
                    track.locked_zone = locked  # 방 독점
                    assigned += 1  # 배정 집계
                    self._send_goal(track, batch[0], is_inspect=False)  # 탐색 출발
                else:
                    track.locked_zone = ''  # 타 로봇에 양보
                    self._grid.release_robot(track.ns)  # 예약 해제
            self._all_done = evaluated > 0 and assigned == 0 and not waiting  # 검토했으나 일 없음

    def _on_publish_tick(self) -> None:
        """커버리지 지도·상태 JSON 발행.

        주의: 지도 수신 전에는 상태만.
        """
        with self._lock:  # 일관된 스냅샷
            if self._grid is not None:  # 격자 준비됨
                self._map_pub.publish(self._grid.to_occupancy_grid(  # RViz 표시용 변환
                    self._map_frame, stamp=self.get_clock().now().to_msg()))
            self._status_pub.publish(String(data=json.dumps(self.build_status_dict())))  # JSON 문자열

    def build_status_dict(self) -> dict:
        """탐색·구역·로봇 상태 스냅샷.

        출력: JSON 직렬화용 dict, `completed`는 순간값.
        `completed`: 격자 준비·운용 중·대기 요청 없음·정합 로봇 IDLE·`_all_done`.
        """
        with self._lock:  # 발행 콜백에서 재진입
            grid_ready = self._grid is not None  # 지도 수신 여부
            robots = {  # 로봇별 요약
                ns: {
                    'state': t.state,  # 주행 상태
                    'localized': t.localized,  # 정합 여부
                    'pose': list(t.pose) if t.pose else None,  # None은 JSON null
                    'goal': list(t.goal) if t.goal else None,  # 현재 목표
                    'locked_zone': t.locked_zone,  # 잠근 방
                    'is_inspect': t.is_inspect,  # 긴급 여부
                }
                for ns, t in self._tracks.items()}  # 전 로봇
            completed = (  # 5개 조건 모두 참
                grid_ready and not self._paused and not self._inspect_queue  # 정지 ≠ 완료
                and all(t.state == 'IDLE' for t in self._tracks.values() if t.localized)  # 작업 없음
                and self._all_done)  # 빈 all()의 True 보완
            return {
                'paused': self._paused,  # 정지 여부
                'grid_ready': grid_ready,  # 격자 준비
                'overall_ratio': self._grid.coverage_ratio() if grid_ready else 0.0,  # 0~1
                'zones': self._grid.get_zone_stats() if grid_ready else {},  # 구역별 통계
                'priority_zones': list(self._priority_zones),  # 복사본: 내부 보호
                'completed_goals': self._completed_goals,  # 탐색 완료
                'completed_inspects': self._completed_inspects,  # 긴급 완료
                'failed_inspects': self._failed_inspects,  # 긴급 실패
                'pending_inspects': len(self._inspect_queue),  # 긴급 대기
                'robots': robots,  # 로봇 요약
                'completed': completed,  # 완료 여부
            }

    def destroy_node(self) -> None:
        """활성 목표 취소 후 노드 정리.

        주의: 컨텍스트가 먼저 닫히면 취소 전달 미보장.
        """
        with self._lock:  # 타이머와 경합 방지
            self._paused = True  # 새 목표 차단
            for track in self._tracks.values():  # 전 로봇
                if track.state != 'IDLE':  # 작업 중
                    self._cancel_robot(track)  # 잔여 주행 방지
            for client in self._nav_clients.values():  # 취소 요청 후
                client.destroy()  # 액션 자원 해제
        super().destroy_node()  # 나머지 자원 해제


def main(args=None) -> None:
    """노드 실행 진입점.

    입력: ROS 명령행 인자 (None이면 `sys.argv`).
    """
    rclpy.init(args=args)  # rclpy 사용 전 필수
    node = CoverageNode()  # 노드 생성
    executor = MultiThreadedExecutor(num_threads=4)  # 콜백 스레드 4개
    executor.add_node(node)  # 실행 대상 등록
    try:
        executor.spin()  # 종료까지 콜백 실행
    except KeyboardInterrupt:  # Ctrl+C
        pass  # 정상 종료 경로
    finally:
        node.destroy_node()  # 목표 취소·정리
        rclpy.try_shutdown()  # 중복 종료에도 무예외
