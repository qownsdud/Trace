"""TRACE 파트 1 통합 테스트(T1~T6) 실행 및 실험 기록 생성기.

실물 로봇(PC A/B 기동 상태)과 `--fake-harness`(오프라인 사전 검증) 양쪽에서
동일한 `Part1IntegrationRunner` 코드로 T1~T6를 실행하고,
`results.csv`, `summary.json`, `README.md`를 자동 저장한다.

주의:
- `test/` 패키지에 의존하지 않도록 `--fake-harness`용 경량 Fake Nav2 액션 서버를
  이 모듈 내부에 자체 포함한다(`colcon build` 설치 후에도 단독 실행 가능).
- `RobotPose.msg`의 구역 필드는 `zone_id`, 위치 필드는 `map_pose`(`PoseStamped`)이다.
- 개인 PC 절대경로는 `write_artifacts()` 저장 시 `<REPO_ROOT>` 등으로 비식별화한다.
"""
import argparse
from collections import deque
import contextlib
import csv
from dataclasses import asdict, dataclass, field
from datetime import datetime
import getpass
import io
import json
import math
import os
import platform
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import RobotPose
from trace_interfaces.srv import NavControl, ValidatePath
import yaml

import trace_navigation
from trace_navigation.navigation_node import (
    resolve_default_zones_file,
    TraceNavigationNode,
)

# 시나리오 결과 상태 상수
STATUS_PASS = 'PASS'
STATUS_FAIL = 'FAIL'
STATUS_SKIPPED = 'SKIPPED'

# 검증 기준
MIN_POSE_HZ = 10.0  # RobotPose.msg의 10~20Hz 규약 하한
POSE_SAMPLE_SEC = 2.0  # T1 주파수 측정 시간(초, 초기 지터 완화)
POSE_SETTLE_SEC = 0.8  # T1 초기 수렴 및 DDS 매칭 안정화 대기(초)
MAX_AMCL_COV = 0.5  # T0 사전 점검용 AMCL 공분산 상한(trace_params.yaml 기본값과 동일)
SNAP_TOLERANCE_M = 0.55  # validate 보정 반경 0.5m + 격자 반 칸
PAIR_MAX_GAP_SEC = 0.2  # T6 두 로봇 위치 표본을 같은 시점으로 보는 최대 간격(초)
OCCUPIED_PROBE_XY = (2.0, 2.0)  # T2a 점유 셀 보정 확인 좌표(Fake costmap의 점유 블록)
OUT_OF_MAP_PROBE_XY = (999.0, 999.0)  # T2b 지도 밖 거부 확인 좌표
DEFAULT_SCENARIOS = 'T0,T1,T2,T3,T4,T5,T6,T7'  # 기본 전체 시나리오
PREFLIGHT_SCENARIOS = ('T0', 'T1', 'T2')  # 무주행 사전 점검(--preflight) 시나리오
ARTIFACT_NAMES = ('results.csv', 'summary.json', 'README.md')  # 필수 저장 파일 이름


@dataclass
class ScenarioResult:
    """단일 통합 테스트 시나리오의 실행 결과."""

    scenario_id: str
    title: str
    status: str  # 'PASS' | 'FAIL' | 'SKIPPED'
    duration_sec: float
    detail: str
    metrics: Dict[str, Any] = field(default_factory=dict)


def _wait_for(condition, timeout_sec: float) -> bool:
    """`condition()`이 참이 될 때까지 최대 `timeout_sec`초 대기하고 성공 여부를 반환한다."""
    deadline = time.monotonic() + timeout_sec  # 제한 시각
    while not condition():
        if time.monotonic() >= deadline:  # 시간 초과
            return False
        time.sleep(0.02)  # 폴링 간격
    return True


def _spin_in_thread(executor) -> threading.Thread:
    """실행기를 백그라운드 스레드에서 돌리고 그 스레드를 반환한다."""
    def _run() -> None:
        """종료 과정의 예외는 로그만 남긴다."""
        try:
            executor.spin()
        except Exception as exc:  # shutdown 경합 등
            print(f'executor 종료: {exc!r}', file=sys.stderr)

    thread = threading.Thread(target=_run, daemon=True)  # 주 스레드 종료를 막지 않음
    thread.start()
    return thread


def load_zones_config(zones_file: str) -> dict:
    """`zones.yaml` 파일을 읽어 파이썬 dict로 반환한다.

    입력: `zones_file` 경로 문자열(비어 있으면 `resolve_default_zones_file()` 사용)
    출력: `zones`, `user_wait_zones`, `dock_approach_poses` 등을 포함한 dict
    주의: 파일이 없거나 파싱 실패 시 `FileNotFoundError` 또는 `ValueError`를 발생시킨다.
    """
    path = zones_file or resolve_default_zones_file()  # 미지정 시 자동 탐색
    if not path or not os.path.isfile(path):
        raise FileNotFoundError(f'zones.yaml을 찾지 못했습니다: {path!r}')
    try:
        with open(path, encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
        if not data['zones']:
            raise ValueError('zones가 비어 있습니다.')
        for zone in data['zones']:  # 주행에 필요한 키와 숫자 형식 확인
            str(zone['zone_id'])
            if not zone['search_waypoints']:
                raise ValueError('search_waypoints가 비어 있습니다.')
            for point in zone['search_waypoints']:
                float(point['x'])
                float(point['y'])
    except (yaml.YAMLError, KeyError, TypeError) as exc:  # 형식 오류를 ValueError로 통일
        raise ValueError(f'zones.yaml 형식 오류: {exc!r}') from exc
    return data


def make_pose_stamped(
    x: float,
    y: float,
    yaw: float = 0.0,
    frame_id: str = 'map',
) -> PoseStamped:
    """평면 좌표 `(x, y, yaw)`를 `geometry_msgs/PoseStamped`로 변환한다.

    입력: x(m), y(m), yaw(rad), 기준 프레임 ID(기본 `'map'`)
    출력: z/w 쿼터니언이 설정된 `PoseStamped`
    """
    pose = PoseStamped()
    pose.header.frame_id = frame_id  # 기준 프레임
    pose.pose.position.x = float(x)  # m
    pose.pose.position.y = float(y)  # m
    pose.pose.orientation.z = math.sin(float(yaw) / 2.0)  # 평면 회전 쿼터니언
    pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return pose


def _sanitize_text(text: str) -> str:
    """저장할 문서·로그에서 개인 홈 경로를 `<REPO_ROOT>` 또는 `<HOME>`으로 비식별화한다."""
    cleaned = str(text)
    directory = os.path.dirname(os.path.abspath(__file__))  # 저장소 루트 탐색 시작
    while directory != os.path.dirname(directory):
        if os.path.isdir(os.path.join(directory, 'ros2_ws')):  # 저장소 루트의 표식
            cleaned = cleaned.replace(directory, '<REPO_ROOT>')
            break
        directory = os.path.dirname(directory)
    home = os.path.expanduser('~')
    if len(home) > 1:  # '/' 전체 치환 방지
        cleaned = cleaned.replace(home, '<HOME>')
    cleaned = re.sub(r'/home/[^/\s\'",:]+', '<HOME>', cleaned)  # 다른 계정 홈
    try:
        user = re.escape(getpass.getuser())  # 현재 사용자명
        cleaned = re.sub(rf'/(run/media|media|Users)/{user}\b', '<HOME>', cleaned)
    except (KeyError, OSError):  # 사용자명을 알 수 없는 환경
        pass
    return cleaned


class _EmbeddedFakeNav2:
    """`FakePart1Harness` 내부에서 동작하는 단일 로봇용 경량 Fake Nav2 서버."""

    def __init__(self, node: Node, init_x: float = -2.0, init_y: float = 2.9):
        """가짜 `NavigateToPose`/`Spin` 액션 서버와 `odom`/`amcl_pose`/`tf`/`costmap` 발행기를 구성한다.

        입력: 네임스페이스가 지정된 ROS 2 노드, 초기 x/y 좌표
        """
        self._node = node
        self._lock = threading.Lock()  # 모드·목표·자세 보호
        self._closing = threading.Event()  # 종료 시 실행 루프 중단
        self._cb_group = ReentrantCallbackGroup()  # 실행 중에도 취소 처리
        self.mode = 'succeed'  # NavigateToPose 응답 모드
        self.exec_duration_sec = 0.45  # 가짜 주행 시간(초)
        self.current_pose = (float(init_x), float(init_y), 0.0)  # x, y, yaw
        self.received_goals: List[PoseStamped] = []  # 받은 이동 목표
        self._ticks = 0  # 저주기 발행용 카운터
        latched = QoSProfile(  # 실물 amcl_pose·costmap과 같은 QoS
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._odom_pub = node.create_publisher(Odometry, 'odom', 10)
        self._amcl_pub = node.create_publisher(
            PoseWithCovarianceStamped, 'amcl_pose', latched)
        self._tf_pub = node.create_publisher(TFMessage, 'tf', 100)
        self._costmap_pub = node.create_publisher(
            OccupancyGrid, 'global_costmap/costmap', latched)
        self._costmap = self._build_costmap()  # 고정 지도
        self._nav_server = ActionServer(
            node, NavigateToPose, 'navigate_to_pose',
            execute_callback=self._execute_nav,
            goal_callback=self._on_nav_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self._spin_server = ActionServer(
            node, Spin, 'spin',
            execute_callback=self._execute_spin,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self._timer = node.create_timer(0.05, self._publish_state)  # 20Hz

    @staticmethod
    def _build_costmap() -> OccupancyGrid:
        """(2.0, 2.0) 부근에 5x5 점유 블록이 있는 100x100 costmap을 만든다."""
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.10  # 셀 크기(m)
        grid.info.width = 100
        grid.info.height = 100
        grid.info.origin.position.x = -5.0
        grid.info.origin.position.y = -3.0
        grid.info.origin.orientation.w = 1.0
        data = [0] * (100 * 100)  # 대부분 자유 셀
        col = int(round((OCCUPIED_PROBE_XY[0] + 5.0) / 0.10))  # 블록 중심 열
        row = int(round((OCCUPIED_PROBE_XY[1] + 3.0) / 0.10))  # 블록 중심 행
        for d_row in range(-2, 3):
            for d_col in range(-2, 3):
                data[(row + d_row) * 100 + col + d_col] = 100  # 점유
        grid.data = data
        return grid

    def _publish_state(self) -> None:
        """TF·odom은 매번, amcl_pose·costmap은 0.5초마다 발행한다."""
        with self._lock:
            x, y, yaw = self.current_pose
        stamp = self._node.get_clock().now().to_msg()
        transform = TransformStamped()  # map -> base_link
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        self._tf_pub.publish(TFMessage(transforms=[transform]))
        odom = Odometry()  # 속도 0 (vx=0, wz=0)
        odom.header.stamp = stamp  # 정지 확인은 측정 시각이 있는 odom만 근거로 씀
        self._odom_pub.publish(odom)
        if self._ticks == 0:  # costmap은 TRANSIENT_LOCAL이므로 최초 1회만 발행해 GIL 정체를 막음
            self._costmap.header.stamp = stamp
            self._costmap_pub.publish(self._costmap)
        if self._ticks % 10 == 0:  # amcl_pose는 0.5초마다 발행
            amcl = PoseWithCovarianceStamped()
            amcl.header.stamp = stamp
            amcl.header.frame_id = 'map'
            amcl.pose.pose.position.x = x
            amcl.pose.pose.position.y = y
            amcl.pose.pose.orientation = transform.transform.rotation
            amcl.pose.covariance[0] = 0.01  # x 분산(합성값)
            amcl.pose.covariance[7] = 0.01  # y 분산(합성값)
            self._amcl_pub.publish(amcl)
        self._ticks += 1

    def _on_nav_goal(self, goal_request) -> GoalResponse:
        """받은 목표를 기록하고 수락한다."""
        with self._lock:
            self.received_goals.append(goal_request.pose)
        return GoalResponse.ACCEPT

    def _run_for(self, goal_handle, duration_sec: float) -> str:
        """지정 시간 동안 동작을 흉내 내고 'done'/'canceled'/'closing'을 반환한다."""
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            if self._closing.is_set():  # 하네스 종료 중
                return 'closing'
            if goal_handle.is_cancel_requested:  # 취소 요청
                return 'canceled'
            time.sleep(0.02)
        return 'canceled' if goal_handle.is_cancel_requested else 'done'

    def _execute_nav(self, goal_handle) -> NavigateToPose.Result:
        """가짜 주행을 수행하고 성공 시 현재 위치를 목표 좌표로 옮긴다."""
        outcome = self._run_for(goal_handle, self.exec_duration_sec)
        with self._lock:
            mode = self.mode
        if outcome == 'canceled':
            goal_handle.canceled()
        elif outcome == 'closing' or mode == 'abort':
            goal_handle.abort()
        else:
            pose = goal_handle.request.pose.pose
            yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
            with self._lock:  # 도착 위치 반영
                self.current_pose = (pose.position.x, pose.position.y, yaw)
            goal_handle.succeed()
        return NavigateToPose.Result()

    def _execute_spin(self, goal_handle) -> Spin.Result:
        """가짜 제자리 회전을 수행한다."""
        outcome = self._run_for(goal_handle, 0.1)
        if outcome == 'canceled':
            goal_handle.canceled()
        elif outcome == 'closing':
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return Spin.Result()

    def set_mode(self, mode: str) -> None:
        """`NavigateToPose` 응답 모드(`'succeed'` 또는 `'abort'`)를 전환한다."""
        if mode not in ('succeed', 'abort'):
            raise ValueError(f'알 수 없는 모드입니다: {mode}')
        with self._lock:
            self.mode = mode

    def reset_received_goals(self) -> None:
        """수신된 목표 기록 목록을 비운다."""
        with self._lock:
            self.received_goals.clear()

    def get_received_goals(self) -> List[PoseStamped]:
        """지금까지 수신한 `NavigateToPose` 목표 사본 목록을 반환한다."""
        with self._lock:
            return list(self.received_goals)

    def close(self) -> None:
        """실행 중인 콜백이 빨리 끝나도록 종료를 알린다."""
        self._closing.set()

    def destroy(self) -> None:
        """액션 서버와 타이머를 정리한다."""
        self.close()
        self._node.destroy_timer(self._timer)
        self._nav_server.destroy()
        self._spin_server.destroy()


class FakePart1Harness:
    """실물 없이 `/robot1`, `/robot2` 주행 노드(자식 프로세스 격리)와 Fake Nav2 환경을 띄우는 하네스.

    실제 PC A·PC B 환경과 동일하게 각 로봇의 `TraceNavigationNode`를 별도 OS 프로세스로 기동해
    단일 프로세스 Python GIL 경합으로 인한 `RobotPose` 주파수 저하를 제거한다.
    """

    def __init__(
        self,
        zones_file: str,
        robots: Optional[List[str]] = None,
        waypoint_dwell_sec: float = 0.25,
        nav_retry_limit: int = 2,
        nav_retry_wait_sec: float = 0.05,
        nav_exec_duration_sec: float = 0.45,
    ):
        """하네스 설정을 저장한다(실제 노드·프로세스 기동은 `start()`에서 수행)."""
        self.zones_file = zones_file or resolve_default_zones_file()
        self.robots = [r.strip('/') for r in (robots or ['robot1', 'robot2'])]
        self.waypoint_dwell_sec = float(waypoint_dwell_sec)
        self.nav_retry_limit = int(nav_retry_limit)
        self.nav_retry_wait_sec = float(nav_retry_wait_sec)
        self.nav_exec_duration_sec = float(nav_exec_duration_sec)
        self._fake_state = tempfile.mkdtemp(prefix='trace-fake-navigation-')  # 실물 목표 기록과 분리
        self.initial_zones: List[str] = []  # 로봇별 시작 구역(비면 파일의 구역 순서)
        self._executor: Optional[MultiThreadedExecutor] = None
        self._thread: Optional[threading.Thread] = None
        self._nodes: List[Node] = []  # 파괴 대상 노드(Fake Nav2)
        self._procs: Dict[str, subprocess.Popen] = {}  # 로봇별 주행 노드 자식 프로세스
        self._nav_nodes: Dict[str, TraceNavigationNode] = {}  # 하위 호환용(프로세스 격리 시 비어 있음)
        self._fakes: Dict[str, _EmbeddedFakeNav2] = {}
        self._owns_rclpy = False  # 직접 초기화했는지 여부

    def _spawn_nav_process(self, robot: str, enable_validator: bool) -> subprocess.Popen:
        """단일 로봇용 `TraceNavigationNode`를 별도 OS 프로세스로 기동해 `Popen`을 반환한다.

        불변조건:
        - `sys.executable -c 'from trace_navigation.navigation_node import main; main()'`으로 실행한다.
        - `PYTHONPATH` 맨 앞에 현재 로드된 `trace_navigation` 패키지의 상위 디렉터리를 넣어
          `pytest`·`ros2 run` 어느 쪽에서 실행해도 동일 소스가 사용되도록 한다.
        - `--ros-args -r __ns:=/<robot> -r /tf:=tf -r /tf_static:=tf_static` 및 파라미터 오버라이드를 넘긴다.
        """
        package_parent = os.path.dirname(  # 지금 로드된 패키지의 상위 디렉터리
            os.path.dirname(os.path.abspath(trace_navigation.__file__)))
        env = os.environ.copy()  # 부모의 ROS 환경 상속
        env['XDG_STATE_HOME'] = self._fake_state  # 같은 하네스의 자식만 이 실행의 목표 기록을 공유
        env['PYTHONPATH'] = os.pathsep.join(  # 같은 소스를 먼저 찾도록 맨 앞에 추가
            p for p in (package_parent, env.get('PYTHONPATH', '')) if p)
        cmd = [
            sys.executable, '-c',
            'from trace_navigation.navigation_node import main; main()',
            '--ros-args',
            '-r', f'__ns:=/{robot}',  # 로봇 네임스페이스
            '-r', '/tf:=tf',  # 네임스페이스별 TF 사용
            '-r', '/tf_static:=tf_static',
            '-p', f'robot_id:={robot}',
            '-p', f'zones_file:={self.zones_file}',
            '-p', f'enable_path_validator:={str(enable_validator).lower()}',
            '-p', f'waypoint_dwell_sec:={self.waypoint_dwell_sec}',
            '-p', 'scan_step_dwell_sec:=0.05',  # 기본 회전 스캔 활성 상태에서 Fake 하네스 대기 시간 단축
            '-p', f'nav_retry_limit:={self.nav_retry_limit}',
            '-p', f'nav_retry_wait_sec:={self.nav_retry_wait_sec}',
        ]
        return subprocess.Popen(cmd, env=env)  # 출력은 부모 터미널에 표시

    def start(self) -> None:
        """in-process `_EmbeddedFakeNav2`와 로봇별 `TraceNavigationNode` 자식 프로세스를 기동한다.

        주의:
        - `_EmbeddedFakeNav2`들은 `MultiThreadedExecutor(num_threads=4)`로 실행한다.
        - 각 로봇의 주행 노드는 `_spawn_nav_process()`로 별도 프로세스에 기동한다.
        - 기동 실패 시 `self.stop()`을 호출해 자식 프로세스와 노드가 남지 않게 정리한다.
        """
        try:
            zones = {  # 구역 ID -> 구역 설정
                z['zone_id']: z for z in load_zones_config(self.zones_file)['zones']}
            initial_zones = self.initial_zones or list(zones)  # 로봇별 시작 구역
            if not rclpy.ok():  # 바깥에서 초기화하지 않은 경우
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
                self._owns_rclpy = True
            self._executor = MultiThreadedExecutor(num_threads=2)  # Fake Nav2 전용(GIL 경합 완화)
            for index, robot in enumerate(self.robots):
                zone = zones[initial_zones[index % len(initial_zones)]]
                first = zone['search_waypoints'][0]  # 시작 위치
                node = Node('fake_nav2', namespace=f'/{robot}')
                self._nodes.append(node)  # 실패해도 stop()이 파괴하도록 먼저 등록
                fake = _EmbeddedFakeNav2(node, first['x'], first['y'])
                fake.exec_duration_sec = self.nav_exec_duration_sec
                self._fakes[robot] = fake
                self._executor.add_node(node)
            self._thread = _spin_in_thread(self._executor)
            for index, robot in enumerate(self.robots):  # 첫 로봇만 ValidatePath 제공
                self._procs[robot] = self._spawn_nav_process(robot, index == 0)
        except BaseException:  # Ctrl+C 포함: 자식 프로세스를 남기지 않음
            self.stop()
            raise

    def set_robot_nav_mode(self, robot_ns: str, mode: str) -> None:
        """지정 로봇의 Fake Nav2 응답 모드(`'succeed'`/`'abort'`)를 전환한다."""
        self._fakes[robot_ns.strip('/')].set_mode(mode)

    def reset_robot_goals(self, robot_ns: str) -> None:
        """지정 로봇 Fake Nav2의 수신 목표 기록을 비운다."""
        self._fakes[robot_ns.strip('/')].reset_received_goals()

    def get_robot_goals(self, robot_ns: str) -> List[PoseStamped]:
        """지정 로봇 Fake Nav2가 받은 목표 목록을 반환한다."""
        return self._fakes[robot_ns.strip('/')].get_received_goals()

    def stop(self) -> None:
        """자식 프로세스(`SIGINT`→대기→`kill`), 실행기, 모든 노드를 안전하게 종료·해제한다."""
        for proc in self._procs.values():  # Fake Nav2보다 주행 노드를 먼저 종료
            if proc.poll() is not None:  # 이미 종료됨
                continue
            proc.send_signal(signal.SIGINT)  # 정상 종료 요청
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:  # 응답이 없으면 강제 종료
                proc.kill()
                proc.wait(timeout=3.0)
        self._procs.clear()
        for node in self._nav_nodes.values():  # 남은 경로를 먼저 정지
            if self._thread is not None and node.route_executor.get_state() != 'IDLE':
                node.route_executor.handle_nav_control(NavControl.Request.CMD_STOP)
        for fake in self._fakes.values():
            fake.close()
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=5.0)
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        for fake in self._fakes.values():
            fake.destroy()
        for node in self._nav_nodes.values():  # 액션 객체는 명시적으로 해제
            node._execute_route_server.destroy()
            node.nav_wrapper._nav_client.destroy()
            node.nav_wrapper._spin_client.destroy()
        for node in self._nodes:
            node.destroy_node()
        self._nodes, self._nav_nodes, self._fakes = [], {}, {}
        self._executor, self._thread = None, None
        if self._owns_rclpy:  # 직접 초기화한 경우만 종료
            rclpy.try_shutdown()
            self._owns_rclpy = False

    def __enter__(self) -> 'FakePart1Harness':
        """컨텍스트 매니저 진입 시 하네스를 기동한다."""
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        """컨텍스트 매니저 종료 시 하네스를 정리한다."""
        self.stop()


class Part1IntegrationRunner:
    """파트 1 통합 테스트 시나리오(T1~T6)를 실행·판정하는 클라이언트 러너."""

    def __init__(
        self,
        zones_config: dict,
        robots: Optional[List[str]] = None,
        zone_primary: str = 'zone_a',
        zone_secondary: str = 'zone_b',
        guide_zone: str = 'zone_a',
        include_wait_desk: bool = False,
        test_blocked: bool = False,
        timeout_sec: float = 180.0,  # 기본 360도 스캔 포함 시나리오 대기 제한 시간(초)
        fake_harness: Optional[FakePart1Harness] = None,
    ):
        """러너 설정과 ROS 2 클라이언트 노드 연결을 초기화한다."""
        self.robots = [r.strip('/') for r in (robots or ['robot1', 'robot2'])]
        self.zones = {zone['zone_id']: zone for zone in zones_config['zones']}
        self.wait_zones = zones_config.get('user_wait_zones') or []
        # 로봇별 도킹 전 대기 위치(dock_approach_poses) 매핑
        self.dock_poses = {
            str(item['robot_ns']).strip('/'): dict(item['pose'])
            for item in (zones_config.get('dock_approach_poses') or [])
            if item.get('robot_ns') and item.get('pose')
        }
        self.zone_primary = zone_primary
        self.zone_secondary = zone_secondary
        self.guide_zone = guide_zone
        self.include_wait_desk = bool(include_wait_desk)
        self.test_blocked = bool(test_blocked)
        self.timeout_sec = float(timeout_sec)
        self.fake_harness = fake_harness
        self._owns_rclpy = False
        if not rclpy.ok():
            # Ctrl+C 뒤에도 CMD_STOP을 보낼 수 있도록 rclpy 시그널 처리기를 끔
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            self._owns_rclpy = True
        self._node = Node('part1_integration_runner')
        self._pose_lock = threading.Lock()
        self._poses = {r: deque(maxlen=5000) for r in self.robots}  # (수신 시각, msg)
        self._active = {}  # 로봇별 진행 중인 (goal_handle, result_future)
        pose_qos = QoSProfile(  # IF-07 RobotPose QoS
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._action_clients = {}
        self._nav2_clients = {}  # T0 무주행 사전 점검용 Nav2 액션 클라이언트
        self._control_clients = {}
        for robot in self.robots:
            self._node.create_subscription(
                RobotPose, f'/{robot}/robot_pose',
                lambda msg, name=robot: self._on_pose(name, msg), pose_qos)
            self._action_clients[robot] = ActionClient(
                self._node, ExecuteRoute, f'/{robot}/execute_route')
            self._nav2_clients[robot] = ActionClient(
                self._node, NavigateToPose, f'/{robot}/navigate_to_pose')
            self._control_clients[robot] = self._node.create_client(
                NavControl, f'/{robot}/nav_control')
        self._validate_client = self._node.create_client(
            ValidatePath, '/navigation/validate_path')
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._node)
        self._thread = _spin_in_thread(self._executor)

    def _on_pose(self, robot: str, msg: RobotPose) -> None:
        """RobotPose를 수신 시각과 함께 저장한다."""
        with self._pose_lock:
            self._poses[robot].append((time.monotonic(), msg))

    def _pose_history(self, robot: str) -> list:
        """저장된 `(수신 시각, RobotPose)` 목록의 사본을 반환한다."""
        with self._pose_lock:
            return list(self._poses[robot])

    def _clear_poses(self) -> None:
        """모든 로봇의 위치 이력을 비운다."""
        with self._pose_lock:
            for history in self._poses.values():
                history.clear()

    def close(self) -> None:
        """내부 ROS 2 클라이언트 노드와 실행기를 정리한다."""
        if self._node is None:  # 중복 호출 방지
            return
        self._stop_active()  # 종료 전에 남은 주행 정지
        self._executor.shutdown(timeout_sec=5.0)
        self._thread.join(timeout=5.0)
        for client in self._action_clients.values():
            client.destroy()
        for client in self._nav2_clients.values():
            client.destroy()
        self._node.destroy_node()
        self._node = None
        if self._owns_rclpy:
            rclpy.try_shutdown()

    def _call(self, client, request, timeout_sec: float = 10.0, retries: int = 2):
        """멱등 서비스를 호출해 응답을 반환한다(일시 통신 지연 시 최대 retries회 재시도)."""
        last_error = ''  # 마지막 실패 사유 저장
        for attempt in range(retries + 1):  # 최초 시도 1회 + 재시도 retries회
            if not client.wait_for_service(timeout_sec=5.0):  # 서비스 준비 대기
                last_error = f'서비스를 찾지 못했습니다: {client.srv_name}'
            else:
                future = client.call_async(request)  # 비동기 서비스 요청 전송
                if _wait_for(future.done, timeout_sec):  # 지정 시간 내 응답 확인
                    return future.result()  # 응답 수신 성공 시 즉시 반환
                last_error = f'서비스 응답 시간 초과: {client.srv_name}'
            if attempt < retries:  # 남은 재시도가 있으면 짧게 대기 후 재호출
                time.sleep(0.3)
        raise RuntimeError(last_error)  # 모든 시도 실패 시 마지막 오류 전달

    def _nav_control(self, robot: str, command: int):
        """`NavControl` 명령을 보내고 응답을 반환한다."""
        request = NavControl.Request()
        request.command = command
        request.reason = 'part1 integration test'
        return self._call(self._control_clients[robot], request)

    def _zone_points(self, *zone_ids: str) -> list:
        """구역들의 탐색 웨이포인트를 `(zone_id, PoseStamped)` 목록으로 만든다."""
        return [
            (zone_id, make_pose_stamped(p['x'], p['y'], p.get('yaw', 0.0)))
            for zone_id in zone_ids
            for p in self.zones[zone_id]['search_waypoints']
        ]

    def _send_goal(self, robot: str, task_type: int, points: list):
        """Goal을 보내고 `(result_future, feedback 목록)`을 반환한다."""
        client = self._action_clients[robot]
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{robot}: execute_route 서버를 찾지 못했습니다.')
        goal = ExecuteRoute.Goal()
        goal.mission_id = 'part1-integration'
        goal.task_type = task_type
        goal.zone_ids = [zone_id for zone_id, _ in points]
        goal.waypoints = [pose for _, pose in points]
        feedback = []
        send = client.send_goal_async(
            goal, feedback_callback=lambda m: feedback.append(m.feedback))
        if not _wait_for(send.done, 10.0):
            # 늦게 수락되면 혼자 주행하지 않도록 취소
            send.add_done_callback(
                lambda f: f.result().accepted and f.result().cancel_goal_async())
            raise RuntimeError(f'{robot}: Goal 수락 응답 시간 초과')
        handle = send.result()
        if not handle.accepted:
            raise RuntimeError(f'{robot}: Goal이 거부됐습니다.')
        result_future = handle.get_result_async()
        self._active[robot] = (handle, result_future)  # 실패 시 정지 대상
        return result_future, feedback

    def _await_result(self, robot: str, result_future) -> ExecuteRoute.Result:
        """액션 결과를 기다린다(시간 초과 시 RuntimeError, 정지는 정리 단계에서 수행)."""
        if not _wait_for(result_future.done, self.timeout_sec):
            raise RuntimeError(f'{robot}: {self.timeout_sec}초 안에 결과가 오지 않았습니다.')
        self._active.pop(robot, None)
        return result_future.result().result

    def _run_goal(self, robot: str, task_type: int, points: list) -> ExecuteRoute.Result:
        """Goal 전송부터 결과 수신까지 한 번에 수행한다."""
        result_future, _ = self._send_goal(robot, task_type, points)
        return self._await_result(robot, result_future)

    def _stop_active(self) -> None:
        """끝나지 않은 Goal이 있으면 CMD_STOP과 Action Cancel로 정지시킨다."""
        for robot, (handle, result_future) in list(self._active.items()):
            if not result_future.done():
                try:
                    response = self._nav_control(robot, NavControl.Request.CMD_STOP)
                    if not response.success:
                        print(f'[경고] {robot} 정지 실패: {response.message}', file=sys.stderr)
                except Exception as exc:  # 서비스 실패 시에도 Cancel 시도
                    print(f'[경고] {robot} 정지 요청 실패: {exc}', file=sys.stderr)
                handle.cancel_goal_async()
                _wait_for(result_future.done, 10.0)
            self._active.pop(robot, None)

    @staticmethod
    def _make_result(
        scenario_id: str,
        title: str,
        failures: list,
        started: float,
        detail: str,
        metrics: Dict[str, Any],
    ) -> ScenarioResult:
        """실패 사유 목록이 비어 있으면 PASS인 `ScenarioResult`를 만든다."""
        return ScenarioResult(
            scenario_id,
            title,
            STATUS_FAIL if failures else STATUS_PASS,
            round(time.monotonic() - started, 3),
            '; '.join(failures) if failures else detail,
            metrics,
        )

    def run_scenarios(self, scenario_ids: List[str]) -> List[ScenarioResult]:
        """지정한 시나리오 ID 목록(`['T0', 'T1', ...]`)을 순서대로 실행하고 결과 목록을 반환한다."""
        handlers = {
            'T0': self.run_t0_preflight,
            'T1': self.run_t1_robot_pose,
            'T2': self.run_t2_validate_path,
            'T3': self.run_t3_single_search,
            'T4': self.run_t4_nav_control,
            'T5': self.run_t5_guide_and_blocked,
            'T6': self.run_t6_dual_robots,
            'T7': self.run_t7_return_dock,
        }
        results = []
        for raw_id in scenario_ids:
            scenario_id = raw_id.strip().upper()
            started = time.monotonic()
            try:
                results.append(handlers[scenario_id]())
            except Exception as exc:  # 한 시나리오의 오류가 다음 실행을 막지 않음
                results.append(self._make_result(
                    scenario_id, '실행 오류', [f'{type(exc).__name__}: {exc}'],
                    started, '', {}))
            finally:
                self._stop_active()  # 남은 주행 정지(Ctrl+C 포함)
        return results

    def run_t0_preflight(self) -> ScenarioResult:
        """T0: 무주행 사전 점검 — 액션·서비스 서버 준비 상태 및 `RobotPose` 수렴 여부만 확인한다.

        점검 항목(로봇 이동 명령 없음):
        1) `/{robot}/execute_route` 액션 서버
        2) `/{robot}/nav_control` 서비스 서버
        3) `/navigation/validate_path` 전역 서비스 서버
        4) `/{robot}/navigate_to_pose` (Nav2) 액션 서버 (미기동 시 `export TRACE_ROOT=<저장소경로>` 및 `nav2.launch.py` 안내)
        5) `/{robot}/robot_pose` 수신 및 `is_localized=True`, `0.0 <= position_covariance <= MAX_AMCL_COV` (실패 시 RViz `2D Pose Estimate` 안내)
        """
        started = time.monotonic()
        failures, metrics = [], {}

        def _ready(name: str) -> bool:
            """최신 RobotPose가 수렴 상태이고 공분산이 상한 이내인지 확인한다."""
            history = self._pose_history(name)
            if not history:  # 아직 미수신
                return False
            last = history[-1][1]
            return bool(
                last.is_localized and 0.0 <= last.position_covariance <= MAX_AMCL_COV)

        metrics['validate_path'] = self._validate_client.wait_for_service(timeout_sec=10.0)
        if not metrics['validate_path']:
            failures.append('/navigation/validate_path 서비스가 없습니다.')
        for robot in self.robots:  # 서버 존재만 확인하고 Goal은 보내지 않음
            checks = {
                'execute_route': self._action_clients[robot].wait_for_server(timeout_sec=10.0),
                'nav_control': self._control_clients[robot].wait_for_service(timeout_sec=5.0),
                'navigate_to_pose': self._nav2_clients[robot].wait_for_server(timeout_sec=5.0),
            }
            metrics[robot] = checks
            if not checks['execute_route']:
                failures.append(f'{robot}: execute_route 액션 서버가 없습니다.')
            if not checks['nav_control']:
                failures.append(f'{robot}: nav_control 서비스가 없습니다.')
            if not checks['navigate_to_pose']:
                failures.append(
                    f'{robot}: navigate_to_pose(Nav2) 액션 서버가 없습니다. '
                    '`export TRACE_ROOT=<저장소경로>` 후 nav2.launch.py를 기동하십시오.')
        _wait_for(lambda: all(_ready(r) for r in self.robots), 10.0)  # 위치 수렴 대기
        for robot in self.robots:
            history = self._pose_history(robot)
            if not history:
                metrics[robot]['pose_received'] = False
                failures.append(f'{robot}: robot_pose 미수신')
                continue
            last = history[-1][1]  # 최신 위치
            metrics[robot].update({
                'pose_received': True,
                'is_localized': bool(last.is_localized),
                'position_covariance': round(float(last.position_covariance), 4),
            })
            if not last.is_localized:
                failures.append(
                    f'{robot}: is_localized=False. RViz의 `2D Pose Estimate`로 '
                    '초기 위치를 지정하십시오.')
            if not 0.0 <= last.position_covariance <= MAX_AMCL_COV:
                failures.append(
                    f'{robot}: position_covariance={last.position_covariance:.3f} '
                    f'(허용 0~{MAX_AMCL_COV})')
        return self._make_result(
            'T0', '무주행 사전 점검', failures, started, '서버·위치 준비 확인', metrics)

    def run_t1_robot_pose(self) -> ScenarioResult:
        """T1(`NAV-F01`): 대상 로봇들의 `/{ns}/robot_pose` 수신(1.5초), 주파수(Hz), `frame_id=='map'`, `is_localized`, `zone_id` 검증."""
        started = time.monotonic()
        _wait_for(  # 노드 발견·위치 수렴 대기
            lambda: all(
                any(m.is_localized for _, m in self._pose_history(r))
                for r in self.robots),
            10.0,
        )
        time.sleep(POSE_SETTLE_SEC)  # 수렴 직후의 불규칙한 수신 간격 제외
        self._clear_poses()
        time.sleep(POSE_SAMPLE_SEC)  # 측정 구간
        failures, metrics = [], {'min_hz': MIN_POSE_HZ, 'sample_sec': POSE_SAMPLE_SEC}
        expected = (self.zone_primary, self.zone_secondary)
        for index, robot in enumerate(self.robots):
            history = self._pose_history(robot)
            if len(history) < 2:
                failures.append(f'{robot}: robot_pose 미수신')
                continue
            hz = (len(history) - 1) / max(history[-1][0] - history[0][0], 1e-6)
            last = history[-1][1]
            metrics[robot] = {
                'hz': round(hz, 2),
                'is_localized': bool(last.is_localized),
                'zone_id': last.zone_id,
                'position_covariance': round(float(last.position_covariance), 4),
            }
            if hz < MIN_POSE_HZ:
                failures.append(f'{robot}: {hz:.1f}Hz < {MIN_POSE_HZ}Hz')
            if not last.is_localized:
                failures.append(f'{robot}: is_localized=False')
            if last.header.frame_id != 'map':  # 메시지 좌표계
                failures.append(f'{robot}: header.frame_id={last.header.frame_id!r}')
            if last.map_pose.header.frame_id != 'map':  # 위치 좌표계
                failures.append(
                    f'{robot}: map_pose.header.frame_id={last.map_pose.header.frame_id!r}')
            # 실물은 구역 밖(빈 문자열)에 있을 수 있어 Fake에서만 기대 구역과 비교
            if self.fake_harness is not None and index < 2:
                if last.zone_id != expected[index]:
                    failures.append(f'{robot}: zone_id={last.zone_id!r}, 기대 {expected[index]}')
            elif last.zone_id and last.zone_id not in self.zones:
                failures.append(f'{robot}: 알 수 없는 zone_id={last.zone_id!r}')
        return self._make_result(
            'T1', 'RobotPose 수신', failures, started, '수신·수렴 확인', metrics)

    def run_t2_validate_path(self) -> ScenarioResult:
        """T2(`NAV-F05`): T2a(`zones.yaml` 좌표 + Fake 점유 셀 보정 1:1 순서 보존) 및 T2b(지도 밖 `OUT_OF_MAP_PROBE_XY` 거부) 검증."""
        started = time.monotonic()
        points = [
            (p.pose.position.x, p.pose.position.y)
            for _, p in self._zone_points(*self.zones)
        ]
        # Fake 환경에서만 점유 블록 좌표(2.0, 2.0)를 추가(실물 지도는 x <= 0.407m 범위)
        if self.fake_harness is not None:
            points.append(OCCUPIED_PROBE_XY)  # 점유 셀 보정 확인
        request = ValidatePath.Request()
        request.raw_points = [Point(x=float(x), y=float(y)) for x, y in points]
        deadline = time.monotonic() + 10.0  # costmap 수신 대기 한도
        response = self._call(self._validate_client, request)
        while (not response.valid and '아직 수신되지' in response.message
                and time.monotonic() < deadline):
            time.sleep(0.2)
            response = self._call(self._validate_client, request)
        failures = []
        metrics = {'input_count': len(points), 'output_count': len(response.valid_waypoints)}
        if not response.valid:
            failures.append(f'valid=False: {response.message}')
        elif len(response.valid_waypoints) != len(points):
            failures.append('입력과 출력 좌표 수가 다릅니다.')
        else:
            shifts = [  # 같은 순번끼리의 이동 거리
                math.hypot(w.pose.position.x - x, w.pose.position.y - y)
                for (x, y), w in zip(points, response.valid_waypoints)
            ]
            metrics['max_snap_m'] = round(max(shifts), 3)
            if self.fake_harness is not None:
                metrics['probe_snap_m'] = round(shifts[-1], 3)
            if max(shifts) > SNAP_TOLERANCE_M:
                failures.append(f'보정 거리 {max(shifts):.2f}m 초과(순서 또는 보정 오류)')
            if self.fake_harness is not None and shifts[-1] <= 0.01:
                failures.append('점유 셀 좌표가 보정되지 않았습니다.')
        probe = ValidatePath.Request()  # T2b: 지도 밖 좌표
        probe.raw_points = [
            Point(x=float(OUT_OF_MAP_PROBE_XY[0]), y=float(OUT_OF_MAP_PROBE_XY[1]))]
        rejected = self._call(self._validate_client, probe)
        metrics['out_of_map_valid'] = bool(rejected.valid)
        if rejected.valid is not False:
            failures.append('지도 밖 좌표를 거부하지 않았습니다.')
        if not rejected.message.strip():
            failures.append('지도 밖 거부 사유(message)가 비어 있습니다.')
        return self._make_result(
            'T2', 'ValidatePath', failures, started, '순서 보존·보정·지도 밖 거부 확인', metrics)

    def run_t3_single_search(self) -> ScenarioResult:
        """T3(`NAV-F02`): 첫 번째 로봇에 `zone_primary` `TASK_SEARCH` 전송 후 완료, 피드백 순서, `verified_zones` 검증."""
        started = time.monotonic()
        points = self._zone_points(self.zone_primary)
        future, feedback = self._send_goal(
            self.robots[0], ExecuteRoute.Goal.TASK_SEARCH, points)
        result = self._await_result(self.robots[0], future)
        indices = list(dict.fromkeys(  # 처음 등장한 순서를 유지하며 중복 제거
            int(f.current_waypoint_index) for f in feedback))
        failures = []
        if indices != list(range(len(points))):
            failures.append(f'피드백 순서={indices}, 기대 {list(range(len(points)))}')
        if result.status != ExecuteRoute.Result.STATUS_COMPLETED:
            failures.append(f'status={result.status}: {result.message}')
        if list(result.verified_zones) != [self.zone_primary]:
            failures.append(f'verified_zones={list(result.verified_zones)}')
        metrics = {
            'status': int(result.status),
            'verified_zones': list(result.verified_zones),
            'unverified_zones': list(result.unverified_zones),
            'feedback_indices': indices,
        }
        return self._make_result('T3', '단일 구역 탐색', failures, started, '탐색 완료', metrics)

    def run_t4_nav_control(self) -> ScenarioResult:
        """T4: T4a(`CMD_PAUSE` -> `CMD_RESUME` 완료) 및 T4b(`CMD_STOP` -> `STATUS_CANCELED`, 미확인 구역) 검증."""
        started = time.monotonic()
        robot = self.robots[0]
        zone_ids = [self.zone_primary, self.zone_secondary]
        points = self._zone_points(*zone_ids)
        failures, metrics = [], {}

        # T4a: 일시정지 후 재개
        future, feedback = self._send_goal(robot, ExecuteRoute.Goal.TASK_PATROL, points)
        if not _wait_for(lambda: bool(feedback), 10.0):
            raise RuntimeError('T4a: 피드백이 오지 않았습니다.')
        time.sleep(0.2)  # 주행 중 개입
        paused = self._nav_control(robot, NavControl.Request.CMD_PAUSE)
        if not paused.success:
            failures.append(f'T4a PAUSE 실패: {paused.message}')
        time.sleep(0.5)  # 정지 상태 유지
        resumed = self._nav_control(robot, NavControl.Request.CMD_RESUME)
        if not resumed.success:
            failures.append(f'T4a RESUME 실패: {resumed.message}')
            self._stop_active()  # 재개 불가 시 바로 정지
        result = self._await_result(robot, future)
        metrics['t4a_status'] = int(result.status)
        metrics['t4a_verified_zones'] = list(result.verified_zones)
        if result.status != ExecuteRoute.Result.STATUS_COMPLETED:
            failures.append(f'T4a status={result.status}: {result.message}')
        if list(result.verified_zones) != zone_ids:
            failures.append(f'T4a verified_zones={list(result.verified_zones)}')

        # T4b: 정지
        future, feedback = self._send_goal(robot, ExecuteRoute.Goal.TASK_PATROL, points)
        if not _wait_for(lambda: bool(feedback), 10.0):
            raise RuntimeError('T4b: 피드백이 오지 않았습니다.')
        time.sleep(0.2)  # 주행 중 개입
        requested = time.monotonic()
        stopped = self._nav_control(robot, NavControl.Request.CMD_STOP)
        metrics['t4b_stop_response_sec'] = round(time.monotonic() - requested, 3)
        if not stopped.success:
            failures.append(f'T4b STOP 실패: {stopped.message}')
        result = self._await_result(robot, future)
        metrics['t4b_status'] = int(result.status)
        metrics['t4b_unverified_zones'] = list(result.unverified_zones)
        if result.status != ExecuteRoute.Result.STATUS_CANCELED:
            failures.append(f'T4b status={result.status}: {result.message}')
        if not result.unverified_zones:
            failures.append('T4b unverified_zones가 비어 있습니다.')
        return self._make_result(
            'T4', '일시정지·재개·정지', failures, started, 'PAUSE/RESUME/STOP 확인', metrics)

    def run_t5_guide_and_blocked(self) -> ScenarioResult:
        """T5: T5a(`TASK_GUIDE_PICKUP` 선택 + `TASK_GUIDE_ESCORT`) 및 T5b(차단 `STATUS_BLOCKED`) 검증."""
        started = time.monotonic()
        robot = self.robots[0]
        failures, metrics = [], {}
        desk = next((z for z in self.wait_zones if z.get('zone_id') == 'wait_desk'), None)
        pose = (desk or {}).get('pose') or {}
        xyz = [float(pose.get(k, 0.0)) for k in ('x', 'y', 'yaw')]
        if desk is not None and (self.include_wait_desk or any(xyz)):  # (0,0,0)은 임시 좌표
            result = self._run_goal(
                robot, ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
                [('wait_desk', make_pose_stamped(*xyz))])
            metrics['t5a_pickup_status'] = int(result.status)
            if result.status != ExecuteRoute.Result.STATUS_COMPLETED:
                failures.append(f'PICKUP status={result.status}: {result.message}')
        else:
            metrics['t5a_pickup_status'] = STATUS_SKIPPED
        safe = self.zones[self.guide_zone]['safe_arrival_pose']
        result = self._run_goal(
            robot, ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
            [(self.guide_zone, make_pose_stamped(safe['x'], safe['y'], safe.get('yaw', 0.0)))])
        metrics['t5a_escort_status'] = int(result.status)
        if result.status != ExecuteRoute.Result.STATUS_COMPLETED:
            failures.append(f'ESCORT status={result.status}: {result.message}')

        if self.fake_harness is None and not self.test_blocked:
            metrics['t5b_status'] = STATUS_SKIPPED  # 장애물 없이 실물 차단 시험 불가
            detail = '길안내 완료, T5b 차단 시험은 SKIPPED'
        else:
            try:
                if self.fake_harness is not None:
                    self.fake_harness.set_robot_nav_mode(robot, 'abort')
                result = self._run_goal(
                    robot, ExecuteRoute.Goal.TASK_PATROL,
                    self._zone_points(self.zone_primary))
            finally:
                if self.fake_harness is not None:
                    self.fake_harness.set_robot_nav_mode(robot, 'succeed')
            metrics['t5b_status'] = int(result.status)
            metrics['t5b_unverified_zones'] = list(result.unverified_zones)
            if result.status != ExecuteRoute.Result.STATUS_BLOCKED:
                failures.append(f'T5b status={result.status}: {result.message}')
            if not result.unverified_zones:
                failures.append('T5b unverified_zones가 비어 있습니다.')
            detail = '길안내 완료, 차단 보고 확인'
        return self._make_result('T5', '길안내·차단', failures, started, detail, metrics)

    def _min_distance(self, first: str, second: str) -> Tuple[Optional[float], int]:
        """두 로봇의 위치 이력에서 `(최단 거리 m, 비교 표본 수)`를 계산한다."""
        others = self._pose_history(second)
        best, count, cursor = None, 0, 0
        for stamp, msg in self._pose_history(first):
            while cursor + 1 < len(others) and others[cursor + 1][0] <= stamp:
                cursor += 1  # stamp 직전의 상대 표본
            if not others or abs(others[cursor][0] - stamp) > PAIR_MAX_GAP_SEC:
                continue
            other = others[cursor][1]
            if not (msg.is_localized and other.is_localized):  # 미수렴 좌표 제외
                continue
            a, b = msg.map_pose.pose.position, other.map_pose.pose.position
            distance = math.hypot(a.x - b.x, a.y - b.y)
            best = distance if best is None else min(best, distance)
            count += 1
        return best, count

    def run_t6_dual_robots(self) -> ScenarioResult:
        """T6: 2대 동시 `ExecuteRoute` 주행, 최단 로봇 간 거리(`min_inter_robot_dist_m`) 측정 및 완료 검증."""
        started = time.monotonic()
        if len(self.robots) < 2:
            return ScenarioResult(
                'T6', '2대 동시 주행', STATUS_SKIPPED, 0.0, '로봇이 1대라 실행하지 않음')
        pairs = list(zip(self.robots[:2], (self.zone_primary, self.zone_secondary)))
        self._clear_poses()
        futures = {
            robot: self._send_goal(
                robot, ExecuteRoute.Goal.TASK_SEARCH, self._zone_points(zone))[0]
            for robot, zone in pairs
        }
        failures, metrics = [], {}
        for robot, zone in pairs:
            result = self._await_result(robot, futures[robot])
            metrics[f'{robot}_status'] = int(result.status)
            if (result.status != ExecuteRoute.Result.STATUS_COMPLETED
                    or list(result.verified_zones) != [zone]):
                failures.append(f'{robot}: status={result.status} {result.message}')
        distance, count = self._min_distance(self.robots[0], self.robots[1])
        metrics['min_inter_robot_dist_m'] = None if distance is None else round(distance, 3)
        metrics['distance_samples'] = count
        if distance is None:
            failures.append('로봇 간 거리를 계산할 위치 표본이 없습니다.')
        return self._make_result(
            'T6', '2대 동시 주행', failures, started, '2대 완료·거리 측정', metrics)

    def run_t7_return_dock(self) -> ScenarioResult:
        """T7(`NAV-F08`): `TASK_RETURN_DOCK(5)`로 `dock_approach_poses` 복귀 완료(T7a) 및 차단 시 `STATUS_BLOCKED`(T7b) 검증.

        주의:
        - 물리 도크 접속(`/dock`)은 수행하지 않고 충전기 앞 대기 위치(`dock_approach_poses`)까지만 이동한다.
        - T7a: 대상 로봇별 `dock_approach_poses` 좌표로 `TASK_RETURN_DOCK(5)`를 전송(2대면 동시 전송)해
          `STATUS_COMPLETED` 및 `verified_zones == ['dock_approach']`를 확인한다.
        - T7b: `self.fake_harness is not None` 또는 `self.test_blocked`일 때 `self.robots[0]` 차단 모드로
          `STATUS_BLOCKED` 및 `unverified_zones == ['dock_approach']`를 확인하고 `finally`에서 모드를 복구한다.
        """
        started = time.monotonic()
        title = '도크 앞 복귀·차단'
        missing = [r for r in self.robots if r not in self.dock_poses]
        if missing:  # 좌표가 하나라도 없으면 아무 로봇도 움직이지 않음
            return self._make_result(
                'T7', title, [f'dock_approach_poses에 좌표가 없습니다: {missing}'],
                started, '', {})
        points = {  # 로봇별 복귀 목표 1개
            robot: [('dock_approach', make_pose_stamped(
                self.dock_poses[robot]['x'], self.dock_poses[robot]['y'],
                self.dock_poses[robot].get('yaw', 0.0)))]
            for robot in self.robots
        }
        task = ExecuteRoute.Goal.TASK_RETURN_DOCK
        failures, metrics = [], {}

        # T7a: 모든 Goal을 먼저 보낸 뒤 결과를 기다려 동시에 복귀
        futures = {r: self._send_goal(r, task, points[r])[0] for r in self.robots}
        for robot in self.robots:
            result = self._await_result(robot, futures[robot])
            metrics[f'{robot}_t7a_status'] = int(result.status)
            if result.status != ExecuteRoute.Result.STATUS_COMPLETED:
                failures.append(f'{robot}: T7a status={result.status}: {result.message}')
            if list(result.verified_zones) != ['dock_approach']:
                failures.append(f'{robot}: T7a verified_zones={list(result.verified_zones)}')

        # T7b: 첫 번째 로봇의 차단 보고
        if self.fake_harness is None and not self.test_blocked:
            metrics['t7b_status'] = STATUS_SKIPPED  # 장애물 없이 실물 차단 시험 불가
            detail = '도크 앞 복귀 완료, T7b 차단 시험은 SKIPPED'
        else:
            robot = self.robots[0]
            try:
                if self.fake_harness is not None:
                    self.fake_harness.set_robot_nav_mode(robot, 'abort')
                result = self._run_goal(robot, task, points[robot])
            finally:
                if self.fake_harness is not None:  # 실패해도 모드 복구
                    self.fake_harness.set_robot_nav_mode(robot, 'succeed')
            metrics['t7b_status'] = int(result.status)
            metrics['t7b_unverified_zones'] = list(result.unverified_zones)
            if result.status != ExecuteRoute.Result.STATUS_BLOCKED:
                failures.append(f'T7b status={result.status}: {result.message}')
            if list(result.unverified_zones) != ['dock_approach']:
                failures.append(f'T7b unverified_zones={list(result.unverified_zones)}')
            detail = '도크 앞 복귀 완료, 차단 보고 확인'
        return self._make_result('T7', title, failures, started, detail, metrics)


def write_artifacts(
    output_dir: str,
    results: List[ScenarioResult],
    meta: Dict[str, Any],
) -> None:
    """통합 테스트 결과를 `results.csv`, `summary.json`, `README.md`로 저장한다.

    입력: 출력 디렉터리 경로, `ScenarioResult` 목록, 실행 메타정보 dict
    주의: 개인 경로는 `_sanitize_text()`로 비식별화하고, 기존 파일이 없는 새 실행 ID 폴더 사용을 권장한다.
    """
    os.makedirs(output_dir, exist_ok=True)
    zones_file = str(meta.get('zones_file') or '')  # 실행에 사용한 구역 파일
    snapshots = []  # (저장 이름, 원본 경로)
    if os.path.isfile(zones_file):
        snapshots.append(('zones_used.yaml', zones_file))
        nav2_file = os.path.join(os.path.dirname(zones_file), 'nav2.yaml')  # 인접 설정
        if os.path.isfile(nav2_file):
            snapshots.append(('nav2_used.yaml', nav2_file))
    names = ARTIFACT_NAMES + tuple(name for name, _ in snapshots)
    existing = [n for n in names if os.path.exists(os.path.join(output_dir, n))]
    if existing:  # 기존 실험 기록은 덮어쓰지 않음
        raise FileExistsError(f'이미 결과 파일이 있습니다: {existing}')
    counts = {
        status: sum(1 for r in results if r.status == status)
        for status in (STATUS_PASS, STATUS_FAIL, STATUS_SKIPPED)
    }

    table = io.StringIO()  # CSV 본문
    writer = csv.writer(table, lineterminator='\n')
    writer.writerow(
        ['scenario_id', 'title', 'status', 'duration_sec', 'detail', 'metrics'])
    for r in results:
        writer.writerow([
            r.scenario_id, r.title, r.status, r.duration_sec, r.detail,
            json.dumps(r.metrics, ensure_ascii=False),
        ])

    summary = json.dumps(
        {'meta': meta, 'counts': counts, 'results': [asdict(r) for r in results]},
        ensure_ascii=False, indent=2, default=str)

    lines = ['# 파트 1 통합 테스트 결과', '']
    lines.append(
        '실물 없이 Fake Nav2로 실행한 합성 결과이며 실측값이 아닙니다.'
        if meta.get('mode') == 'fake_harness'
        else '실행 모드와 조건은 아래 실행 정보를 확인하십시오.')
    mode_flag = ' --fake-harness' if meta.get('mode') == 'fake_harness' else ''
    lines += [
        '', '## 목적', '',
        '파트 1 주행 노드의 위치 발행, 좌표 검증, 경로 실행·제어, 도크 앞 복귀를 '
        '한 번에 확인합니다.',
        '', '## 담당 파트', '', '파트 1 (주행·내비게이션)',
        '', '## 판정 기준 (NAV-F01~NAV-F08)', '',
        '| 시나리오 | 요구사항 ID | PASS 조건 |',
        '|---|---|---|',
        '| T0 | - | 액션·서비스 서버 준비, 위치 수렴, 공분산 상한 이내(이동 명령 없음) |',
        f'| T1 | NAV-F01 | robot_pose {MIN_POSE_HZ}Hz 이상, map 좌표계, 위치 수렴, 구역 ID |',
        f'| T2 | NAV-F05 | 좌표 수·순서 보존, 보정 {SNAP_TOLERANCE_M}m 이내, 지도 밖 거부 |',
        '| T3 | NAV-F02, NAV-F03 | 탐색 완료, 피드백 순서, verified_zones 일치 |',
        '| T4 | NAV-F03, NAV-F04 | 일시정지 후 재개 완료, 정지 시 CANCELED와 미확인 구역 |',
        '| T5 | NAV-F03, NAV-F06, NAV-F07 | 길안내 완료, 차단 시험 시 재시도 한도 후 BLOCKED |',
        '| T6 | - | 두 로봇 동시 탐색 완료, 로봇 간 거리 측정 |',
        '| T7 | NAV-F08 | 도크 앞 대기 위치 복귀 완료, 차단 시험 시 BLOCKED |',
        '',
        '※ T0·T6은 실물 사전 점검 및 2대 동시 주행 안전성 확인 항목이며, '
        'T4·T5의 상세 검증 기준은 `experiments/criteria/01_navigation.md`를 따릅니다.',
        '', '## 재현 방법', '',
        '같은 커밋에서 ROS 2 환경을 불러온 뒤 새 출력 폴더를 지정해 실행합니다.',
        '실물 로봇과 섞이지 않도록 Fake 실행은 별도의 `ROS_DOMAIN_ID`를 사용합니다.',
        '',
        f'    ros2 run trace_navigation part1_integration_test{mode_flag} '
        '--output-dir <새 폴더>',
    ]
    lines += ['', '## 실행 정보', '']
    lines += [  # 설정 사본은 summary.json에만 저장
        f'- {key}: {value}' for key, value in meta.items() if key != 'zones_config']
    lines += ['', '## 결과', '']
    lines.append(', '.join(f'{k} {v}건' for k, v in counts.items()))
    lines += ['', '| ID | 항목 | 결과 | 소요(초) | 내용 |', '|---|---|---|---|---|']
    for r in results:
        detail = r.detail.replace('|', '/').replace('\n', ' ')  # 표 깨짐 방지
        lines.append(
            f'| {r.scenario_id} | {r.title} | {r.status} | {r.duration_sec} | {detail} |')
    lines += [
        '', '## 근거 파일', '',
        '- `results.csv`: 시나리오별 결과와 측정값',
        '- `summary.json`: 실행 정보, 설정 사본, 결과 전체']
    lines += [  # 실제로 저장하는 설정 사본만 표시
        f'- `{name}`: 저장 시점의 설정 파일 사본(개인 경로 비식별화)'
        for name, _ in snapshots]
    if any(name == 'nav2_used.yaml' for name, _ in snapshots):
        lines.append(
            '- `nav2_used.yaml`은 구역 파일과 같은 폴더의 `nav2.yaml`이며, '
            '실행 중인 Nav2가 이 값을 읽었는지는 확인하지 않았습니다.')
    lines.append('')

    contents = [table.getvalue(), summary + '\n', '\n'.join(lines)]
    for _, source in snapshots:  # 설정 원본 읽기
        with open(source, encoding='utf-8') as stream:
            contents.append(stream.read())
    for name, content in zip(names, contents):
        with open(os.path.join(output_dir, name), 'x', encoding='utf-8') as stream:
            stream.write(_sanitize_text(content))  # 개인 경로 비식별화


def _git_info(*args: str) -> str:
    """현재 작업 디렉터리의 git 정보를 읽는다(실패 시 '확인 불가')."""
    try:
        output = subprocess.run(
            ['git', *args], capture_output=True, text=True, timeout=5, check=True)
    except (OSError, subprocess.SubprocessError):
        return '확인 불가'
    return output.stdout.strip() or '없음'


def _parse_args(argv=None) -> argparse.Namespace:
    """CLI 인자를 파싱한다."""
    parser = argparse.ArgumentParser(
        description='TRACE 파트 1 통합 테스트(T1~T6) 실행 및 기록 생성기')
    parser.add_argument(
        '--robots',
        default='robot1,robot2',
        help='쉼표로 구분한 대상 로봇 네임스페이스(기본: robot1,robot2)',
    )
    parser.add_argument(
        '--scenarios',
        default=DEFAULT_SCENARIOS,
        help=f'실행할 시나리오 목록(기본: {DEFAULT_SCENARIOS})',
    )
    parser.add_argument(
        '--preflight',
        action='store_true',
        help='무주행 사전 점검 모드(T0, T1, T2만 실행, 이동 명령 없음)',
    )
    parser.add_argument(
        '--zones-file',
        default='',
        help='zones.yaml 경로(비어 있으면 자동 탐색)',
    )
    parser.add_argument(
        '--zone-primary',
        default='zone_a',
        help='기본 탐색 구역 ID(기본: zone_a)',
    )
    parser.add_argument(
        '--zone-secondary',
        default='zone_b',
        help='보조 탐색/2대 동시 주행용 구역 ID(기본: zone_b)',
    )
    parser.add_argument(
        '--guide-zone',
        default='zone_a',
        help='T5 길안내 safe_arrival_pose 대상 구역 ID(기본: zone_a)',
    )
    parser.add_argument(
        '--include-wait-desk',
        action='store_true',
        help='wait_desk가 (0,0,0)이어도 T5a TASK_GUIDE_PICKUP을 강제 실행',
    )
    parser.add_argument(
        '--test-blocked',
        action='store_true',
        help='실물 환경에서 T5b 경로 차단 시험을 활성화(장애물 배치 상태에서만 사용)',
    )
    parser.add_argument(
        '--fake-harness',
        action='store_true',
        help='실물 없이 내장 Fake Nav2 + TraceNavigationNode 하네스로 T1~T6 실행',
    )
    parser.add_argument(
        '--output-dir',
        default='',
        help='결과(results.csv, summary.json, README.md)를 저장할 폴더 경로',
    )
    parser.add_argument(
        '--timeout-sec',
        type=float,
        default=180.0,
        help='각 시나리오 액션 대기 제한 시간(초, 기본: 180.0)',
    )
    return parser.parse_args(argv)


def main(argv=None) -> int:
    """CLI 진입점: 인자를 해석해 통합 테스트를 실행하고 실패가 없으면 0, 있으면 1을 반환한다."""
    args = _parse_args(argv)
    robots = [r.strip().strip('/') for r in args.robots.split(',') if r.strip().strip('/')]
    # --preflight 지정 시 이동 없는 T0, T1, T2만 실행한다.
    scenarios = (
        list(PREFLIGHT_SCENARIOS)
        if args.preflight
        else [x.strip().upper() for x in args.scenarios.split(',') if x.strip()]
    )
    zones_file = args.zones_file or resolve_default_zones_file()
    try:
        config = load_zones_config(zones_file)
        known = {zone['zone_id'] for zone in config['zones']}
        unknown = {args.zone_primary, args.zone_secondary, args.guide_zone} - known
        if unknown:
            raise ValueError(f'zones.yaml에 없는 구역입니다: {sorted(unknown)}')
        if not robots or not scenarios:
            raise ValueError('--robots와 --scenarios는 비울 수 없습니다.')
        if args.output_dir and any(  # 주행 전에 덮어쓰기 여부 확인
                os.path.exists(os.path.join(args.output_dir, n)) for n in ARTIFACT_NAMES):
            raise FileExistsError('출력 폴더에 이미 결과가 있습니다. 새 폴더를 지정하십시오.')
    except (OSError, ValueError) as exc:
        print(f'설정 오류: {exc}', file=sys.stderr)
        return 1

    started_at = datetime.now().astimezone()
    meta = {
        'run_id': started_at.strftime('%Y%m%d-%H%M%S'),
        'started_at': started_at.isoformat(timespec='seconds'),
        'mode': 'fake_harness' if args.fake_harness else 'real_robot',
        'command': ' '.join(
            ['part1_integration_runner', *(sys.argv[1:] if argv is None else argv)]),
        'settings': vars(args),
        'zones_file': zones_file,
        'zones_config': config,
        'platform': platform.platform(),
        'ros_distro': os.environ.get('ROS_DISTRO', '확인 불가'),
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '미설정'),
        'git_branch': _git_info('rev-parse', '--abbrev-ref', 'HEAD'),
        'git_commit': _git_info('rev-parse', 'HEAD'),
        'git_uncommitted': _git_info('status', '--porcelain'),
    }

    results: List[ScenarioResult] = []
    try:
        harness = None
        if args.fake_harness:
            harness = FakePart1Harness(zones_file, robots)
            harness.initial_zones = [args.zone_primary, args.zone_secondary]
        with harness or contextlib.nullcontext():
            runner = Part1IntegrationRunner(
                config, robots, args.zone_primary, args.zone_secondary, args.guide_zone,
                args.include_wait_desk, args.test_blocked, args.timeout_sec, harness)
            try:
                for scenario_id in scenarios:  # 중단 시 완료분을 남기도록 하나씩 실행
                    results += runner.run_scenarios([scenario_id])
                    last = results[-1]
                    print(f'[{last.status}] {last.scenario_id} {last.title} '
                          f'({last.duration_sec}s): {last.detail}')
            finally:
                runner.close()
    except KeyboardInterrupt:
        results.append(ScenarioResult(
            'RUN', '실행 중단', STATUS_FAIL, 0.0, '사용자 중단(Ctrl+C)'))
    except Exception as exc:  # 기동 실패도 기록으로 남김
        results.append(ScenarioResult(
            'RUN', '실행 오류', STATUS_FAIL, 0.0, f'{type(exc).__name__}: {exc}'))
        print(f'실행 오류: {exc}', file=sys.stderr)

    failed = sum(1 for r in results if r.status == STATUS_FAIL)
    print(f'총 {len(results)}건, FAIL {failed}건')
    if args.output_dir:
        meta['finished_at'] = datetime.now().astimezone().isoformat(timespec='seconds')
        try:
            write_artifacts(args.output_dir, results, meta)
            print(f'기록 저장: {args.output_dir}')
        except OSError as exc:
            print(f'기록 저장 실패: {exc}', file=sys.stderr)
            return 1
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
