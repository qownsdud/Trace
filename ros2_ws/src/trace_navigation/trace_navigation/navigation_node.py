"""TRACE 파트 1 분산 주행 제어 노드 진입점 (`navigation_node`).

PC A (`/robot1`)와 PC B (`/robot2`)가 동일 바이너리로 네임스페이스만 바꿔 실행한다:
    # PC A (/robot1, 전역 ValidatePath 활성)
    ros2 run trace_navigation navigation_node --ros-args -r __ns:=/robot1 \
        -p robot_id:=robot1 -p enable_path_validator:=true

    # PC B (/robot2, 전역 ValidatePath 비활성 대기)
    ros2 run trace_navigation navigation_node --ros-args -r __ns:=/robot2 \
        -p robot_id:=robot2 -p enable_path_validator:=false

주의:
- `trace_params.yaml`에 아직 신규 키가 없어도 모든 파라미터 기본값으로 즉시 기동된다.
- TF 리매핑(`/tf -> tf`, `/tf_static -> tf_static`)은 런치/CLI 인자로 로봇 네임스페이스에 맞춘다.
"""
import os
from pathlib import Path
import sys
from typing import Optional

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl

from trace_navigation.control_link import CONTROL_LINK_TIMEOUT_SEC, ControlLinkMonitor
from trace_navigation.nav_client_wrapper import NavClientWrapper, ODOM_FRESH_SEC
from trace_navigation.path_validator import PathValidator
from trace_navigation.pose_bridge import PoseBridge
from trace_navigation.route_executor import NAV_EXECUTOR_THREADS, RouteExecutor
from trace_navigation.safe_shutdown import run_until_shutdown


def resolve_default_zones_file(anchor_file: str = __file__) -> str:
    """`zones.yaml` 기본 경로를 패키지 share와 워크스페이스 상대 경로 순으로 탐색한다.

    입력: 기준 파일 경로(`anchor_file`, 기본값 현재 모듈 `__file__`)
    출력: 존재하는 `zones.yaml` 절대 경로 문자열(찾지 못하면 빈 문자열)
    탐색 순서:
    1) `get_package_share_directory('trace_bringup')/config/zones.yaml`
    2) `anchor_file` 상위 디렉터리를 순회하며
       `src/trace_bringup/config/zones.yaml` 또는
       `ros2_ws/src/trace_bringup/config/zones.yaml` 존재 여부 확인
    """
    try:  # 1) 설치된 trace_bringup 패키지 share
        share_file = os.path.join(
            get_package_share_directory('trace_bringup'), 'config', 'zones.yaml')
        if os.path.isfile(share_file):
            return os.path.abspath(share_file)
    except Exception:  # 패키지 미설치·환경 미설정이면 워크스페이스 탐색으로 진행
        pass
    relative_paths = (  # 2) 워크스페이스 기준 상대 경로 후보
        os.path.join('src', 'trace_bringup', 'config', 'zones.yaml'),
        os.path.join('ros2_ws', 'src', 'trace_bringup', 'config', 'zones.yaml'),
    )
    directory = os.path.dirname(os.path.abspath(anchor_file))  # 탐색 시작 위치
    while True:
        for relative in relative_paths:
            candidate = os.path.join(directory, relative)
            if os.path.isfile(candidate):  # 처음 찾은 파일 사용
                return candidate
        parent = os.path.dirname(directory)  # 한 단계 위
        if parent == directory:  # 파일시스템 루트까지 확인
            return ''
        directory = parent


class TraceNavigationNode(Node):
    """단일 로봇의 `ExecuteRoute`, `NavControl`, `RobotPose`, (선택) `ValidatePath`를 묶는 노드."""

    def __init__(self, node_name: str = 'trace_navigation_node', **kwargs):
        """파라미터를 선언하고 하위 모듈·서비스·액션 서버를 구성한다."""
        super().__init__(node_name, **kwargs)

        # 네임스페이스 기반 기본 robot_id 추출(예: '/robot1' -> 'robot1')
        ns_clean = self.get_namespace().strip('/')
        default_robot_id = ns_clean if ns_clean else 'robot1'

        # SSOT 및 실물 확인값 기반 파라미터 선언(trace_params.yaml 미동기화 대비 기본값 내장)
        self.declare_parameter('robot_id', default_robot_id)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('zones_file', '')
        self.declare_parameter('enable_path_validator', False)
        self.declare_parameter('nav_retry_limit', 3)
        self.declare_parameter('nav_retry_wait_sec', 2.0)
        self.declare_parameter('nav_response_timeout_sec', 10.0)  # 공유기 순간 지연 대비 Nav2 응답 대기 여유
        self.declare_parameter('stop_confirm_timeout_sec', 1.5)
        self.declare_parameter('verify_odom_stop', True)
        self.declare_parameter('odom_fresh_sec', ODOM_FRESH_SEC)  # 정지 근거로 쓰는 odom의 최대 나이(초)
        self.declare_parameter('control_link_timeout_sec', CONTROL_LINK_TIMEOUT_SEC)  # 관제 단절 판정(초)
        self.declare_parameter('waypoint_dwell_sec', 2.0)
        self.declare_parameter('enable_waypoint_scan', True)  # 웨이포인트 도착 시 기본 360도 회전 스캔 활성화
        self.declare_parameter('scan_yaw_steps', 4)
        self.declare_parameter('scan_step_dwell_sec', 2.0)
        self.declare_parameter('spin_time_allowance_sec', 10.0)
        self.declare_parameter('stop_wait_timeout_sec', 12.0)  # PAUSE/STOP 정지 완료 대기 여유(nav_response_timeout_sec 이상)
        self.declare_parameter('pose_publish_hz', 15.0)
        self.declare_parameter('max_amcl_cov', 0.5)
        self.declare_parameter('tf_stale_sec', 5.0)  # 공유기 짧은 지연 시 미정합 오탐 방지
        self.declare_parameter('zone_match_radius_m', 1.2)
        self.declare_parameter('validate_snap_radius_m', 0.5)
        self.declare_parameter('validate_fallback_clearance_m', 0.30)

        self._cb_group = ReentrantCallbackGroup()
        self.nav_wrapper: Optional[NavClientWrapper] = None
        self.route_executor: Optional[RouteExecutor] = None
        self.pose_bridge: Optional[PoseBridge] = None
        self.path_validator: Optional[PathValidator] = None
        self._execute_route_server: Optional[ActionServer] = None
        self._nav_control_service = None

        def _param(name: str):
            """선언한 파라미터의 현재 값을 읽는다."""
            return self.get_parameter(name).value

        # 구역 파일 미지정 시 패키지 share 또는 워크스페이스 상대 경로에서 zones.yaml을 탐색한다.
        zones_file = _param('zones_file')
        if not zones_file:
            zones_file = resolve_default_zones_file(__file__)
            if not zones_file:
                self.get_logger().warning('zones.yaml을 찾지 못했습니다.')

        # 미확인 Nav2 목표는 같은 로봇의 주행 프로세스를 재시작해도 확인할 수 있어야 한다.
        state_root = Path(os.environ.get('XDG_STATE_HOME') or Path.home() / '.local' / 'state')
        goal_journal = state_root / 'trace' / 'navigation' / (ns_clean or '_root') / 'goals.sqlite3'
        # Nav2 호출기
        self.nav_wrapper = NavClientWrapper(
            self,
            retry_limit=_param('nav_retry_limit'),
            retry_wait_sec=_param('nav_retry_wait_sec'),
            response_timeout_sec=_param('nav_response_timeout_sec'),
            stop_confirm_timeout_sec=_param('stop_confirm_timeout_sec'),
            verify_odom_stop=_param('verify_odom_stop'),
            odom_fresh_sec=_param('odom_fresh_sec'),
            goal_journal_path=str(goal_journal),  # 네임스페이스별로 같은 로컬 기록을 다시 연다.
        )
        # 관제 생존 감시(기존 /mission/ui_state 구독)
        self.control_link = ControlLinkMonitor(self, _param('control_link_timeout_sec'))
        # 경로 실행기
        self.route_executor = RouteExecutor(
            self,
            self.nav_wrapper,
            waypoint_dwell_sec=_param('waypoint_dwell_sec'),
            enable_waypoint_scan=_param('enable_waypoint_scan'),
            scan_yaw_steps=_param('scan_yaw_steps'),
            scan_step_dwell_sec=_param('scan_step_dwell_sec'),
            spin_time_allowance_sec=_param('spin_time_allowance_sec'),
            stop_wait_timeout_sec=_param('stop_wait_timeout_sec'),  # 정지 완료 대기 시간 주입
            link_monitor=self.control_link,  # 경로 실행 중 관제 단절 감시
        )
        # RobotPose 발행기
        self.pose_bridge = PoseBridge(
            self,
            _param('robot_id'),
            map_frame=_param('map_frame'),
            base_frame=_param('base_frame'),
            publish_hz=_param('pose_publish_hz'),
            max_amcl_cov=_param('max_amcl_cov'),
            tf_stale_sec=_param('tf_stale_sec'),
            zone_match_radius_m=_param('zone_match_radius_m'),
            zones_file=zones_file,
        )
        # 좌표 검증기(활성화한 노드만 전역 서비스 노출)
        self.path_validator = PathValidator(
            self,
            enable_service=_param('enable_path_validator'),
            map_frame=_param('map_frame'),
            snap_radius_m=_param('validate_snap_radius_m'),
            fallback_clearance_m=_param('validate_fallback_clearance_m'),
        )
        # 경로 실행 액션 서버
        self._execute_route_server = ActionServer(
            self,
            ExecuteRoute,
            'execute_route',
            execute_callback=self._on_execute,
            goal_callback=self._on_goal_request,
            cancel_callback=self._on_cancel_request,
            callback_group=self._cb_group,
        )
        # 일시정지·재개·정지 서비스
        self._nav_control_service = self.create_service(
            NavControl,
            'nav_control',
            self._on_nav_control,
            callback_group=self._cb_group,
        )

    def _on_goal_request(self, goal_request: ExecuteRoute.Goal) -> GoalResponse:
        """`ExecuteRoute` Goal 수락/거부를 판정하고 수락 시 원자적으로 슬롯을 예약한다."""
        accepted, message = self.route_executor.reserve_goal(goal_request)
        if not accepted:
            self.get_logger().warning(f'ExecuteRoute 거부: {message}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel_request(self, goal_handle) -> CancelResponse:
        """외부 Action Cancel 요청을 수락한다(실제 정지는 `execute()`에서 확인)."""
        self.get_logger().info('ExecuteRoute 취소 요청을 수락합니다.')
        return CancelResponse.ACCEPT

    def _on_execute(self, goal_handle) -> ExecuteRoute.Result:
        """`ExecuteRoute` Goal 본문 실행을 위임한다."""
        return self.route_executor.execute(goal_handle)  # 실행기에 위임

    def _on_nav_control(
        self,
        request: NavControl.Request,
        response: NavControl.Response,
    ) -> NavControl.Response:
        """`NavControl` 서비스(`CMD_PAUSE`/`RESUME`/`STOP`) 요청을 처리한다."""
        response.success, response.message = (
            self.route_executor.handle_nav_control(
                request.command, request.reason))
        return response


def main(args=None) -> None:
    """노드를 실행하고, 종료 신호를 받으면 정지를 확인한 뒤 끝낸다.

    주의: 정지를 확인하지 못하면 종료 코드 3으로 끝나 성공으로 처리되지 않는다.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)  # 정지 전에 통신이 닫히지 않게 함
    node = None
    code, error = 0, None
    try:
        node = TraceNavigationNode()
        executor = MultiThreadedExecutor(num_threads=NAV_EXECUTOR_THREADS)  # 명령이 겹쳐도 통신을 처리
        executor.add_node(node)
        code, error = run_until_shutdown(
            executor, node.route_executor.shutdown_stop, node.get_logger())
    except KeyboardInterrupt:  # 노드를 만드는 중의 Ctrl+C. 아직 경로를 받을 수 없음
        pass
    finally:
        if node is not None:
            node.control_link.close()  # 구독 스레드를 먼저 끝내야 통신을 안전하게 닫을 수 있음
            node.nav_wrapper.close_goal_journal()  # 실행기를 멈춘 뒤 닫고 미확인 기록은 남긴다.
            node.destroy_node()
        rclpy.try_shutdown()
    if error is not None:  # 콜백 예외는 숨기지 않음
        raise error
    if code:
        sys.exit(code)
