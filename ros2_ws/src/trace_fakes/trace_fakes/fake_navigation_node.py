"""로봇 없이 실제 주행 노드와 같은 인터페이스를 제공하는 가짜 주행 노드다.

경로 실행 규칙은 실제 trace_navigation의 RouteExecutor를 그대로 쓴다.
Nav2로 이동하는 부분만 시간에 따라 위치를 바꾸는 계산으로 대신한다.
"""
import math  # 방향과 각도를 계산한다.
import sys  # 종료 코드를 전달한다.
import threading  # 여러 콜백이 위치를 함께 쓸 때 보호한다.
import time  # 이동 시간을 잰다.

from nav_msgs.msg import Odometry  # GUIDE 시험 전용 가짜 정지 증거다.
from geometry_msgs.msg import PoseStamped  # 지도 위의 위치와 방향이다.
from rcl_interfaces.msg import ParameterDescriptor  # 파라미터의 성질을 정한다.
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # 액션 서버를 만든다.
from rclpy.callback_groups import ReentrantCallbackGroup  # 콜백을 동시에 처리하게 한다.
from rclpy.node import Node  # ROS 2 노드의 기본 클래스다.
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # 통신 방식을 정한다.
from trace_interfaces.action import ExecuteRoute  # 경로 실행 액션이다.
from trace_interfaces.msg import RobotPose  # 로봇 위치 메시지다.
from trace_interfaces.srv import NavControl, ValidatePath  # 주행 제어와 경로 확인 서비스다.
from trace_navigation.control_link import CONTROL_LINK_TIMEOUT_SEC, ControlLinkMonitor  # 실제 관제 감시다.
from trace_navigation.nav_client_wrapper import (  # 실제 노드와 같은 결과 형식을 쓴다.
    ERR_NAV_FAILED,  # 주행 실패 코드
    ERR_PATH_BLOCKED,  # 길 막힘 코드
    NavCallResult,  # 이동 한 번의 결과
    OUTCOME_BLOCKED,  # 길 막힘
    OUTCOME_CANCELED,  # 취소나 일시 정지
    OUTCOME_FAILED,  # 주행 실패
    OUTCOME_SUCCEEDED,  # 도착
)
from trace_navigation.pose_bridge import load_zone_points, match_zone_id  # 현재 구역을 찾는다.
from trace_navigation.route_executor import RouteExecutor  # 실제 경로 실행 규칙이다.
import yaml  # zones.yaml을 읽는다.

from trace_fakes.common import (  # 가짜 노드가 함께 쓰는 기능이다.
    declare_zones_file,  # 구역 파일 경로 읽기
    ensure_no_server,  # 이미 켜진 서버 확인
    FakeStartError,  # 시작할 수 없을 때의 오류
    robot_id_from_namespace,  # 로봇 이름 읽기
    run_node,  # 노드 실행
    SERVER_CHECK_SEC,  # 서버 확인 시간
    watch_duplicate_server,  # 켠 뒤의 서버 확인
)

# 이동 중 위치를 다시 계산하는 간격(초)이다.
MOVE_STEP_SEC = 0.05
# 위치 발행 주기(Hz)다. 설계 범위 10~20Hz의 아래쪽 값이다.
POSE_HZ = 10.0
# 길 막힘과 실패를 흉내 낼 때 멈추는 지점이다. 0.5는 이동 구간의 절반이다.
STOP_RATIO = 0.5


# 기능: zones.yaml에서 로봇의 도킹 전 위치를 읽는다.
# 입력: 구역 파일 경로, 로봇 이름. 출력: [x, y, yaw]. 해당 로봇이 없으면 None.
def load_dock_pose(zones_file, robot_id):
    # 한글 주석이 있는 파일이므로 UTF-8로 연다.
    with open(zones_file, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    # 로봇별로 적힌 위치를 살펴본다.
    for dock in data.get('dock_approach_poses', []):
        # 같은 로봇의 위치를 찾으면 돌려준다.
        if dock['robot_ns'] == robot_id:
            return [dock['pose']['x'], dock['pose']['y'], dock['pose']['yaw']]
    # 적혀 있지 않은 로봇이다.
    return None


# 기능: Nav2 대신 로봇의 위치를 직선으로 옮긴다. 실제 NavClientWrapper와 같은 함수를 제공한다.
# 입력: 노드, 시작 위치 [x, y, yaw]. 출력: 이동 결과(NavCallResult)와 현재 위치.
class FakeMover:
    """시간에 따라 위치를 바꾸는 가짜 이동 기능이다."""

    # 기능: 시작 위치를 저장한다.
    # 입력: 노드, 시작 위치. 출력: 없음.
    def __init__(self, node, start_pose):
        # 파라미터를 읽을 때 쓴다.
        self._node = node
        # 위치를 읽고 쓰는 일이 겹치지 않게 한다.
        self._lock = threading.Lock()
        # 정수로 적은 값도 실수로 바꿔 저장한다.
        self._pose = tuple(float(value) for value in start_pose)
        # 현재 순번과 작업 종류를 알려 줄 경로 실행기다. 만든 뒤에 연결한다.
        self.route_executor = None

    # 기능: 현재 위치를 읽는다.
    # 입력: 없음. 출력: (x, y, yaw).
    def get_pose(self):
        # 이동 스레드가 바꾸는 중에는 기다린다.
        with self._lock:
            return self._pose

    # 기능: 현재 위치를 바꾼다.
    # 입력: x, y(m), yaw(rad). 출력: 없음.
    def _set_pose(self, x, y, yaw):
        # 세 값이 한 번에 바뀌게 한다.
        with self._lock:
            self._pose = (x, y, yaw)

    # 기능: 이번 웨이포인트에서 길 막힘이나 실패를 흉내 낼지 정한다.
    # 입력: 없음(파라미터와 현재 순번 사용). 출력: OUTCOME_BLOCKED, OUTCOME_FAILED, OUTCOME_SUCCEEDED 중 하나.
    def _planned_outcome(self):
        # 도크 복귀는 길 막힘 뒤의 동작이므로 따로 정한다.
        if self.route_executor.current_task() == ExecuteRoute.Goal.TASK_RETURN_DOCK:
            blocked = self._node.get_parameter('block_return_dock').value
            return OUTCOME_BLOCKED if blocked else OUTCOME_SUCCEEDED
        # 지금 가는 웨이포인트의 순번이다.
        index = self.route_executor.get_current_index()
        # 길 막힘을 먼저 확인한다.
        if index == self._node.get_parameter('block_at').value:
            return OUTCOME_BLOCKED
        # 주행 실패를 확인한다.
        if index == self._node.get_parameter('fail_at').value:
            return OUTCOME_FAILED
        # 정한 순번이 아니면 도착한다.
        return OUTCOME_SUCCEEDED

    # 기능: 목표까지 직선으로 이동한다. 실제 노드의 send_goal과 같은 자리에 쓰인다.
    # 입력: 목표 위치, 중단할지 알려 주는 함수. 출력: 이동 결과.
    # 주의: 일시 정지하면 그 자리에 멈추고, 재개하면 멈춘 자리에서 같은 목표로 다시 이동한다.
    def send_goal(self, pose, should_cancel=lambda: False, on_feedback=None):
        # 출발 위치다.
        start_x, start_y, _ = self.get_pose()
        # 목표 위치다.
        goal_x, goal_y = pose.pose.position.x, pose.pose.position.y
        # 이동하는 동안 바라볼 방향이다.
        heading = math.atan2(goal_y - start_y, goal_x - start_x)
        # 이번 이동의 결과를 미리 정한다.
        outcome = self._planned_outcome()
        # 도착하지 못할 때는 중간까지만 이동한다.
        end_ratio = 1.0 if outcome == OUTCOME_SUCCEEDED else STOP_RATIO
        # 웨이포인트 하나를 이동하는 시간이다.
        travel_sec = self._node.get_parameter('travel_sec').value
        # 이동을 시작한 시각이다.
        began = time.monotonic()
        # 정한 지점에 닿을 때까지 위치를 조금씩 바꾼다.
        while True:
            # 일시 정지, 정지, 취소 요청이 오면 바로 멈춘다.
            if should_cancel():
                return NavCallResult(OUTCOME_CANCELED, message='이동을 멈췄습니다.')
            # 노드가 종료 중이면 이동을 끝낸다.
            if not self._node.context.ok():
                return NavCallResult(OUTCOME_FAILED, ERR_NAV_FAILED, '노드가 종료됐습니다.')
            # 지난 시간이다.
            elapsed = time.monotonic() - began
            # 이동 시간이 0 이하면 바로 도착한 것으로 본다.
            ratio = elapsed / travel_sec if travel_sec > 0 else 1.0
            # 멈출 지점을 넘지 않게 한다.
            ratio = min(ratio, end_ratio)
            # 출발점과 목표 사이의 위치를 계산한다.
            self._set_pose(
                start_x + (goal_x - start_x) * ratio,  # x
                start_y + (goal_y - start_y) * ratio,  # y
                heading,  # 이동 방향
            )
            # 정한 지점에 닿았으면 반복을 끝낸다.
            if ratio >= end_ratio:
                break
            # 다음 계산까지 기다린다.
            time.sleep(MOVE_STEP_SEC)
        # 중간에서 길이 막힌 것으로 끝낸다.
        if outcome == OUTCOME_BLOCKED:
            return NavCallResult(outcome, ERR_PATH_BLOCKED, '가짜 길 막힘입니다.')
        # 중간에서 주행이 실패한 것으로 끝낸다.
        if outcome == OUTCOME_FAILED:
            return NavCallResult(outcome, ERR_NAV_FAILED, '가짜 주행 실패입니다.')
        # 목표의 방향을 사원수에서 yaw로 바꾼다. 지도 위에서는 z와 w만 쓴다.
        goal_yaw = 2.0 * math.atan2(pose.pose.orientation.z, pose.pose.orientation.w)
        # 도착한 뒤에는 목표가 정한 방향을 본다.
        self._set_pose(goal_x, goal_y, goal_yaw)
        # 도착을 알린다.
        return NavCallResult(OUTCOME_SUCCEEDED, message='도착했습니다.')

    # 기능: 실제 NavClientWrapper처럼 정지 확인 결과를 알려 준다.
    # 입력: 없음(장애 주입 파라미터 사용). 출력: (정지 확인 여부, 이유).
    # 주의: 실제 odom 판정이 아니다. send_goal이 끝나면 가짜 위치가 바뀌지 않아 정지로 본다.
    def wait_stopped(self):
        # 정지 근거를 잃은 상황을 주입하면 확인에 실패한다.
        if self._node.get_parameter('lose_stop_evidence').value:
            return False, '가짜 odom 끊김입니다.'
        return True, ''

    # 기능: 끝내지 못한 Nav2 목표가 있는지 알려 준다.
    # 입력: 대기 시간(초, 쓰지 않음). 출력: 항상 (True, ''). 가짜 이동은 send_goal이 끝나면 남지 않는다.
    def cancel_leftovers(self, _timeout_sec):
        return True, ''


# 기능: 실제 RouteExecutor에 작업 종류를 읽는 함수만 더한다. 경로 규칙은 모두 실제 코드를 그대로 쓴다.
# 입력과 출력은 RouteExecutor와 같다.
class FakeRouteExecutor(RouteExecutor):
    """실행 중인 작업 종류를 알려 주는 경로 실행기다."""

    # 기능: 실행 중인 작업 종류를 알려 준다.
    # 입력: 없음. 출력: TASK_* 값.
    def current_task(self):
        # 실제 실행기가 저장한 현재 목표에서 읽는다.
        return self._active_goal_handle.request.task_type


# 기능: 로봇 한 대의 위치 발행, 경로 실행, 주행 제어, 경로 확인을 제공한다.
# 입력: 서버 확인 시간(초), Node에 전달할 값. 출력: ROS 2 토픽, 서비스, 액션.
class FakeNavigationNode(Node):
    """시험용 가짜 주행 노드다."""

    # 기능: 파라미터를 읽고 겹치는 서버가 없을 때만 서버를 연다.
    # 입력: 서버 확인 시간, Node 인자. 출력: 없음(시작할 수 없으면 FakeStartError).
    def __init__(self, check_sec=SERVER_CHECK_SEC, **kwargs):
        # 실제 노드와 구분되는 이름을 쓴다.
        super().__init__('fake_navigation_node', **kwargs)
        # 메시지에 넣을 로봇 이름이다.
        self._robot_id = self.declare_parameter('robot_id', robot_id_from_namespace(self)).value
        # 구역 파일 경로다.
        zones_file = declare_zones_file(self)
        # 정하지 않은 상태와 정수 입력을 모두 받을 수 있게 한다.
        any_type = ParameterDescriptor(dynamic_typing=True)
        # 시작 위치를 따로 정했는지 읽는다. 없으면 도킹 전 위치를 쓴다.
        start_pose = self.declare_parameter('start_pose', None, any_type).value
        if start_pose is None:
            start_pose = load_dock_pose(zones_file, self._robot_id)
        # 시작 위치를 알 수 없으면 켜지 않는다.
        if start_pose is None or len(start_pose) != 3:
            raise FakeStartError(f'{self._robot_id}의 시작 위치가 없습니다. start_pose:=[x, y, yaw]로 정하세요.')
        # 웨이포인트 하나를 이동하는 시간(초)이다.
        self.declare_parameter('travel_sec', 2.0)
        # 이 순번에서 길이 막힌다. 음수면 막히지 않는다.
        self.declare_parameter('block_at', -1)
        # 도크로 돌아가는 길도 막을지 정한다.
        self.declare_parameter('block_return_dock', False)
        # 이 순번에서 주행이 실패한다. 음수면 실패하지 않는다.
        self.declare_parameter('fail_at', -1)
        # false로 바꾸면 위치 발행을 멈춘다.
        self.declare_parameter('publish_pose', True)
        # 장애 주입: false면 위치 추정이 풀린 것으로 알린다.
        self.declare_parameter('is_localized', True)
        # 장애 주입: true면 CMD_STOP에 정지 확인 실패로 답하고 경로를 그대로 둔다.
        self.declare_parameter('reject_stop', False)
        # 장애 주입: true면 정지 근거(odom)를 잃은 것처럼 정지 확인에 실패한다.
        self.declare_parameter('lose_stop_evidence', False)
        # 장애 주입: 이 번호의 NavControl 명령을 값이 바뀔 때까지 처리하지도 답하지도 않는다. 음수면 끈다.
        self.declare_parameter('hold_command', -1)
        # 실제 주행 노드와 같은 관제 단절 판정 시간(초)이다.
        link_timeout = self.declare_parameter('control_link_timeout_sec', CONTROL_LINK_TIMEOUT_SEC).value
        self.declare_parameter('reject_pause', False)  # GUIDE 정지 오류를 주입한다.
        self.declare_parameter('publish_guide_odom', False)  # 기존 FAKE 구성에서는 발행하지 않는다.
        # 전체에서 하나만 있어야 하는 경로 확인 서비스를 열지 정한다.
        use_validator = self.declare_parameter('enable_path_validator', False).value

        # 이 노드가 열 서비스다.
        services = {'nav_control': NavControl}
        # 경로 확인을 켠 로봇만 전역 서비스를 연다.
        if use_validator:
            services['/navigation/validate_path'] = ValidatePath
        # 서버를 열기 전에 실제 노드가 켜져 있는지 확인한다.
        ensure_no_server(self, {'execute_route': ExecuteRoute}, services, check_sec)

        # 위치마다 구역 이름을 붙일 때 쓰는 지점 목록이다.
        self._zone_points = load_zone_points(zones_file)
        # 가짜 이동 기능을 만든다.
        self._mover = FakeMover(self, start_pose)
        # 도착 후 관찰 시간 없이 다음 지점으로 가게 한다.
        self._link = ControlLinkMonitor(self, link_timeout)
        # 관제가 끊기면 실제 노드와 같은 규칙으로 경로를 끝낸다.
        self._route = FakeRouteExecutor(self, self._mover, waypoint_dwell_sec=0.0, link_monitor=self._link)
        # run_node가 종료 전에 부를 정지 함수다.
        self.safe_stop = self._route.shutdown_stop
        # 이동 기능이 현재 순번과 작업 종류를 읽을 수 있게 연결한다.
        self._mover.route_executor = self._route

        # 주행 중에도 다른 요청을 처리하게 한다.
        group = ReentrantCallbackGroup()
        # 설계와 같은 위치 토픽 통신 방식이다.
        pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,  # 최근 메시지만 보관
            depth=5,  # 보관할 개수
            reliability=ReliabilityPolicy.BEST_EFFORT,  # 놓친 메시지는 다시 보내지 않음
        )
        # 위치 토픽을 연다.
        self._pose_publisher = self.create_publisher(RobotPose, 'robot_pose', pose_qos)
        self._guide_odom_pub = None  # 시험에서 기능을 켤 때만 가짜 odom 토픽을 생성한다.
        # 정지 중에도 같은 주기로 발행한다.
        self.create_timer(1.0 / POSE_HZ, self._publish_pose, callback_group=group)
        # 경로 실행 액션을 연다.
        self._route_server = ActionServer(
            self,  # 이 노드
            ExecuteRoute,  # 액션 종류
            'execute_route',  # 액션 이름
            execute_callback=self._route.execute,  # 실제 실행 규칙
            goal_callback=self._on_goal,  # 수락 여부
            cancel_callback=lambda _: CancelResponse.ACCEPT,  # 취소는 항상 받는다.
            callback_group=group,  # 동시에 처리
        )
        # 일시 정지, 재개, 정지 서비스를 연다.
        self.create_service(NavControl, 'nav_control', self._on_nav_control, callback_group=group)
        # 경로 확인을 켠 로봇만 서비스를 연다.
        if use_validator:
            self.create_service(
                ValidatePath,  # 서비스 종류
                '/navigation/validate_path',  # 두 로봇이 함께 쓰는 이름
                self._on_validate_path,  # 처리 함수
                callback_group=group,  # 동시에 처리
            )
        # 늦게 나타난 실제 노드가 있으면 가짜 노드를 끝낸다.
        watch_duplicate_server(self, ['execute_route'], services)
        # 실제 노드로 착각하지 않게 알린다.
        self.get_logger().warning(f'가짜 노드: {self._robot_id}의 주행을 흉내 냅니다. 실제 로봇은 움직이지 않습니다.')

    # 기능: 액션을 없앤 뒤 노드를 정리한다.
    # 입력: 없음. 출력: 없음.
    def destroy_node(self):
        # 관제 감시 스레드를 먼저 끝낸다. 만들기 전에 실패했으면 건너뛴다.
        if hasattr(self, '_link'):
            self._link.close()
        # 서버를 열기 전에 실패했으면 없앨 액션이 없다.
        if hasattr(self, '_route_server'):
            self._route_server.destroy()
        # 나머지는 기본 방법으로 정리한다.
        super().destroy_node()

    # 기능: 경로 목표를 받을지 정하고, 받으면 다른 목표가 끼어들지 못하게 자리를 예약한다.
    # 입력: ExecuteRoute 목표. 출력: 수락 또는 거부.
    def _on_goal(self, goal):
        # 실제 주행 노드와 같은 함수로 검사와 예약을 한 번에 한다.
        accepted, reason = self._route.reserve_goal(goal)
        # 거부한 이유를 로그에 남긴다.
        if not accepted:
            self.get_logger().warning(f'ExecuteRoute 거부: {reason}')
        # 검사 결과를 액션 응답으로 바꾼다.
        return GoalResponse.ACCEPT if accepted else GoalResponse.REJECT

    # 기능: 일시 정지, 재개, 정지 요청을 처리한다.
    # 입력: NavControl 요청. 출력: 성공 여부와 설명.
    def _on_nav_control(self, request, response):
        # 무응답을 주입한 동안에는 기다린다. 풀리면 늦게 도착한 명령처럼 처리한다.
        while request.command == self.get_parameter('hold_command').value and self.context.ok():
            time.sleep(MOVE_STEP_SEC)
        # 정지 실패를 주입한 동안에는 정지 명령을 실행하지 않는다.
        if request.command == NavControl.Request.CMD_STOP and self.get_parameter('reject_stop').value:
            response.success, response.message = False, '정지 미확인: 가짜 정지 실패입니다.'
            return response
        if request.command == NavControl.Request.CMD_PAUSE and self.get_parameter('reject_pause').value:
            response.success, response.message = False, '정지 미확인: 가짜 PAUSE 실패입니다.'
            return response
        # 실제 주행 노드와 같은 규칙으로 처리한다.
        response.success, response.message = self._route.handle_nav_control(request.command, request.reason)
        return response

    # 기능: 받은 좌표를 그대로 갈 수 있는 경로로 돌려준다.
    # 입력: ValidatePath 요청. 출력: 유효 여부와 웨이포인트.
    # 주의: 벽이나 장애물을 검사하지 않는다.
    def _on_validate_path(self, request, response):
        # 좌표를 순서대로 웨이포인트로 바꾼다.
        for point in request.raw_points:
            waypoint = PoseStamped()  # 방향은 지도 오른쪽(yaw 0)이 기본이다.
            waypoint.header.frame_id = 'map'  # 지도 기준 좌표
            waypoint.header.stamp = self.get_clock().now().to_msg()  # 만든 시각
            waypoint.pose.position = point  # 받은 좌표 그대로
            response.valid_waypoints.append(waypoint)  # 결과에 추가
        # 좌표가 하나도 없으면 갈 곳이 없다.
        response.valid = bool(request.raw_points)
        # 검사하지 않았다는 사실을 함께 알린다.
        response.message = '가짜 확인: 지도를 검사하지 않았습니다.' if response.valid else '좌표가 비어 있습니다.'
        return response

    # 기능: 현재 위치를 발행한다.
    # 입력: 없음(타이머가 호출). 출력: RobotPose 메시지.
    def _publish_pose(self):
        # 통신 끊김을 흉내 내는 동안에는 보내지 않는다.
        if not self.get_parameter('publish_pose').value:
            return
        # 이동 중이면 계산된 중간 위치다.
        x, y, yaw = self._mover.get_pose()
        # 보낼 메시지를 만든다.
        message = RobotPose()
        message.header.frame_id = 'map'  # 지도 기준 좌표
        message.header.stamp = self.get_clock().now().to_msg()  # 현재 시각
        message.robot_id = self._robot_id  # 로봇 이름
        message.map_pose.header = message.header  # 안쪽 위치에도 같은 기준과 시각을 쓴다.
        message.map_pose.pose.position.x = x  # 지도 x(m)
        message.map_pose.pose.position.y = y  # 지도 y(m)
        message.map_pose.pose.orientation.z = math.sin(yaw / 2.0)  # yaw를 사원수로 바꾼 값
        message.map_pose.pose.orientation.w = math.cos(yaw / 2.0)  # yaw를 사원수로 바꾼 값
        message.zone_id = match_zone_id(x, y, self._zone_points)  # 가까운 구역이 없으면 빈 값
        message.is_localized = self.get_parameter('is_localized').value  # 기본값은 추정 완료다.
        # 메시지를 보낸다.
        self._pose_publisher.publish(message)
        if self.get_parameter('publish_guide_odom').value:
            if self._guide_odom_pub is None:
                self._guide_odom_pub = self.create_publisher(Odometry, 'odom', 5)
            odom = Odometry()
            odom.header.stamp = message.header.stamp
            # 속도는 계측값이 아니다. 가짜 실행기가 정지한 상태만 0으로 표현한다.
            if self._route.get_state() not in ('IDLE', 'PAUSED'):
                odom.twist.twist.linear.x = 0.1
            self._guide_odom_pub.publish(odom)


# 기능: 가짜 주행 노드를 실행한다.
# 입력: 명령행 인자. 출력: 종료 코드.
def main(args=None):
    return run_node(FakeNavigationNode, args)


# 파일을 직접 실행했을 때만 노드를 켠다.
if __name__ == '__main__':
    sys.exit(main())
