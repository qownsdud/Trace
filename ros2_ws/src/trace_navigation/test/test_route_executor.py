"""`RouteExecutor` 단위 테스트 (`NAV-F02`, `NAV-F03`, `NAV-F04`, `NAV-F07`, 2대 동시 실행)."""
import threading
import time
import uuid

from geometry_msgs.msg import PoseStamped
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl

from test.fake_nav2_server import FakeNav2Server
from trace_navigation.nav_client_wrapper import NavClientWrapper
from trace_navigation.route_executor import (
    compute_zone_summary,
    RouteExecutor,
    STATE_IDLE,
    STATE_PAUSED,
)

PAUSE = NavControl.Request.CMD_PAUSE
RESUME = NavControl.Request.CMD_RESUME
STOP = NavControl.Request.CMD_STOP


def _wait_for(condition, timeout: float = 8.0) -> bool:
    """조건이 참이 될 때까지 기다린다."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return False


def _goal(zones, task=ExecuteRoute.Goal.TASK_PATROL) -> ExecuteRoute.Goal:
    """구역 목록에 맞춰 x=1,2,3... 웨이포인트를 가진 Goal을 만든다."""
    goal = ExecuteRoute.Goal()
    goal.task_type = task
    goal.zone_ids = list(zones)
    waypoints = []
    for index in range(len(zones)):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(index + 1)
        pose.pose.orientation.w = 1.0
        waypoints.append(pose)
    goal.waypoints = waypoints
    return goal


class Robot:
    """한 네임스페이스의 Fake Nav2, 실행기, 액션 서버·클라이언트 묶음."""

    def __init__(self, executor, namespace: str):
        """노드 3개를 만들어 실행기에 등록한다."""
        self.server_node = Node('fake_nav2', namespace=namespace)
        self.node = Node('route_node', namespace=namespace)
        self.client_node = Node('route_client', namespace=namespace)
        self.fake = FakeNav2Server(self.server_node)
        self.wrapper = NavClientWrapper(
            self.node, retry_wait_sec=0.05, response_timeout_sec=2.0)
        self.route = RouteExecutor(
            self.node,
            self.wrapper,
            waypoint_dwell_sec=0.2,
            scan_step_dwell_sec=0.05,
        )
        self.server = ActionServer(
            self.node,
            ExecuteRoute,
            'execute_route',
            execute_callback=self.route.execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.client = ActionClient(
            self.client_node, ExecuteRoute, 'execute_route')
        self.feedback = []
        for node in (self.server_node, self.node, self.client_node):
            executor.add_node(node)

    def _on_goal(self, goal) -> GoalResponse:
        """실행기의 검증 결과로 수락 여부를 정한다."""
        accepted, _ = self.route.validate_goal(goal)
        return GoalResponse.ACCEPT if accepted else GoalResponse.REJECT

    def ready(self) -> None:
        """서버 연결이 끝날 때까지 기다린다."""
        assert self.client.wait_for_server(timeout_sec=5.0)
        assert _wait_for(self.wrapper._nav_client.server_is_ready)
        assert _wait_for(self.wrapper._spin_client.server_is_ready)

    def send(self, goal):
        """Goal을 보내고 결과 future를 반환한다."""
        send = self.client.send_goal_async(
            goal,
            feedback_callback=lambda m: self.feedback.append(m.feedback))
        assert _wait_for(send.done)
        assert send.result().accepted
        return send.result().get_result_async()

    def destroy(self) -> None:
        """서버와 노드를 정리한다."""
        self.fake.destroy()
        self.server.destroy()
        self.client.destroy()
        for node in (self.server_node, self.node, self.client_node):
            node.destroy_node()


def _result(future) -> ExecuteRoute.Result:
    """결과 future를 기다려 Result를 꺼낸다."""
    assert _wait_for(future.done, 15.0)
    return future.result().result


def _xs(robot):
    """Fake 서버가 받은 목표의 x 좌표 목록을 반환한다."""
    return [p.pose.position.x for p in robot.fake.received_poses]


@pytest.fixture
def make_robot():
    """로봇 묶음을 만드는 함수를 제공하고 끝나면 정리한다."""
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=16)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    robots = []
    prefix = f'/t{uuid.uuid4().hex[:8]}'  # 테스트별 고유 접두어

    def _make(name: str = 'robot1') -> Robot:
        """지정 이름의 로봇 묶음을 만든다."""
        robot = Robot(executor, f'{prefix}/{name}')
        robots.append(robot)
        robot.ready()
        return robot

    yield _make
    for robot in robots:
        robot.route.handle_nav_control(STOP)
    executor.shutdown(timeout_sec=3.0)
    thread.join(timeout=3.0)
    for robot in robots:
        robot.destroy()
    rclpy.shutdown()


def test_compute_zone_summary():
    """등장 순서를 지키고 부분 방문 구역은 미확인으로 분류한다."""
    zones = ['b', 'a', 'b']
    assert compute_zone_summary(zones, {0, 1, 2}) == (['b', 'a'], [])
    assert compute_zone_summary(zones, {0, 1}) == (['a'], ['b'])


def test_sequential_waypoints_and_feedback(make_robot):
    """입력 순서대로 주행하고 피드백을 낸다."""
    robot = make_robot()
    result = _result(robot.send(_goal(['a', 'a', 'b'])))
    assert result.status == ExecuteRoute.Result.STATUS_COMPLETED
    assert list(result.verified_zones) == ['a', 'b']
    assert _xs(robot) == [1.0, 2.0, 3.0]
    assert [f.current_waypoint_index for f in robot.feedback] == [0, 1, 2]


def test_task_search_dwell_and_optional_spin_fallback(make_robot):
    """Spin이 실패해도 정지 관찰로 대체해 완료한다."""
    robot = make_robot()
    robot.route._enable_waypoint_scan = True
    robot.fake.spin_mode = 'abort'
    goal = _goal(['a'], ExecuteRoute.Goal.TASK_SEARCH)
    result = _result(robot.send(goal))
    assert result.status == ExecuteRoute.Result.STATUS_COMPLETED
    assert robot.fake.spin_goal_count == 1


@pytest.mark.parametrize('task', [
    ExecuteRoute.Goal.TASK_SPOT_VERIFY,
    ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
    ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
    ExecuteRoute.Goal.TASK_RETURN_DOCK,
])
def test_tasks_without_spin(make_robot, task):
    """현장 확인, 길안내, 도크 복귀는 회전하지 않는다."""
    robot = make_robot()
    robot.route._enable_waypoint_scan = True
    result = _result(robot.send(_goal(['a'], task)))
    assert result.status == ExecuteRoute.Result.STATUS_COMPLETED
    assert robot.fake.spin_goal_count == 0


def test_waypoint_scan_runs_only_on_zone_last_waypoint(make_robot):
    """탐색 시 구역 최종 지점에서만 360도 회전하고 안내 임무는 회전하지 않는다."""
    robot = make_robot()  # 격리된 테스트용 로봇 묶음 생성
    robot.route._enable_waypoint_scan = True  # 회전 스캔 기능 활성화
    robot.route._scan_yaw_steps = 4  # 90도씩 4단계 회전 설정
    robot.route._scan_step_dwell_sec = 0.01  # 회전 단계별 짧은 대기
    robot.route._waypoint_dwell_sec = 0.01  # 정지 관찰 시간 단축

    # 2개 구역 × 2개 지점 = 4웨이포인트 -> 구역당 마지막 1곳씩만 회전(총 8회)
    search_goal = _goal(
        ['zone_a', 'zone_a', 'zone_b', 'zone_b'],
        ExecuteRoute.Goal.TASK_SEARCH,
    )
    search_result = _result(robot.send(search_goal))  # 탐색 주행 실행
    assert search_result.status == ExecuteRoute.Result.STATUS_COMPLETED  # 완료 확인
    assert list(search_result.verified_zones) == ['zone_a', 'zone_b']  # 전 구역 확인
    assert robot.fake.spin_goal_count == 8  # 중간 지점 제외: 2구역 × 4단계 = 8회

    # 길안내(PICKUP, ESCORT)는 다중 지점이어도 회전 스캔이 0회 추가돼야 함
    for guide_task in (
        ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
        ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
    ):
        guide_goal = _goal(['wait_desk', 'zone_a'], guide_task)  # 다중 지점 안내 Goal
        guide_result = _result(robot.send(guide_goal))  # 안내 주행 실행
        assert guide_result.status == ExecuteRoute.Result.STATUS_COMPLETED  # 완료 확인
        assert robot.fake.spin_goal_count == 8  # 회전 횟수 증가 없음


def test_task_return_dock_completes_immediately_without_dwell_and_rejects_invalid_type(
    make_robot,
):
    """TASK_RETURN_DOCK(5)는 대기·회전 없이 완료되고 범위 밖 task_type(6)은 거부된다."""
    robot = make_robot()  # 격리된 테스트용 로봇 묶음 생성
    robot.route._waypoint_dwell_sec = 1.5  # 대기 생략 여부를 확인하기 위해 길게 설정
    robot.route._enable_waypoint_scan = True  # 회전 스캔 생략 여부도 함께 확인
    dock_goal = _goal(  # 도크 앞 대기 위치 복귀 Goal 생성
        ['dock_approach'], ExecuteRoute.Goal.TASK_RETURN_DOCK)
    accepted, reason = robot.route.validate_goal(dock_goal)  # 수락 가능 여부 검사
    assert accepted, reason  # task_type=5는 유효하므로 수락돼야 함
    start_time = time.monotonic()  # 실행 시작 시각 기록
    result = _result(robot.send(dock_goal))  # 도크 복귀 주행 실행 및 결과 대기
    elapsed_sec = time.monotonic() - start_time  # 전체 소요 시간 계산
    assert result.status == ExecuteRoute.Result.STATUS_COMPLETED  # 정상 완료 확인
    assert list(result.verified_zones) == ['dock_approach']  # 도크 구역 완료 기록 확인
    assert robot.fake.spin_goal_count == 0  # 회전 스캔 미수행 확인
    assert elapsed_sec < 0.7  # dwell(1.5초)을 건너뛰고 즉시 완료됐는지 확인
    invalid_goal = _goal(['dock_approach'], 6)  # 허용 범위(0~5) 밖 임무 유형 생성
    invalid_accepted, _ = robot.route.validate_goal(invalid_goal)  # 거부 여부 검사
    assert not invalid_accepted  # task_type=6은 거부돼야 함


def test_pause_resume_keeps_waypoint_index(make_robot):
    """일시정지한 지점부터 재개하고 완료 지점은 다시 가지 않는다."""
    robot = make_robot()
    robot.fake.exec_duration_sec = 0.6
    future = robot.send(_goal(['a', 'b', 'c']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 2)
    success, message = robot.route.handle_nav_control(PAUSE)
    assert success, message
    assert robot.route.get_state() == STATE_PAUSED
    assert robot.route.get_current_index() == 1
    assert robot.route.handle_nav_control(RESUME)[0]
    result = _result(future)
    assert result.status == ExecuteRoute.Result.STATUS_COMPLETED
    assert _xs(robot) == [1.0, 2.0, 2.0, 3.0]


def test_pause_during_dwell_then_resume(make_robot):
    """관찰 중 일시정지하면 재개 후 같은 지점부터 다시 수행한다."""
    robot = make_robot()
    robot.route._waypoint_dwell_sec = 1.0
    future = robot.send(_goal(['a', 'b']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    time.sleep(0.6)  # 주행(0.2초)이 끝나고 관찰 중인 시점
    assert robot.route.handle_nav_control(PAUSE)[0]
    assert robot.route.handle_nav_control(RESUME)[0]
    assert _result(future).status == ExecuteRoute.Result.STATUS_COMPLETED
    assert _xs(robot) == [1.0, 1.0, 2.0]


def test_stop_returns_canceled_and_partial_zones(make_robot):
    """정지하면 CANCELED와 부분 구역 목록을 반환한다."""
    robot = make_robot()
    robot.fake.exec_duration_sec = 0.6
    future = robot.send(_goal(['a', 'b']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 2)
    success, message = robot.route.handle_nav_control(STOP)
    assert success, message
    result = _result(future)
    assert result.status == ExecuteRoute.Result.STATUS_CANCELED
    assert list(result.verified_zones) == ['a']
    assert list(result.unverified_zones) == ['b']
    assert robot.route.get_state() == STATE_IDLE


def test_blocked_stops_route_immediately(make_robot):
    """차단되면 현재·잔여 구역을 미확인으로 남기고 중단한다."""
    robot = make_robot()
    robot.fake.nav_mode_queue.append('succeed')
    robot.fake.default_nav_mode = 'abort'
    result = _result(robot.send(_goal(['a', 'b', 'c'])))
    assert result.status == ExecuteRoute.Result.STATUS_BLOCKED
    assert list(result.verified_zones) == ['a']
    assert list(result.unverified_zones) == ['b', 'c']
    assert 3.0 not in _xs(robot)


def test_invalid_goals_rejected(make_robot):
    """잘못된 Goal과 중복 실행을 거부한다."""
    robot = make_robot()
    assert not robot.route.validate_goal(_goal([]))[0]
    mismatch = _goal(['a'])
    mismatch.zone_ids = ['a', 'b']
    assert not robot.route.validate_goal(mismatch)[0]
    wrong_frame = _goal(['a'])
    wrong_frame.waypoints[0].header.frame_id = 'odom'
    assert not robot.route.validate_goal(wrong_frame)[0]
    robot.fake.exec_duration_sec = 0.6
    future = robot.send(_goal(['a']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    assert not robot.route.validate_goal(_goal(['b']))[0]
    assert _result(future).status == ExecuteRoute.Result.STATUS_COMPLETED


def test_two_robots_execute_concurrently(make_robot):
    """두 로봇이 서로 영향 없이 동시에 완료한다."""
    first = make_robot('robot1')
    second = make_robot('robot2')
    futures = [first.send(_goal(['a', 'b'])), second.send(_goal(['c']))]
    results = [_result(f) for f in futures]
    assert all(
        r.status == ExecuteRoute.Result.STATUS_COMPLETED for r in results)
    assert first.fake.nav_goal_count == 2
    assert second.fake.nav_goal_count == 1
