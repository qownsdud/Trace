"""`RouteExecutor` 예약 경합 방어, `zones.yaml` 탐색, `Part1IntegrationRunner` Fake 통합 테스트."""
import importlib.util
import os
import threading
import time
import uuid

from geometry_msgs.msg import PoseStamped
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl

from test.fake_nav2_server import FakeNav2Server
from trace_navigation.nav_client_wrapper import NavClientWrapper
from trace_navigation.navigation_node import resolve_default_zones_file
from trace_navigation.part1_integration_runner import (
    FakePart1Harness,
    load_zones_config,
    Part1IntegrationRunner,
    STATUS_PASS,
    write_artifacts,
)
from trace_navigation.route_executor import (
    RouteExecutor,
    STATE_ACCEPTED,
    STATE_IDLE,
    STATE_STOPPING,
)

STOP = NavControl.Request.CMD_STOP
BRINGUP_DIR = os.path.join(  # 소스 트리의 trace_bringup 폴더
    os.path.dirname(os.path.abspath(__file__)), os.pardir, os.pardir, 'trace_bringup')


class _GoalHandle:
    """`execute()`를 직접 호출하기 위한 최소 goal_handle 대역."""

    def __init__(self, goal):
        """Goal을 저장하고 종료 상태를 비워 둔다."""
        self.request = goal  # 실행할 Goal
        self.is_cancel_requested = False  # Action Cancel 없음
        self.final_state = ''  # succeed/abort/canceled 기록

    def publish_feedback(self, feedback):
        """피드백은 검증하지 않는다."""

    def succeed(self):
        """성공 종료를 기록한다."""
        self.final_state = 'succeeded'

    def abort(self):
        """중단 종료를 기록한다."""
        self.final_state = 'aborted'

    def canceled(self):
        """취소 종료를 기록한다."""
        self.final_state = 'canceled'


def _goal() -> ExecuteRoute.Goal:
    """map 좌표 웨이포인트 1개짜리 Goal을 만든다."""
    goal = ExecuteRoute.Goal()
    goal.task_type = ExecuteRoute.Goal.TASK_PATROL  # 정기 순찰
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.orientation.w = 1.0
    goal.waypoints = [pose]
    goal.zone_ids = ['zone_a']
    return goal


@pytest.fixture
def ros_context():
    """테스트마다 rclpy를 초기화하고 끝나면 종료한다."""
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_cmd_stop_in_accepted_window_cancels_before_nav2(ros_context):
    """`reserve_goal()` 직후 `execute()` 진입 전에 `CMD_STOP`이 와도 Nav2 전송 0회로 즉시 취소된다."""
    namespace = f'/t{uuid.uuid4().hex[:8]}'  # 다른 테스트와 격리
    server_node = Node('fake_nav2', namespace=namespace)
    node = Node('route_node', namespace=namespace)
    fake = FakeNav2Server(server_node)
    wrapper = NavClientWrapper(node, retry_wait_sec=0.05, response_timeout_sec=2.0)
    route = RouteExecutor(node, wrapper, waypoint_dwell_sec=0.1)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server_node)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        goal = _goal()
        assert route.reserve_goal(goal)[0]
        assert route.get_state() == STATE_ACCEPTED

        response = []  # CMD_STOP 반환값
        stopper = threading.Thread(
            target=lambda: response.append(route.handle_nav_control(STOP)))
        stopper.start()
        deadline = time.monotonic() + 3.0
        while route.get_state() != STATE_STOPPING and time.monotonic() < deadline:
            time.sleep(0.01)
        assert route.get_state() == STATE_STOPPING

        handle = _GoalHandle(goal)
        result = route.execute(handle)
        stopper.join(timeout=10.0)

        assert fake.nav_goal_count == 0
        assert result.status == ExecuteRoute.Result.STATUS_CANCELED
        assert list(result.unverified_zones) == ['zone_a']
        assert handle.final_state == 'aborted'
        assert response and response[0][0], response
        assert route.get_state() == STATE_IDLE
    finally:
        executor.shutdown(timeout_sec=3.0)
        spin.join(timeout=3.0)
        fake.destroy()
        wrapper._nav_client.destroy()
        wrapper._spin_client.destroy()
        server_node.destroy_node()
        node.destroy_node()


def test_concurrent_reserve_goal_rejects_second(ros_context):
    """첫 `reserve_goal()`이 `STATE_ACCEPTED`를 점유 중일 때 두 번째 `reserve_goal()`은 거부된다."""
    route = RouteExecutor(None, None)  # 예약은 노드·Nav2를 사용하지 않음
    barrier = threading.Barrier(8)  # 동시에 예약 시도
    accepted = []

    def _reserve() -> None:
        """모든 스레드가 모인 뒤 예약을 시도한다."""
        barrier.wait(timeout=5.0)
        accepted.append(route.reserve_goal(_goal())[0])

    threads = [threading.Thread(target=_reserve) for _ in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=5.0)
    assert sorted(accepted) == [False] * 7 + [True]
    assert not route.reserve_goal(_goal())[0]
    assert route.get_state() == STATE_ACCEPTED


def test_resolve_default_zones_file_finds_workspace_zones(monkeypatch, tmp_path):
    """`resolve_default_zones_file()`이 워크스페이스 `trace_bringup/config/zones.yaml`을 찾는다."""
    suffix = os.path.join('trace_bringup', 'config', 'zones.yaml')
    path = resolve_default_zones_file()
    assert os.path.isfile(path)
    assert path.endswith(suffix)

    def _missing(name):
        """패키지 share가 없는 환경을 흉내 낸다."""
        raise LookupError(name)

    monkeypatch.setattr(
        'trace_navigation.navigation_node.get_package_share_directory', _missing)
    workspace_path = resolve_default_zones_file()  # 상위 디렉터리 탐색
    assert workspace_path.endswith(os.path.join('src', suffix))
    assert resolve_default_zones_file(str(tmp_path / 'anchor.py')) == ''


def test_robots_bringup_launch_sets_trace_root_and_dual_nodes(monkeypatch):
    """`robots_bringup.launch.py`가 `TRACE_ROOT`를 자동 설정하고 `mode:=dual`에서 노드 2개를 구성한다."""
    spec = importlib.util.spec_from_file_location(
        'robots_bringup_launch',
        os.path.join(BRINGUP_DIR, 'launch', 'robots_bringup.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    root = module._detect_repo_root()
    assert os.path.isdir(os.path.join(root, 'ros2_ws'))

    def _must_not_call(name):
        """TB4 런치를 끈 상태에서는 패키지를 찾으면 안 된다."""
        raise AssertionError(name)

    monkeypatch.setattr(module, 'get_package_share_directory', _must_not_call)
    assert module._build_tb4_includes('robot1', False, False, '', '') == []

    monkeypatch.setenv('TRACE_ROOT', 'unset')  # 테스트 후 원래 상태로 복원되게 먼저 기록
    monkeypatch.delenv('TRACE_ROOT')
    built = []  # (robot_ns, enable_validator)
    original = module._build_node_for_robot

    def _spy(**kwargs):
        """노드 구성 인자를 기록하고 원래 함수를 호출한다."""
        built.append((kwargs['robot_ns'], kwargs['enable_validator']))
        return original(**kwargs)

    monkeypatch.setattr(module, '_build_node_for_robot', _spy)
    context = LaunchContext()
    context.launch_configurations['mode'] = 'dual'
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, (SetEnvironmentVariable, DeclareLaunchArgument)):
            entity.execute(context)
    assert os.environ['TRACE_ROOT'] == root
    actions = module._launch_setup(context)
    assert len(actions) == 2  # TB4 include와 중복 환경 설정 없이 노드만
    assert built == [('robot1', True), ('robot2', False)]

    # include_rviz=true면 로봇별 TopDownOrtho RViz2 노드가 추가되고 토픽이 리매핑된다.
    rviz_context = LaunchContext()
    rviz_context.launch_configurations['mode'] = 'single'
    rviz_context.launch_configurations['robot_ns'] = 'robot1'
    rviz_context.launch_configurations['include_rviz'] = 'true'
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, (SetEnvironmentVariable, DeclareLaunchArgument)):
            entity.execute(rviz_context)
    rviz_actions = module._launch_setup(rviz_context)
    assert len(rviz_actions) == 2  # 주행 노드 1개 + rviz2 1개
    rviz_node = rviz_actions[-1]
    assert rviz_node.node_executable == 'rviz2'
    assert rviz_node._Node__node_namespace == '/robot1'
    assert any('nav2_topdown.rviz' in str(arg) for arg in rviz_node._Node__arguments)
    remaps = [
        (src[0].perform(rviz_context), dst[0].perform(rviz_context))
        for src, dst in rviz_node._Node__remappings
    ]
    assert ('/initialpose', 'initialpose') in remaps
    assert ('/goal_pose', 'goal_pose') in remaps


def test_part1_integration_runner_preflight_zero_movement(ros_context):
    """`FakePart1Harness` 위에서 `--preflight`(`T0, T1, T2`)가 주행 명령 0회로 모두 PASS한다."""
    zones_file = os.path.join(BRINGUP_DIR, 'config', 'zones.yaml')
    with FakePart1Harness(zones_file) as harness:
        runner = Part1IntegrationRunner(
            load_zones_config(zones_file), harness.robots, fake_harness=harness)
        try:
            results = runner.run_scenarios(['T0', 'T1', 'T2'])
        finally:
            runner.close()
        assert [r.status for r in results] == [STATUS_PASS] * 3, results
        for robot in harness.robots:  # 무주행: Nav2 목표 0건
            assert harness.get_robot_goals(robot) == []


def test_part1_integration_runner_fake_harness_t0_to_t7(ros_context, tmp_path):
    """`FakePart1Harness`(프로세스 격리) 위에서 `T0~T7` 전수 PASS하고 기록·설정 스냅샷을 생성한다."""
    zones_file = os.path.join(BRINGUP_DIR, 'config', 'zones.yaml')
    scenarios = [f'T{i}' for i in range(8)]  # T0~T7
    with FakePart1Harness(zones_file) as harness:
        runner = Part1IntegrationRunner(
            load_zones_config(zones_file), harness.robots, fake_harness=harness)
        try:
            results = runner.run_scenarios(scenarios)
        finally:
            runner.close()
    assert [r.scenario_id for r in results] == scenarios
    assert all(r.status == STATUS_PASS for r in results), [
        (r.scenario_id, r.status, r.detail) for r in results]

    output = tmp_path / 'run'
    write_artifacts(
        str(output), results, {'mode': 'fake_harness', 'zones_file': zones_file})
    repo_root = os.path.abspath(os.path.join(BRINGUP_DIR, os.pardir, os.pardir, os.pardir))
    for name in ('results.csv', 'summary.json', 'README.md',
                 'zones_used.yaml', 'nav2_used.yaml'):
        path = output / name
        assert path.stat().st_size > 0, name
        text = path.read_text(encoding='utf-8')
        assert repo_root not in text, name  # 개인 경로 비식별화
        assert os.path.expanduser('~') not in text, name
