"""실제 `navigation_node` 프로세스와 가짜 Nav2로 종료(N-1), 관제 단절(LINK), odom 끊김(F-4)을 시험한다.

FAKE 시험이다. 실물 로봇의 제동 거리나 무선망 단절 시간을 검증하지 않는다.
"""
import os
import signal
import subprocess
import sys
import threading
import time
import uuid

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import MissionUiState
from trace_interfaces.srv import NavControl

import trace_navigation
from test.fake_nav2_server import FakeNav2Server
from test.test_route_executor import _goal, _wait_for, PAUSE, RESUME, STOP

Result = ExecuteRoute.Result
EXIT_LIMIT_SEC = 10.0  # ros2 launch가 SIGKILL을 보내기 전의 시간(초)


class Bench:
    """주행 노드 프로세스 하나와 가짜 Nav2, 가짜 관제를 묶는다."""

    def __init__(self):
        """통신을 시작하고 주행 노드를 별도 프로세스로 켠다."""
        self.ns = f'/t{uuid.uuid4().hex[:8]}'  # 시험마다 다른 이름
        rclpy.init()
        self.fake_node = Node('fake_nav2', namespace=self.ns)
        self.client = Node('fake_control', namespace=self.ns)
        self.fake = FakeNav2Server(self.fake_node)
        self.fake.exec_duration_sec = 30.0  # 시험 동안 끝나지 않는 주행
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in (self.fake_node, self.client):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 실제 관제와 같은 통신 방식
        self.ui = self.client.create_publisher(MissionUiState, 'ui_state', qos)
        self.control_on = True
        self.client.create_timer(0.25, self._beat)  # 실제 관제와 같은 4Hz
        self.routes = ActionClient(self.client, ExecuteRoute, 'execute_route')
        self.control = self.client.create_client(NavControl, 'nav_control')
        self.start_navigation()

    def start_navigation(self):
        """같은 네임스페이스에 주행 프로세스만 새로 올린다. 가짜 Nav2는 계속 실행한다."""
        package = os.path.dirname(os.path.dirname(os.path.abspath(trace_navigation.__file__)))
        env = dict(os.environ)
        env['PYTHONPATH'] = os.pathsep.join([package, env.get('PYTHONPATH', '')])
        self.proc = subprocess.Popen([
            sys.executable, '-c', 'from trace_navigation.navigation_node import main; main()',
            '--ros-args', '-r', f'__ns:={self.ns}', '-r', f'/mission/ui_state:={self.ns}/ui_state',
            '-p', 'waypoint_dwell_sec:=0.1', '-p', 'enable_waypoint_scan:=false',
        ], env=env)
        assert self.routes.wait_for_server(15.0) and self.control.wait_for_service(5.0)
        _wait_for(lambda: self.ui.get_subscription_count() == 1, 3.0)  # 감시가 없는 수정 전 코드도 실행할 수 있게 함
        assert _wait_for(lambda: self.fake._odom_pub.get_subscription_count() >= 1)
        time.sleep(0.5)  # 첫 odom과 관제 신호가 도착할 시간
        self._open_replies()

    def _open_replies(self):
        """요청뿐 아니라 응답 통로까지 연결될 때까지 기다린다.

        wait_for_server는 요청 쪽만 확인한다. 시작 직후에는 주행 노드가 수락하고도 응답을 못 전할 수 있어
        (rmw `client will not receive response`), 움직임이 없는 요청이 거절로 돌아올 때까지 다시 보낸다.
        """
        def answered(send, refused):
            """거절 응답을 받으면 True. 응답이 유실되면 최대 5번 다시 보낸다."""
            for _ in range(5):
                future = send()
                if _wait_for(future.done, 2.0):
                    return refused(future.result())
            return False

        assert answered(lambda: self.routes.send_goal_async(ExecuteRoute.Goal()),  # 빈 경로
                        lambda handle: not handle.accepted)
        assert answered(lambda: self.control.call_async(NavControl.Request(command=RESUME)),  # 경로가 없음
                        lambda reply: not reply.success)

    def _beat(self):
        """켜져 있는 동안 관제 생존 신호를 보낸다."""
        if self.control_on:
            self.ui.publish(MissionUiState())

    def call(self, command, timeout=16.0):
        """NavControl 명령을 보내고 응답을 받는다."""
        future = self.control.call_async(NavControl.Request(command=command, reason='test'))
        assert _wait_for(future.done, timeout)
        return future.result()

    def send(self, goal):
        """경로를 보내고 goal_handle을 받는다."""
        future = self.routes.send_goal_async(goal)
        assert _wait_for(future.done)
        return future.result()

    def drive(self, zones=('a', 'b')):
        """경로를 보내 가짜 Nav2가 주행을 시작할 때까지 기다린다."""
        count = self.fake.nav_goal_count
        handle = self.send(_goal(list(zones)))
        assert handle.accepted
        assert _wait_for(lambda: self.fake.nav_goal_count > count and self.fake.speed > 0)
        return handle.get_result_async()

    def quit(self, number):
        """신호를 보내고 (종료 코드, 걸린 시간)을 반환한다. 제한 시간 안에 끝나지 않으면 실패한다."""
        began = time.monotonic()
        self.proc.send_signal(number)
        return self.proc.wait(EXIT_LIMIT_SEC), time.monotonic() - began

    def close(self):
        """이 시험이 켠 프로세스와 노드를 정리한다."""
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(5.0)
        self.fake.destroy()
        self.executor.shutdown(timeout_sec=3.0)
        self.thread.join(timeout=3.0)
        self.routes.destroy()
        for node in (self.fake_node, self.client):
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def bench():
    """시험 묶음을 만들고 끝나면 정리한다."""
    item = Bench()
    yield item
    item.close()


@pytest.mark.parametrize('number', [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize('state', ['idle', 'driving', 'paused'])
def test_signal_stops_robot_then_exits(bench, state, number):
    """어느 상태에서든 신호를 받으면 로봇을 멈춘 뒤 제한 시간 안에 정상 종료한다."""
    if state != 'idle':
        future = bench.drive()
    if state == 'paused':
        assert bench.call(PAUSE).success
    code, took = bench.quit(number)
    assert code == 0, (code, took)
    assert bench.fake.speed == 0.0
    if state != 'idle':
        assert bench.fake.cancel_accepted_count == 1
        assert _wait_for(future.done, 3.0)  # 종료 전에 결과를 관제로 보냄
        assert future.result().result.status == Result.STATUS_CANCELED


def test_repeated_signals_do_not_skip_stop(bench):
    """연달아 온 신호도 정지 절차를 건너뛰지 않는다."""
    bench.drive()
    bench.proc.send_signal(signal.SIGINT)
    time.sleep(0.05)
    bench.proc.send_signal(signal.SIGTERM)
    assert bench.quit(signal.SIGINT)[0] == 0
    assert bench.fake.speed == 0.0


def test_signal_right_after_goal_accept(bench):
    """수락 직후 신호가 와도 주행이 남지 않는다."""
    assert bench.send(_goal(['a'])).accepted
    assert bench.quit(signal.SIGINT)[0] == 0
    time.sleep(0.3)
    assert bench.fake.speed == 0.0


def test_unconfirmed_stop_is_not_successful_exit(bench):
    """정지를 확인하지 못하면 제한 시간 안에 끝나되 종료 코드가 0이 아니다."""
    bench.drive()
    bench.fake.odom_enabled = False
    code, took = bench.quit(signal.SIGINT)
    assert code == 3, (code, took)
    assert bench.fake.cancel_accepted_count == 1  # 취소는 시도했음


def test_rejected_cancel_exits_in_time_with_error(bench):
    """Nav2가 취소를 거부해도 강제 종료되기 전에 오류 코드로 끝난다."""
    bench.fake.default_nav_mode = 'reject_cancel'
    bench.drive()
    code, took = bench.quit(signal.SIGINT)
    assert code == 3, (code, took)


@pytest.mark.parametrize('paused', [False, True])
def test_control_loss_stops_route(bench, paused):
    """관제 신호가 끊기면 정지하고, 돌아와도 STOP 전에는 출발하지 않는다."""
    future = bench.drive()
    if paused:
        assert bench.call(PAUSE).success
    bench.control_on = False
    began = time.monotonic()
    assert _wait_for(future.done, 8.0)
    took = time.monotonic() - began
    assert 2.5 <= took <= 4.5, took  # 제한 3.0초, 마지막 신호와 폴링·정지 확인 여유
    assert future.result().result.status == Result.STATUS_FAILED
    assert bench.fake.speed == 0.0
    goals = bench.fake.nav_goal_count
    bench.control_on = True
    time.sleep(1.0)
    assert not bench.call(RESUME).success
    assert not bench.send(_goal(['c'])).accepted
    assert bench.fake.nav_goal_count == goals
    assert bench.call(STOP).success
    assert bench.send(_goal(['c'])).accepted


def test_short_control_gap_keeps_route(bench):
    """제한 3.0초보다 짧은 2.0초 끊김에는 경로를 유지한다."""
    future = bench.drive()
    for _ in range(2):
        bench.control_on = False
        time.sleep(2.0)
        bench.control_on = True
        time.sleep(0.6)
    assert not future.done() and bench.fake.speed > 0


@pytest.mark.parametrize('command', [PAUSE, STOP])
def test_odom_loss_is_not_reported_as_stopped(bench, command):
    """주행 중 odom이 끊기면 성공으로 답하지 않고 새 Goal도 받지 않는다."""
    future = bench.drive()
    bench.fake.odom_enabled = False
    assert not bench.call(command).success
    assert _wait_for(future.done)
    assert future.result().result.status == Result.STATUS_FAILED
    assert not bench.send(_goal(['c'])).accepted
    bench.fake.odom_enabled = True
    time.sleep(0.3)
    assert bench.call(STOP).success
    assert bench.send(_goal(['c'])).accepted
