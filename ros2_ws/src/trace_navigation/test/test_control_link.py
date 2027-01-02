"""LINK: 관제 신호가 끊기면 정지하고, 신호가 돌아와도 STOP 확인 전에는 출발하지 않는지 시험한다."""
import time

import pytest
import rclpy

from test.test_nav_client_wrapper import _wait_for
from test.test_route_executor import (  # noqa: F401
    _goal, _result, make_robot, PAUSE, RESUME, STOP,
)
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import MissionUiState
from trace_navigation.control_link import CONTROL_LINK_TOPIC, ControlLinkMonitor

LIMIT = 3.0  # 시험에 쓰는 단절 제한 시간(초). 제품 기본값과 같다.


class Clock:
    """시험이 직접 움직이는 시계."""

    def __init__(self):
        """0보다 큰 임의 시각에서 시작한다."""
        self.now = 100.0

    def __call__(self):
        """현재 시각을 반환한다."""
        return self.now


@pytest.fixture
def link():
    """구독 없이 시계만 바꿔 쓰는 감시기를 만든다."""
    clock = Clock()
    return ControlLinkMonitor(None, LIMIT, clock=clock), clock


@pytest.mark.parametrize('value', [0.0, -1.0, float('nan'), float('inf')])
def test_invalid_timeout_rejected(value):
    """감시를 끄는 값은 받지 않는다."""
    with pytest.raises(ValueError):
        ControlLinkMonitor(None, value)


def test_lost_only_after_limit(link):
    """제한 시간까지는 정상이고, 넘으면 단절이다."""
    monitor, clock = link
    monitor.on_signal()
    monitor.start_route('')  # 순찰은 미션 ID가 비어 있음
    clock.now += LIMIT
    assert not monitor.lost_reason()
    clock.now += 0.1
    assert monitor.lost_reason()


def test_coordinator_mission_without_signal(link):
    """관제 미션은 신호를 한 번도 못 받아도 제한 시간 뒤 단절이다."""
    monitor, clock = link
    monitor.start_route('MIS-12345678')
    assert not monitor.lost_reason()
    clock.now += LIMIT + 0.1
    assert monitor.lost_reason()


def test_standalone_tool_is_not_monitored(link):
    """관제 없이 쓰는 기존 시험 도구의 경로는 감시하지 않는다."""
    monitor, clock = link
    monitor.start_route('part1-integration')
    clock.now += 100.0
    assert not monitor.lost_reason()
    monitor.on_signal()  # 실행 중 관제가 나타나면 그때부터 감시
    clock.now += LIMIT + 0.1
    assert monitor.lost_reason()


def _linked(robot):
    """로봇의 실행기에 시험용 감시기를 연결한다."""
    clock = Clock()
    monitor = ControlLinkMonitor(None, LIMIT, clock=clock)
    robot.route._link_monitor = monitor
    monitor.on_signal()
    monitor.start_route('')
    return monitor, clock


@pytest.mark.parametrize('paused', [False, True])
def test_link_loss_stops_and_blocks_until_stop(make_robot, paused):  # noqa: F811
    """주행·일시정지 중 단절되면 정지 후 실패로 끝나고, 명시적 STOP 전에는 새 Goal을 받지 않는다."""
    robot = make_robot()
    monitor, clock = _linked(robot)
    robot.fake.exec_duration_sec = 5.0
    future = robot.send(_goal(['a', 'b']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    if paused:
        assert robot.route.handle_nav_control(PAUSE)[0]
    clock.now += LIMIT + 0.1
    result = _result(future)
    assert result.status == ExecuteRoute.Result.STATUS_FAILED
    assert '관제 연결 끊김' in result.message
    assert robot.fake.speed == 0.0
    assert robot.fake.nav_goal_count == 1
    monitor.on_signal()  # 연결 복구
    assert not robot.route.handle_nav_control(RESUME)[0]
    assert not robot.route.reserve_goal(_goal(['c']))[0]
    assert robot.fake.nav_goal_count == 1  # 자동 재개 없음
    assert robot.route.handle_nav_control(STOP)[0]
    assert robot.route.validate_goal(_goal(['c']))[0]


def test_short_loss_during_route_does_not_resume(make_robot):  # noqa: F811
    """단절을 판정한 뒤 취소가 끝나기 전에 신호가 돌아와도 경로를 이어 가지 않는다."""
    robot = make_robot()
    monitor, clock = _linked(robot)
    robot.fake.exec_duration_sec = 5.0
    future = robot.send(_goal(['a', 'b']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    clock.now += LIMIT + 0.1
    assert _wait_for(lambda: robot.fake.cancel_accepted_count == 1)
    monitor.on_signal()
    assert _result(future).status == ExecuteRoute.Result.STATUS_FAILED
    assert robot.fake.nav_goal_count == 1


def test_subscription_does_not_share_navigation_executor():
    """감시 구독은 주행 노드의 실행기를 쓰지 않는다. 함께 쓰면 상태 발행 직후의 STOP 처리가 늦어진다."""
    rclpy.init()
    try:
        node = rclpy.create_node('link_owner', namespace='/t_link')
        sender = rclpy.create_node('link_sender', namespace='/t_link')
        monitor = ControlLinkMonitor(node, LIMIT)
        try:
            assert CONTROL_LINK_TOPIC not in [item.topic_name for item in node.subscriptions]
            publisher = sender.create_publisher(MissionUiState, CONTROL_LINK_TOPIC, 10)
            deadline = time.monotonic() + 8.0
            while monitor._last_signal is None and time.monotonic() < deadline:
                publisher.publish(MissionUiState())  # 주행 노드는 돌리지 않아도 신호를 받아야 함
                time.sleep(0.05)
            assert monitor._last_signal is not None
        finally:
            monitor.close()
            monitor.close()  # 두 번 불러도 안전함
            assert not monitor._thread.is_alive()
            node.destroy_node()
            sender.destroy_node()
    finally:
        rclpy.try_shutdown()
