"""시각 없는 모니터 장애를 운영자의 명시적 재확인으로만 푸는지 확인한다(가짜 Future와 시계)."""

import pytest

from test_fault_recovery import capture_stops, ctx, reply, stabilize  # noqa: F401  같은 시험 도구를 쓴다.
from trace_interfaces.msg import SystemHealth
from trace_interfaces.srv import ControlMission

RESUME = ControlMission.Request.CMD_RESUME


# 기능: robot2의 시각 없는 상태를 전달한다.
def send(node, severity):
    node._on_system_health(SystemHealth(robot_id='robot2', severity=severity, error_code='ERR_TEST'))


# 기능: 모니터를 쓰는 탐색 중 시각 없는 장애로 일시 중단된 관제를 만든다.
@pytest.fixture
def paused(ctx):  # noqa: F811
    node, clock = ctx
    node.use_health_monitor = True
    stops = capture_stops(node)
    send(node, SystemHealth.SEVERITY_CRITICAL)
    reply(stops)
    return node, clock


# 기능: 시각 없는 정상만으로는 장애가 남고 자동으로 재개하지 않는다. 운영자가 재개하면 풀린다.
def test_unstamped_ok_waits_for_operator(paused):
    node, clock = paused
    send(node, SystemHealth.SEVERITY_OK)
    stabilize(node, clock)
    assert node.state == 'PAUSED_FAULT' and 'robot2' in node.health_faults
    assert '직접 확인' in node.status_message
    assert node.control(RESUME).success
    assert node.state == 'SEARCHING' and not node.health_faults


# 기능: 정상 뒤에 다시 장애가 오면 앞선 정상은 재확인의 근거가 아니다.
def test_new_critical_cancels_reconfirm(paused):
    node, clock = paused
    send(node, SystemHealth.SEVERITY_OK)
    send(node, SystemHealth.SEVERITY_CRITICAL)
    stabilize(node, clock)
    assert not node.control(RESUME).success
    assert 'robot2' in node.health_faults


# 기능: 정상 직후의 재개 요청은 안정화 시간을 채우지 않아 거부한다.
def test_reconfirm_needs_stable_time(paused):
    node, _ = paused
    send(node, SystemHealth.SEVERITY_OK)
    assert not node.control(RESUME).success
    assert 'robot2' in node.health_faults
