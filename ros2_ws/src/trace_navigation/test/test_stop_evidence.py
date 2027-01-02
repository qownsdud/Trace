"""F-4: 정지 판정이 최신 odom에만 근거하는지, 확인하지 못하면 새 Goal을 막는지 시험한다."""
import math
import time

from nav_msgs.msg import Odometry
import pytest
from rclpy.clock import Clock, ClockType

from test.test_nav_client_wrapper import _cancel_after_start, _make_pose, _wait_for, env  # noqa: F401
from test.test_route_executor import (  # noqa: F401
    _goal, _result, make_robot, PAUSE, RESUME, STOP,
)
from trace_interfaces.action import ExecuteRoute
from trace_navigation.nav_client_wrapper import (
    NavClientWrapper, OUTCOME_BLOCKED, OUTCOME_CANCELED, OUTCOME_FAILED,
)

FAILED = ExecuteRoute.Result.STATUS_FAILED


def _odom(vx=0.0, wz=0.0) -> Odometry:
    """지금 측정한 지정 속도의 odom 메시지를 만든다."""
    msg = Odometry()
    msg.header.stamp = Clock(clock_type=ClockType.ROS_TIME).now().to_msg()  # 실제 측정 시각
    msg.twist.twist.linear.x = float(vx)
    msg.twist.twist.angular.z = float(wz)
    return msg


@pytest.fixture
def quiet(env):  # noqa: F811
    """주기 odom을 끄고, 수신 이력이 없는 호출기를 만든다."""
    _, fake, node = env
    fake.odom_enabled = False
    time.sleep(0.2)  # 이미 발행한 odom이 지나가게 함
    wrapper = NavClientWrapper(
        node, retry_wait_sec=0.1, response_timeout_sec=1.0, stop_confirm_timeout_sec=0.5)
    assert _wait_for(wrapper._nav_client.server_is_ready)
    return wrapper, fake


def test_never_received_is_not_stopped(quiet):
    """odom을 한 번도 받지 못했으면 정지가 아니다."""
    assert not quiet[0].is_odom_stopped()


def test_stale_zero_is_not_stopped(quiet):
    """속도 0을 받은 뒤 1초 넘게 끊기면 정지가 아니다."""
    wrapper, _ = quiet
    wrapper._on_odom(_odom())
    assert wrapper.is_odom_stopped()
    time.sleep(1.1)
    assert not wrapper.is_odom_stopped()


@pytest.mark.parametrize('vx, wz, stopped', [
    (0.0, 0.0, True), (0.02, 0.05, True), (0.03, 0.0, False), (-0.2, 0.0, False),
    (0.0, 0.06, False), (math.nan, 0.0, False), (0.0, math.inf, False),
])
def test_fresh_odom_uses_speed(quiet, vx, wz, stopped):
    """최신 odom은 속도로 판정하고, 비정상 값은 정지로 보지 않는다."""
    wrapper, _ = quiet
    wrapper._on_odom(_odom(vx, wz))
    assert wrapper.is_odom_stopped() is stopped


def test_cancel_without_odom_is_unconfirmed(quiet):
    """취소가 수락돼도 odom이 없으면 정지 미확인 실패다."""
    wrapper, fake = quiet
    fake.exec_duration_sec = 3.0
    result = _cancel_after_start(wrapper, fake)
    assert (result.outcome, result.stop_confirmed) == (OUTCOME_FAILED, False)


def test_sample_before_cancel_is_not_evidence(quiet):
    """취소하기 전에 받은 속도 0은 신선해도 취소 뒤 정지의 근거가 아니다."""
    wrapper, fake = quiet
    fake.exec_duration_sec = 3.0
    wrapper._on_odom(_odom())
    result = _cancel_after_start(wrapper, fake)
    assert (result.outcome, result.stop_confirmed) == (OUTCOME_FAILED, False)


def test_blocked_without_odom_is_unconfirmed(quiet):
    """길 막힘 결과도 정지 근거가 없으면 정지 미확인이다."""
    wrapper, fake = quiet
    fake.default_nav_mode = 'abort'
    result = wrapper.send_goal(_make_pose())
    assert (result.outcome, result.stop_confirmed) == (OUTCOME_BLOCKED, False)


@pytest.mark.parametrize('command', [PAUSE, STOP])
def test_lost_odom_fails_control_and_blocks_next_goal(make_robot, command):  # noqa: F811
    """주행 중 odom이 끊기면 PAUSE·STOP이 실패하고, STOP 확인 전까지 새 Goal을 받지 않는다."""
    robot = make_robot()
    robot.fake.exec_duration_sec = 3.0
    future = robot.send(_goal(['a', 'b']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    robot.fake.odom_enabled = False
    success, message = robot.route.handle_nav_control(command)
    assert not success and '정지 미확인' in message
    assert _result(future).status == FAILED
    robot.fake.odom_enabled = True  # odom이 돌아온 것만으로는 풀리지 않음
    assert _wait_for(robot.wrapper.is_odom_stopped)
    assert not robot.route.reserve_goal(_goal(['c']))[0]
    assert robot.route.handle_nav_control(STOP)[0]
    assert robot.route.validate_goal(_goal(['c']))[0]


def test_idle_stop_and_dwell_pause_need_odom(make_robot):  # noqa: F811
    """경로가 없을 때의 STOP과 관찰 중 PAUSE도 최신 odom이 있어야 성공한다."""
    robot = make_robot()
    robot.route._waypoint_dwell_sec = 3.0
    future = robot.send(_goal(['a']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    time.sleep(0.6)  # 주행 0.2초가 끝나고 관찰 중
    robot.fake.odom_enabled = False
    assert not robot.route.handle_nav_control(PAUSE)[0]
    assert _result(future).status == FAILED
    assert not robot.route.handle_nav_control(STOP)[0]


def test_moving_while_paused_fails_repeated_pause(make_robot):  # noqa: F811
    """이미 일시 정지 상태여도 로봇이 움직이면 다시 온 PAUSE에 성공으로 답하지 않는다."""
    robot = make_robot()
    robot.fake.exec_duration_sec = 3.0
    robot.send(_goal(['a']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    assert robot.route.handle_nav_control(PAUSE)[0]
    robot.fake.speed = 0.2
    time.sleep(0.2)
    assert not robot.route.handle_nav_control(PAUSE)[0]


def test_stop_retry_cancels_unfinished_nav2_goal(make_robot):  # noqa: F811
    """Nav2가 취소를 거부해 남은 목표는 다음 STOP에서 다시 취소하고, 끝나기 전에는 성공하지 않는다."""
    robot = make_robot()
    robot.wrapper._response_timeout_sec = 0.5
    robot.route._stop_wait_timeout_sec = 1.5
    robot.fake.default_nav_mode = 'reject_cancel'
    robot.fake.exec_duration_sec = 8.0
    robot.send(_goal(['a']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    assert not robot.route.handle_nav_control(STOP)[0]
    robot.fake.speed = 0.0  # 순간적으로 속도가 0이어도 목표는 남아 있음
    time.sleep(0.2)
    assert not robot.route.handle_nav_control(STOP)[0]
    assert not robot.route.reserve_goal(_goal(['b']))[0]
    robot.fake._nav_mode = 'succeed'  # 이제 취소를 수락
    assert robot.route.handle_nav_control(STOP)[0]
    assert robot.fake.cancel_accepted_count == 1


def test_resume_then_immediate_pause_is_answered(make_robot):  # noqa: F811
    """R-1: RESUME 직후 온 PAUSE도 시간 초과 없이 정지를 다시 확인해 답한다."""
    robot = make_robot()
    robot.route._stop_wait_timeout_sec = 3.0
    robot.fake.exec_duration_sec = 5.0
    robot.send(_goal(['a']))
    assert _wait_for(lambda: robot.fake.nav_goal_count == 1)
    for _ in range(5):  # 폴링 간격 안의 경합을 되풀이
        assert robot.route.handle_nav_control(PAUSE)[0]
        assert robot.route.handle_nav_control(RESUME)[0]
        success, message = robot.route.handle_nav_control(PAUSE)
        assert success, message
        assert robot.route.handle_nav_control(RESUME)[0]
    assert robot.route.handle_nav_control(STOP)[0]


def test_cancel_with_fresh_odom_still_succeeds(env):  # noqa: F811
    """정상 odom이 있으면 기존처럼 취소와 정지가 확인된다."""
    wrapper, fake, _ = env
    fake.exec_duration_sec = 3.0
    result = _cancel_after_start(wrapper, fake)
    assert (result.outcome, result.stop_confirmed) == (OUTCOME_CANCELED, True)
