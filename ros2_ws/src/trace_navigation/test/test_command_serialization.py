"""PAUSE·RESUME·STOP이 겹칠 때 잘못된 정지 성공과 새 출발이 생기지 않는지 시험한다(가짜 Nav2)."""
import signal
import threading
import time

from nav_msgs.msg import Odometry
import pytest

from test.test_control_link import Clock, LIMIT
from test.test_nav_client_wrapper import _make_pose, _wait_for, env  # noqa: F401
from test.test_navigation_process import bench  # noqa: F401
from test.test_route_executor import (  # noqa: F401
    _goal, _result, make_robot, PAUSE, RESUME, STOP,
)
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl
from trace_navigation.control_link import ControlLinkMonitor
from trace_navigation.route_executor import STATE_PAUSED

Result = ExecuteRoute.Result


class Call:
    """명령 하나를 별도 스레드에서 보내고 결과를 보관한다."""

    def __init__(self, function, *args):
        """바로 시작한다."""
        self.value = None
        self.thread = threading.Thread(target=self._run, args=(function, args), daemon=True)
        self.thread.start()

    def _run(self, function, args):
        """함수를 실행하고 결과를 저장한다."""
        self.value = function(*args)

    def get(self, timeout=10.0):
        """결과를 기다려 반환한다."""
        self.thread.join(timeout)
        assert self.value is not None, '명령이 끝나지 않았습니다.'
        return self.value


class Gate:
    """정지 확인을 시험이 원하는 시점까지 붙잡는다."""

    def __init__(self, wrapper):
        """`wait_stopped`를 감싼다."""
        self.entered, self.release = threading.Event(), threading.Event()
        self._original = wrapper.wait_stopped
        wrapper.wait_stopped = self._wait

    def __enter__(self):
        """`with`로 쓴다."""
        return self

    def __exit__(self, *_):
        """시험이 실패해도 붙잡은 명령을 풀어 다음 시험에 영향을 주지 않는다."""
        self.release.set()

    def _wait(self):
        """확인에 들어온 사실을 알리고 풀릴 때까지 기다린다."""
        self.entered.set()
        assert self.release.wait(10.0)
        return self._original()


def _drive(robot, zones=('a', 'b'), duration=5.0):
    """경로를 보내 첫 Nav2 목표가 시작될 때까지 기다린다."""
    robot.fake.exec_duration_sec = duration
    count = robot.fake.nav_goal_count
    future = robot.send(_goal(list(zones)))
    assert _wait_for(lambda: robot.fake.nav_goal_count > count)
    return future


# ---- odom 측정 시각

def test_late_arriving_old_odom_is_not_evidence(make_robot):  # noqa: F811
    """방금 도착했어도 측정한 지 오래된 속도 0은 정지 근거가 아니다."""
    robot = make_robot()
    robot.fake.odom_age_sec = 1.5  # 기본 허용 나이 1.0초보다 오래된 측정값
    time.sleep(0.3)
    assert not robot.wrapper.is_odom_stopped()
    assert not robot.route.handle_nav_control(STOP)[0]
    assert not robot.route.reserve_goal(_goal(['a']))[0]
    robot.fake.odom_age_sec = 0.0
    time.sleep(0.2)
    assert robot.route.handle_nav_control(STOP)[0]


def test_sample_measured_before_check_is_not_evidence(make_robot):  # noqa: F811
    """확인을 시작하기 전에 측정한 값은 확인 중에 도착해도 쓰지 않는다."""
    robot = make_robot()
    robot.wrapper._stop_confirm_timeout_sec = 0.3
    robot.fake.odom_age_sec = 0.8  # 허용 나이 안이지만 확인 시작보다 먼저 측정
    time.sleep(0.2)
    assert not robot.wrapper.wait_stopped()[0]


@pytest.mark.parametrize('age', [None, -5.0])
def test_odom_without_usable_stamp_is_not_evidence(env, age):  # noqa: F811
    """측정 시각이 없거나 먼 미래이면 새 값인지 알 수 없어 정지로 보지 않는다."""
    wrapper, fake, _ = env
    if age is None:
        fake.publish_odom = lambda *_: fake._odom_pub.publish(Odometry())
    else:
        fake.odom_age_sec = age
    time.sleep(0.3)
    assert not wrapper.wait_stopped()[0]


def test_reordered_old_zero_does_not_hide_motion(env):  # noqa: F811
    """움직인다는 최신 값 뒤에 먼저 측정한 속도 0이 도착해도 움직임 판단을 유지한다."""
    wrapper, fake, _ = env
    fake.odom_enabled = False
    time.sleep(0.2)
    fake.publish_odom(0.2)
    assert _wait_for(lambda: not wrapper.is_odom_stopped(), 1.0)
    fake.odom_age_sec = 0.5
    fake.publish_odom(0.0)
    time.sleep(0.2)
    assert not wrapper.is_odom_stopped()


# ---- 끝나지 않은 Nav2 목표

def test_unreachable_nav2_goal_is_not_stopped(make_robot):  # noqa: F811
    """끝나지 않은 목표가 있는데 Nav2가 안 보이면 속도가 0이어도 STOP 성공이 아니다."""
    robot = make_robot()
    robot.wrapper._response_timeout_sec = 0.5
    robot.route._stop_wait_timeout_sec = 2.0
    robot.fake.default_nav_mode = 'reject_cancel'
    _drive(robot, ['a'], 8.0)
    assert not robot.route.handle_nav_control(STOP)[0]
    robot.fake.speed = 0.0
    time.sleep(0.2)
    client = robot.wrapper._nav_client
    client.server_is_ready = lambda: False  # 통신이 잠시 끊겨 서버가 안 보임
    assert not robot.route.handle_nav_control(STOP)[0]
    assert not robot.route.reserve_goal(_goal(['b']))[0]
    del client.server_is_ready  # 다시 연결
    robot.fake._nav_mode = 'succeed'
    assert robot.route.handle_nav_control(STOP)[0]


def test_stop_waits_for_unanswered_goal(make_robot):  # noqa: F811
    """수락 응답을 못 받은 목표는 나중에 출발할 수 있으므로 응답이 올 때까지 STOP 성공이 아니다."""
    robot = make_robot()
    robot.wrapper._response_timeout_sec = 0.5
    robot.fake.default_nav_mode = 'late_accept'
    robot.fake.accept_delay_sec = 3.0
    future = robot.send(_goal(['a']))
    assert _result(future).status == Result.STATUS_FAILED  # 0.5초에 수락 대기 포기
    robot.route._stop_wait_timeout_sec = 0.5
    assert not robot.route.handle_nav_control(STOP)[0]
    robot.route._stop_wait_timeout_sec = 6.0
    assert robot.route.handle_nav_control(STOP)[0]  # 늦은 수락을 취소하고 종료를 확인한 뒤
    assert robot.fake.late_goal_canceled and robot.fake.speed == 0.0


# ---- 겹친 명령

def test_goal_during_idle_stop_is_rejected(make_robot):  # noqa: F811
    """STOP이 정지를 확인하는 동안 온 새 Goal은 받지 않고, 끝나면 받는다."""
    robot = make_robot()
    with Gate(robot.wrapper) as gate:
        stop = Call(robot.route.handle_nav_control, STOP)
        assert gate.entered.wait(3.0)
        assert not robot.route.validate_goal(_goal(['a']))[0]
        assert not robot.route.reserve_goal(_goal(['a']))[0]
        gate.release.set()
        assert stop.get()[0]
        assert robot.route.reserve_goal(_goal(['a']))[0]
        with robot.route._lock:  # 예약만 하고 실행하지 않았으므로 되돌림
            robot.route._state = 'IDLE'


def test_failed_stop_blocks_next_goal(make_robot):  # noqa: F811
    """경로가 없을 때의 STOP이 실패해도, 시간 초과로 실패해도 다음 STOP 성공 전에는 새 Goal을 받지 않는다."""
    robot = make_robot()
    robot.fake.speed = 0.2
    time.sleep(0.2)
    assert not robot.route.handle_nav_control(STOP)[0]
    robot.fake.speed = 0.0
    time.sleep(0.2)
    assert not robot.route.reserve_goal(_goal(['a']))[0]
    assert robot.route.handle_nav_control(STOP)[0]
    robot.route._stop_wait_timeout_sec = 0.5
    robot.fake.default_nav_mode = 'hang_cancel'  # 취소를 받아도 3초 동안 끝나지 않음
    future = _drive(robot, ['a'])
    assert not robot.route.handle_nav_control(STOP)[0]
    _result(future)
    assert not robot.route.reserve_goal(_goal(['a']))[0]
    robot.route._stop_wait_timeout_sec = 5.0
    assert robot.route.handle_nav_control(STOP)[0]


def test_resume_cannot_overtake_pause(make_robot):  # noqa: F811
    """PAUSE가 정지를 다시 확인하는 동안 온 RESUME은 거부한다. 그래야 PAUSE 성공이 사실이다."""
    robot = make_robot()
    _drive(robot)
    assert robot.route.handle_nav_control(PAUSE)[0]
    with Gate(robot.wrapper) as gate:
        pause = Call(robot.route.handle_nav_control, PAUSE)
        assert gate.entered.wait(3.0)
        assert not robot.route.handle_nav_control(RESUME)[0]
        gate.release.set()
        assert pause.get()[0]
        assert robot.route.get_state() == STATE_PAUSED
        assert robot.route.handle_nav_control(RESUME)[0]


def test_stop_during_pause_check_wins(make_robot):  # noqa: F811
    """PAUSE 확인 중 STOP이 오면 경로는 끝나고 PAUSE는 일시 정지 성공으로 답하지 않는다."""
    robot = make_robot()
    future = _drive(robot)
    assert robot.route.handle_nav_control(PAUSE)[0]
    with Gate(robot.wrapper) as gate:
        pause = Call(robot.route.handle_nav_control, PAUSE)
        assert gate.entered.wait(3.0)
        stop = Call(robot.route.handle_nav_control, STOP)
        time.sleep(0.2)
        gate.release.set()
        assert stop.get()[0] and not pause.get()[0]
        assert _result(future).status == Result.STATUS_CANCELED
        assert robot.fake.nav_goal_count == 1


@pytest.mark.parametrize('round_', range(5))
def test_simultaneous_commands_never_restart_after_stop(make_robot, round_):  # noqa: F811
    """세 명령을 한꺼번에 보내도 STOP 성공 뒤에는 정지해 있고 Nav2 목표가 더 나가지 않는다."""
    robot = make_robot()
    future = _drive(robot)
    calls = [Call(robot.route.handle_nav_control, c) for c in (PAUSE, RESUME, STOP, PAUSE, RESUME, STOP)]
    assert calls[2].get()[0] and calls[5].get()[0]
    count = robot.fake.nav_goal_count
    assert robot.fake.speed == 0.0
    for call in calls:
        call.get()
    assert _result(future).status == Result.STATUS_CANCELED
    time.sleep(0.5)
    assert robot.fake.nav_goal_count == count and robot.fake.speed == 0.0


def test_overlapping_commands_leave_threads_for_nav2(bench):  # noqa: F811
    """실제 노드에 STOP·PAUSE가 여러 개 겹쳐도 Nav2 취소 응답과 odom을 처리해 정지를 확인한다."""
    future = bench.drive()
    futures = [
        bench.control.call_async(NavControl.Request(command=c, reason='test'))
        for c in (PAUSE, STOP, STOP, STOP, PAUSE)]
    assert _wait_for(lambda: all(f.done() for f in futures), 6.0), '응답이 막혔습니다.'
    assert all(futures[i].result().success for i in (1, 2, 3))
    assert future.done() and bench.fake.speed == 0.0
    assert bench.send(_goal(['c'])).accepted


def test_command_flood_keeps_callbacks_alive(bench):  # noqa: F811
    """실행기 스레드보다 많은 명령이 와도 모두 답하고, 처리하지 못한 STOP은 성공으로 답하지 않는다.

    ROS 2 서비스의 기본 요청 대기열이 10개라 한꺼번에 10개까지만 보낸다(더 보내면 전달 전에 버려짐).
    """
    bench.drive()
    futures = [
        bench.control.call_async(NavControl.Request(command=STOP, reason='test')) for _ in range(10)]
    assert _wait_for(lambda: all(f.done() for f in futures), 10.0), '응답이 막혔습니다.'
    assert any(f.result().success for f in futures)
    assert bench.fake.speed == 0.0
    assert bench.call(STOP).success


# ---- 감시 스레드와 종료

def test_dead_link_thread_stops_and_blocks(make_robot):  # noqa: F811
    """감시 스레드가 오류로 죽으면 감시 대상이 아니던 경로도 멈추고, 살아나기 전에는 새 Goal을 받지 않는다."""
    robot = make_robot()
    monitor = ControlLinkMonitor(robot.node, LIMIT)
    robot.route._link_monitor = monitor
    try:
        monitor.start_route('part1-integration')  # 관제 없이 쓰는 도구의 경로
        future = _drive(robot)
        assert not monitor.lost_reason()

        def _broken():
            """감시 실행기 안에서 예외를 만든다."""
            raise RuntimeError('시험용 감시 오류')

        monitor._executor.create_task(_broken)
        assert _wait_for(lambda: not monitor._thread.is_alive(), 3.0)
        assert monitor.lost_reason()
        assert _result(future).status == Result.STATUS_FAILED
        assert robot.fake.speed == 0.0
        assert robot.route.handle_nav_control(STOP)[0]  # 정지 자체는 계속 가능
        assert not robot.route.reserve_goal(_goal(['c']))[0]
    finally:
        robot.route._link_monitor = None
        monitor.close()


def test_recovered_link_needs_stop_before_goal(make_robot):  # noqa: F811
    """관제가 끊겼다 돌아온 뒤 STOP이 실패하면 계속 막고, 성공한 뒤에만 출발한다."""
    robot = make_robot()
    clock = Clock()
    monitor = ControlLinkMonitor(None, LIMIT, clock=clock)
    robot.route._link_monitor = monitor
    monitor.on_signal()
    monitor.start_route('MIS-TEST')
    future = _drive(robot)
    clock.now += LIMIT + 0.1
    assert _result(future).status == Result.STATUS_FAILED
    monitor.on_signal()
    robot.fake.odom_enabled = False
    assert not robot.route.handle_nav_control(STOP)[0]
    assert not robot.route.reserve_goal(_goal(['c']))[0]
    robot.fake.odom_enabled = True
    time.sleep(0.2)
    assert robot.route.handle_nav_control(STOP)[0]
    assert robot.route.validate_goal(_goal(['c']))[0]


def test_shutdown_with_silent_stop_reports_unconfirmed(make_robot):  # noqa: F811
    """다른 STOP이 답 없이 걸려 있어도 종료 절차는 제한 시간 안에 정지 미확인으로 끝난다."""
    robot = make_robot()
    _drive(robot, ['a'])
    with Gate(robot.wrapper) as gate:
        stop = Call(robot.route.handle_nav_control, STOP)
        assert gate.entered.wait(5.0)
        began = time.monotonic()
        assert not robot.route.shutdown_stop(1.0)[0]
        assert time.monotonic() - began < 3.0
        assert not robot.route.reserve_goal(_goal(['b']))[0]
        gate.release.set()
        stop.get()


def test_hung_cancel_shutdown_exits_with_error(bench):  # noqa: F811
    """Nav2가 취소를 받고도 끝내지 않으면 강제 종료 전에 오류 코드로 끝난다."""
    bench.fake.default_nav_mode = 'hang_cancel'
    bench.fake._run_nav = lambda _handle: time.sleep(12.0)  # 종료까지 결과를 주지 않음
    bench.drive()
    code, took = bench.quit(signal.SIGINT)
    assert code == 3, (code, took)


def test_small_future_odom_is_not_evidence(make_robot):  # noqa: F811
    """기존 1초 창 안에 있어도 수신 시 미래인 odom을 정지에 쓰지 않는다."""
    robot = make_robot()
    robot.fake.odom_age_sec = -0.10
    time.sleep(0.2)
    assert not robot.wrapper.wait_stopped()[0]
