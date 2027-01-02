"""가짜 ROS 시계로 정지 표본의 시각 순서와 오차 여유를 검증한다."""
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import pytest
from rclpy.clock import ROSClock
from rclpy.time import Time

from test.test_nav_client_wrapper import env  # noqa: F401
from trace_navigation.nav_client_wrapper import NavClientWrapper
from trace_storage.safety_clock import SafetyClock


@pytest.fixture
def clocked(env, monkeypatch):  # noqa: F811
    """정지 판정에 사용할 시각과 입력 표본을 직접 진행할 수 있게 한다."""
    _, _, node = env
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(clock.now * 1e9))))
    wrapper = NavClientWrapper(node, odom_topic_name='clock_test_odom')
    wrapper._odom_clock = SafetyClock(steady_ns=lambda: int(clock.now * 1e9))
    return wrapper, clock


def sample(wrapper, stamp, speed=0.0):
    """실제 ROS 메시지 형식으로 지정 시각의 속도 0을 전달한다."""
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    msg.twist.twist.linear.x = speed
    wrapper._on_odom(msg)


def test_rollback_rejects_cached_and_replayed_odom(clocked):
    """ROS 시계가 후퇴하면 최근 정지 표본도 거부하고 시각이 회복된 뒤에도 새 근거로 해석하지 않는다."""
    wrapper, clock = clocked
    sample(wrapper, 99.99)
    assert wrapper.is_odom_stopped()
    clock.now = 99.95
    sample(wrapper, 99.94)
    assert not wrapper.is_odom_stopped()
    clock.now = 100.10
    sample(wrapper, 100.08)
    assert not wrapper.is_odom_stopped()


@pytest.mark.parametrize('stamp,stopped', [(99.99, False), (100.14, False), (100.20, True)])
def test_stop_requires_sample_after_skew_margin(clocked, monkeypatch, stamp, stopped):
    """수신 당시 미래가 아니어도 확인 시작과의 차이가 150 ms 이하면 거부한다."""
    wrapper, clock = clocked

    def supply(condition, _timeout_sec):
        """정지 확인이 이미 시작된 뒤 표본을 전달한다."""
        clock.now = 100.25
        sample(wrapper, stamp)
        return condition()

    monkeypatch.setattr(wrapper, '_wait_until', supply)
    assert wrapper.wait_stopped()[0] is stopped


def test_pre_rewind_zero_cannot_confirm_later_stop(clocked, monkeypatch):
    """이전 시계 구간의 속도 0 표본을 이후 STOP 확인 중에 전달한다."""
    wrapper, clock = clocked
    sample(wrapper, 99.99)
    clock.now = 99.90
    assert not wrapper.is_odom_stopped()  # 역행을 확인
    clock.now = 100.10  # 이후 STOP이 정지 근거 수집을 시작한다.

    def supply(condition, _timeout_sec):
        """역행 전에 100.30초에 만들어져 늦게 도착한 중복 표본을 주입한다."""
        clock.now = 100.35
        sample(wrapper, 100.30)
        sample(wrapper, 100.30)
        return condition()

    monkeypatch.setattr(wrapper, '_wait_until', supply)
    assert not wrapper.wait_stopped()[0]


def test_duplicate_odom_cannot_replace_moving_sample(clocked):
    """같은 측정 시각에 뒤따라온 속도 0은 저장된 움직임을 덮지 못한다."""
    wrapper, _ = clocked
    sample(wrapper, 99.99, speed=0.2)
    sample(wrapper, 99.99)
    assert not wrapper.is_odom_stopped()


def test_waiting_stop_cannot_cross_ros_clock_rewind(clocked, monkeypatch):
    """정지 확인 중 시계가 역행하면 기존 확인을 이후 메시지로 성공시키지 않는다."""
    wrapper, clock = clocked

    def supply(condition, _timeout_sec):
        """역행을 관측하고, 원래 시각을 지나도록 진행한 뒤 이전 표본을 전달한다."""
        clock.now = 99.90
        assert not condition()
        clock.now = 100.50
        sample(wrapper, 100.30)
        return condition()

    monkeypatch.setattr(wrapper, '_wait_until', supply)
    assert not wrapper.wait_stopped()[0]


def test_restarted_wrapper_rejects_pre_rewind_zero(env, monkeypatch, tmp_path):  # noqa: F811
    """SQLite 파일을 같은 로봇의 새 호출기가 다시 열어 시각 차단을 이어받는다."""
    _, _, node = env
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(clock.now * 1e9))))
    journal = str(tmp_path / 'goals.sqlite3')
    first = NavClientWrapper(node, goal_journal_path=journal, odom_topic_name='clock_restart_first')
    clock.now = 99.90
    assert not first.is_odom_stopped()
    first.close_goal_journal()
    clock.now = 100.10
    reopened = NavClientWrapper(node, goal_journal_path=journal, odom_topic_name='clock_restart_second')
    clock.now = 100.50
    sample(reopened, 100.30)
    try:
        assert not reopened.is_odom_stopped()
        assert not reopened.wait_stopped()[0]
    finally:
        reopened.close_goal_journal()


def test_ros_jump_callback_blocks_between_odom_reads(env, monkeypatch):  # noqa: F811
    """수신 콜백이 역행 구간을 직접 읽지 않아도 ROS 시각 변경 통지가 정지 근거를 막는다."""
    _, _, node = env
    clock = ROSClock()
    clock._set_ros_time_is_active(True)
    clock.set_ros_time_override(Time(seconds=100))
    monkeypatch.setattr(node, 'get_clock', lambda: clock)
    wrapper = NavClientWrapper(node, odom_topic_name='clock_jump_test')
    clock.set_ros_time_override(Time(seconds=99))  # 중간 시각을 호출기가 읽지 않음
    clock.set_ros_time_override(Time(seconds=100, nanoseconds=25_000_000))
    sample(wrapper, 100.01)
    assert not wrapper.is_odom_stopped()
