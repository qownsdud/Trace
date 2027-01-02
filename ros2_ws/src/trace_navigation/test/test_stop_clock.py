"""가짜 ROS 시계로 정지 표본의 시각 순서와 오차 여유를 검증한다."""
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import pytest

from test.test_nav_client_wrapper import env  # noqa: F401
from trace_navigation.nav_client_wrapper import NavClientWrapper


@pytest.fixture
def clocked(env, monkeypatch):  # noqa: F811
    """정지 판정에 사용할 시각과 입력 표본을 직접 진행할 수 있게 한다."""
    _, _, node = env
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(clock.now * 1e9))))
    wrapper = NavClientWrapper(node, odom_topic_name='clock_test_odom')
    return wrapper, clock


def sample(wrapper, stamp):
    """실제 ROS 메시지 형식으로 지정 시각의 속도 0을 전달한다."""
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    wrapper._on_odom(msg)


def test_rollback_rejects_cached_and_replayed_odom(clocked):
    """ROS 시계가 후퇴하면 최근 정지 표본도 거부하고 이전 최고 시각 이후의 표본으로 회복한다."""
    wrapper, clock = clocked
    sample(wrapper, 99.99)
    assert wrapper.is_odom_stopped()
    clock.now = 99.95
    sample(wrapper, 99.94)
    assert not wrapper.is_odom_stopped()
    clock.now = 100.10
    sample(wrapper, 100.08)
    assert wrapper.is_odom_stopped()


@pytest.mark.parametrize('stamp,stopped', [(100.03, False), (100.08, True)])
def test_stop_requires_sample_after_skew_margin(clocked, monkeypatch, stamp, stopped):
    """수신 당시 미래가 아니어도 확인 시작과의 차이가 50 ms 이하면 거부한다."""
    wrapper, clock = clocked

    def supply(condition, _timeout_sec):
        """정지 확인이 이미 시작된 뒤 표본을 전달한다."""
        clock.now = 100.12
        sample(wrapper, stamp)
        return condition()

    monkeypatch.setattr(wrapper, '_wait_until', supply)
    assert wrapper.wait_stopped()[0] is stopped
