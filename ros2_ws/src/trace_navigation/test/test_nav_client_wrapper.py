"""`NavClientWrapper` 단위 테스트(Fake Nav2 서버 기반)."""
import threading
import time
import uuid

from geometry_msgs.msg import PoseStamped
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from test.fake_nav2_server import FakeNav2Server
from trace_navigation.nav_client_wrapper import (
    ERR_NAV_FAILED,
    ERR_PATH_BLOCKED,
    NavClientWrapper,
    OUTCOME_BLOCKED,
    OUTCOME_CANCELED,
    OUTCOME_FAILED,
    OUTCOME_SUCCEEDED,
)


def _make_pose(x: float = 1.0, y: float = 0.0) -> PoseStamped:
    """테스트용 `map` 좌표계 `PoseStamped`를 생성한다."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0
    return pose


def _wait_for(condition, timeout: float = 5.0) -> bool:
    """조건이 참이 될 때까지 기다린다."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def env():
    """고유 네임스페이스의 노드, Fake Nav2, 클라이언트, 실행기를 만든다."""
    rclpy.init()
    namespace = f'/t{uuid.uuid4().hex[:8]}'  # 다른 테스트와 이름 충돌 방지
    node = Node('wrapper_client', namespace=namespace)
    server_node = Node('fake_nav2', namespace=namespace)
    fake = FakeNav2Server(server_node)
    wrapper = NavClientWrapper(
        node,
        retry_wait_sec=0.1,
        response_timeout_sec=1.0,
        stop_confirm_timeout_sec=0.5,
    )
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    executor.add_node(server_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert _wait_for(wrapper._nav_client.server_is_ready)
    assert _wait_for(wrapper._spin_client.server_is_ready)
    assert _wait_for(lambda: fake._odom_pub.get_subscription_count() > 0)
    yield wrapper, fake, node
    fake.destroy()
    executor.shutdown(timeout_sec=2.0)
    thread.join(timeout=2.0)
    node.destroy_node()
    server_node.destroy_node()
    rclpy.shutdown()


def _cancel_after_start(wrapper, fake):
    """목표가 서버에 도달한 뒤 취소를 요청하고 결과를 반환한다."""
    return wrapper.send_goal(
        _make_pose(),
        should_cancel=lambda: fake.nav_goal_count > 0,
    )


def test_send_goal_succeeded(env):
    """정상 도착하고 피드백을 받는다."""
    wrapper, fake, _ = env
    feedback = []
    result = wrapper.send_goal(
        _make_pose(), on_feedback=lambda d, r: feedback.append((d, r)))
    assert result.outcome == OUTCOME_SUCCEEDED
    assert result.retry_count == 0
    assert feedback


def test_retry_then_succeed(env):
    """ABORTED 2회 뒤 3번째에 성공한다."""
    wrapper, fake, _ = env
    fake.nav_mode_queue.extend(['abort', 'abort'])
    result = wrapper.send_goal(_make_pose())
    assert result.outcome == OUTCOME_SUCCEEDED
    assert result.retry_count == 2
    assert fake.nav_goal_count == 3


def test_retry_exhausted_blocked(env):
    """계속 ABORTED면 4회 전송 후 BLOCKED가 된다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = 'abort'
    result = wrapper.send_goal(_make_pose())
    assert result.outcome == OUTCOME_BLOCKED
    assert result.error_code == ERR_PATH_BLOCKED
    assert fake.nav_goal_count == 4


@pytest.mark.parametrize('mode', ['unknown', 'reject'])
def test_unknown_or_rejected_no_retry(env, mode):
    """STATUS_UNKNOWN과 목표 거부는 재시도하지 않는다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = mode
    result = wrapper.send_goal(_make_pose())
    assert result.outcome == OUTCOME_FAILED
    assert result.error_code == ERR_NAV_FAILED
    assert fake.nav_goal_count == 1


def test_server_unavailable_failed(env):
    """서버가 없는 액션 이름은 FAILED가 된다."""
    _, _, node = env
    lonely = NavClientWrapper(
        node, response_timeout_sec=0.3, nav_action_name='no_such_action')
    result = lonely.send_goal(_make_pose())
    assert result.outcome == OUTCOME_FAILED
    assert result.error_code == ERR_NAV_FAILED


def test_cancel_confirmed_with_stopped_odom(env):
    """취소 수락과 odom 정지가 확인되면 CANCELED다."""
    wrapper, fake, _ = env
    fake.exec_duration_sec = 3.0
    result = _cancel_after_start(wrapper, fake)
    assert result.outcome == OUTCOME_CANCELED
    assert result.stop_confirmed
    assert fake.cancel_accepted_count == 1


@pytest.mark.parametrize('mode', ['reject_cancel', 'hang_cancel'])
def test_cancel_rejected_or_hang_unconfirmed(env, mode):
    """취소 거부와 취소 후 미종결은 정지 미확인 실패다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = mode
    fake.exec_duration_sec = 3.0
    result = _cancel_after_start(wrapper, fake)
    assert result.outcome == OUTCOME_FAILED
    assert not result.stop_confirmed
    assert fake.nav_goal_count == 1


def test_cancel_with_moving_odom_unconfirmed(env):
    """취소가 끝나도 odom 속도가 남으면 정지 미확인이다."""
    wrapper, fake, _ = env
    fake.exec_duration_sec = 3.0
    fake.moving_after_cancel = True
    result = _cancel_after_start(wrapper, fake)
    assert result.outcome == OUTCOME_FAILED
    assert not result.stop_confirmed


def test_late_accepted_goal_auto_canceled(env):
    """수락 제한 시간 뒤 수락된 목표는 자동으로 취소한다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = 'late_accept'
    fake.accept_delay_sec = 1.5
    result = wrapper.send_goal(_make_pose())
    assert result.outcome == OUTCOME_FAILED
    assert not result.stop_confirmed
    assert _wait_for(lambda: fake.late_goal_canceled)


def test_duplicate_concurrent_goal_rejected(env):
    """진행 중 중복 호출은 즉시 실패한다."""
    wrapper, fake, _ = env
    fake.exec_duration_sec = 1.0
    results = []
    thread = threading.Thread(
        target=lambda: results.append(wrapper.send_goal(_make_pose())))
    thread.start()
    assert _wait_for(lambda: fake.nav_goal_count == 1)
    duplicate = wrapper.send_goal(_make_pose(2.0))
    thread.join(timeout=5.0)
    assert duplicate.outcome == OUTCOME_FAILED
    assert results[0].outcome == OUTCOME_SUCCEEDED
    assert fake.nav_goal_count == 1


def test_abort_during_cancel_not_retried(env):
    """취소 중 ABORTED는 재시도하지 않는다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = 'abort_on_cancel'
    fake.exec_duration_sec = 3.0
    result = _cancel_after_start(wrapper, fake)
    assert result.outcome == OUTCOME_CANCELED
    assert fake.nav_goal_count == 1


def test_cancel_during_retry_wait(env):
    """재시도 대기 중 취소하면 다시 보내지 않는다."""
    _, fake, node = env
    wrapper = NavClientWrapper(node, retry_wait_sec=2.0)
    assert _wait_for(wrapper._nav_client.server_is_ready)
    fake.default_nav_mode = 'abort'
    cancel = threading.Event()
    results = []
    thread = threading.Thread(target=lambda: results.append(
        wrapper.send_goal(_make_pose(), should_cancel=cancel.is_set)))
    thread.start()
    assert _wait_for(lambda: fake.nav_goal_count == 1)
    time.sleep(0.8)  # ABORTED 수신 후 재시도 대기 구간
    cancel.set()
    thread.join(timeout=5.0)
    assert results[0].outcome == OUTCOME_CANCELED
    assert fake.nav_goal_count == 1


def test_spin_step_succeed_and_abort(env):
    """Spin은 성공·실패 모두 한 번만 시도한다."""
    wrapper, fake, _ = env
    assert wrapper.spin_step(1.57).outcome == OUTCOME_SUCCEEDED
    fake.spin_mode = 'abort'
    assert wrapper.spin_step(1.57).outcome == OUTCOME_BLOCKED
    assert fake.spin_goal_count == 2
