"""가짜 Nav2로 NavClientWrapper를 시험한다. 실제 로봇에는 연결하지 않는다."""
import os
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

# 실제 로봇과 섞이지 않도록 도메인을 바꾸고 이 PC 안에서만 통신한다.
os.environ['ROS_DOMAIN_ID'] = '92'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('ROS_DISCOVERY_SERVER', None)
os.environ.pop('ROS_SUPER_CLIENT', None)
os.environ.pop('ROS_LOCALHOST_ONLY', None)

from action_msgs.msg import GoalStatus  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from trace_navigation import nav_client_wrapper as nav  # noqa: E402


class FakeNav2:
    """정해 둔 순서대로 응답하는 가짜 Nav2."""

    def __init__(self, node, ns, plan):
        """plan은 목표마다 할 행동 목록이다. 마지막 행동은 계속 반복한다."""
        self.plan = plan
        self.count = 0      # 받은 목표 수
        self.canceled = 0   # 취소가 끝난 목표 수
        self.stop = False   # 시험이 끝나면 이동 흉내를 멈춘다
        self.server = ActionServer(
            node, NavigateToPose, f'/{ns}/navigate_to_pose', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup())

    def action(self):
        """지금 목표에 적용할 행동을 반환한다."""
        return self.plan[min(self.count, len(self.plan)) - 1]

    def on_goal(self, _):
        """목표를 세고 수락하거나 거부한다."""
        self.count += 1
        if self.action() == 'late':
            time.sleep(1.5)   # 제한 시간보다 늦게 수락한다
        return GoalResponse.REJECT if self.action() == 'reject' else GoalResponse.ACCEPT

    def on_cancel(self, _):
        """취소를 받아들이거나 무시한다."""
        return CancelResponse.REJECT if self.action() == 'ignore' else CancelResponse.ACCEPT

    def execute(self, goal):
        """행동에 따라 도착, 포기, 계속 이동을 흉내 낸다."""
        action = self.action()
        goal.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.5))
        time.sleep(0.1)
        if action == 'abort':
            goal.abort()
        elif action == 'succeed':
            goal.succeed()
        else:
            # 취소되거나 시험이 끝날 때까지 계속 이동하는 상태로 둔다.
            while not goal.is_cancel_requested and not self.stop:
                time.sleep(0.02)
            if goal.is_cancel_requested:
                self.canceled += 1
                goal.canceled()
            else:
                goal.abort()
        return NavigateToPose.Result()


@pytest.fixture
def setup():
    """시험마다 노드를 새로 만들고, 끝나면 정리한다."""
    rclpy.init()
    node = rclpy.create_node('nav_wrapper_test')
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    fakes = []

    def make(plans, **options):
        """로봇별 행동으로 가짜 Nav2와 시험할 객체를 만든다."""
        settings = {'retry_limit': 3, 'retry_wait_sec': 0.2, 'response_timeout_sec': 1.0}
        wrapper = nav.NavClientWrapper(node, **{**settings, **options})
        for ns, plan in plans.items():
            wrapper.add_robot(ns)
            # plan이 None이면 Nav2가 꺼진 상황이므로 서버를 만들지 않는다.
            if plan:
                fakes.append(FakeNav2(node, ns, plan))
        return wrapper, fakes

    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield make
    for fake in fakes:
        fake.stop = True
    time.sleep(0.1)
    executor.shutdown()
    thread.join(timeout=3)
    node.destroy_node()
    rclpy.shutdown()


def goal_pose():
    """시험용 목표 위치를 만든다."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.orientation.w = 1.0
    return pose


def after(seconds):
    """지정한 시간이 지나면 True를 반환하는 취소 함수를 만든다."""
    end = time.monotonic() + seconds
    return lambda: time.monotonic() > end


def test_succeeds_and_reports_feedback(setup):
    """NAV-01: 도착을 보고하고 남은 거리를 전달한다."""
    wrapper, _ = setup({'robot1': ['succeed']})
    seen = []
    result = wrapper.send_goal('robot1', goal_pose(), on_feedback=lambda *x: seen.append(x))
    assert (result.status, result.error_code, result.retry_count) == (nav.STATUS_SUCCEEDED, '', 0)
    assert (1.5, 0) in seen


def test_cancel_while_moving(setup):
    """NAV-02: 이동 중 취소하면 Nav2에서도 취소된다."""
    wrapper, fakes = setup({'robot1': ['move']})
    result = wrapper.send_goal('robot1', goal_pose(), should_cancel=after(0.5))
    assert result.status == nav.STATUS_CANCELED
    assert (fakes[0].count, fakes[0].canceled) == (1, 1)


def test_cancel_while_waiting_to_retry(setup):
    """NAV-03: 재시도를 기다리는 중 취소하면 다시 출발하지 않는다."""
    wrapper, fakes = setup({'robot1': ['abort']}, retry_wait_sec=3.0)
    # 첫 시도는 약 0.1초 만에 끝나므로 1.5초 뒤에는 재시도를 기다리는 중이다.
    result = wrapper.send_goal('robot1', goal_pose(), should_cancel=after(1.5))
    assert (result.status, result.message) == (nav.STATUS_CANCELED, '재시도를 기다리는 중 취소됨')
    assert fakes[0].count == 1


def test_blocked_after_retry_limit(setup):
    """NAV-04: 첫 시도와 재시도 3회가 모두 실패하면 막힘을 보고한다."""
    wrapper, fakes = setup({'robot1': ['abort']})
    result = wrapper.send_goal('robot1', goal_pose())
    assert (result.status, result.error_code) == (nav.STATUS_BLOCKED, nav.ERR_PATH_BLOCKED)
    assert (fakes[0].count, result.retry_count) == (4, 3)


def test_succeeds_on_retry(setup):
    """NAV-07: 두 번 실패한 뒤 도착하면 도착으로 보고한다."""
    wrapper, fakes = setup({'robot1': ['abort', 'abort', 'succeed']})
    result = wrapper.send_goal('robot1', goal_pose())
    assert (result.status, result.retry_count, fakes[0].count) == (nav.STATUS_SUCCEEDED, 2, 3)


@pytest.mark.parametrize('plan', [None, ['reject']])
def test_nav2_unavailable(setup, plan):
    """NAV-06: Nav2가 없거나 목표를 거부하면 길 막힘과 다른 오류를 보고한다."""
    wrapper, _ = setup({'robot1': plan})
    result = wrapper.send_goal('robot1', goal_pose())
    assert (result.status, result.error_code) == (nav.STATUS_FAILED, nav.ERR_NAV_UNAVAILABLE)


def test_cancel_not_confirmed(setup):
    """NAV-08: 취소 확인이 없으면 취소됐다고 보고하지 않는다."""
    wrapper, _ = setup({'robot1': ['ignore']})
    result = wrapper.send_goal('robot1', goal_pose(), should_cancel=after(0.3))
    assert (result.status, result.error_code) == (nav.STATUS_FAILED, nav.ERR_CANCEL_TIMEOUT)


def test_late_goal_is_canceled(setup):
    """NAV-09: 늦게 수락된 목표는 자동으로 취소한다."""
    wrapper, fakes = setup({'robot1': ['late']})
    assert wrapper.send_goal('robot1', goal_pose()).error_code == nav.ERR_NAV_UNAVAILABLE
    end = time.monotonic() + 3
    while not fakes[0].canceled and time.monotonic() < end:
        time.sleep(0.05)
    assert fakes[0].canceled == 1


def test_two_robots_are_independent(setup):
    """NAV-10: 로봇 1이 이동 중이어도 로봇 2는 따로 도착한다."""
    wrapper, fakes = setup({'robot1': ['move'], 'robot2': ['succeed']})
    results = {}
    thread = threading.Thread(target=lambda: results.update(
        robot1=wrapper.send_goal('robot1', goal_pose(), should_cancel=after(1.5))))
    thread.start()
    results['robot2'] = wrapper.send_goal('robot2', goal_pose())
    # 로봇 2가 도착했을 때 로봇 1은 아직 이동 중이어야 한다.
    assert results['robot2'].status == nav.STATUS_SUCCEEDED and 'robot1' not in results
    thread.join()
    assert results['robot1'].status == nav.STATUS_CANCELED
    assert [fake.count for fake in fakes] == [1, 1]


# 아래 시험은 통신 예외처럼 가짜 Nav2로 만들기 어려운 상황을 모의 객체로 만든다.
# 파트 3과 합의 전인 임시 오류 코드이다. 이름이 바뀌면 여기도 함께 바꾼다.
ERR_NAV_RESULT_UNKNOWN = 'ERR_NAV_RESULT_UNKNOWN'
ERR_NAV_ABORTED = 'ERR_NAV_ABORTED'
ERR_GOAL_BUSY = 'ERR_GOAL_BUSY'


class MockFuture:
    """값이나 예외를 돌려주는 모의 응답. 아무것도 주지 않으면 끝나지 않는다."""

    def __init__(self, value=None, error=None):
        self.value, self.error, self.callback = value, error, None

    def done(self):
        """값이나 예외가 정해졌으면 True를 반환한다."""
        return self.value is not None or self.error is not None

    def result(self):
        """정해진 예외를 내거나 값을 반환한다."""
        if self.error:
            raise self.error
        return self.value

    def add_done_callback(self, callback):
        """늦은 응답을 흉내 내도록 콜백을 보관한다."""
        self.callback = callback


def finished(status):
    """지정한 최종 상태로 끝난 결과 응답을 만든다."""
    return MockFuture(SimpleNamespace(status=status))


def cancel_reply(accepted):
    """취소 수락 또는 거부 응답을 만든다."""
    return MockFuture(SimpleNamespace(return_code=0 if accepted else 1,
                                      goals_canceling=[object()] if accepted else []))


def mock_nav(result=None, cancel=None, sent=None):
    """모의 Nav2와 시험할 객체를 만든다. 출력: 시험할 객체, 액션 연결, 목표"""
    wrapper = nav.NavClientWrapper(
        MagicMock(), retry_limit=3, retry_wait_sec=0.05, response_timeout_sec=0.4)
    # 진행 소식을 기다리는 제한 시간이다. 시험이 빨리 끝나도록 짧게 바꾼다.
    wrapper._feedback_timeout_sec = 0.4
    goal = MagicMock(accepted=True)
    goal.get_result_async.return_value = result or MockFuture()
    goal.cancel_goal_async.return_value = cancel or cancel_reply(True)
    client = MagicMock()
    client.server_is_ready.return_value = True
    client.send_goal_async.return_value = sent or MockFuture(goal)
    wrapper._clients['robot1'] = client
    return wrapper, client, goal


def run(wrapper, should_cancel=lambda: False, limit_sec=4.0):
    """제한 시간 안에 결과가 오는지 확인한다. 예외가 나면 시험을 실패로 처리한다."""
    box = {}

    def work():
        try:
            box['result'] = wrapper.send_goal('robot1', goal_pose(), should_cancel)
        except Exception as error:
            box['error'] = error

    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    thread.join(limit_sec)
    assert not thread.is_alive(), '결과를 반환하지 않고 계속 기다림'
    assert 'error' not in box, f'GoalResult 대신 예외 발생: {box.get("error")!r}'
    return box['result']


def check(result, client, status, code, sends=1):
    """상태, 오류 코드, 목표 전송 횟수와 재시도 횟수를 확인한다."""
    assert (result.status, result.error_code) == (status, code)
    assert client.send_goal_async.call_count == sends
    assert result.retry_count == max(sends - 1, 0)


@pytest.mark.parametrize('status', [GoalStatus.STATUS_UNKNOWN, GoalStatus.STATUS_EXECUTING, 99])
def test_unknown_status_is_not_retried(status):
    """NAV-11: 결과를 알 수 없거나 예상하지 못한 상태이면 재시도하지 않는다."""
    wrapper, client, _ = mock_nav(finished(status))
    check(run(wrapper), client, nav.STATUS_FAILED, ERR_NAV_RESULT_UNKNOWN)


def test_cancel_rejected_then_unknown():
    """NAV-12: 취소가 거부된 뒤 결과를 모르면 취소됐다고 보고하지 않는다."""
    wrapper, client, goal = mock_nav(cancel=cancel_reply(False))
    result_future = goal.get_result_async.return_value

    def reject():
        # 취소를 거부하고 곧바로 알 수 없는 상태로 끝난다.
        result_future.value = SimpleNamespace(status=GoalStatus.STATUS_UNKNOWN)
        return cancel_reply(False)

    goal.cancel_goal_async.side_effect = reject
    result = run(wrapper, after(0.1))
    check(result, client, nav.STATUS_FAILED, ERR_NAV_RESULT_UNKNOWN)
    assert '움직일 수 있음' in result.message


@pytest.mark.parametrize('when, code', [
    ('send', nav.ERR_NAV_UNAVAILABLE), ('reply', ERR_NAV_RESULT_UNKNOWN)])
def test_send_exception(when, code):
    """NAV-13: 목표 전송이나 수락 응답에서 예외가 나면 실패를 반환한다."""
    wrapper, client, _ = mock_nav(sent=MockFuture(error=RuntimeError('reply')))
    if when == 'send':
        client.send_goal_async.side_effect = RuntimeError('send')
    check(run(wrapper), client, nav.STATUS_FAILED, code)
    assert wrapper._node.get_logger.called


@pytest.mark.parametrize('when', ['request', 'reply'])
def test_result_exception(when):
    """NAV-14: 결과 조회에서 예외가 나면 취소를 시도하고 실패를 반환한다."""
    wrapper, client, goal = mock_nav(MockFuture(error=RuntimeError('reply')))
    if when == 'request':
        goal.get_result_async.side_effect = RuntimeError('request')
    check(run(wrapper), client, nav.STATUS_FAILED, ERR_NAV_RESULT_UNKNOWN)
    assert goal.cancel_goal_async.call_count == 1
    assert wrapper._node.get_logger.called


def test_no_result_while_server_alive():
    """NAV-15: 서버는 있지만 소식이 끊기면 취소를 시도하고 실패를 반환한다."""
    wrapper, client, goal = mock_nav()
    check(run(wrapper), client, nav.STATUS_FAILED, ERR_NAV_RESULT_UNKNOWN)
    assert goal.cancel_goal_async.call_count == 1


def test_duplicate_goal_is_rejected():
    """NAV-16: 이동 중인 로봇에 온 두 번째 목표는 Nav2에 보내지 않는다."""
    wrapper, client, _ = mock_nav()
    stop = threading.Event()
    first = threading.Thread(
        target=wrapper.send_goal, args=('robot1', goal_pose(), stop.is_set), daemon=True)
    first.start()
    time.sleep(0.15)
    second = run(wrapper, after(0.1))
    stop.set()
    first.join(2)
    assert (second.status, second.error_code) == (nav.STATUS_FAILED, ERR_GOAL_BUSY)
    assert (client.send_goal_async.call_count, second.retry_count) == (1, 0)


def test_connection_lost_while_moving():
    """NAV-17: 이동 중 연결이 끊기면 취소를 시도하고 정지를 단정하지 않는다."""
    wrapper, client, goal = mock_nav()
    wrapper._feedback_timeout_sec = 5.0
    moving = threading.Event()
    goal.get_result_async.side_effect = lambda: moving.set() or MockFuture()
    client.server_is_ready.side_effect = lambda: not moving.is_set()
    result = run(wrapper)
    check(result, client, nav.STATUS_FAILED, nav.ERR_NAV_UNAVAILABLE)
    assert goal.cancel_goal_async.call_count == 1
    assert '움직일 수 있음' in result.message


@pytest.mark.parametrize('when', ['request', 'reply'])
def test_cancel_exception(when):
    """NAV-18: 취소 요청이나 응답에서 예외가 나면 취소됐다고 보고하지 않는다."""
    wrapper, client, goal = mock_nav(cancel=MockFuture(error=RuntimeError('reply')))
    if when == 'request':
        goal.cancel_goal_async.side_effect = RuntimeError('request')
    result = run(wrapper, after(0.1))
    check(result, client, nav.STATUS_FAILED, nav.ERR_CANCEL_TIMEOUT)
    assert '움직일 수 있음' in result.message
    assert wrapper._node.get_logger.called


@pytest.mark.parametrize('when', ['accept', 'request', 'reply'])
def test_late_goal_cancel_exception(when):
    """NAV-19: 늦은 목표를 취소하다 예외가 나도 콜백 밖으로 내보내지 않는다."""
    sent = MockFuture()
    wrapper, client, goal = mock_nav(sent=sent)
    check(run(wrapper), client, nav.STATUS_FAILED, nav.ERR_NAV_UNAVAILABLE)
    # 제한 시간이 지난 뒤 수락 응답이 온 상황을 만든다.
    if when == 'accept':
        sent.error = RuntimeError('accept')
    else:
        sent.value = goal
    reply = MockFuture(error=RuntimeError('reply'))
    goal.cancel_goal_async.return_value = reply
    if when == 'request':
        goal.cancel_goal_async.side_effect = RuntimeError('request')
    wrapper._node.reset_mock()
    sent.callback(sent)
    # 취소 응답 콜백이 등록됐으면 그 안의 예외도 확인한다.
    if reply.callback:
        reply.callback(reply)
    assert wrapper._node.get_logger.called, '예외가 로그에 남지 않음'
    assert client.send_goal_async.call_count == 1


@pytest.mark.parametrize('status, expected, code', [
    (GoalStatus.STATUS_ABORTED, nav.STATUS_FAILED, ERR_NAV_ABORTED),
    (GoalStatus.STATUS_SUCCEEDED, nav.STATUS_SUCCEEDED, '')])
def test_final_status_while_canceling(status, expected, code):
    """NAV-20: 취소 중 포기나 도착으로 끝나면 실제 상태를 보고하고 재시도하지 않는다."""
    wrapper, client, goal = mock_nav()
    result_future = goal.get_result_async.return_value

    def accept():
        # 취소를 수락했지만 다른 상태로 끝난다.
        result_future.value = SimpleNamespace(status=status)
        return cancel_reply(True)

    goal.cancel_goal_async.side_effect = accept
    check(run(wrapper, after(0.1)), client, expected, code)
