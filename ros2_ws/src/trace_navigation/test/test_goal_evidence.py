"""가짜 Nav2에서 종결을 증명하지 못한 목표가 새 주행을 차단하는지 검사한다."""
import signal
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
import pytest
from rclpy.action.client import ClientGoalHandle
from rclpy.task import Future

from test.test_nav_client_wrapper import _cancel_after_start, _make_pose, _wait_for, env  # noqa: F401
from test.test_navigation_process import bench  # noqa: F401
from test.test_route_executor import _goal, STOP
from trace_navigation.nav_client_wrapper import OUTCOME_FAILED


@pytest.mark.parametrize('fault', ['cancel', 'get_result', 'future', 'cancelled_future', 'unknown', 'canceling'])
def test_unproven_result_keeps_goal_tracked(env, monkeypatch, fault):  # noqa: F811
    """취소·결과 조회 예외 및 종결 전 결과에서 STOP과 새 주행을 거부한다."""
    wrapper, fake, _ = env
    fake.default_nav_mode = 'reject_cancel'  # 시험 중에는 실제로 가짜 목표가 계속 실행된다.
    fake.exec_duration_sec = 15.0

    def broken(_handle):
        """호출 예외 또는 끝났다고 볼 수 없는 Future를 재현한다."""
        if fault in ('cancel', 'get_result'):
            raise RuntimeError('시험용 서비스 호출 예외')
        future = Future()
        if fault == 'future':
            future.set_exception(RuntimeError('시험용 결과 예외'))
        elif fault == 'cancelled_future':
            future.cancel()
        else:
            status = GoalStatus.STATUS_UNKNOWN if fault == 'unknown' else GoalStatus.STATUS_CANCELING
            future.set_result(SimpleNamespace(status=status))
        return future

    method = 'cancel_goal_async' if fault == 'cancel' else 'get_result_async'
    with monkeypatch.context() as inject:
        inject.setattr(ClientGoalHandle, method, broken)
        result = (_cancel_after_start(wrapper, fake) if fault == 'cancel'
                  else wrapper.send_goal(_make_pose()))
        assert result.outcome == OUTCOME_FAILED and not result.stop_confirmed
    assert not wrapper.cancel_leftovers(0.5)[0]
    assert wrapper.send_goal(_make_pose()).outcome == OUTCOME_FAILED
    assert fake.nav_goal_count == 1  # 새 Nav2 요청은 한 번도 전송하지 않음
    fake._nav_mode = 'succeed'
    assert wrapper.cancel_leftovers(2.0)[0]  # 같은 UUID의 종결 결과가 있어야 잠금을 푼다.


def test_restart_keeps_unfinished_goal_and_recovers(bench):  # noqa: F811
    """주행 프로세스만 강제 종료하고 같은 가짜 Nav2에서 종결을 다시 확인한다."""
    bench.fake.exec_duration_sec = 90.0  # DDS가 죽은 서버를 내릴 때까지 가짜 목표를 계속 실행
    bench.drive(('a',))
    assert bench.quit(signal.SIGKILL)[0] == -signal.SIGKILL
    assert _wait_for(lambda: not bench.routes.server_is_ready(), 35.0)  # 이전 서버의 DDS 발견 정보가 사라질 때까지 대기
    bench.start_navigation()
    assert bench.fake.speed > 0.0  # 새 주행 노드를 켜도 이전 Nav2 목표는 살아 있다.
    assert not bench.send(_goal(['b'])).accepted
    assert bench.fake.nav_goal_count == 1
    assert bench.call(STOP).success
    assert bench.fake.speed == 0.0
    assert bench.send(_goal(['b'])).accepted


def test_unknown_id_after_restart_does_not_clear_journal(env, monkeypatch, tmp_path):  # noqa: F811
    """전송 예외 뒤 재시작해 UUID를 모른다는 응답을 받아도 기록을 유지한다."""
    from trace_navigation.nav_client_wrapper import NavClientWrapper

    _, fake, node = env
    path = str(tmp_path / 'goals.sqlite3')
    first = NavClientWrapper(node, goal_journal_path=path, response_timeout_sec=1.0)
    assert first._nav_client.wait_for_server(2.0)

    def broken_send(*_args, **_kwargs):
        """클라이언트가 예외를 받았으므로 전송·수락 여부는 미확인이다."""
        raise RuntimeError('시험용 전송 예외')

    monkeypatch.setattr(first._nav_client, 'send_goal_async', broken_send)
    assert first.send_goal(_make_pose()).outcome == OUTCOME_FAILED
    first.close_goal_journal()
    reopened = NavClientWrapper(node, goal_journal_path=path, response_timeout_sec=1.0)
    try:
        assert reopened._nav_client.wait_for_server(2.0)
        assert not reopened.cancel_leftovers(0.5)[0]
        assert not reopened.wait_stopped()[0]
        assert reopened.send_goal(_make_pose()).outcome == OUTCOME_FAILED
        assert fake.nav_goal_count == 0  # 모르는 UUID 때문에 새 목표를 보내지 않았다.
    finally:
        reopened.close_goal_journal()
