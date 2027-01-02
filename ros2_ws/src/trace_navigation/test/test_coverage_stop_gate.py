"""F-3: 커버리지 노드가 정지를 확인하기 전에는 새 Goal을 보내지 않는지 시험한다(통신 없는 가짜 응답)."""
from concurrent.futures import Future
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from trace_interfaces.action import ExecuteRoute

from test.test_coverage_grid import _real_grid, _start_poses, ZONES_YAML
from trace_navigation import coverage_coordinator_node as module

Result = ExecuteRoute.Result


class Robot:
    """robot1의 서비스와 액션을 가짜로 바꾼 커버리지 노드를 조작한다."""

    def __init__(self, monkeypatch):
        """노드를 만들고 첫 경로를 보내게 한다."""
        self.now = time.monotonic()
        monkeypatch.setattr(module.time, 'monotonic', lambda: self.now)  # 시험이 시간을 직접 움직임
        self.node = module.CoverageCoordinatorNode(
            parameter_overrides=[rclpy.Parameter('zones_file', value=ZONES_YAML)])
        self.node._grid = _real_grid()
        self.stops, self.goals, self.handles = [], [], []
        self.track = self.node._tracks['robot1']
        self.pose = _start_poses(self.node._grid)['robot1']
        for client in self.node._action_clients.values():
            client.destroy()
        control, action = Mock(), Mock()
        control.service_is_ready.return_value = True
        control.call_async.side_effect = lambda _request: self._new(self.stops)
        action.server_is_ready.return_value = True
        action.send_goal_async.side_effect = lambda _goal, **_kw: self._new(self.goals)
        other = Mock()
        other.server_is_ready.return_value = False
        self.control = control
        self.node._control_clients = {'robot1': control, 'robot2': Mock()}
        self.node._action_clients = {'robot1': action, 'robot2': other}
        self.tick()
        assert len(self.goals) == 1

    @staticmethod
    def _new(items):
        """응답을 아직 받지 않은 Future를 기록한다."""
        items.append(Future())
        return items[-1]

    def tick(self, seconds=0.0, fresh=True):
        """시간을 보내고 제어 주기를 한 번 실행한다. fresh면 로봇 위치를 최신으로 만든다."""
        self.now += seconds
        if fresh:
            self.track.pose, self.track.is_localized = self.pose, True
            self.track.last_pose_sec = self.now
        self.node._on_control_tick()

    def accept(self, index=-1):
        """Goal을 수락한다."""
        handle = Mock(accepted=True)
        handle.result = Future()
        handle.get_result_async.return_value = handle.result
        self.handles.append(handle)
        self.goals[index].set_result(handle)

    def finish(self, status, index=-1):
        """경로 결과를 전달한다."""
        self.handles[index].result.set_result(
            SimpleNamespace(result=SimpleNamespace(status=status)))

    def reply(self, success, index=-1):
        """STOP 응답을 전달한다."""
        self.stops[index].set_result(SimpleNamespace(success=success, message='시험'))

    def preempt(self):
        """우선 구역을 바꿔 진행 중인 경로를 선점한다."""
        self.node._on_command(SimpleNamespace(
            data='{"cmd": "set_priority", "zones": ["zone_c"], "preempt": true}'))


@pytest.fixture
def robot(monkeypatch):
    """ROS를 시작하고 첫 경로가 주행 중인 로봇을 만든다."""
    rclpy.init()
    item = Robot(monkeypatch)
    item.accept()
    yield item
    item.node.destroy_node()
    rclpy.try_shutdown()


def test_confirmed_stop_sends_next_goal(robot):
    """STOP 성공과 이전 경로 종료를 모두 확인하면 다음 경로를 보낸다."""
    robot.preempt()
    robot.reply(True)
    assert len(robot.goals) == 1  # 이전 경로의 결과를 기다림
    robot.finish(Result.STATUS_CANCELED)
    assert len(robot.goals) == 2


@pytest.mark.parametrize('failure', ['rejected', 'silent', 'exception', 'no_service'])
def test_unconfirmed_stop_never_sends_goal(robot, failure):
    """거부·무응답·예외·서비스 미준비가 60초 이어져도 새 Goal은 0건이고 STOP을 다시 보낸다."""
    if failure == 'no_service':
        robot.control.service_is_ready.return_value = False
    robot.preempt()
    robot.finish(Result.STATUS_CANCELED)
    for _ in range(120):
        for future in robot.stops:
            if not future.done() and failure == 'rejected':
                future.set_result(SimpleNamespace(success=False, message='정지 미확인'))
            elif not future.done() and failure == 'exception':
                future.set_exception(RuntimeError('통신 오류'))
        robot.tick(0.5)
    assert len(robot.goals) == 1
    assert robot.track.state == 'PREEMPTING'
    if failure != 'no_service':
        assert len(robot.stops) > 1
    robot.control.service_is_ready.return_value = True
    robot.tick(11.0)  # 무응답 제한 시간도 지나 STOP을 다시 보냄
    robot.reply(True)
    assert len(robot.goals) == 2  # 정지를 확인한 뒤에만 이어 감


def test_late_stop_reply_waits(robot):
    """응답이 늦어도 오기 전까지 새 Goal을 보내지 않는다."""
    robot.preempt()
    robot.finish(Result.STATUS_CANCELED)
    robot.tick(9.0)
    assert len(robot.goals) == 1
    robot.reply(True, 0)
    assert len(robot.goals) == 2


def test_unknown_goal_acceptance_waits(monkeypatch):
    """수락 여부를 모르는 Goal이 있으면 STOP이 성공해도 기다리고, 늦게 수락되면 다시 정지시킨다."""
    rclpy.init()
    robot = Robot(monkeypatch)
    try:
        robot.preempt()
        robot.reply(True)
        robot.tick(60.0)
        assert len(robot.goals) == 1
        robot.accept()
        assert robot.handles[0].cancel_goal_async.called
        assert len(robot.stops) == 2  # 수락 전의 STOP 성공은 근거가 아님
        robot.finish(Result.STATUS_CANCELED)
        assert len(robot.goals) == 1
        robot.reply(True)
        assert len(robot.goals) == 2
    finally:
        robot.node.destroy_node()
        rclpy.try_shutdown()


def test_goal_response_error_needs_new_stop(monkeypatch):
    """정지 중 수락 응답이 예외로 끝나면 그 전에 받은 STOP 성공으로 새 Goal을 보내지 않는다."""
    rclpy.init()
    robot = Robot(monkeypatch)
    try:
        robot.preempt()
        robot.reply(True)
        robot.goals[0].set_exception(RuntimeError('통신 오류'))
        robot.tick(0.5)
        assert len(robot.goals) == 1 and len(robot.stops) == 2
        robot.reply(True)
        assert len(robot.goals) == 2
    finally:
        robot.node.destroy_node()
        rclpy.try_shutdown()


def test_lost_result_after_confirmed_stop_continues(robot):
    """정지는 확인했는데 결과만 유실되면 제한 시간 뒤 이어 간다(영구 정체 방지)."""
    robot.preempt()
    robot.reply(True)
    robot.tick(5.0)
    assert len(robot.goals) == 1
    robot.tick(6.0)
    assert len(robot.goals) == 2


@pytest.mark.parametrize('status', [Result.STATUS_FAILED, Result.STATUS_BLOCKED, None])
def test_abnormal_result_needs_stop(robot, status):
    """주행 실패·차단·결과 예외 뒤에는 STOP을 확인한 뒤에만 다음 경로를 보낸다."""
    if status is None:
        robot.handles[0].result.set_exception(RuntimeError('통신 오류'))
    else:
        robot.finish(status)
    assert len(robot.stops) == 1
    robot.tick(8.0)
    assert len(robot.goals) == 1
    robot.reply(True)
    robot.tick(6.0)
    assert len(robot.goals) == 2


def test_stale_robot_needs_stop_before_new_goal(robot):
    """위치가 끊긴 로봇은 돌아와도 정지를 확인하기 전까지 새 Goal을 받지 않는다."""
    robot.tick(6.0, fresh=False)
    assert robot.track.state == 'PREEMPTING' and len(robot.stops) == 1
    robot.tick(1.0)  # 위치 복구
    robot.finish(Result.STATUS_CANCELED)
    robot.tick(1.0)
    assert len(robot.goals) == 1
    robot.reply(True)
    robot.tick(0.5)
    assert len(robot.goals) == 2


def test_stop_rejected_then_confirmed_while_paused(robot):
    """운영자 일시정지 중에는 정지를 확인해도 새 Goal을 보내지 않는다."""
    robot.node._on_command(SimpleNamespace(data='{"cmd": "pause"}'))
    robot.finish(Result.STATUS_CANCELED)
    robot.reply(False)
    robot.tick(1.5)
    robot.reply(True)
    robot.tick(0.5)
    assert robot.track.state == 'IDLE' and len(robot.goals) == 1


def test_slow_stop_reply_after_resend_converges(robot):
    """주행 노드가 최대 13.5초 뒤에 답해도 10초에 다시 보낸 STOP의 응답으로 이어 가고, 그 전에는 출발하지 않는다."""
    robot.preempt()
    robot.finish(Result.STATUS_CANCELED)
    robot.tick(10.0)
    assert len(robot.stops) == 2  # 커버리지 제한 10초에 다시 보냄
    robot.tick(3.5)
    robot.reply(True, 0)  # 이미 버린 요청의 늦은 응답
    assert len(robot.goals) == 1
    robot.reply(True, 1)
    assert len(robot.goals) == 2


def test_central_control_takes_over(robot):
    """관제가 나타나면 자기 경로만 멈추고 새 경로를 보내지 않는다. 관제가 사라져도 저절로 출발하지 않는다."""
    central = {'count': 1}
    robot.node.count_publishers = lambda _topic: central['count']
    robot.tick(0.5)
    assert len(robot.stops) == 1  # 자기 경로 정지
    robot.reply(False)
    robot.finish(Result.STATUS_CANCELED)
    for _ in range(40):
        robot.tick(0.5)
    assert len(robot.stops) == 1  # 끝난 자기 경로 때문에 관제 경로를 멈추지 않음
    robot.node._on_command(SimpleNamespace(data='{"cmd": "resume"}'))
    robot.tick(0.5)
    assert len(robot.goals) == 1  # 관제가 있으면 재개 명령도 거부
    central['count'] = 0
    robot.tick(0.5)
    assert len(robot.goals) == 1  # 관제 단절만으로 출발하지 않음
    robot.node._on_command(SimpleNamespace(data='{"cmd": "resume"}'))
    robot.tick(0.5)
    robot.reply(True)
    robot.tick(0.5)
    assert len(robot.goals) == 2  # 운영자 재개와 정지 확인 뒤에만 이어 감


def test_central_control_keeps_stopping_own_running_route(robot):
    """관제가 있어도 아직 끝나지 않은 자기 경로는 정지가 확인될 때까지 STOP을 다시 보낸다."""
    robot.node.count_publishers = lambda _topic: 1
    robot.tick(0.5)
    robot.reply(False)
    robot.tick(1.5)
    assert len(robot.stops) == 2 and len(robot.goals) == 1
