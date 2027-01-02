"""일시 정지가 끝나기 전에 후보를 거절해도 탐색이 재개되는지 ROS 실행기 없이 확인한다."""

from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from test_expanded_search import Mission
from trace_coordinator.coordinator_node import ControlMission, NavControl, ROBOTS

PAUSE = NavControl.Request.CMD_PAUSE
RESUME = NavControl.Request.CMD_RESUME
STOP = NavControl.Request.CMD_STOP


# 기능: 두 로봇이 탐색 중이고 주행 제어 응답을 시험이 직접 정하는 상황을 만든다.
# 입력: monkeypatch. 출력: calls에 로봇별 (명령, 응답 Future)를 기록하는 객체.
class RejectedMission:
    def __init__(self, monkeypatch):
        self.now = 100.0  # 실제로 기다리지 않고 기한을 넘긴다.
        monkeypatch.setattr(
            'trace_coordinator.coordinator_node.time.monotonic', lambda: self.now)
        self.mission = Mission(['zone_a', 'zone_b', 'zone_c'])
        self.node = self.mission.node
        self.node.perception_error_code = dict.fromkeys(ROBOTS, '')  # 장애 정지에서 읽는다.
        self.calls = {robot: [] for robot in ROBOTS}
        for robot in ROBOTS:
            self.node.nav_ctrl_cli[robot].call_async.side_effect = self._sender(robot)

    # 기능: 로봇별 주행 제어 전송을 기록하는 함수를 만든다.
    def _sender(self, robot):
        def send(request):
            future = Future()
            self.calls[robot].append((request.command, future))
            return future
        return send

    # 기능: 로봇에 보낸 명령 목록을 반환한다.
    def commands(self, robot):
        return [command for command, _ in self.calls[robot]]

    # 기능: 지정한 순번의 명령에 응답한다.
    def reply(self, robot, index, success):
        self.calls[robot][index][1].set_result(
            SimpleNamespace(success=success, message='' if success else '거부'))

    # 기능: 후보를 거절하고, 아직 정지 중인 두 로봇이 재개를 거부한 상황까지 진행한다.
    def reject_while_pausing(self):
        self.mission.detect()
        assert self.mission.confirm(False).processed
        for robot in ROBOTS:
            assert self.commands(robot) == [PAUSE, RESUME]
            self.reply(robot, 1, False)


@pytest.fixture
def ctx(monkeypatch):
    return RejectedMission(monkeypatch)


# 기능: PAUSE 응답 전에는 기다리고, 응답 뒤 재개가 성공할 때까지만 다시 보낸다.
def test_refused_resume_is_retried_after_pause_reply(ctx):
    ctx.reject_while_pausing()
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME]  # 아직 일시 정지를 마치지 않았다.
    ctx.reply('robot1', 0, True)
    ctx.node._watchdog_tick()
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME, RESUME]  # 응답 전에는 중복 전송하지 않는다.
    assert ctx.commands('robot2') == [PAUSE, RESUME]  # 다른 로봇의 정지는 따로 기다린다.
    ctx.reply('robot1', 2, False)
    ctx.node._watchdog_tick()
    ctx.reply('robot1', 3, True)
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME, RESUME, RESUME]
    assert 'robot1' not in ctx.node.recovery.resume_retries
    assert ctx.node.state == 'SEARCHING'


# 기능: 첫 재개가 성공하면 추가로 보내지 않는다.
def test_accepted_resume_is_not_retried(ctx):
    ctx.mission.detect()
    for robot in ROBOTS:
        ctx.reply(robot, 0, True)
    assert ctx.mission.confirm(False).processed
    for robot in ROBOTS:
        ctx.reply(robot, 1, True)
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME]


# 기능: 중단한 미션은 늦은 PAUSE 응답 뒤에도 다시 출발시키지 않는다.
def test_abort_cancels_retry(ctx):
    ctx.reject_while_pausing()
    assert ctx.node.control(ControlMission.Request.CMD_ABORT).success
    for robot in ROBOTS:
        ctx.reply(robot, 0, True)
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME, STOP]


# 기능: 새 후보를 확인하는 동안에는 이전 거절의 재개를 보내지 않는다.
def test_new_candidate_cancels_retry(ctx):
    ctx.reject_while_pausing()
    ctx.mission.detect()
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    for robot in ROBOTS:
        ctx.reply(robot, 0, True)
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME, PAUSE]


# 기능: 재시도 전에 경로가 끝난 로봇에는 재개를 보내지 않는다.
def test_finished_route_cancels_retry(ctx):
    ctx.reject_while_pausing()
    ctx.mission.finish(0)  # robot1의 경로가 끝났다.
    ctx.reply('robot1', 0, False)
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME]


# 기능: PAUSE가 거부되면 정지가 확인될 때까지 PAUSE를 다시 보낸 뒤에만 재개한다.
def test_failed_pause_is_confirmed_before_resume(ctx):
    ctx.reject_while_pausing()
    ctx.reply('robot1', 0, False)
    ctx.node._watchdog_tick()
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE]  # 응답 전에는 중복 전송하지 않는다.
    ctx.reply('robot1', 2, False)
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1')[-1] == PAUSE  # 여전히 정지를 확인하지 못했다.
    ctx.reply('robot1', 3, True)
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE, PAUSE, RESUME]
    assert 'robot1' in ctx.node.recovery.resume_retries  # 재개 응답 전에는 감시를 유지한다.
    ctx.reply('robot1', 4, True)
    assert 'robot1' not in ctx.node.recovery.resume_retries
    assert ctx.node.state == 'SEARCHING'


# 기능: PAUSE를 보내지 못한 로봇도 주행 중이라고 가정하지 않고 정지와 재개를 차례로 확인한다.
def test_unsent_pause_is_confirmed_before_resume(ctx):
    for robot in ROBOTS:
        ctx.node.nav_ctrl_cli[robot].service_is_ready.return_value = False
    ctx.mission.detect()
    for robot in ROBOTS:
        ctx.node.nav_ctrl_cli[robot].service_is_ready.return_value = True
    assert ctx.mission.confirm(False).processed
    for robot in ROBOTS:
        ctx.reply(robot, 0, False)
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [RESUME, PAUSE]
        ctx.reply(robot, 1, True)
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [RESUME, PAUSE, RESUME]
        ctx.reply(robot, 2, True)
    assert not ctx.node.recovery.resume_retries
    assert ctx.node.state == 'SEARCHING'


# 기능: 첫 RESUME을 보내지 못했거나 응답이 오지 않아도 기한이 지나면 안전 정지한다.
@pytest.mark.parametrize('sent', [True, False])
def test_unanswered_resume_stops_at_deadline(ctx, sent):
    ctx.mission.detect()
    for robot in ROBOTS:
        ctx.reply(robot, 0, True)
        ctx.node.nav_ctrl_cli[robot].service_is_ready.return_value = sent
    assert ctx.mission.confirm(False).processed
    ctx.now += ctx.node.stop_response_timeout_sec - 0.1
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'SEARCHING'  # 기한 전에는 기다린다.
    ctx.now += 0.1
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'PAUSED_FAULT'


# 기능: 기한 안에 재개를 확인하지 못하면 PAUSE의 성공·거부·무응답과 관계없이 두 로봇을 정지한다.
@pytest.mark.parametrize('pause_ok', [True, False, None])
def test_retry_deadline(ctx, pause_ok):
    ctx.reject_while_pausing()
    if pause_ok is not None:  # None은 PAUSE 응답이 오지 않는 경우다.
        for robot in ROBOTS:
            ctx.reply(robot, 0, pause_ok)
    ctx.now += ctx.node.stop_response_timeout_sec
    ctx.node._watchdog_tick()
    assert not ctx.node.recovery.resume_retries
    assert ctx.node.state == 'PAUSED_FAULT'
    assert '재개 미확인' in ctx.node.status_message
    for robot in ROBOTS:
        assert ctx.commands(robot)[-1] == STOP
