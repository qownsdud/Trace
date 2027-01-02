"""후보 확인 중 정지와 거절 뒤 재개를 실제 응답으로 확인하는지 ROS 실행기 없이 시험한다."""

from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from test_expanded_search import Mission
from trace_coordinator.coordinator_node import (
    ControlMission, NavControl, ROBOTS, SetPerceptionMode,
)

PAUSE = NavControl.Request.CMD_PAUSE
RESUME = NavControl.Request.CMD_RESUME
STOP = NavControl.Request.CMD_STOP
ACTIVE = SetPerceptionMode.Request.MODE_ACTIVE_SEARCH


# 기능: 두 로봇이 탐색 중이고 주행 제어 응답을 시험이 직접 정하는 상황을 만든다.
# 입력: monkeypatch. 출력: calls에 로봇별 (명령, 응답 Future)를 기록하는 객체.
class HeldMission:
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

    # 기능: 로봇에 마지막으로 보낸 명령에 응답한다.
    def reply(self, robot, success=True):
        self.calls[robot][-1][1].set_result(
            SimpleNamespace(success=success, message='' if success else '거부'))

    # 기능: 후보를 띄우고 비전 호출 기록을 비운다. paused면 두 로봇의 정지까지 확인한다.
    def detect(self, paused=False):
        self.mission.detect()
        self.node._call_set_perception_mode.reset_mock()
        for robot in ROBOTS if paused else ():
            self.reply(robot)

    # 기능: 비전 탐색을 다시 켠 로봇 목록을 반환한다.
    def searching_robots(self):
        return [c.args[0] for c in self.node._call_set_perception_mode.call_args_list
                if c.args[1] == ACTIVE]

    # 기능: 아직 탐색 중으로 표시하거나 비전을 켜지 않았는지 확인한다.
    def assert_not_searching(self):
        assert self.node.state == 'WAITING_USER_CONFIRM'
        assert self.node.fc_stage == 'FC-06'
        assert self.searching_robots() == []

    # 기능: 두 로봇에 STOP을 보내고 장애 정지로 바뀌었는지 확인한다.
    def assert_safe_stop(self):
        assert self.node.state == 'PAUSED_FAULT'
        for robot in ROBOTS:
            assert self.commands(robot)[-1] == STOP


@pytest.fixture
def ctx(monkeypatch):
    return HeldMission(monkeypatch)


# 기능: 정지를 확인하기 전에 거절하면 재개를 보내지 않고, 모든 로봇이 재개한 뒤에만 탐색으로 표시한다.
def test_reject_while_pausing_resumes_only_after_confirmed_pause(ctx):
    ctx.detect()
    response = ctx.mission.confirm(False)
    assert response.processed and '재개했습니다' not in response.message
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE]
    ctx.assert_not_searching()

    ctx.reply('robot1')  # robot1만 정지를 마쳤다.
    assert ctx.commands('robot1') == [PAUSE, RESUME]
    assert ctx.commands('robot2') == [PAUSE]
    ctx.assert_not_searching()  # RESUME을 보냈을 뿐 아직 응답을 받지 않았다.
    ctx.reply('robot1')
    assert ctx.searching_robots() == ['robot1']
    assert ctx.node.state == 'WAITING_USER_CONFIRM'  # robot2는 아직 재개하지 않았다.

    ctx.reply('robot2')
    ctx.reply('robot2')
    assert ctx.node.state == 'SEARCHING' and ctx.node.fc_stage == 'FC-04'
    assert ctx.searching_robots() == ['robot1', 'robot2']
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME]


# 기능: 이미 정지를 확인했으면 거절 즉시 재개를 보내되 응답 전에는 탐색으로 표시하지 않는다.
def test_reject_after_confirmed_pause(ctx):
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME]
    ctx.assert_not_searching()
    for robot in ROBOTS:
        ctx.reply(robot)
    assert ctx.node.state == 'SEARCHING'


# 기능: 이용객 응답을 기다리는 동안 PAUSE가 거부되면 한 번 다시 보내고, 또 실패하면 두 로봇을 정지한다.
@pytest.mark.parametrize('rejected', [False, True])
def test_refused_pause_is_retried_once_then_stops(ctx, rejected):
    ctx.detect()
    ctx.reply('robot2')
    if rejected:
        assert ctx.mission.confirm(False).processed
    ctx.reply('robot1', False)
    assert ctx.commands('robot1') == [PAUSE]  # 다시 보내는 것은 감시 주기에서만 한다.
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, PAUSE]
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    ctx.reply('robot1', False)
    ctx.node._watchdog_tick()
    ctx.assert_safe_stop()
    assert '정지 미확인' in ctx.node.status_message
    # 거절한 후보는 재개 뒤 다시 띄우지 않고, 확인 중이던 후보는 유지한다.
    assert ctx.node.recovery.prev_state == ('SEARCHING' if rejected else 'WAITING_USER_CONFIRM')
    assert (ctx.node.pending_candidate is None) == rejected


# 기능: 다시 보낸 PAUSE가 성공하면 후보 확인을 계속하고, 거절하면 정상 재개한다.
def test_pause_retry_success_keeps_candidate(ctx):
    ctx.detect()
    ctx.reply('robot2')
    ctx.reply('robot1', False)
    ctx.node._watchdog_tick()
    ctx.reply('robot1')
    ctx.now += 100.0  # 정지를 확인한 뒤에는 이용객의 응답을 기한 없이 기다린다.
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'WAITING_USER_CONFIRM' and ctx.node.pending_candidate is not None
    assert ctx.mission.confirm(False).processed
    for robot in ROBOTS:
        ctx.reply(robot)
    assert ctx.commands('robot1') == [PAUSE, PAUSE, RESUME]
    assert ctx.node.state == 'SEARCHING'


# 기능: PAUSE를 보내지 못해도 거부와 같이 다시 보내고, 또 보내지 못하면 정지 절차로 바꾼다.
def test_unsent_pause_enters_fault_stop(ctx):
    ctx.node.nav_ctrl_cli['robot1'].service_is_ready.return_value = False
    ctx.detect()
    ctx.reply('robot2')
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'PAUSED_FAULT'
    assert ctx.commands('robot2')[-1] == STOP
    assert ctx.commands('robot1') == []


# 기능: PAUSE 또는 RESUME의 응답이 오지 않으면 기한에 두 로봇을 정지한다.
@pytest.mark.parametrize('command', [PAUSE, RESUME])
def test_unanswered_command_stops_at_deadline(ctx, command):
    ctx.detect(paused=command == RESUME)
    if command == RESUME:
        assert ctx.mission.confirm(False).processed
    ctx.now += ctx.node.stop_response_timeout_sec - 0.1
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'WAITING_USER_CONFIRM'  # 기한 전에는 기다린다.
    ctx.now += 0.2
    ctx.node._watchdog_tick()
    ctx.assert_safe_stop()
    assert '응답 시간 초과' in ctx.node.status_message


# 기능: RESUME이 거부되면 로봇 상태를 모르므로 정지를 다시 확인한 뒤 재개한다.
def test_refused_resume_reconfirms_pause(ctx):
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot2')
    ctx.reply('robot1', False)
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE]
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    ctx.reply('robot1')
    ctx.reply('robot1')
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE, RESUME]
    assert ctx.node.state == 'SEARCHING'


# 기능: 경로가 막 끝나 PAUSE가 거부된 로봇은 장애로 보지 않고 나머지 로봇만 재개한다.
def test_finished_route_is_not_a_pause_failure(ctx):
    ctx.detect()
    ctx.reply('robot1', False)  # 경로가 끝난 로봇은 PAUSE를 거부한다.
    ctx.mission.finish(0)  # 완료 결과가 뒤이어 도착했다.
    ctx.node._watchdog_tick()
    ctx.reply('robot2')
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot2')
    assert ctx.commands('robot1') == [PAUSE]
    assert ctx.node.state == 'SEARCHING'
    assert ctx.searching_robots() == ['robot2']


# 기능: 재개를 확인하는 동안 남은 경로가 모두 끝나면 멈춰 있지 않고 탐색 완료를 처리한다.
def test_routes_finished_while_resuming_complete_search(ctx):
    ctx.detect()
    assert ctx.mission.confirm(False).processed
    ctx.mission.finish(0)
    ctx.mission.finish(1)
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'NOT_FOUND'


# 기능: 중단한 미션은 늦은 PAUSE 응답 뒤에도 다시 출발시키지 않는다.
def test_abort_cancels_resume(ctx):
    ctx.detect()
    assert ctx.mission.confirm(False).processed
    assert ctx.node.control(ControlMission.Request.CMD_ABORT).success
    for robot in ROBOTS:
        ctx.calls[robot][0][1].set_result(SimpleNamespace(success=True, message=''))
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, STOP]


# 기능: 먼저 재개한 로봇의 새 후보는 받고, 아직 재개하지 않은 로봇의 늦은 후보는 받지 않는다.
def test_new_candidate_while_other_robot_is_resuming(ctx):
    ctx.detect()
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')
    ctx.reply('robot1')
    ctx.mission.detect('robot2')
    assert ctx.node.pending_candidate is None
    ctx.mission.detect('robot1')
    assert ctx.node.pending_candidate is not None
    assert not ctx.node.recovery.resuming
    ctx.calls['robot2'][0][1].set_result(SimpleNamespace(success=True, message=''))
    for robot in ROBOTS:  # 이전 거절의 늦은 응답으로 재개하지 않는다.
        assert ctx.commands(robot)[-1] == PAUSE


# 기능: 마감 직전에 실패한 PAUSE·RESUME의 재확인 PAUSE는 새 응답 기한을 받아 즉시 시간 초과되지 않는다.
@pytest.mark.parametrize('fail_command', [PAUSE, RESUME])
def test_pause_retry_after_near_deadline_gets_fresh_deadline(ctx, fail_command):
    ctx.detect(paused=fail_command == RESUME)
    if fail_command == RESUME:
        assert ctx.mission.confirm(False).processed
    ctx.reply('robot2')
    ctx.now += ctx.node.stop_response_timeout_sec - 0.1
    ctx.reply('robot1', False)
    ctx.now += 0.5  # 이전 요청의 마감 시각을 지난 감시 주기에서 PAUSE를 다시 보낸다.
    ctx.node._watchdog_tick()
    assert ctx.commands('robot1')[-1] == PAUSE
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    ctx.node._watchdog_tick()  # 새 기한 안에서는 즉시 시간 초과로 멈추지 않는다.
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    ctx.reply('robot1')
    if fail_command == RESUME:
        ctx.reply('robot1')
        assert ctx.node.state == 'SEARCHING'
    else:
        assert ctx.node.state == 'WAITING_USER_CONFIRM'


# 기능: RESUME 재시도까지 실패하면 무한 반복하지 않고 두 로봇을 안전 정지한다.
def test_resume_second_failure_enters_safe_stop(ctx):
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot2')
    ctx.reply('robot1', False)
    ctx.node._watchdog_tick()  # PAUSE 재확인 전송
    ctx.reply('robot1')  # PAUSE 성공 -> RESUME 재전송
    ctx.reply('robot1', False)  # 두 번째 실패
    ctx.node._watchdog_tick()
    ctx.assert_safe_stop()
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE, RESUME, STOP]
    assert ctx.node.recovery.prev_state == 'SEARCHING'


# 기능: 이미 경로가 끝난 로봇의 늦은 후보 탐지는 다른 로봇의 재개 확인 중에 수락하지 않는다.
def test_finished_robot_late_detection_ignored_while_resuming(ctx):
    ctx.mission.finish(1)  # robot2 경로 완료
    ctx.detect()
    assert ctx.mission.confirm(False).processed
    ctx.mission.detect('robot2')
    assert ctx.node.pending_candidate is None
    assert ctx.node.recovery.resuming
    ctx.reply('robot1')
    ctx.reply('robot1')
    assert ctx.node.state == 'SEARCHING'


# 기능: 후보 확인·재개 중 미션을 중단하면 대기 중인 PAUSE/RESUME 요청을 정리하고 재개하지 않는다.
def test_abort_clears_pending_hold_requests(ctx):
    ctx.detect()
    pending_r1 = ctx.calls['robot1'][0][1]
    assert ctx.mission.confirm(False).processed
    assert ctx.node.control(ControlMission.Request.CMD_ABORT).success
    ctx.node.nav_ctrl_cli['robot1'].remove_pending_request.assert_called_with(pending_r1)
    assert not ctx.node.recovery.holds and not ctx.node.recovery.resuming
    for robot in ROBOTS:
        ctx.calls[robot][0][1].set_result(SimpleNamespace(success=True, message=''))
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, STOP]


# 기능: 같은 재개 확인 흐름에서 _run_holds가 중복 호출되어도 RESUME이 중복 전송되지 않는다.
def test_duplicate_run_holds_does_not_duplicate_resume(ctx):
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.node._run_holds()
    ctx.node._watchdog_tick()
    for robot in ROBOTS:
        assert ctx.commands(robot) == [PAUSE, RESUME]
    ctx.reply('robot1')
    ctx.node._run_holds()
    assert ctx.searching_robots() == ['robot1']
    ctx.reply('robot2')
    assert ctx.node.state == 'SEARCHING'
    assert ctx.searching_robots() == ['robot1', 'robot2']
