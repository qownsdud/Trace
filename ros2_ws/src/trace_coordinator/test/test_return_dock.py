"""ROS 실행기 없이 도크 앞 복귀의 시작·차단·재시도·취소·타임아웃을 확인한다."""

from concurrent.futures import Future
import time
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
import pytest

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    ControlMission, ExecuteRoute, MissionUiState, NavControl, ROBOTS, SubmitLostItem,
)

ABORT = ControlMission.Request.CMD_ABORT
FINISH = ControlMission.Request.CMD_FINISH
COMPLETED = ExecuteRoute.Result.STATUS_COMPLETED
BLOCKED = ExecuteRoute.Result.STATUS_BLOCKED
FAILED = ExecuteRoute.Result.STATUS_FAILED


# 기능: 이동 안전 조건을 모두 만족하고 Goal·STOP 응답을 직접 제어하는 관제 객체를 만든다.
def make_node(state='ARRIVED_HANDOFF'):
    node = CoordinatorHarness(state)
    node.zones_config = {
        'zone_order': ['zone_a'],
        'wait_zone_order': [],
        'zones': {'zone_a': {'search_waypoints': [{'x': 1.0, 'y': 0.0, 'yaw': 0.0}]}},
        'dock_approach_poses': {
            'robot1': {'x': -0.7, 'y': 0.0, 'yaw': 0.0},
            'robot2': {'x': -0.6, 'y': -1.1, 'yaw': 0.0},
        },
    }
    node.last_pose_time = dict.fromkeys(ROBOTS, time.monotonic())
    node.robot_localized = dict.fromkeys(ROBOTS, True)
    node.replies = {robot: [] for robot in ROBOTS}  # 보낸 Goal의 수락 Future다.
    for robot in ROBOTS:
        node.nav_ctrl_cli[robot].call_async.side_effect = lambda request: Future()
        node.route_cli[robot].send_goal_async.side_effect = (
            lambda goal, r=robot, **kwargs: node.replies[r].append(Future()) or node.replies[r][-1]
        )
    return node


# 기능: 아직 응답하지 않은 최신 STOP에 두 로봇의 응답을 넣는다.
def confirm_stops(node, success=True):
    for future in list(node._stop_batch.futures.values()):
        future.set_result(SimpleNamespace(success=success, message='odom 미확인'))


# 기능: 로봇의 최신 Goal을 수락하고 결과를 넣을 Future를 돌려준다.
def accept(node, robot):
    result = Future()
    node.replies[robot][-1].set_result(
        SimpleNamespace(accepted=True, get_result_async=lambda: result, cancel_goal_async=Mock()),
    )
    return result


# 기능: 수락한 Goal에 주행 결과를 넣는다.
def deliver(result, status=COMPLETED):
    goal_status = GoalStatus.STATUS_SUCCEEDED if status == COMPLETED else GoalStatus.STATUS_ABORTED
    result.set_result(SimpleNamespace(status=goal_status, result=ExecuteRoute.Result(status=status)))


def goals(node, robot):
    return [c.args[0] for c in node.route_cli[robot].send_goal_async.call_args_list]


def stop_count(node, robot):
    return node.nav_ctrl_cli[robot].call_async.call_count


# 기능: 종료하고 정지를 확인해 robot1 복귀가 시작된 상태를 만든다.
def finished_node():
    node = make_node()
    assert node.control(FINISH).success
    confirm_stops(node)
    return node


def test_finish_returns_one_robot_at_a_time_after_stop():
    node = make_node()
    assert node.control(FINISH).success
    assert goals(node, 'robot1') == []  # 정지 확인 전에는 움직이지 않는다.
    confirm_stops(node)
    assert node.state == 'IDLE' and node.mission_id == ''
    goal, = goals(node, 'robot1')
    assert goal.task_type == ExecuteRoute.Goal.TASK_RETURN_DOCK
    assert list(goal.zone_ids) == ['dock_approach']
    assert goal.waypoints[0].pose.position.x == -0.7
    assert goal.waypoints[0].header.frame_id == 'map'
    assert goals(node, 'robot2') == []  # 한 대씩 보낸다.
    deliver(accept(node, 'robot1'))
    assert len(goals(node, 'robot2')) == 1
    deliver(accept(node, 'robot2'))
    assert node._return_job is None
    assert '복귀 완료' in node.status_message


@pytest.mark.parametrize('unsafe', ['stale', 'unlocalized', 'nav', 'route', 'monitor', 'dock'])
def test_unsafe_condition_blocks_return(unsafe):
    node = make_node()
    if unsafe == 'stale':
        node.last_pose_time['robot2'] -= 10.0
    elif unsafe == 'unlocalized':
        node.robot_localized['robot1'] = False
    elif unsafe == 'nav':
        node.nav_ctrl_cli['robot2'].service_is_ready.return_value = False
    elif unsafe == 'route':
        node.route_cli['robot1'].server_is_ready.return_value = False
    elif unsafe == 'monitor':
        node.use_health_monitor, node.monitor_ready = True, False
    else:
        del node.zones_config['dock_approach_poses']['robot2']
    assert node.control(FINISH).success
    if unsafe == 'nav':
        node._stop_batch.futures['robot1'].set_result(SimpleNamespace(success=True))
        assert node.state == 'ARRIVED_HANDOFF'  # 정지를 확인하지 못해 종료도 하지 않는다.
    else:
        confirm_stops(node)
        assert '복귀' in node.status_message and '않' in node.status_message
    for robot in ROBOTS:
        assert goals(node, robot) == []


def test_stop_failure_blocks_return():
    node = make_node()
    node.control(FINISH)
    confirm_stops(node, success=False)
    assert goals(node, 'robot1') == []


def test_route_failure_returns_then_auto_idle():
    node = make_node('GUIDING_AND_GUARDING')
    node._route_tokens['robot2'] = token = object()
    node._fail_route('robot2', 'current', token, '경로가 막혔습니다')
    confirm_stops(node)
    assert node.state == 'ROUTE_FAILED' and node.mission_id == 'current'
    assert node.mission_result == MissionUiState.RESULT_ABORTED
    assert not node._srv_submit(SimpleNamespace(), SimpleNamespace()).accepted
    deliver(accept(node, 'robot1'))
    deliver(accept(node, 'robot2'))
    assert node.state == 'IDLE' and node.mission_id == ''


def test_blocked_return_stops_without_retry_and_keeps_failed_mission():
    node = make_node('GUIDING_AND_GUARDING')
    node._route_tokens['robot2'] = token = object()
    node._fail_route('robot2', 'current', token, '경로가 막혔습니다')
    confirm_stops(node)
    deliver(accept(node, 'robot1'), BLOCKED)
    assert len(goals(node, 'robot1')) == 1 and goals(node, 'robot2') == []
    confirm_stops(node)
    assert node.state == 'ROUTE_FAILED' and '막혔' in node.status_message
    assert node.control(FINISH).success  # 직원 종료는 복귀를 다시 시작하지 않는다.
    confirm_stops(node)
    assert node.state == 'IDLE'
    assert len(goals(node, 'robot1')) == 1


@pytest.mark.parametrize('failure', ['failed', 'rejected'])
def test_failure_is_retried_once_after_stop_confirmation(failure):
    node = finished_node()

    def fail():
        if failure == 'failed':
            deliver(accept(node, 'robot1'), FAILED)
        else:
            node.replies['robot1'][-1].set_result(SimpleNamespace(accepted=False))

    fail()
    assert len(goals(node, 'robot1')) == 1  # 재시도 전에 정지를 확인한다.
    confirm_stops(node)
    assert len(goals(node, 'robot1')) == 2
    fail()
    confirm_stops(node)
    assert len(goals(node, 'robot1')) == 2 and goals(node, 'robot2') == []
    assert node._return_job is None and '실패' in node.status_message


def test_canceled_result_is_not_retried():
    node = finished_node()
    deliver(accept(node, 'robot1'), ExecuteRoute.Result.STATUS_CANCELED)
    confirm_stops(node)
    assert len(goals(node, 'robot1')) == 1 and '취소' in node.status_message


@pytest.mark.parametrize('cause', ['timeout', 'pose_lost'])
def test_watchdog_stops_return(monkeypatch, cause):
    node = finished_node()
    result = accept(node, 'robot1')
    before = stop_count(node, 'robot1')
    now = time.monotonic() + (node.return_timeout_sec + 1 if cause == 'timeout' else 4.0)
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: now)
    if cause == 'timeout':
        node.last_pose_time = dict.fromkeys(ROBOTS, now)
    node._watchdog_tick()
    assert node._return_job is None
    assert stop_count(node, 'robot1') == before + 1
    command = node.nav_ctrl_cli['robot1'].call_async.call_args.args[0].command
    assert command == NavControl.Request.CMD_STOP
    deliver(result)  # 늦은 결과는 다음 로봇을 움직이지 않는다.
    assert goals(node, 'robot2') == []


def test_abort_cancels_return_after_mission_closed():
    node = finished_node()
    result = accept(node, 'robot1')
    response = node._srv_control_mission(
        SimpleNamespace(command=ABORT, mission_id='', reason=''), SimpleNamespace(),
    )
    assert response.success and node._return_job is None
    confirm_stops(node)
    deliver(result)
    assert goals(node, 'robot2') == [] and node.state == 'IDLE'


def test_abort_cancels_auto_return_without_restarting_it():
    node = make_node('GUIDING_AND_GUARDING')
    node._route_tokens['robot2'] = token = object()
    node._fail_route('robot2', 'current', token, '주행 실패')
    confirm_stops(node)
    accept(node, 'robot1')
    assert node.control(ABORT).success
    confirm_stops(node)
    assert node.control(FINISH).success
    confirm_stops(node)
    assert node.state == 'IDLE' and len(goals(node, 'robot1')) == 1


@pytest.mark.parametrize('accepted_first', [True, False])
def test_new_request_stops_return_before_searching(accepted_first):
    node = finished_node()
    if accepted_first:
        accept(node, 'robot1')
    before = stop_count(node, 'robot1')
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    if not accepted_first:
        assert stop_count(node, 'robot1') == before  # 수락 응답 전에는 STOP이 앞지를 수 있다.
        accept(node, 'robot1')
    assert stop_count(node, 'robot1') == before + 1
    assert len(goals(node, 'robot1')) == 1  # 정지 확인 전에는 탐색 Goal이 없다.
    confirm_stops(node)
    assert [g.task_type for g in goals(node, 'robot1')][-1] == ExecuteRoute.Goal.TASK_SEARCH
    assert node.state == 'SEARCHING'


def test_new_request_is_not_searched_when_stop_is_unconfirmed():
    node = finished_node()
    accept(node, 'robot1')
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    confirm_stops(node, success=False)
    assert node.state == 'ROUTE_FAILED' and len(goals(node, 'robot1')) == 1
    assert node.control(FINISH).success
    confirm_stops(node)
    assert node.state == 'IDLE'


# 기능: 빈 미션 ID 등으로 중단을 요청한다. 미션이 끝난 뒤의 직원 조작과 같다.
def abort_closed(node, mission_id=''):
    return node._srv_control_mission(
        SimpleNamespace(command=ABORT, mission_id=mission_id, reason=''), SimpleNamespace(),
    )


# 기능: 관제의 단조 시계를 복귀 제한 시간 뒤로 옮기고 위치 신호는 최신으로 둔다.
def skip_past_return_timeout(node, monkeypatch):
    now = time.monotonic() + node.return_timeout_sec + 1
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: now)
    node.last_pose_time = dict.fromkeys(ROBOTS, now)


@pytest.mark.parametrize('cause', ['abort', 'timeout', 'retry'])
@pytest.mark.parametrize('mission_id', ['', 'current'])
def test_stop_can_be_resent_after_unconfirmed_return_stop(monkeypatch, cause, mission_id):
    node = finished_node()
    result = accept(node, 'robot1')
    if cause == 'abort':
        assert abort_closed(node).success
    elif cause == 'timeout':
        skip_past_return_timeout(node, monkeypatch)
        node._watchdog_tick()
    else:
        deliver(result, FAILED)  # 재시도 전 정지부터 실패한다.
    confirm_stops(node, success=False)
    before = stop_count(node, 'robot1')
    assert not abort_closed(node, 'other').success
    assert abort_closed(node, mission_id).success
    assert stop_count(node, 'robot1') == before + 1
    confirm_stops(node)
    assert '정지를 확인' in node.status_message and node.state == 'IDLE'
    assert not abort_closed(node).success  # 정지를 확인한 뒤에는 중단할 대상이 없다.
    assert len(goals(node, 'robot1')) == 1 and goals(node, 'robot2') == []


def test_repeated_abort_does_not_replace_pending_stop():
    node = finished_node()
    accept(node, 'robot1')
    assert abort_closed(node).success
    before = stop_count(node, 'robot1')
    assert abort_closed(node).success  # 응답을 기다리는 STOP을 그대로 쓴다.
    assert stop_count(node, 'robot1') == before


def test_lost_accept_response_does_not_block_next_search(monkeypatch):
    node = finished_node()  # 수락 응답은 끝까지 오지 않는다.
    old = node.replies['robot1'][-1]
    skip_past_return_timeout(node, monkeypatch)
    node._watchdog_tick()
    confirm_stops(node)
    assert '확인 실패' not in node.status_message
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    if node._stop_batch is not None:
        confirm_stops(node)
    assert node.state == 'SEARCHING'
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_SEARCH
    handle = SimpleNamespace(accepted=True, cancel_goal_async=Mock())
    old.set_result(handle)  # 늦게 수락된 복귀 Goal은 계속 취소한다.
    handle.cancel_goal_async.assert_called_once()


# 기능: 관제의 단조 시계를 시험에서 옮길 수 있게 하고 장애 재개에 필요한 값을 채운다.
# 입력: 관제 객체, monkeypatch. 출력: 시각(now)을 바꿀 수 있는 객체.
def enable_fault_watch(node, monkeypatch):
    clock = SimpleNamespace(now=time.monotonic())
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: clock.now)
    node.recovery_stable_sec = 3.0
    node.last_perc_time = dict.fromkeys(ROBOTS, clock.now)
    node.perception_error_code = dict.fromkeys(ROBOTS, '')
    node.perc_mode_cli = {robot: Mock() for robot in ROBOTS}
    return clock


# 기능: 시계를 옮긴 뒤 두 로봇의 위치·비전 신호를 최신으로 맞춘다.
def refresh_signals(node, clock):
    node.last_pose_time = dict.fromkeys(ROBOTS, clock.now)
    node.last_perc_time = dict.fromkeys(ROBOTS, clock.now)


@pytest.mark.parametrize('phase', ['waiting_accept', 'stopping'])
def test_fault_during_handover_keeps_new_search(monkeypatch, phase):
    node = finished_node()
    clock = enable_fault_watch(node, monkeypatch)
    if phase == 'stopping':
        accept(node, 'robot1')
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    node.robot_localized['robot2'] = False
    node._fault_tick()
    assert node.state == 'PAUSED_FAULT'
    if phase == 'waiting_accept':
        accept(node, 'robot1')  # 늦게 수락된 복귀 Goal은 정지를 다시 확인하게 한다.
    confirm_stops(node)
    node._watchdog_tick()
    assert node.state == 'PAUSED_FAULT' and len(goals(node, 'robot1')) == 1

    node.robot_localized['robot2'] = True
    node._fault_tick()
    clock.now += node.recovery_stable_sec
    refresh_signals(node, clock)
    response = node.control(ControlMission.Request.CMD_RESUME)
    if not response.success:  # 늦은 수락 때문에 STOP만 다시 보낸 경우다.
        confirm_stops(node)
        response = node.control(ControlMission.Request.CMD_RESUME)
    assert response.success and node.state == 'SEARCHING'
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_SEARCH


def test_late_return_accept_after_fault_stop_requires_new_stop(monkeypatch):
    node = finished_node()
    clock = enable_fault_watch(node, monkeypatch)
    old = node.replies['robot1'][-1]
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    clock.now += node.stop_response_timeout_sec + 1  # 수락 대기 기한이 지난다.
    refresh_signals(node, clock)
    node.robot_localized['robot2'] = False
    node._fault_tick()
    confirm_stops(node)
    assert node.recovery.stop_confirmed
    old.set_result(SimpleNamespace(accepted=True, cancel_goal_async=Mock()))
    assert not node.recovery.stop_confirmed


def test_monitor_critical_blocks_return():
    node = make_node()
    node.use_health_monitor, node.monitor_ready = True, True
    node.health_faults = {'robot2': 'ERR_NAV'}
    assert node.control(FINISH).success
    confirm_stops(node)
    assert goals(node, 'robot1') == [] and 'ERR_NAV' in node.status_message


def test_monitor_critical_stops_moving_return():
    node = make_node()
    node.use_health_monitor, node.monitor_ready = True, True
    assert node.control(FINISH).success
    confirm_stops(node)
    accept(node, 'robot1')
    before = stop_count(node, 'robot1')
    node.health_faults = {'': 'ERR_NAV'}
    node._watchdog_tick()
    assert node._return_job is None and stop_count(node, 'robot1') == before + 1


def test_handover_stop_drops_expired_accept_wait(monkeypatch):
    node = finished_node()  # 신고가 먼저 오고 수락 응답은 오지 않는다.
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    skip_past_return_timeout(node, monkeypatch)
    node._watchdog_tick()
    confirm_stops(node)
    assert node.state == 'SEARCHING'
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_SEARCH


def test_abort_during_handover_accept_wait_still_returns_after_finish():
    node = finished_node()  # robot1 복귀 Goal은 수락 응답 대기 중이다.
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    assert node.control(ABORT).success  # 취소한 복귀는 이전 미션의 것이다.
    accept(node, 'robot1')  # 늦은 수락이 겹쳐 첫 정지 확인은 실패한다.
    confirm_stops(node)
    assert node.control(FINISH).success
    confirm_stops(node)
    assert node.state == 'IDLE'
    assert len(goals(node, 'robot1')) == 2  # 새 미션을 끝냈으므로 다시 복귀한다.
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_RETURN_DOCK


def test_handover_stop_failure_still_returns_after_finish():
    node = finished_node()
    accept(node, 'robot1')
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    confirm_stops(node, success=False)
    assert node.state == 'ROUTE_FAILED' and len(goals(node, 'robot1')) == 1
    assert node.control(FINISH).success
    assert len(goals(node, 'robot1')) == 1  # 새 정지 확인 전에는 움직이지 않는다.
    confirm_stops(node)
    assert node.state == 'IDLE' and len(goals(node, 'robot1')) == 2
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_RETURN_DOCK


# 정상 인계 시 각 로봇이 GUIDE인 경우와 첫 복귀 실패를 같은 경로로 확인한다.
@pytest.mark.parametrize('guide,guard', [('robot1', 'robot2'), ('robot2', 'robot1')])
@pytest.mark.parametrize('blocked', [False, True])
def test_handoff_returns_guide_before_guard(guide, guard, blocked):
    node = make_node()
    node.guide_robot, node.guard_robot = guide, guard
    assert node.control(FINISH).success
    assert not goals(node, guide) and not goals(node, guard)
    confirm_stops(node)
    assert node.mission_id == '' and not node.guide_robot and not node.guard_robot
    assert len(goals(node, guide)) == 1 and not goals(node, guard)
    deliver(accept(node, guide), BLOCKED if blocked else COMPLETED)
    assert len(goals(node, guard)) == (0 if blocked else 1)
