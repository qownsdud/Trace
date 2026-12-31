"""가짜 Future로 경로 종료와 후보 확인이 겹치는 경우를 재현한다."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
import pytest

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    ControlMission, ExecuteRoute, MissionUiState, NavControl, ROBOTS, SetPerceptionMode,
)
from trace_storage import PatrolStore


# 기능: 현재 미션의 경로 결과를 주입한다. 출력은 없으며 관제 상태를 직접 바꾼다.
def deliver_result(node, robot, task, status, *, goal_status=GoalStatus.STATUS_SUCCEEDED):
    token = object()  # 각 결과에 현재 경로 식별자를 붙인다.
    node._route_tokens[robot] = token
    result = ExecuteRoute.Result(status=status)
    future = Future()
    future.set_result(SimpleNamespace(status=goal_status, result=result))
    node._on_route_result(robot, node.mission_id, task, token, future)


# 기능: 자동 종료가 두 로봇을 정지시키고 FINISH 뒤 대기로 복귀하는지 확인한다.
def assert_can_finish(node, stops, expected):
    assert node.mission_result == expected
    for robot in ROBOTS:
        request = node.nav_ctrl_cli[robot].call_async.call_args.args[0]
        assert request.command == NavControl.Request.CMD_STOP
        node._call_set_perception_mode.assert_any_call(robot, SetPerceptionMode.Request.MODE_IDLE)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    for future in stops:
        future.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: 탐색과 안내의 실패 결과가 모두 종료 가능하며 미발견으로 저장되지 않는지 확인한다.
@pytest.mark.parametrize('state, task, status', [
    ('SEARCHING', ExecuteRoute.Goal.TASK_SEARCH, ExecuteRoute.Result.STATUS_BLOCKED),
    ('SEARCHING', ExecuteRoute.Goal.TASK_SEARCH, ExecuteRoute.Result.STATUS_FAILED),
    ('ROLE_SWITCHING', ExecuteRoute.Goal.TASK_GUIDE_PICKUP, ExecuteRoute.Result.STATUS_FAILED),
    ('GUIDING_AND_GUARDING', ExecuteRoute.Goal.TASK_GUIDE_ESCORT, ExecuteRoute.Result.STATUS_BLOCKED),
])
def test_route_failure_is_finishable(state, task, status):
    node = CoordinatorHarness(state)
    stops = node.prepare_stops()
    if task == ExecuteRoute.Goal.TASK_SEARCH:
        # 한 로봇이 정상 완료해도 다른 로봇의 미확인 구역은 미발견으로 집계하지 않는다.
        node.robot_assigned_zones = {'robot1': ['zone_a'], 'robot2': ['zone_b']}
        deliver_result(node, 'robot1', task, ExecuteRoute.Result.STATUS_COMPLETED)
    deliver_result(node, 'robot2', task, status)
    assert 'robot2' in node.status_message
    node.store.add_unresolved.assert_not_called()
    assert_can_finish(node, stops, MissionUiState.RESULT_ABORTED)


# 기능: 현재 작업의 Goal 거절 또는 서버 미준비를 재현한다.
@pytest.mark.parametrize('ready', [False, True])
def test_goal_start_failure_is_finishable(ready):
    node = CoordinatorHarness('ROLE_SWITCHING')
    stops = node.prepare_stops()
    client = node.route_cli['robot2']
    client.server_is_ready.return_value = ready
    future = Future()
    client.send_goal_async.return_value = future
    node._start_pickup('robot2', node.mission_id, [PoseStamped()], ['wait'])
    if ready:
        future.set_result(SimpleNamespace(accepted=False))
    assert ('Goal 거절' if ready else '액션 서버 미준비') in node.status_message
    assert_can_finish(node, stops, MissionUiState.RESULT_ABORTED)


# 기능: 한 대 또는 두 대가 배정된 경우에 마지막 정상 완료만 미발견을 확정하는지 확인한다.
@pytest.mark.parametrize('robots', [ROBOTS[:1], ROBOTS])
@pytest.mark.parametrize('pending', [False, True])
def test_not_found_waits_for_all_assigned_routes_and_candidate(robots, pending, tmp_path):
    node = CoordinatorHarness('WAITING_USER_CONFIRM' if pending else 'SEARCHING')
    node.robot_assigned_zones = {robot: ['zone_a'] if robot in robots else [] for robot in ROBOTS}
    db_path = tmp_path / 'patrol.sqlite3'
    node.store = Mock(wraps=PatrolStore(db_path))  # 실제 DB에 쓰면서 호출 횟수도 확인한다.
    node.mission_result = MissionUiState.RESULT_NONE
    candidate = SimpleNamespace(candidate_id='candidate', object_pose=Point())
    node.pending_candidate = candidate if pending else None
    node.status_message = '후보를 확인해 주세요.'
    node.rejected_points = []
    stops = node.prepare_stops()

    for robot in robots:
        assert node.mission_result == MissionUiState.RESULT_NONE
        deliver_result(node, robot, ExecuteRoute.Goal.TASK_SEARCH, ExecuteRoute.Result.STATUS_COMPLETED)
    if pending:
        assert node.pending_candidate is candidate
        assert node.status_message == '후보를 확인해 주세요.'
        node.store.add_unresolved.assert_not_called()
        response = node._srv_confirm_candidate(
            SimpleNamespace(mission_id=node.mission_id, candidate_id='candidate', accept=False),
            SimpleNamespace(),
        )
        assert response.processed
    assert node.store.add_unresolved.call_count == 1
    assert node.store.add_unresolved.call_args.kwargs['reason'] == 'NOT_FOUND'
    mission_id = node.mission_id
    assert_can_finish(node, stops, MissionUiState.RESULT_NOT_FOUND)
    row, = PatrolStore(db_path, read_only=True).find_unresolved()
    assert row['mission_id'] == mission_id
    assert row['reason'] == 'NOT_FOUND'


# 기능: 액션 서버가 중단되면서 기본 Result(상태 0)를 반환해도 미발견으로 저장하지 않는다.
def test_aborted_action_with_default_result_is_not_not_found():
    node = CoordinatorHarness('SEARCHING')
    node.robot_assigned_zones = {'robot1': ['zone_a'], 'robot2': []}
    stops = node.prepare_stops()
    deliver_result(
        node, 'robot1', ExecuteRoute.Goal.TASK_SEARCH,
        ExecuteRoute.Result.STATUS_COMPLETED, goal_status=GoalStatus.STATUS_ABORTED,
    )
    node.store.add_unresolved.assert_not_called()
    assert 'robot1' in node.status_message
    assert_can_finish(node, stops, MissionUiState.RESULT_ABORTED)
