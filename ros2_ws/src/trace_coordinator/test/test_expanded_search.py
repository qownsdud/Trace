"""가짜 Future로 지정 구역 미발견 뒤의 전체 구역 확대 탐색을 확인한다."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import pytest

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    DetectionEvent, ExecuteRoute, MissionUiState, NavControl, ROBOTS, SetPerceptionMode,
)

# 시험용 구역 순서다. 실제 zones.yaml과 같은 세 구역을 쓴다.
ZONES = ['zone_a', 'zone_b', 'zone_c']
COMPLETED = ExecuteRoute.Result.STATUS_COMPLETED


# 기능: 신고 접수부터 액션 콜백까지 실제 관제 코드를 거치는 시험 상황을 만든다.
# 입력: 사용자가 지정한 구역 목록. 출력: 전송된 Goal을 goals에 기록하는 객체.
class Mission:
    def __init__(self, selected):
        self.node = CoordinatorHarness('IDLE')
        pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}  # 시험용 좌표이며 실측값이 아니다.
        self.node.zones_config = {
            'zone_order': list(ZONES),
            'zones': {
                zone: {'search_waypoints': [pose], 'safe_arrival_pose': pose} for zone in ZONES
            },
            'wait_zone_order': ['wait_desk'],
            'user_wait_zones': {'wait_desk': pose},
        }
        self.goals = []  # (로봇, Goal, 수락 Future)를 전송 순서대로 담는다.
        for robot in ROBOTS:
            self.node.route_cli[robot].send_goal_async.side_effect = self._sender(robot)
        response = self.node._srv_submit(
            SimpleNamespace(
                report_id='report', item_type='bag', color='', features='',
                selected_zones=list(selected), user_wait_pose=PoseStamped(),
            ),
            SimpleNamespace(),
        )
        assert response.accepted

    # 기능: 로봇별 Goal 전송을 기록하는 함수를 만든다.
    def _sender(self, robot):
        def send(goal, **_kwargs):
            future = Future()
            self.goals.append((robot, goal, future))
            return future
        return send

    # 기능: 지정한 순번의 Goal을 수락하고 결과를 전달한다. verified를 생략하면 배정 구역 전체다.
    def finish(self, index, status=COMPLETED, verified=None, unverified=()):
        _, goal, accept = self.goals[index]
        zones = list(dict.fromkeys(goal.zone_ids))
        if verified is None:
            verified = zones if status == COMPLETED else []
        result = Future()
        result.set_result(SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED if status == COMPLETED else GoalStatus.STATUS_ABORTED,
            result=ExecuteRoute.Result(
                status=status, verified_zones=list(verified), unverified_zones=list(unverified),
            ),
        ))
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = result
        accept.set_result(handle)

    # 기능: 전송된 Goal의 (로봇, 구역 목록)을 반환한다.
    def sent(self, start=0):
        return [(robot, list(goal.zone_ids)) for robot, goal, _ in self.goals[start:]]

    # 기능: 현재 미션의 후보를 한 건 전달한다.
    def detect(self, robot='robot1', zone='zone_c'):
        msg = DetectionEvent()
        msg.mission_id = self.node.mission_id
        msg.candidate_id = 'candidate'
        msg.robot_id = robot
        msg.zone_id = zone
        msg.confidence = 0.9
        self.node.store.record_observation.return_value = ('observation', 'created')
        self.node._on_detection(robot, msg)

    # 기능: 후보 확인 응답을 전달한다.
    def confirm(self, accept):
        return self.node._srv_confirm_candidate(
            SimpleNamespace(accept=accept, mission_id=self.node.mission_id, candidate_id='candidate'),
            SimpleNamespace(),
        )


# 기능: 지정 구역을 모두 끝낸 뒤에만 남은 구역을 겹치지 않게 보내는지 확인한다.
def test_designated_miss_expands_to_remaining_zones():
    mission = Mission(['zone_a'])
    assert mission.sent() == [('robot1', ['zone_a'])]
    mission.finish(0)
    node = mission.node
    assert mission.sent(1) == [('robot1', ['zone_b']), ('robot2', ['zone_c'])]
    assert node.state == 'SEARCHING'
    assert node.fc_stage == 'FC-05'
    assert node.mission_result == MissionUiState.RESULT_NONE
    node.store.add_unresolved.assert_not_called()
    for robot, zone in (('robot1', 'zone_b'), ('robot2', 'zone_c')):
        assert node.robot_roles[robot] == MissionUiState.ROLE_SEARCH
        call = [c for c in node._call_set_perception_mode.call_args_list if c.args[0] == robot][-1]
        assert call.args[1] == SetPerceptionMode.Request.MODE_ACTIVE_SEARCH
        assert call.kwargs['active_zones'] == [zone]


# 기능: 남은 구역이 하나면 한 대만 보내고 다른 로봇의 비전과 역할을 대기로 둔다.
def test_single_remaining_zone_uses_one_robot():
    mission = Mission(['zone_a', 'zone_b'])
    mission.finish(0)
    assert len(mission.goals) == 2  # robot2의 지정 경로를 기다린다.
    mission.finish(1)
    assert mission.sent(2) == [('robot1', ['zone_c'])]
    node = mission.node
    assert node.robot_roles['robot2'] == MissionUiState.ROLE_IDLE
    node._call_set_perception_mode.assert_called_with('robot2', SetPerceptionMode.Request.MODE_IDLE)


# 기능: 확대 탐색까지 모두 확인한 경우에만 미발견을 한 번 저장하고 추가 Goal을 보내지 않는다.
def test_expanded_miss_is_not_found_once():
    mission = Mission(['zone_a'])
    mission.finish(0)
    mission.finish(1)
    assert mission.node.state == 'SEARCHING'
    mission.finish(2)
    node = mission.node
    assert node.state == 'NOT_FOUND'
    assert node.mission_result == MissionUiState.RESULT_NOT_FOUND
    assert len(mission.goals) == 3
    node.store.add_unresolved.assert_called_once()
    assert node.verified_zones == ZONES
    assert node.unverified_zones == []


# 기능: 처음부터 모든 구역을 지정했으면 같은 구역을 다시 탐색하지 않는다.
@pytest.mark.parametrize('selected', [[], ZONES])
def test_all_zones_selected_does_not_search_again(selected):
    mission = Mission(selected)
    mission.finish(0)
    mission.finish(1)
    assert mission.node.state == 'NOT_FOUND'
    assert len(mission.goals) == 2


# 기능: 같은 결과 콜백이 다시 와도 확대 Goal이나 미발견 기록이 중복되지 않는다.
def test_duplicate_result_does_not_duplicate_goals():
    mission = Mission(['zone_a', 'zone_b'])
    mission.finish(0)
    mission.finish(1)
    _, goal, accept = mission.goals[1]
    token_result = accept.result().get_result_async()
    mission.node._on_route_result(
        'robot2', mission.node.mission_id, goal.task_type, object(), token_result,
    )
    assert len(mission.goals) == 3
    mission.node.store.add_unresolved.assert_not_called()


# 기능: 확대 탐색 중 발견하면 두 로봇을 일시 정지하고 수락 시 기존 역할 전환을 따른다.
def test_found_during_expansion_uses_candidate_flow():
    mission = Mission(['zone_a'])
    mission.finish(0)
    node = mission.node
    stops = node.prepare_stops()
    mission.detect()
    assert node.state == 'WAITING_USER_CONFIRM'
    for robot in ROBOTS:
        assert node.nav_ctrl_cli[robot].call_async.call_args.args[0].command == NavControl.Request.CMD_PAUSE
    assert mission.confirm(True).processed
    assert node.state == 'ROLE_SWITCHING'
    assert node.guard_robot == 'robot1'
    assert len(stops) == 2


# 기능: 확대 탐색 중 거절하면 남은 확대 경로를 재개하고 새 Goal은 보내지 않는다.
def test_reject_during_expansion_resumes_without_new_goal():
    mission = Mission(['zone_a'])
    mission.finish(0)
    node = mission.node
    mission.detect()
    assert mission.confirm(False).processed
    assert node.state == 'SEARCHING'
    assert node.fc_stage == 'FC-05'
    assert len(mission.goals) == 3
    for robot in ROBOTS:
        assert node.nav_ctrl_cli[robot].call_async.call_args.args[0].command == NavControl.Request.CMD_RESUME


# 기능: 후보 확인 중 지정 경로가 끝나면 거절한 뒤에 거절 좌표를 유지하며 확대한다.
def test_expansion_waits_for_candidate_rejection():
    mission = Mission(['zone_a'])
    mission.detect(zone='zone_a')
    mission.finish(0)
    node = mission.node
    assert node.state == 'WAITING_USER_CONFIRM'
    assert len(mission.goals) == 1
    response = mission.confirm(False)
    assert response.processed
    assert '확대' in response.message
    assert mission.sent(1) == [('robot1', ['zone_b']), ('robot2', ['zone_c'])]
    assert node.fc_stage == 'FC-05'
    for call in node._call_set_perception_mode.call_args_list[-2:]:
        assert len(call.kwargs['rejected_points']) == 1
    for client in node.nav_ctrl_cli.values():  # 새 Goal을 보냈으므로 재개 요청은 없다.
        assert all(
            c.args[0].command != NavControl.Request.CMD_RESUME
            for c in client.call_async.call_args_list
        )


# 기능: 확대 탐색 중 주행 실패는 미발견이 아니며 미확인 구역을 표시한다.
@pytest.mark.parametrize('status', [
    ExecuteRoute.Result.STATUS_BLOCKED, ExecuteRoute.Result.STATUS_FAILED,
])
def test_route_failure_during_expansion(status):
    mission = Mission(['zone_a'])
    mission.finish(0)
    node = mission.node
    node.prepare_stops()
    mission.finish(1, status, unverified=['zone_b'])
    assert node.state == 'ROUTE_FAILED'
    assert node.mission_result == MissionUiState.RESULT_ABORTED
    assert node.verified_zones == ['zone_a']
    assert node.unverified_zones == ['zone_b', 'zone_c']
    assert '미확인 구역: zone_b, zone_c' in node.status_message
    node.store.add_unresolved.assert_not_called()
    assert len(mission.goals) == 3
    for client in node.nav_ctrl_cli.values():
        assert client.call_async.call_args.args[0].command == NavControl.Request.CMD_STOP


# 기능: 지정 구역에서 실패하면 확대하지 않는다.
def test_designated_failure_does_not_expand():
    mission = Mission(['zone_a'])
    mission.finish(0, ExecuteRoute.Result.STATUS_BLOCKED, unverified=['zone_a'])
    assert mission.node.state == 'ROUTE_FAILED'
    assert len(mission.goals) == 1


# 기능: 완료 코드여도 확인 구역이 빠졌거나 미확인 구역이 있으면 정상 미발견이 아니다.
@pytest.mark.parametrize('expanded', [False, True])
@pytest.mark.parametrize('unverified', [False, True])
def test_unverified_zone_is_never_not_found(expanded, unverified):
    mission = Mission(['zone_a'])
    index = 0
    if expanded:
        mission.finish(0)
        index = 1
    zone = mission.goals[index][1].zone_ids[0]
    mission.finish(
        index, verified=[zone] if unverified else [], unverified=[zone] if unverified else [],
    )
    node = mission.node
    assert node.state == 'ROUTE_FAILED'
    assert zone in node.unverified_zones
    assert zone not in node.verified_zones
    node.store.add_unresolved.assert_not_called()


# 기능: 확대 시점에 주행 서버가 없으면 추가 Goal 없이 실패로 끝낸다.
def test_unready_server_at_expansion():
    mission = Mission(['zone_a'])
    mission.node.route_cli['robot2'].server_is_ready.return_value = False
    mission.finish(0)
    node = mission.node
    assert node.state == 'ROUTE_FAILED'
    assert '액션 서버 미준비' in node.status_message
    assert node.unverified_zones == ['zone_b', 'zone_c']
    node.store.add_unresolved.assert_not_called()


# 기능: 후보 확인 대기 중에 탐색 경로가 실패해도 미션 전체의 미확인 구역을 표시한다.
@pytest.mark.parametrize('expanded', [False, True])
def test_failure_while_confirming_reports_unverified(expanded):
    mission = Mission(['zone_a'])
    index = 0
    remaining = ZONES  # 지정 구역 탐색 중에는 아직 확인한 구역이 없다.
    if expanded:
        mission.finish(0)
        index = 1
        remaining = ['zone_b', 'zone_c']
    mission.node.prepare_stops()
    zone = mission.goals[index][1].zone_ids[0]
    mission.detect(zone=zone)
    assert mission.node.state == 'WAITING_USER_CONFIRM'
    mission.finish(index, ExecuteRoute.Result.STATUS_FAILED, unverified=[zone])
    assert mission.node.state == 'ROUTE_FAILED'
    assert '미확인 구역: ' + ', '.join(remaining) in mission.node.status_message
