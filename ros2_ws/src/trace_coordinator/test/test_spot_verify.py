"""과거 관측 기록 기반 현장 재확인을 ROS 실행기 없이 가짜 Future로 확인한다."""

from datetime import datetime, timedelta, timezone  # 기록의 관측 시각을 만든다.
import time  # 장애 시험의 신호 수신 시각을 만든다.
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
import pytest

from test_expanded_search import Mission, ZONES
from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    ControlMission, DetectionEvent, ExecuteRoute, MissionUiState, NavControl, ROBOTS,
    SetPerceptionMode,
)
from trace_coordinator.detection_zone import load_detection_areas
from trace_coordinator.spot_verify import select_record
from trace_storage import PatrolStore

NOW = datetime(2027, 1, 1, 12, 0, tzinfo=timezone.utc)  # 시험용 기준 시각이다.
SPOT = ExecuteRoute.Goal.TASK_SPOT_VERIFY
SEARCH = ExecuteRoute.Goal.TASK_SEARCH
MODE_SPOT = SetPerceptionMode.Request.MODE_SPOT_VERIFY


# 기능: 선택 규칙 시험용 기록 한 건을 만든다. 좌표는 zone_a 범위 안의 시험값이다.
def record(age_sec=10.0, **changes):
    row = {
        'observation_id': 'obs', 'zone_id': 'zone_a', 'x': -2.0, 'y': 4.0, 'z': 0.0,
        'last_seen_at': (NOW - timedelta(seconds=age_sec)).isoformat(),
    }
    row.update(changes)
    return row


# 기능: 선택 규칙을 시험용 유효 시간 100초로 호출한다.
def select(records, zones=ZONES):
    return select_record(records, NOW, 100.0, zones, load_detection_areas())


# 기능: 유효한 기록 중 목록 앞(최신)의 것을 고른다.
def test_select_first_valid_record():
    assert select([record(observation_id='new'), record(observation_id='old')])['observation_id'] == 'new'
    assert select([record(age_sec=100.0)]) is not None  # 유효 시간의 경계는 포함한다.
    assert select([]) is None


# 기능: 오래된 기록, 미래·손상 시각, 잘못된 좌표와 구역은 쓰지 않는다.
@pytest.mark.parametrize('bad', [
    {'last_seen_at': (NOW - timedelta(seconds=101)).isoformat()},
    {'last_seen_at': (NOW + timedelta(seconds=60)).isoformat()},
    {'last_seen_at': 'broken'},
    {'last_seen_at': '2027-01-01T11:59:50'},  # 시간대가 없다.
    {'x': float('inf')},
    {'y': float('nan')},
    {'z': float('inf')},
    {'x': 'broken'},
    {'x': 0.0, 'y': 0.0},  # zone_a 범위 밖이다.
    {'zone_id': 'unknown'},
])
def test_select_skips_unusable_record(bad):
    assert select([record(**bad)]) is None
    assert select([record(**bad), record(observation_id='good')])['observation_id'] == 'good'


# 기능: 신고에서 고르지 않은 구역의 기록은 쓰지 않는다.
def test_select_skips_unselected_zone():
    assert select([record()], zones=['zone_b']) is None


# 기능: 실제 PatrolStore에 기록을 심고 신고 접수부터 실행하는 시험 상황이다.
class SpotMission(Mission):
    def __init__(
        self, tmp_path, selected=('zone_a',), label='black bag', age_sec=10.0, point=(-2.0, 4.0),
        item_type='bag', color='', robot_xy=None, prepare=None,
    ):
        store = PatrolStore(tmp_path / 'patrol.sqlite3')
        if label:
            store.record_observation(
                'event', label, 'zone_a', point[0], point[1], 0.9, 'robot2',
                seen_at=datetime.now(timezone.utc) - timedelta(seconds=age_sec),
            )
        self.node = CoordinatorHarness('IDLE')
        self.node.store = Mock(wraps=store)  # 실제 DB를 쓰면서 호출도 확인한다.
        pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}  # 시험용 좌표이며 실측값이 아니다.
        self.node.zones_config = {
            'zone_order': list(ZONES),
            'zones': {
                zone: {'search_waypoints': [pose], 'safe_arrival_pose': pose} for zone in ZONES
            },
            'wait_zone_order': ['wait_desk'],
            'user_wait_zones': {'wait_desk': pose},
        }
        for robot, xy in (robot_xy or {}).items():
            self.node.robot_poses[robot].pose.position.x = xy[0]
            self.node.robot_poses[robot].pose.position.y = xy[1]
        self.goals = []
        for robot in ROBOTS:
            self.node.route_cli[robot].send_goal_async.side_effect = self._sender(robot)
        if prepare:
            prepare(self.node)
        response = self.node._srv_submit(
            SimpleNamespace(
                report_id='report', item_type=item_type, color=color, features='',
                selected_zones=list(selected), user_wait_pose=PoseStamped(),
            ),
            SimpleNamespace(),
        )
        assert response.accepted

    # 기능: 보낸 Goal의 (로봇, 작업 종류) 목록이다.
    def tasks(self):
        return [(robot, goal.task_type) for robot, goal, _ in self.goals]

    # 기능: 지정한 순번의 Goal을 수락만 하고 결과는 보내지 않는다.
    def accept(self, index=0):
        self.goals[index][2].set_result(Mock(accepted=True))

    # 기능: 재확인 로봇의 후보를 전달한다.
    def redetect(self, robot='robot1', mode=MODE_SPOT, point=(-2.0, 4.0), label='black bag'):
        msg = DetectionEvent()
        msg.mission_id = self.node.mission_id
        msg.candidate_id = 'candidate'
        msg.robot_id = robot
        msg.mode = mode
        msg.label = label
        msg.header.frame_id = 'map'
        msg.object_pose.x, msg.object_pose.y = point
        msg.confidence = 0.9
        self.node._on_detection(robot, msg)

    # 기능: 현재 후보를 수락하고 픽업, 출발 확인, 안내를 거쳐 인계 도착까지 진행한다.
    def deliver(self):
        self.node.require_departure_confirm = True
        self.accept(len(self.goals) - 1)  # 수락 응답이 있어야 정지를 확인할 수 있다.
        stops = self.node.prepare_stops()
        assert self.confirm(True).processed
        for future in stops:
            future.set_result(SimpleNamespace(success=True, message=''))
        self.finish(len(self.goals) - 1)  # 픽업 결과다.
        response = self.node._srv_confirm_departure(
            SimpleNamespace(confirmed=True, mission_id=self.node.mission_id), SimpleNamespace(),
        )
        assert response.started
        self.finish(len(self.goals) - 1)  # 안내 결과다.
        assert self.node.state == 'ARRIVED_HANDOFF'

    # 기능: 종료를 요청하고 두 로봇의 정지 성공을 전달한다.
    def close(self):
        stops = self.node.prepare_stops()
        assert self.node.control(ControlMission.Request.CMD_FINISH).success
        for future in stops:
            future.set_result(SimpleNamespace(success=True, message=''))
        assert self.node.state == 'IDLE'

    # 기능: DB에 남은 물품명을 정렬해 반환한다.
    def labels(self):
        return sorted(row['label'] for row in self.node.store.find_observations())

    # 기능: 재확인 마감 시각을 지난 것으로 만들고 워치독을 실행한다.
    def expire(self):
        self.node._spot.deadline = 0.0
        self.node._watchdog_tick()

    # 기능: 두 로봇에 전송된 마지막 NavControl 명령 목록이다.
    def nav_commands(self):
        return [
            call.args[0].command
            for client in self.node.nav_ctrl_cli.values()
            for call in client.call_async.call_args_list
        ]


# 기능: 기록이 있으면 로봇 1대에만 재확인 이동과 비전 모드를 보내고 존재를 확정하지 않는다.
def test_record_starts_spot_verify_on_one_robot(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    assert mission.tasks() == [('robot1', SPOT)]
    assert node.state == 'SEARCHING'
    assert node.fc_stage == 'FC-03'
    assert node.pending_candidate is None  # 기록만으로 후보를 만들지 않는다.
    assert node.mission_result == MissionUiState.RESULT_NONE
    assert node.robot_roles == {
        'robot1': MissionUiState.ROLE_SEARCH, 'robot2': MissionUiState.ROLE_IDLE,
    }
    call, = node._call_set_perception_mode.call_args_list
    assert call.args == ('robot1', MODE_SPOT)
    assert (call.kwargs['target_point'].x, call.kwargs['target_point'].y) == (-2.0, 4.0)
    assert call.kwargs['active_zones'] == ['zone_a']
    assert call.kwargs['text_prompts'] == ['bag']


# 기능: 물품에 가까운 로봇을 고르고 마지막 지점에서 물품을 바라보게 한다.
def test_nearest_robot_faces_item(tmp_path):
    mission = SpotMission(tmp_path, robot_xy={'robot1': (3.0, 0.0), 'robot2': (-2.0, 3.0)})
    assert mission.tasks() == [('robot2', SPOT)]
    pose = mission.goals[0][1].waypoints[-1].pose
    assert (pose.position.x, pose.position.y) == (0.0, 0.0)  # 지점 위치는 바꾸지 않는다.
    assert pose.orientation.z > 0.5  # (-2, 4) 방향은 왼쪽 위다.


# 기능: 가까운 로봇의 서버가 없으면 다른 로봇을, 둘 다 없으면 일반 탐색 경로를 사용한다.
def test_unready_nearest_robot_is_not_chosen(tmp_path):
    def prepare(node):
        node.route_cli['robot1'].server_is_ready.return_value = False

    assert SpotMission(tmp_path, prepare=prepare).tasks() == [('robot2', SPOT)]


# 기능: 기록이 없거나 오래됐거나 좌표가 틀렸거나 신고와 다르면 바로 일반 탐색한다.
@pytest.mark.parametrize('options', [
    {'label': ''},
    {'label': 'wallet'},
    {'color': 'red'},
    {'age_sec': 7200.0},
    {'point': (0.0, 0.0)},
    {'selected': ('zone_b',)},
    {'item_type': ''},
])
def test_without_usable_record_searches_directly(tmp_path, options):
    mission = SpotMission(tmp_path, **options)
    assert [task for _, task in mission.tasks()] == [SEARCH]
    assert mission.node.fc_stage == 'FC-04'


# 기능: 기록 조회가 실패해도 신고를 받고 일반 탐색한다.
def test_lookup_error_searches_directly(tmp_path):
    def prepare(node):
        node.store.find_observations.side_effect = RuntimeError('DB 잠김')

    mission = SpotMission(tmp_path, prepare=prepare)
    assert mission.tasks() == [('robot1', SEARCH)]


# 기능: 재검출하면 기존 후보 확인과 역할 전환 흐름을 따른다.
def test_redetection_uses_candidate_flow(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.accept()
    stops = node.prepare_stops()
    mission.redetect()
    assert node.state == 'WAITING_USER_CONFIRM'
    assert node.pending_candidate.zone_id == 'zone_a'
    assert mission.nav_commands() == [NavControl.Request.CMD_PAUSE] * 2
    assert mission.confirm(True).processed
    assert node.state == 'ROLE_SWITCHING'
    assert node.guard_robot == 'robot1'
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    assert mission.tasks()[-1] == ('robot2', ExecuteRoute.Goal.TASK_GUIDE_PICKUP)


# 기능: 빈 구역 ID의 재검출이 범위를 조금 벗어나도 재확인 구역으로 판정해 안내할 수 있다.
def test_redetection_outside_area_uses_spot_zone(tmp_path):
    mission = SpotMission(tmp_path, point=(-2.0, 5.2))  # zone_a 위쪽 경계(y=5.25) 근처다.
    node = mission.node
    mission.redetect(point=(-2.0, 5.3))
    assert node.pending_candidate.zone_id == 'zone_a'
    assert mission.confirm(True).processed


# 기능: 일반 탐색으로 바꾼 뒤에는 재확인 구역을 판정 대체값으로 남기지 않는다.
def test_fallback_clears_spot_zone(tmp_path):
    mission = SpotMission(tmp_path, robot_xy={'robot1': (3.0, 0.0), 'robot2': (-2.0, 3.0)})
    mission.finish(0)
    mission.expire()
    assert mission.tasks()[1:] == [('robot2', SEARCH)]  # 재확인한 robot2가 그 구역을 이어받는다.
    assert mission.node._search_zones == {'robot1': '', 'robot2': ''}


# 기능: 재확인 로봇의 재확인 모드 탐지만 후보로 받는다.
@pytest.mark.parametrize('robot, mode', [
    ('robot2', MODE_SPOT),
    ('robot1', SetPerceptionMode.Request.MODE_ACTIVE_SEARCH),
])
def test_unrelated_detection_is_ignored(tmp_path, robot, mode):
    mission = SpotMission(tmp_path)
    mission.redetect(robot, mode)
    assert mission.node.state == 'SEARCHING'
    assert mission.node.pending_candidate is None


# 기능: 이동을 마치고 관찰 시간이 지나면 정지 요청 없이 일반 탐색을 시작한다.
def test_no_redetection_after_arrival_falls_back(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.finish(0)
    node._watchdog_tick()
    assert len(mission.goals) == 1  # 도착 직후에는 관찰 시간을 기다린다.
    mission.expire()
    assert mission.tasks()[1:] == [('robot1', SEARCH)]
    assert node.state == 'SEARCHING'
    assert node.fc_stage == 'FC-04'
    assert node.verified_zones == []  # 재확인 이동은 구역 탐색으로 세지 않는다.
    assert mission.nav_commands() == []
    assert node._call_set_perception_mode.call_args.args[1] == (
        SetPerceptionMode.Request.MODE_ACTIVE_SEARCH
    )
    node.store.mark_gone.assert_not_called()


# 기능: 도착하면 남은 마감 시간을 관찰 시간으로 줄인다.
def test_arrival_shortens_deadline(tmp_path):
    mission = SpotMission(tmp_path)
    before = mission.node._spot.deadline
    mission.finish(0)
    assert mission.node._spot.deadline < before - 60.0


# 기능: 이동 중 시간 초과는 두 로봇의 정지를 확인한 뒤에만 일반 탐색을 보낸다.
def test_timeout_while_driving_stops_before_search(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.accept()
    first, second = node.prepare_stops()
    mission.expire()
    assert mission.nav_commands() == [NavControl.Request.CMD_STOP] * 2
    assert len(mission.goals) == 1
    mission.redetect()  # 정지 중에 늦게 온 재확인 후보는 받지 않는다.
    assert node.pending_candidate is None
    first.set_result(SimpleNamespace(success=True, message=''))
    assert len(mission.goals) == 1
    second.set_result(SimpleNamespace(success=True, message=''))
    assert mission.tasks()[1:] == [('robot1', SEARCH)]
    assert node.fc_stage == 'FC-04'
    mission.redetect()  # 일반 탐색 중의 늦은 재확인 후보도 받지 않는다.
    assert node.pending_candidate is None


# 기능: 시간 초과 정지에 실패하면 새 경로 없이 이동을 막고 중단·종료할 수 있다.
def test_timeout_stop_failure_blocks_movement(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.accept()
    first, second = node.prepare_stops()
    mission.expire()
    first.set_result(SimpleNamespace(success=True, message=''))
    second.set_result(SimpleNamespace(success=False, message='odom 미확인'))
    assert node.state == 'STOP_FAILED'
    assert '중단한 뒤 종료' in node.status_message
    assert len(mission.goals) == 1
    node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_ABORT).success


# 기능: 시간 초과 정지 중에 중단하면 일반 탐색을 시작하지 않는다.
def test_abort_during_fallback_stop(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.accept()
    stops = node.prepare_stops()
    mission.expire()
    assert node.control(ControlMission.Request.CMD_ABORT).success
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    assert node.state == 'ABORTED'
    assert len(mission.goals) == 1


# 기능: 중단한 재확인은 마감 시각이 지나도 다시 움직이지 않는다.
def test_abort_cancels_timeout(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.accept()
    node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node._spot is None
    node._watchdog_tick()
    assert len(mission.goals) == 1


# 기능: 후보 확인을 기다리는 동안에는 시간 초과로 전환하지 않는다.
def test_timeout_waits_for_user_confirmation(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    mission.redetect()
    mission.expire()
    assert mission.node.state == 'WAITING_USER_CONFIRM'
    assert len(mission.goals) == 1


# 기능: 도착 뒤 후보를 거절하면 거절 좌표를 유지한 채 바로 일반 탐색한다.
def test_reject_after_arrival_searches(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.redetect()
    mission.finish(0)
    response = mission.confirm(False)
    assert response.processed
    assert '일반 탐색' in response.message
    assert mission.tasks()[1:] == [('robot1', SEARCH)]
    assert len(node._call_set_perception_mode.call_args.kwargs['rejected_points']) == 1
    assert NavControl.Request.CMD_RESUME not in mission.nav_commands()


# 기능: 이동 중 후보를 거절하면 재개하지 않고 정지를 확인한 뒤 일반 탐색한다.
def test_reject_while_driving_stops_then_searches(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    mission.redetect()
    stops = mission.node.prepare_stops()
    assert mission.confirm(False).processed
    assert len(mission.goals) == 1
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    assert mission.tasks()[1:] == [('robot1', SEARCH)]
    assert NavControl.Request.CMD_RESUME not in mission.nav_commands()


# 기능: 재확인 이동이 막히거나 실패하면 기존 주행 실패 규칙대로 끝낸다.
@pytest.mark.parametrize('status', [
    ExecuteRoute.Result.STATUS_BLOCKED, ExecuteRoute.Result.STATUS_FAILED,
])
def test_spot_route_failure_ends_mission(tmp_path, status):
    mission = SpotMission(tmp_path)
    node = mission.node
    node.prepare_stops()
    mission.finish(0, status, unverified=['zone_a'])
    assert node.state == 'ROUTE_FAILED'
    assert node._spot is None
    assert len(mission.goals) == 1


# 기능: 재검출 기록이 원본과 따로 저장돼도 인계를 끝내면 원본까지 지운다.
# 입력: 물품명이 다른 경우와, 좌표가 인접 구역으로 판정되는 경우다.
@pytest.mark.parametrize('label, origin, point', [
    ('bag', (-2.0, 4.0), (-2.0, 4.0)),  # 비전은 입력 문구를 label로 돌려준다.
    ('black bag', (-2.0, 3.0), (-2.0, 1.0)),  # zone_a 기록이 zone_b에서 재검출된다.
])
def test_handoff_removes_source_record(tmp_path, label, origin, point):
    mission = SpotMission(tmp_path, point=origin)
    mission.redetect(label=label, point=point)
    assert len(mission.labels()) == 2
    mission.deliver()
    assert len(mission.labels()) == 2  # 종료 전에는 지우지 않는다.
    mission.close()
    assert mission.labels() == []


# 기능: 거절한 재확인 후보의 원본은 이후 일반 탐색 물품을 인계해도 남긴다.
def test_rejected_source_record_is_kept(tmp_path):
    mission = SpotMission(tmp_path)
    mission.redetect(label='bag')
    mission.finish(0)
    assert mission.confirm(False).processed
    mission.redetect(mode=SetPerceptionMode.Request.MODE_ACTIVE_SEARCH, label='bag')
    mission.deliver()
    mission.close()
    assert mission.labels() == ['black bag']


# 기능: 수락 뒤 중단하면 원본과 재검출 기록을 모두 남긴다.
def test_abort_keeps_source_record(tmp_path):
    mission = SpotMission(tmp_path)
    node = mission.node
    mission.redetect(label='bag')
    mission.accept()
    stops = node.prepare_stops()
    assert mission.confirm(True).processed
    assert node.control(ControlMission.Request.CMD_ABORT).success
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    mission.close()
    assert mission.labels() == ['bag', 'black bag']


# 기능: 재확인 로봇이 서 있는 구역은 일반 탐색에서 그 로봇이 이어서 맡는다.
def test_fallback_gives_spot_zone_to_spot_robot(tmp_path):
    mission = SpotMission(tmp_path, robot_xy={'robot1': (3.0, 0.0), 'robot2': (-2.0, 3.0)})
    mission.finish(0)
    mission.expire()
    assert mission.tasks()[1:] == [('robot2', SEARCH)]
    assert mission.node.robot_roles['robot1'] == MissionUiState.ROLE_IDLE


# 기능: 여러 구역이면 두 로봇의 목록을 통째로 맞바꿔 구역이 겹치거나 빠지지 않게 한다.
def test_fallback_swaps_zone_lists(tmp_path):
    mission = SpotMission(
        tmp_path, selected=('zone_a', 'zone_b', 'zone_c'),
        robot_xy={'robot1': (3.0, 0.0), 'robot2': (-2.0, 3.0)},
    )
    mission.finish(0)
    mission.expire()
    assert mission.sent(1) == [('robot1', ['zone_b']), ('robot2', ['zone_a', 'zone_c'])]


# 기능: 장애를 만들어 정지를 확인하고 신호를 되돌린 뒤 재개한다.
def pause_and_resume(mission):
    node = mission.node
    node.recovery_stable_sec = 3.0
    set_signals(node)
    stops = node.prepare_stops()
    node.perception_error_code['robot2'] = 'ERR_CAMERA_LOST'
    node._fault_tick()
    assert node.state == 'PAUSED_FAULT'
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    node.perception_error_code['robot2'] = ''
    node._fault_tick()
    node.recovery.stable_since -= 10.0  # 안정화 시간이 지난 것으로 만든다.
    assert node.control(ControlMission.Request.CMD_RESUME).success


# 기능: 두 로봇의 위치와 비전 신호를 방금 받은 정상 값으로 채운다.
def set_signals(node):
    now = time.monotonic()
    node.last_pose_time = dict.fromkeys(ROBOTS, now)
    node.last_perc_time = dict.fromkeys(ROBOTS, now)
    node.robot_localized = dict.fromkeys(ROBOTS, True)
    node.perception_error_code = dict.fromkeys(ROBOTS, '')


# 기능: 재확인 중 장애 뒤 재개하면 같은 로봇에 재확인 경로와 비전 모드를 다시 보낸다.
def test_resume_restarts_spot_check(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    pause_and_resume(mission)
    assert mission.tasks() == [('robot1', SPOT)] * 2
    assert mission.node._call_set_perception_mode.call_args.args == ('robot1', MODE_SPOT)
    mission.redetect()
    assert mission.node.state == 'WAITING_USER_CONFIRM'


# 기능: 재확인 후보 확인 중 장애가 나도 거절하면 일반 탐색을 시작한다.
def test_reject_after_fault_searches(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    mission.redetect()
    pause_and_resume(mission)
    stops = mission.node.prepare_stops()
    assert mission.confirm(False).processed
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    assert mission.tasks()[1:] == [('robot1', SEARCH)]


# 기능: 일반 탐색으로 바꾸기 위한 정지 중에 장애가 나도 재개하면 일반 탐색을 한다.
def test_fault_during_fallback_stop_keeps_search(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    mission.node.prepare_stops()
    mission.expire()
    pause_and_resume(mission)
    assert mission.tasks()[1:] == [('robot1', SEARCH)]
    assert mission.node.robot_roles['robot2'] == MissionUiState.ROLE_IDLE


# 기능: 일반 탐색 전환 뒤의 장애는 탐색 구역을 잃지 않고 다시 보낸다.
def test_second_fault_after_fallback_keeps_zones(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    pause_and_resume(mission)
    mission.finish(1)
    mission.expire()
    mission.accept(2)  # 수락 응답이 있어야 다음 정지를 확인할 수 있다.
    pause_and_resume(mission)
    assert mission.sent(2) == [('robot1', ['zone_a'])] * 2


# 기능: 장애 중에 중단하고 종료한 재확인 정보는 남지 않는다.
def test_abort_from_fault_clears_spot(tmp_path):
    mission = SpotMission(tmp_path)
    mission.accept()
    node = mission.node
    set_signals(node)
    node.perception_error_code['robot2'] = 'ERR_CAMERA_LOST'
    stops = node.prepare_stops()
    node._fault_tick()
    assert node.control(ControlMission.Request.CMD_ABORT).success  # 진행 중인 정지를 함께 쓴다.
    assert node._spot is None
    for future in stops:
        future.set_result(SimpleNamespace(success=True, message=''))
    mission.close()
    assert node._spot is None
