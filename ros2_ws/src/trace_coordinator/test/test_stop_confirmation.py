"""ROS 실행기 없이 제어 응답과 액션 응답 순서를 재현한다."""

from concurrent.futures import Future
from types import SimpleNamespace
from threading import Lock
from unittest.mock import MagicMock, Mock

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped
import pytest

from trace_storage.safety_clock import SafetyClock

from trace_coordinator.detection_zone import load_detection_areas
from trace_coordinator.fault_recovery import RecoveryState
from trace_coordinator.coordinator_node import (
    ControlMission, DetectionEvent, ExecuteRoute, MissionUiState, NavControl, ROBOTS,
    SubmitLostItem, TraceCoordinatorNode,
)


# 기능: ROS 노드 대신 관제 메서드에 필요한 상태와 가짜 클라이언트를 제공한다.
# 입력: 시작 상태. 출력: 요청과 응답을 직접 제어할 수 있는 관제 객체.
class CoordinatorHarness:
    def __init__(self, state='ARRIVED_HANDOFF'):
        self.guide_tracking_enabled = False  # 기존 회귀 시험은 기본 설정을 사용한다.
        self._guide_request = None
        self._guide_tracking = Mock()
        self._lock = Lock()
        self.state = state
        self.guide_robot = self.guard_robot = ''  # 요청마다 역할을 따로 배정한다.
        self.require_ready_before_submit = False  # 제어 시험에서는 준비 검사를 건너뛴다.
        self.mission_id = 'current'
        self.current_observation_id = 'observation'
        self.spot_source_id = None  # 재확인으로 받은 후보가 아니다.
        self.store = Mock()
        self.store.find_observations.return_value = []  # 기본 시험에는 과거 기록이 없다.
        self.get_logger = Mock()
        self._publish_ui_state_locked = Mock()
        self._call_set_perception_mode = Mock()
        self.get_clock = Mock()
        self.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        self.get_clock.return_value.now.return_value.nanoseconds = 100_000_000_000
        # 이 하네스의 가짜 ROS 시각과 단조 시각은 기본적으로 같은 속도로 진행한다.
        self._health_clock = SafetyClock(steady_ns=lambda: self.get_clock().now().nanoseconds)
        self.map_frame = 'map'
        self._detection_areas = load_detection_areas()  # 실제 관제와 같은 임시 범위를 쓴다.
        self._search_zones = dict.fromkeys(ROBOTS, '')  # 기본적으로 피드백을 받기 전이다.
        self.zones_config = {'wait_zone_order': ['wait_desk']}
        self.user_wait_pose = PoseStamped()
        self.raw_query_ko = ''
        self.robot_roles = dict.fromkeys(ROBOTS, MissionUiState.ROLE_SEARCH)
        self.request_item_type = 'bag'
        self.request_color = self.request_features = ''
        self.selected_zones = []
        self.robot_route_done = dict.fromkeys(ROBOTS, False)
        self.nav_ctrl_cli = {robot: Mock() for robot in ROBOTS}
        self.route_cli = {robot: Mock() for robot in ROBOTS}
        self.stop_response_timeout_sec = 15.0
        self._stop_batch = None
        self._finish_requested = False
        self._route_tokens = dict.fromkeys(ROBOTS)
        self._pending_goals = {}  # 수락 대기 토큰과 기한을 보관한다.
        self.expansion_zones = []  # 직접 만든 시험 상태에는 확대할 구역이 없다.
        self.search_expanded = False
        self.verified_zones = []
        self.unverified_zones = []
        self.rejected_points = []
        self.recovery = RecoveryState()  # 실제 관제의 초기값과 같은 빈 복구 상태다.
        self.health_faults = {}
        # 도크 복귀 상태다. 위치를 받기 전이라 기존 시험에서는 로봇이 복귀하지 않는다.
        self.last_pose_time = dict.fromkeys(ROBOTS)
        self.robot_localized = dict.fromkeys(ROBOTS, False)
        self.use_health_monitor = False
        self.monitor_ready = False
        self.return_timeout_sec = 90.0
        self._return_job = None
        self._return_used = False
        self._handover = None
        self._stop_unconfirmed = False
        self._unconfirmed_mission_id = ''
        self._spot = None  # 현장 재확인 중이 아니다.
        self.spot_verify_max_age_sec = 3600.0
        self.spot_verify_timeout_sec = 90.0
        self.spot_verify_observe_sec = 10.0
        self.robot_poses = {robot: PoseStamped() for robot in ROBOTS}
        self.perc_mode_cli = {robot: Mock() for robot in ROBOTS}

    # 정의된 관제 메서드를 이 시험 객체에 바인딩한다.
    def __getattr__(self, name):
        return getattr(TraceCoordinatorNode, name).__get__(self)

    # 제어 명령을 직접 전달하고 서비스 응답을 반환한다.
    def control(self, command):
        return self._srv_control_mission(
            SimpleNamespace(command=command, mission_id=self.mission_id, reason=''),
            SimpleNamespace(),
        )

    # 수락 서비스에 현재 미션의 탐색 후보를 전달한다.
    def accept_candidate(self):
        self.state = 'WAITING_USER_CONFIRM'
        self.pending_candidate = SimpleNamespace(
            candidate_id='candidate', robot_id='robot1', zone_id='zone_a', object_pose=Point(),
        )
        return self._srv_confirm_candidate(
            SimpleNamespace(accept=True, mission_id=self.mission_id, candidate_id='candidate'),
            SimpleNamespace(),
        )

    # 로봇별 다음 정지 호출에 아직 완료되지 않은 Future를 준비한다.
    def prepare_stops(self):
        futures = {robot: Future() for robot in ROBOTS}
        for robot, future in futures.items():
            self.nav_ctrl_cli[robot].call_async.return_value = future
        return tuple(futures.values())


# 기능: 종료 요청 접수, 정지 실패, 재종료를 순서대로 확인한다.
def test_finish_waits_for_both_and_can_retry():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    assert node.state == 'ARRIVED_HANDOFF'
    assert not node._srv_submit(SimpleNamespace(), SimpleNamespace()).accepted
    first.set_result(SimpleNamespace(success=True))
    assert node.mission_id == 'current'
    second.set_result(SimpleNamespace(success=False, message='odom 미확인'))
    assert 'odom 미확인' in node.status_message
    node.store.remove_observation.assert_not_called()

    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'
    node.store.remove_observation.assert_called_once_with('observation')


# 기능: UI가 연속으로 보낸 중단과 종료가 정지 요청 한 번을 공유하는지 확인한다.
def test_abort_then_finish_shares_pending_stops():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node.control(ControlMission.Request.CMD_FINISH).success
    assert node.state == 'ABORTED'
    assert node.mission_result == MissionUiState.RESULT_ABORTED
    for client in node.nav_ctrl_cli.values():
        client.call_async.assert_called_once()
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'
    node.store.remove_observation.assert_not_called()


# 기능: 미준비·거절·무응답에서 안내 이동을 금지하고 늦은 성공을 무시하는지 확인한다.
@pytest.mark.parametrize('failure', ['unavailable', 'rejected', 'timeout', 'guard_rejected'])
def test_pickup_requires_both_stop_confirmations(monkeypatch, failure):
    node = CoordinatorHarness('ROLE_SWITCHING')
    first, second = node.prepare_stops()
    if failure == 'unavailable':
        node.nav_ctrl_cli['robot2'].service_is_ready.return_value = False
    assert node.accept_candidate().processed
    first.set_result(SimpleNamespace(success=failure != 'guard_rejected', message='정지 미확인'))
    if failure == 'guard_rejected':
        second.set_result(SimpleNamespace(success=True))
    if failure == 'rejected':
        second.set_result(SimpleNamespace(success=False, message='정지 미확인'))
    if failure == 'timeout':
        now = node._stop_batch.deadline + 1
        monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: now)
        node._watchdog_tick()
        second.set_result(SimpleNamespace(success=True))
    node.route_cli['robot2'].send_goal_async.assert_not_called()
    failed_robot = 'robot1' if failure == 'guard_rejected' else 'robot2'
    assert failed_robot in node.status_message
    assert node.state == 'STOP_FAILED'


# 기능: 같은 미션에서 교체된 경로와 이전 미션의 수락 및 결과를 무시한다.
@pytest.mark.parametrize('mission', ['current', 'previous'])
def test_stale_goal_is_cancelled_and_result_is_ignored(mission):
    node = CoordinatorHarness('ROLE_SWITCHING')
    robot = 'robot2'
    old = object()
    node._route_tokens[robot] = object()
    node._pending_goals[old] = float('inf')  # 이 시험에서는 응답 기한을 넘기지 않는다.
    handle = Mock(accepted=True)
    future = Future()
    future.set_result(handle)
    task = ExecuteRoute.Goal.TASK_SEARCH
    node._on_goal_response(robot, mission, task, old, future)
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_not_called()
    result = Future()
    result.set_result(SimpleNamespace(result=SimpleNamespace(status=ExecuteRoute.Result.STATUS_CANCELED)))
    node._on_route_result(robot, mission, task, old, result)
    assert not node.robot_route_done[robot]


# 기능: 정지 응답을 기다리는 동안 수신한 물품 미확인 알림이 안내 시작 뒤에도 유지되는지 확인한다.
# 입력: 현재 미션의 지킴이 알림과 두 로봇의 정지 성공 응답. 출력: 없음(상태 검증).
def test_guard_alert_during_stop_is_kept():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()  # 두 정지 응답의 완료 시점을 직접 제어한다.
    assert node.accept_candidate().processed
    first.set_result(SimpleNamespace(success=True))  # 한 로봇은 이미 멈췄다.
    node._on_guard_alert('robot1', SimpleNamespace(mission_id='current', is_missing=True))
    second.set_result(SimpleNamespace(success=True))  # 나머지 로봇이 멈추면 픽업을 시작한다.
    assert node.guard_missing
    node.route_cli['robot2'].send_goal_async.assert_called_once()


# 기능: 두 로봇이 모두 성공한 경우에만 GUIDE 픽업 Goal을 한 번 보낸다.
def test_pickup_starts_after_both_stops():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()
    client = node.route_cli['robot2']
    assert node.accept_candidate().processed
    second.set_result(SimpleNamespace(success=True))
    client.send_goal_async.assert_not_called()
    first.set_result(SimpleNamespace(success=True))
    client.send_goal_async.assert_called_once()
    assert client.send_goal_async.call_args.args[0].task_type == ExecuteRoute.Goal.TASK_GUIDE_PICKUP


# 기능: 역할 전환의 STOP 응답보다 ABORT와 FINISH가 먼저 오면 픽업을 막는다.
def test_abort_during_role_switch_prevents_pickup():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()
    assert node.accept_candidate().processed
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    node.route_cli['robot2'].send_goal_async.assert_not_called()
    assert node.state == 'IDLE'


# 기능: 한 로봇의 정지가 실패한 뒤 ABORT가 두 로봇에 다시 STOP을 보내는지 확인한다.
# 입력: 후보 수락 또는 종료에서 시작한 정지. 출력: 없음(요청 횟수와 상태 검증).
@pytest.mark.parametrize('finish_first', [False, True])
def test_abort_retries_stops_after_partial_failure(finish_first):
    node = CoordinatorHarness()
    old_first, old_second = node.prepare_stops()
    finish = ControlMission.Request.CMD_FINISH
    if finish_first:
        assert node.control(finish).success
    else:
        assert node.accept_candidate().processed
    old_second.set_result(SimpleNamespace(success=False, message='정지 미확인'))

    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_ABORT).success
    # 이미 접수된 종료는 유지하고, ABORT 직후의 종료는 새 정지 요청을 공유한다.
    if not finish_first:
        assert node.control(finish).success
    for client in node.nav_ctrl_cli.values():
        assert client.call_async.call_count == 2
        assert client.call_async.call_args.args[0].command == NavControl.Request.CMD_STOP

    # 교체된 요청의 응답이 새 정지 확인을 대신할 수 없다.
    old_first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'ABORTED'
    first.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'
    node.route_cli['robot2'].send_goal_async.assert_not_called()


# 기능: 정지 확인 중 늦게 수락된 이전 Goal을 취소하고 새 정지 확인을 요구한다.
def test_finish_requires_fresh_stop_after_late_goal_acceptance():
    node = CoordinatorHarness()
    old = object()
    node._route_tokens['robot2'] = old
    node._pending_goals[old] = float('inf')  # 이 시험에서는 응답 기한을 넘기지 않는다.
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    handle = Mock(accepted=True)
    goal_future = Future()
    goal_future.set_result(handle)
    node._on_goal_response('robot2', 'current', ExecuteRoute.Goal.TASK_SEARCH, old, goal_future)
    handle.cancel_goal_async.assert_called_once()
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'ARRIVED_HANDOFF'
    assert '이전 경로' in node.status_message
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: 시간 초과된 종료 요청의 성공 응답이 재시도 결과로 집계되지 않는지 확인한다.
def test_late_stop_reply_does_not_complete_finish_retry(monkeypatch):
    node = CoordinatorHarness()
    old_first, old_second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    now = node._stop_batch.deadline + 1
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: now)
    node._watchdog_tick()
    assert '시간 초과' in node.status_message
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    old_first.set_result(SimpleNamespace(success=True))
    old_second.set_result(SimpleNamespace(success=True))
    first.set_result(SimpleNamespace(success=True))
    assert node.state == 'ARRIVED_HANDOFF'
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: STOP 중 이전 Goal의 수락 여부를 알 수 없으면 종료를 보류하고 재확인을 허용한다.
def test_finish_requires_fresh_stop_after_goal_response_error():
    node = CoordinatorHarness()
    # 실제 전송 경로로 수락 응답 대기 상태를 만든다.
    node.state = 'GUIDING_AND_GUARDING'
    route_reply = Future()
    node.route_cli['robot2'].send_goal_async.return_value = route_reply
    node._send_route_goal('robot2', 'current', ExecuteRoute.Goal.TASK_GUIDE_ESCORT, [], [])
    node.state = 'ARRIVED_HANDOFF'

    # 정지 확인 도중 수락 응답이 예외로 끝나는 순서를 재현한다.
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    route_reply.set_exception(RuntimeError('Goal 수락 응답 오류'))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'ARRIVED_HANDOFF'
    assert 'Goal 수락 응답 오류' in node.status_message

    # 새 STOP 응답을 양쪽에서 받은 뒤에만 종료한다.
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: 이전 미션에서 늦게 수락된 Goal은 취소하고 현재 미션의 종료 판단은 유지한다.
def test_previous_mission_goal_does_not_fail_current_finish():
    node = CoordinatorHarness()
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success

    # 현재 미션에서 보낸 경로와 다른 미션의 수락 응답을 전달한다.
    handle = Mock(accepted=True)
    goal_reply = Future()
    goal_reply.set_result(handle)
    node._on_goal_response(
        'robot2', 'previous', ExecuteRoute.Goal.TASK_SEARCH, object(), goal_reply,
    )
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_not_called()

    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: 수락 응답이 유실돼도 기한 뒤 새 STOP 두 건을 확인하면 종료할 수 있다.
def test_finish_recovers_from_missing_goal_response(monkeypatch):
    now = 100.0  # 실제로 기다리지 않고 수락 응답 기한을 넘긴다.
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: now)
    node = CoordinatorHarness('GUIDING_AND_GUARDING')
    route_reply = Future()
    node.route_cli['robot2'].send_goal_async.return_value = route_reply
    node._send_route_goal('robot2', 'current', ExecuteRoute.Goal.TASK_GUIDE_ESCORT, [], [])

    # 기한을 지나기 전에 시작한 중단·종료는 미확인 Goal 때문에 보류된다.
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'ABORTED'
    assert '수락 응답' in node.status_message

    # 기한을 넘겨도 새 STOP 두 건이 성공하기까지 종료되지 않는다.
    now += node.stop_response_timeout_sec + 1
    first, second = node.prepare_stops()
    assert node.control(ControlMission.Request.CMD_FINISH).success
    first.set_result(SimpleNamespace(success=True))
    assert node.state == 'ABORTED'
    second.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'

    # 새 미션이 시작된 뒤 수락이 도착해도 취소만 요청한다.
    node.mission_id = 'next'
    node.state = 'SEARCHING'
    handle = Mock(accepted=True)
    route_reply.set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_not_called()
    assert node.mission_id == 'next'
    assert node.state == 'SEARCHING'


# 기능: 신고 직후 후보가 들어와도 두 탐색 Goal이 후보 확인으로 인해 빠지지 않는지 검증한다.
# 입력: 두 구역 신고와 첫 잠금 해제 직후 도착하는 후보. 출력: 없음(전송 횟수와 재개 검증).
def test_submit_sends_both_search_goals_before_early_candidate():
    node = CoordinatorHarness('IDLE')
    node.zones_config = {
        'zone_order': ['zone_a', 'zone_b'],
        'wait_zone_order': [],
        'zones': {
            'zone_a': {'search_waypoints': [{'x': 1.0, 'y': 0.0, 'yaw': 0.0}]},
            'zone_b': {'search_waypoints': [{'x': 2.0, 'y': 0.0, 'yaw': 0.0}]},
        },
    }
    node.store.record_observation.return_value = ('observation', 'created')
    # 정지 확인 뒤에만 재개를 보내므로, 이 시험에서는 CMD_PAUSE에 성공 응답을 제공한다.
    def reply_pause(request):
        future = Future()
        if request.command == NavControl.Request.CMD_PAUSE:
            future.set_result(SimpleNamespace(success=True, message=''))
        return future

    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.return_value = Future()
        node.nav_ctrl_cli[robot].call_async.side_effect = reply_pause

    # 잠금이 실제로 풀린 직후 후보를 처리하여 스레드나 대기 시간에 의존하지 않는다.
    lock = node._lock
    candidate = DetectionEvent(candidate_id='early', robot_id='robot1', zone_id='zone_a')

    def release_and_detect(*exc_info):
        lock.__exit__(*exc_info)
        if not candidate.mission_id:
            candidate.mission_id = node.mission_id
            node._on_detection('robot1', candidate)

    node._lock = MagicMock()
    node._lock.__enter__.side_effect = lock.__enter__
    node._lock.__exit__.side_effect = release_and_detect

    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a', 'zone_b'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    assert node.state == 'WAITING_USER_CONFIRM'
    assert node._srv_confirm_candidate(
        SimpleNamespace(accept=False, mission_id=node.mission_id, candidate_id='early'),
        SimpleNamespace(),
    ).processed
    for robot, zone in zip(ROBOTS, ('zone_a', 'zone_b')):
        client = node.route_cli[robot]
        client.send_goal_async.assert_called_once()
        goal = client.send_goal_async.call_args.args[0]
        assert goal.task_type == ExecuteRoute.Goal.TASK_SEARCH
        assert list(goal.zone_ids) == [zone]
        commands = [
            call.args[0].command for call in node.nav_ctrl_cli[robot].call_async.call_args_list
        ]
        assert commands == [NavControl.Request.CMD_PAUSE, NavControl.Request.CMD_RESUME]


# 기능: 도크 복귀 수락을 기다리는 신고에 과거 기록이 있어도 정지 확인 전에는 이동하지 않는다.
# 입력: 복귀를 멈추는 두 로봇의 STOP 성공 여부. 출력: 후속 Goal과 관제 상태를 확인한다.
@pytest.mark.parametrize('stop_ok', [True, False])
def test_return_handover_gates_spot_verify_on_stop_confirmation(stop_ok):
    # 복귀 시험과 같은 Goal 및 STOP 응답 도우미를 사용한다.
    from test_return_dock import accept, confirm_stops, finished_node, goals

    node = finished_node()
    # 기록 조회 결과를 고정해 복귀와 재확인의 전환 순서만 검증한다.
    node._plan_spot_check_locked = Mock(return_value=(
        {'observation_id': 'prior', 'zone_id': 'zone_a', 'x': 1.0, 'y': 0.0, 'z': 0.0},
        'robot1',
    ))
    request = SubmitLostItem.Request(item_type='bag', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    assert node._stop_batch is None  # 복귀 Goal 수락 응답 전에 STOP이 앞서지 않는다.
    accept(node, 'robot1')
    assert [goal.task_type for goal in goals(node, 'robot1')] == [
        ExecuteRoute.Goal.TASK_RETURN_DOCK,
    ]
    node._plan_spot_check_locked.assert_not_called()  # STOP 두 건을 확인하기 전이다.

    confirm_stops(node, success=stop_ok)
    tasks = [goal.task_type for goal in goals(node, 'robot1')]
    assert not goals(node, 'robot2')  # 재확인 로봇 한 대만 추가로 이동할 수 있다.
    if stop_ok:
        node._plan_spot_check_locked.assert_called_once_with('', 'bag')
        assert tasks == [ExecuteRoute.Goal.TASK_RETURN_DOCK, ExecuteRoute.Goal.TASK_SPOT_VERIFY]
        assert node.state == 'SEARCHING'
    else:
        assert tasks == [ExecuteRoute.Goal.TASK_RETURN_DOCK]
        assert node.state == 'ROUTE_FAILED'
