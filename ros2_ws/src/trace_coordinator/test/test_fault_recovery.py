"""ROS 실행기 없이 미션 중 장애 감지, 안전 정지, 재개를 재현한다."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
import pytest

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    ControlMission, ExecuteRoute, MissionUiState, NavControl, PerceptionStatus,
    ROBOTS, RobotPose, SetPerceptionMode, SystemHealth, TraceCoordinatorNode,
)


# 기능: 시험에서 마음대로 진행시키는 단조 시계다.
class Clock:
    def __init__(self, monkeypatch):
        self.now = 100.0
        monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: self.now)


# 기능: 정상 신호를 받은 탐색 중 관제 객체를 만든다.
# 입력: monkeypatch. 출력: (관제 객체, 시계).
@pytest.fixture
def ctx(monkeypatch):
    clock = Clock(monkeypatch)
    node = CoordinatorHarness('SEARCHING')
    node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(
        nanoseconds=int(clock.now * 1_000_000_000),
        to_msg=lambda: node.get_clock.return_value.now.return_value.to_msg(),
    )  # 가짜 ROS 시각을 단조 시계와 함께 진행시킨다.
    node.fc_stage = 'FC-04'
    node.use_health_monitor = False
    node.health_faults = {}
    node.recovery_stable_sec = 3.0
    node.last_pose_time = dict.fromkeys(ROBOTS, clock.now)
    node.last_perc_time = dict.fromkeys(ROBOTS, clock.now)
    node.robot_localized = dict.fromkeys(ROBOTS, True)
    node.perception_error_code = dict.fromkeys(ROBOTS, '')
    node.robot_poses = {}
    node.pending_candidate = None
    node.waiting_departure_confirm = False
    node.guard_missing = False
    node.guard_robot = node.guide_robot = node.accepted_zone_id = ''
    node.mission_result = MissionUiState.RESULT_NONE
    node.status_message = ''
    node.end_reason = ''
    node.rejected_points = []
    node.robot_assigned_zones = {'robot1': ['zone_a', 'zone_c'], 'robot2': ['zone_b']}
    node.zones_config = {
        'wait_zone_order': ['wait_desk'],
        'zones': {
            zone: {
                'search_waypoints': [{'x': 1.0, 'y': 0.0, 'yaw': 0.0}],
                'safe_arrival_pose': {'x': 2.0, 'y': 0.0, 'yaw': 0.0},
            }
            for zone in ('zone_a', 'zone_b', 'zone_c')
        },
    }
    node.perc_mode_cli = {robot: Mock() for robot in ROBOTS}
    node.store.record_observation.return_value = ('observation', 'created')
    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.side_effect = lambda *a, **k: Future()
        node.nav_ctrl_cli[robot].call_async.side_effect = lambda request: Future()
    return node, clock


# 기능: 지정한 로봇의 정상 위치·비전 신호를 현재 시각으로 전달한다.
def feed(node, *robots):
    for robot in robots or ROBOTS:
        node._on_robot_pose(robot, RobotPose(is_localized=True))
        node._on_perception_status(robot, PerceptionStatus())


# 기능: 로봇별로 마지막에 보낸 STOP의 Future를 돌려주는 가짜 응답을 준비한다.
def capture_stops(node):
    futures = {robot: Future() for robot in ROBOTS}
    for robot in ROBOTS:
        node.nav_ctrl_cli[robot].call_async.side_effect = None
        node.nav_ctrl_cli[robot].call_async.return_value = futures[robot]
    return futures


# 기능: 두 로봇의 정지 응답을 완료한다.
def reply(futures, success=True):
    for future in futures.values():
        future.set_result(SimpleNamespace(success=success, message='' if success else '정지 미확인'))


# 기능: 지정 로봇에 보낸 주행 제어 명령 목록이다.
def commands(node, robot):
    return [call.args[0].command for call in node.nav_ctrl_cli[robot].call_async.call_args_list]


# 기능: robot1의 위치 신호만 끊은 뒤 감시 주기를 한 번 실행한다.
def lose_pose(node, clock):
    clock.now += 3.1
    node.last_perc_time = dict.fromkeys(ROBOTS, clock.now)
    node.last_pose_time['robot2'] = clock.now
    node._fault_tick()


# 기능: 두 로봇 신호를 되살리고 안정화 시간만큼 유지한다.
def stabilize(node, clock):
    for _ in range(5):
        feed(node)
        node._fault_tick()
        clock.now += 1.0
    feed(node)
    node._fault_tick()


@pytest.mark.parametrize('fault', ['pose', 'perception', 'localization', 'camera'])
def test_fault_stops_both_robots_and_preserves_mission(ctx, fault):
    node, clock = ctx
    stops = capture_stops(node)
    if fault == 'pose':
        lose_pose(node, clock)
    elif fault == 'perception':
        clock.now += 3.1
        node.last_pose_time = dict.fromkeys(ROBOTS, clock.now)
        node.last_perc_time['robot2'] = clock.now
        node._fault_tick()
    elif fault == 'localization':
        node._on_robot_pose('robot1', RobotPose(is_localized=False))
    else:
        node._on_perception_status('robot1', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    assert node.state == 'PAUSED_FAULT'
    assert node.fc_stage == 'FC-09'
    assert node.mission_id == 'current'
    assert node.robot_assigned_zones['robot1'] == ['zone_a', 'zone_c']
    assert 'robot1' in node.status_message
    for robot in ROBOTS:
        assert commands(node, robot) == [NavControl.Request.CMD_STOP]
    reply(stops)
    assert node.state == 'PAUSED_FAULT'
    assert node.recovery.stop_confirmed


def test_duplicate_fault_events_stop_once(ctx):
    node, clock = ctx
    capture_stops(node)
    for _ in range(3):
        node._on_perception_status('robot1', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
        node._fault_tick()
    for robot in ROBOTS:
        assert commands(node, robot) == [NavControl.Request.CMD_STOP]


@pytest.mark.parametrize('state', ['IDLE', 'ARRIVED_HANDOFF', 'ABORTED', 'ROUTE_FAILED'])
def test_no_monitoring_outside_moving_mission(ctx, state):
    node, clock = ctx
    node.state = state
    clock.now += 10
    node._fault_tick()
    assert node.state == state


def test_resume_waits_for_stable_signals_and_resends_unverified_zones(ctx):
    node, clock = ctx
    node._search_zones['robot1'] = 'zone_c'  # zone_a는 지나갔다.
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    assert not node.control(ControlMission.Request.CMD_RESUME).success  # 아직 신호 없음
    feed(node)
    node._fault_tick()
    assert not node.control(ControlMission.Request.CMD_RESUME).success  # 안정화 전
    node.route_cli['robot1'].send_goal_async.assert_not_called()
    stabilize(node, clock)
    assert node.state == 'PAUSED_FAULT'  # 자동으로 재개하지 않는다.
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'SEARCHING'
    assert node.fc_stage == 'FC-04'
    goal1 = node.route_cli['robot1'].send_goal_async.call_args.args[0]
    goal2 = node.route_cli['robot2'].send_goal_async.call_args.args[0]
    assert list(goal1.zone_ids) == ['zone_c']
    assert list(goal2.zone_ids) == ['zone_b']
    assert not node.control(ControlMission.Request.CMD_RESUME).success  # 중복 재개
    node.route_cli['robot1'].send_goal_async.assert_called_once()


def test_signal_dropout_restarts_stability_window(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    feed(node)
    node._fault_tick()
    clock.now += 2.0
    node._on_perception_status('robot2', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    feed(node)
    clock.now += 2.0
    feed(node)
    node._fault_tick()
    assert not node.control(ControlMission.Request.CMD_RESUME).success


def test_failed_stop_blocks_goals_until_stop_is_reconfirmed(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops, success=False)
    assert '정지 확인 실패' in node.status_message
    retry = capture_stops(node)
    stabilize(node, clock)  # 신호가 돌아오면 STOP을 한 번 다시 보낸다.
    for robot in ROBOTS:
        assert commands(node, robot).count(NavControl.Request.CMD_STOP) == 2
    reply(retry, success=False)
    again = capture_stops(node)
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.assert_not_called()
    reply(again)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'SEARCHING'


def test_stop_timeout_is_a_failure(ctx):
    node, clock = ctx
    capture_stops(node)
    lose_pose(node, clock)
    clock.now += 16
    node._watchdog_tick()
    assert not node.recovery.stop_confirmed
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    node.route_cli['robot1'].send_goal_async.assert_not_called()


def test_old_route_callbacks_are_ignored_while_paused(ctx):
    node, clock = ctx
    node._send_route_goal('robot1', 'current', ExecuteRoute.Goal.TASK_SEARCH, [], [])
    token = node._route_tokens['robot1']
    stops = capture_stops(node)
    lose_pose(node, clock)
    handle = Mock(accepted=True)
    future = Future()
    future.set_result(handle)
    node._on_goal_response('robot1', 'current', ExecuteRoute.Goal.TASK_SEARCH, token, future)
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_not_called()
    reply(stops)
    assert not node.recovery.stop_confirmed  # 정지 중 늦은 수락은 다시 확인해야 한다.
    assert node.state == 'PAUSED_FAULT'


def test_accepted_goal_is_cancelled_on_fault(ctx):
    node, clock = ctx
    node._send_route_goal('robot1', 'current', ExecuteRoute.Goal.TASK_SEARCH, [], [])
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    future = Future()
    future.set_result(handle)
    node._on_goal_response(
        'robot1', 'current', ExecuteRoute.Goal.TASK_SEARCH, node._route_tokens['robot1'], future,
    )
    capture_stops(node)
    lose_pose(node, clock)
    handle.cancel_goal_async.assert_called_once()


# 기능: 후보 확인 중 장애 뒤에는 후보를 유지하고, 거절하면 취소된 탐색을 다시 보낸다.
def test_candidate_is_kept_and_reject_resends_search(ctx):
    node, clock = ctx
    node._on_detection('robot1', SimpleNamespace(
        mission_id='current', zone_id='zone_a', candidate_id='c1', label='bag', confidence=0.9,
        robot_id='robot1', header=SimpleNamespace(frame_id='map'),
        object_pose=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        mode=SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,  # 일반 탐색의 탐지다.
    ))
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    reject = SimpleNamespace(accept=False, mission_id='current', candidate_id='c1')
    assert not node._srv_confirm_candidate(reject, SimpleNamespace()).processed
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'WAITING_USER_CONFIRM'
    assert node.pending_candidate.candidate_id == 'c1'
    node.route_cli['robot1'].send_goal_async.assert_not_called()
    node.pending_candidate.object_pose = RobotPose().map_pose.pose.position
    assert node._srv_confirm_candidate(reject, SimpleNamespace()).processed
    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.assert_called_once()
        assert NavControl.Request.CMD_RESUME not in commands(node, robot)


# 기능: 픽업 전, 출발 확인 대기, 안내 중 장애의 재개 동작을 확인한다.
@pytest.mark.parametrize(('phase', 'task'), [
    ('pickup', ExecuteRoute.Goal.TASK_GUIDE_PICKUP),
    ('departure', None),
    ('escort', ExecuteRoute.Goal.TASK_GUIDE_ESCORT),
])
def test_resume_guiding_phases(ctx, phase, task):
    node, clock = ctx

    # 기능: 주행 서버가 Goal을 바로 수락한 응답을 만든다.
    def accepted(*args, **kwargs):
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = Future()
        future = Future()
        future.set_result(handle)
        return future

    node.route_cli['robot2'].send_goal_async.side_effect = accepted
    accept_stops = capture_stops(node)
    assert node.accept_candidate().processed
    reply(accept_stops)  # 픽업 Goal을 보낸다.
    if phase == 'departure':
        node.waiting_departure_confirm = True
        node.fc_stage = 'FC-07'
    elif phase == 'escort':
        node.state = 'GUIDING_AND_GUARDING'
    previous = node.state
    node.route_cli['robot2'].send_goal_async.reset_mock()
    node._call_set_perception_mode.reset_mock()
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == previous
    assert node.guard_robot == 'robot1' and node.guide_robot == 'robot2'
    modes = [call.args[1] for call in node._call_set_perception_mode.call_args_list]
    assert SetPerceptionMode.Request.MODE_GUARD in modes
    send = node.route_cli['robot2'].send_goal_async
    if task is None:
        send.assert_not_called()
        assert node.waiting_departure_confirm
    else:
        send.assert_called_once()
        assert send.call_args.args[0].task_type == task


def test_abort_from_fault_then_finish(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops)
    assert node.state == 'IDLE'


# 기능: 모니터 사용 시 severity로만 판단하고 사용하지 않으면 무시한다.
@pytest.mark.parametrize('enabled', [False, True])
def test_system_health_critical(ctx, enabled):
    node, clock = ctx
    node.use_health_monitor = enabled
    stops = capture_stops(node)
    critical = SystemHealth(
        robot_id='robot2', severity=SystemHealth.SEVERITY_CRITICAL, error_code='ERR_COMM_LOST',
    )
    node._on_system_health(critical)
    assert node.state == ('PAUSED_FAULT' if enabled else 'SEARCHING')
    if not enabled:
        return
    reply(stops)
    stabilize(node, clock)
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    node._on_system_health(SystemHealth(robot_id='robot2', severity=SystemHealth.SEVERITY_UNKNOWN))
    stabilize(node, clock)
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    # 장애 수신 시각과 시계 오차 여유를 지난 새 정상만 복구에 사용한다.
    healthy = SystemHealth(robot_id='robot2', severity=SystemHealth.SEVERITY_OK)
    healthy.header.stamp.sec = int(clock.now)
    node._on_system_health(healthy)
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success


def test_detector_failure_keeps_that_robot_inferring(ctx):
    node, clock = ctx
    capture_stops(node)
    node._on_perception_status('robot1', PerceptionStatus(error_code='ERR_DETECTOR_FAILURE'))
    idled = [call.args[0] for call in node._call_set_perception_mode.call_args_list]
    assert idled == ['robot2']


def test_fault_times_are_logged(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    stabilize(node, clock)
    node.control(ControlMission.Request.CMD_RESUME)
    logger = node.get_logger.return_value
    lines = [call.args[0] for call in logger.info.call_args_list if '[장애기록]' in call.args[0]]
    for event in ('DETECTED', 'STOPPED', 'STABLE', 'RESUMED'):
        assert sum(f'event={event} ' in line for line in lines) == 1
    assert all('at=' in line for line in lines)


# 기능: 안정화 시간이 지난 뒤 감시 주기보다 재개가 먼저 와도 STABLE 기록이 한 번 남는지 확인한다.
def test_stable_is_logged_when_resume_beats_watchdog(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    feed(node)  # 모든 신호가 정상이 된 시각이 정해진다.
    clock.now += node.recovery_stable_sec  # 감시 평가 없이 안정화 시간만 흐른다.
    node.last_pose_time = dict.fromkeys(ROBOTS, clock.now)
    node.last_perc_time = dict.fromkeys(ROBOTS, clock.now)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    logger = node.get_logger.return_value
    lines = [call.args[0] for call in logger.info.call_args_list if '[장애기록]' in call.args[0]]
    assert sum('event=STABLE ' in line for line in lines) == 1


def test_paused_ui_state_hides_user_buttons(ctx):
    node, clock = ctx
    node.state = 'ROLE_SWITCHING'
    node.waiting_departure_confirm = True
    capture_stops(node)
    lose_pose(node, clock)
    node.ui_state_pub = Mock()
    node.robot_poses = {robot: RobotPose().map_pose for robot in ROBOTS}
    node.blocked_retry_count = 0
    TraceCoordinatorNode._publish_ui_state_locked(node)
    message = node.ui_state_pub.publish.call_args.args[0]
    assert not message.waiting_departure_confirm
    assert node.waiting_departure_confirm


# 기능: 신호가 먼저 돌아오고 정지 응답이 나중에 시간 초과돼도 STOP을 한 번 다시 보낸다.
def test_stop_timeout_after_signals_return_is_retried(ctx):
    node, clock = ctx
    capture_stops(node)
    lose_pose(node, clock)
    for _ in range(20):  # 응답이 없는 채로 신호만 정상인 시간이 기한을 넘긴다.
        feed(node)
        node._watchdog_tick()
        node._fault_tick()
        clock.now += 1.0
    for robot in ROBOTS:
        assert commands(node, robot).count(NavControl.Request.CMD_STOP) == 2


# 기능: 역할 전환의 정지 확인 중 장애가 나면 이전 응답으로 픽업하지 않고 재개 때 보낸다.
def test_fault_during_role_switch_stop(ctx):
    node, clock = ctx
    old = capture_stops(node)
    assert node.accept_candidate().processed
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(old)
    node.route_cli['robot2'].send_goal_async.assert_not_called()
    reply(stops)
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    node.route_cli['robot2'].send_goal_async.assert_called_once()


# 기능: 재개 때 탐색 경로를 보내지 못하면 성공으로 응답하지 않는다.
def test_resume_reports_route_send_failure(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    stabilize(node, clock)
    node.route_cli['robot1'].send_goal_async.side_effect = RuntimeError('전송 오류')
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'ROUTE_FAILED'


# 기능: 재개로 보낸 Goal의 수락이 중단·종료의 정지 확인과 겹치면 종료를 보류하고 재요청을 받는다.
def test_abort_right_after_resume_needs_second_finish(ctx):
    node, clock = ctx
    stops = capture_stops(node)  # 장애 정지의 응답을 직접 완료한다.
    lose_pose(node, clock)
    reply(stops)
    stabilize(node, clock)
    sent = []  # 재개로 보낸 Goal의 수락 Future를 모은다.

    # 기능: 아직 수락 응답이 오지 않은 Goal을 만든다.
    def pending(*args, **kwargs):
        sent.append(Future())
        return sent[-1]

    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.side_effect = pending
    assert node.control(ControlMission.Request.CMD_RESUME).success
    stops = capture_stops(node)  # 중단·종료가 함께 쓰는 정지 요청이다.
    assert node.control(ControlMission.Request.CMD_ABORT).success
    assert node.control(ControlMission.Request.CMD_FINISH).success
    handles = [Mock(accepted=True) for _ in sent]  # 정지 확인 중에 늦게 수락된다.
    for future, handle in zip(sent, handles):
        future.set_result(handle)
    reply(stops)
    for handle in handles:
        handle.cancel_goal_async.assert_called_once()
    assert node.state == 'ABORTED'  # 정지를 다시 확인하기 전에는 종료하지 않는다.
    assert node.mission_id == 'current'
    assert '이전 경로의 수락 응답' in node.status_message
    stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops)
    assert node.state == 'IDLE'


# 기능: 지정 로봇에 보낸 비전 모드 목록이다.
def modes(node, robot):
    calls = node._call_set_perception_mode.call_args_list
    return [call.args[1] for call in calls if call.args[0] == robot]


# 기능: 카메라 오류나 상태 주기에 가려 MODE_IDLE 뒤에 드러난 탐지 오류는 추론 모드를 다시 보내 푼다.
def test_detector_failure_found_after_idle_restarts_inference(ctx):
    node, clock = ctx
    idle = SetPerceptionMode.Request.MODE_IDLE
    search = SetPerceptionMode.Request.MODE_ACTIVE_SEARCH
    stops = capture_stops(node)
    node._on_perception_status(
        'robot1', PerceptionStatus(error_code='ERR_CAMERA_LOST', mode=search),
    )
    reply(stops)
    assert modes(node, 'robot1') == [idle]
    node._on_perception_status(
        'robot1', PerceptionStatus(error_code='ERR_DETECTOR_FAILURE', mode=idle),
    )
    assert modes(node, 'robot1') == [idle, search]
    assert modes(node, 'robot2') == [idle]
    # 이미 추론 모드를 보고하면 같은 명령을 반복하지 않는다.
    node._on_perception_status(
        'robot1', PerceptionStatus(error_code='ERR_DETECTOR_FAILURE', mode=search),
    )
    assert modes(node, 'robot1') == [idle, search]
    # 추론에 성공해 오류가 풀리면 정지 중인 상태에 맞춰 다시 쉬게 한다.
    node._on_perception_status('robot1', PerceptionStatus(mode=search))
    assert modes(node, 'robot1') == [idle, search, idle]
    assert node.state == 'PAUSED_FAULT'
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success


# 기능: 장애 일시 중단에서 종료하면 중단을 기록하고 정지를 확인한 뒤 대기로 돌아간다.
@pytest.mark.parametrize('stopped_first', [False, True])
def test_finish_from_fault(ctx, stopped_first):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    if stopped_first:
        reply(stops)
        stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    assert node.state == 'ABORTED'  # 정지 확인 전에는 대기로 가지 않는다.
    assert node.mission_result == MissionUiState.RESULT_ABORTED
    node.store.add_unresolved.assert_called_once()
    assert node.store.add_unresolved.call_args.kwargs['reason'] == 'ABORTED'
    reply(stops)
    assert node.state == 'IDLE'
    node.store.remove_observation.assert_not_called()


# 기능: 장애 일시 중단에서 종료해도 정지를 확인하지 못하면 미션을 유지하고 재요청을 받는다.
def test_finish_from_fault_requires_confirmed_stop(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops, success=False)
    stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops, success=False)
    assert node.state == 'ABORTED'
    assert node.mission_id == 'current'
    assert '정지 확인 실패' in node.status_message
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops)
    assert node.state == 'IDLE'
    node.store.add_unresolved.assert_called_once()


# 기능: 보낸 Goal과 수락 Future를 로봇별로 모은다.
# 입력: 관제 객체. 출력: {로봇: [(Goal, Future)]}.
def record_goals(node):
    goals = {robot: [] for robot in ROBOTS}

    # 기능: 한 로봇의 전송을 기록하는 함수를 만든다.
    def sender(robot):
        def send(goal, **_kwargs):
            goals[robot].append((goal, Future()))
            return goals[robot][-1][1]
        return send

    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.side_effect = sender(robot)
    return goals


# 기능: 마지막 Goal에 수락과 정상 완료 결과를 전달한다. 확인 구역은 보낸 Goal의 구역뿐이다.
def complete_route(goals, robot):
    goal, accept = goals[robot][-1]
    result = Future()
    result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=ExecuteRoute.Result(
            status=ExecuteRoute.Result.STATUS_COMPLETED,
            verified_zones=list(dict.fromkeys(goal.zone_ids)),
        ),
    ))
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = result
    accept.set_result(handle)


# 기능: 장애 정지부터 재개까지 한 번 진행한다.
def fault_and_resume(node, clock):
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops)
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success


# 기능: 지정 구역은 zone_a·zone_b, 확대 구역은 zone_c인 미션으로 바꾼다.
def with_expansion(node):
    node.robot_assigned_zones = {'robot1': ['zone_a'], 'robot2': ['zone_b']}
    node.zones_config['zone_order'] = ['zone_a', 'zone_b', 'zone_c']
    node.expansion_zones = ['zone_c']


# 기능: 장애 전에 지나온 구역은 재개한 경로의 결과에 없어도 확인한 것으로 본다.
def test_resumed_route_completion_counts_zones_passed_before_fault(ctx):
    node, clock = ctx
    goals = record_goals(node)
    node._search_zones['robot1'] = 'zone_c'
    fault_and_resume(node, clock)
    complete_route(goals, 'robot1')
    assert node.state == 'SEARCHING', node.status_message
    complete_route(goals, 'robot2')
    assert node.state == 'NOT_FOUND', node.status_message


# 기능: 확대 탐색 중 두 번째 장애 뒤에는 지정 구역이 아니라 확대 구역을 다시 보낸다.
def test_fault_during_expansion_resends_expansion_zones(ctx):
    node, clock = ctx
    goals = record_goals(node)
    with_expansion(node)
    fault_and_resume(node, clock)
    for robot in ROBOTS:
        complete_route(goals, robot)
    assert node.search_expanded
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    goals['robot1'][-1][1].set_result(handle)  # 확대 경로가 수락돼 주행 중이다.
    fault_and_resume(node, clock)
    assert list(goals['robot1'][-1][0].zone_ids) == ['zone_c']
    assert len(goals['robot2']) == 1  # 확대 구역이 없는 로봇에는 다시 보내지 않는다.


# 기능: 장애 재개 뒤 거절로 확대한 경로는 다음 거절에서 다시 보내지 않고 RESUME한다.
def test_expansion_after_fault_is_not_resent_on_next_rejection(ctx):
    node, clock = ctx
    goals = record_goals(node)
    with_expansion(node)
    node.state = 'WAITING_USER_CONFIRM'
    node.pending_candidate = SimpleNamespace(candidate_id='c1', object_pose=Point())
    node.robot_route_done = dict.fromkeys(ROBOTS, True)
    fault_and_resume(node, clock)
    reject = SimpleNamespace(accept=False, mission_id='current', candidate_id='c1')
    assert node._srv_confirm_candidate(reject, SimpleNamespace()).processed  # 확대한다.
    node.state = 'WAITING_USER_CONFIRM'
    node.pending_candidate = SimpleNamespace(candidate_id='c1', object_pose=Point())
    assert node._srv_confirm_candidate(reject, SimpleNamespace()).processed
    assert len(goals['robot1']) == 1
    assert commands(node, 'robot1')[-1] == NavControl.Request.CMD_RESUME


# 기능: 장애 화면의 종료는 길 막힘으로 보일 결과를 내지 않고, 정지 실패 시 다시 누를 수 있다.
# 주의: 웹 화면은 FC-09이고 mission_result가 0일 때 종료 버튼을 켠다.
def test_finish_from_fault_keeps_ui_result_none(ctx):
    node, clock = ctx
    node.ui_state_pub = Mock()
    node.robot_poses = {robot: RobotPose().map_pose for robot in ROBOTS}
    node.blocked_retry_count = 0
    node._publish_ui_state_locked = TraceCoordinatorNode._publish_ui_state_locked.__get__(node)
    stops = capture_stops(node)
    lose_pose(node, clock)
    reply(stops, success=False)
    stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops, success=False)
    sent = [call.args[0] for call in node.ui_state_pub.publish.call_args_list]
    assert all(m.mission_result == MissionUiState.RESULT_NONE for m in sent)
    assert sent[-1].fc_stage == 'FC-09' and sent[-1].mission_id == 'current'
    assert '정지 확인 실패' in sent[-1].status_message
    stops = capture_stops(node)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    reply(stops)
    assert node.ui_state_pub.publish.call_args.args[0].mission_id == ''


# 기능: 모니터가 중대 장애를 알린 상태에서는 신고를 거절하고 Goal을 보내지 않는다.
@pytest.mark.parametrize('require_ready', [True, False])
def test_submit_rejected_while_monitor_critical(ctx, require_ready):
    node, clock = ctx
    node.state = 'IDLE'
    node.use_health_monitor = True
    node.monitor_ready = True
    node.require_ready_before_submit = require_ready
    node.zones_config['zone_order'] = ['zone_a', 'zone_b', 'zone_c']
    node.zones_config['user_wait_zones'] = {'wait_desk': {'x': 0.0, 'y': 0.0, 'yaw': 0.0}}
    feed(node)
    node._on_system_health(SystemHealth(
        robot_id='robot2', severity=SystemHealth.SEVERITY_CRITICAL, error_code='ERR_COMM_LOST',
    ))
    response = node._srv_submit(
        SimpleNamespace(
            report_id='r', item_type='bag', color='', features='',
            selected_zones=['zone_a'], user_wait_pose=PoseStamped(),
        ),
        SimpleNamespace(),
    )
    assert not response.accepted
    assert 'robot2' in response.message
    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.assert_not_called()


# 기능: Monitor 활성화 상태에서 Monitor 자체 종료(heartbeat 단절) 시 안전 정지하고 복구 전 재개를 차단한다.
def test_monitor_heartbeat_timeout_pauses_and_blocks_resume(ctx):
    node, clock = ctx
    node.use_health_monitor = True
    node.health_timeout_sec = 6.0
    stops = capture_stops(node)
    node._on_system_health(SystemHealth(robot_id='', is_ready=True, severity=SystemHealth.SEVERITY_OK))
    assert node.state == 'SEARCHING'
    # 로봇 위치/비전은 계속 정상이어도 Monitor 메시지가 6초 넘게 끊기면 PAUSED_FAULT로 전환한다.
    for _ in range(7):
        clock.now += 1.0
        feed(node)
    node._fault_tick()
    assert node.state == 'PAUSED_FAULT'
    assert any('모니터 응답 시간 초과' in r for r in node.recovery.reasons)
    reply(stops)
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    # Monitor가 다시 OK를 발행하고 안정화 시간이 지나면 재개할 수 있다.
    for _ in range(4):
        clock.now += 1.0
        feed(node)
        node._on_system_health(SystemHealth(robot_id='', is_ready=True, severity=SystemHealth.SEVERITY_OK))
        node._fault_tick()
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'SEARCHING'


# 기능: TRANSIENT_LOCAL 캐시로 뒤늦게 수신된 오래된 정상 SystemHealth는 무시한다.
def test_stale_transient_local_system_health_is_ignored(ctx):
    node, _clock = ctx
    node.use_health_monitor = True
    node.monitor_ready = False
    node.health_timeout_sec = 6.0
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000))
    stale_ok = SystemHealth(robot_id='', is_ready=True, severity=SystemHealth.SEVERITY_OK)
    stale_ok.header.stamp.sec = 80  # 현재(100s)보다 20초 오래된 캐시 메시지다.
    node._on_system_health(stale_ok)
    assert node.monitor_ready is False
    assert getattr(node, 'last_health_time', None) is None
    fresh_ok = SystemHealth(robot_id='', is_ready=True, severity=SystemHealth.SEVERITY_OK)
    fresh_ok.header.stamp.sec = 99  # 1초 전 최신 메시지다.
    node._on_system_health(fresh_ok)
    assert node.monitor_ready is True


# 기능: 이미 거절한 후보 반경(0.6m) 안의 지연 도착 DetectionEvent는 팝업을 다시 열지 않는다.
def test_rejected_point_radius_suppresses_inflight_detection(ctx):
    from trace_interfaces.msg import DetectionEvent
    node, _clock = ctx
    node.mission_id = 'MIS-RACE01'
    node.map_frame = 'map'
    node._spot = None
    node._search_zones = {'robot1': 'zone_a', 'robot2': 'zone_b'}
    node._detection_areas = {'zone_a': [[-3.0, 2.0, -1.0, 5.0]]}
    node.rejected_points = [Point(x=-2.0, y=3.0, z=0.0)]
    dup = DetectionEvent(mission_id='MIS-RACE01', candidate_id='cand-dup', label='bag', confidence=0.8)
    dup.header.frame_id = 'map'
    dup.object_pose = Point(x=-1.6, y=3.3, z=0.0)  # 거리 0.5m <= 0.6m
    node._on_detection('robot1', dup)
    assert node.state == 'SEARCHING' and node.pending_candidate is None


# 기능: 두 로봇이 동시에 장애(위치 끊김 + 카메라 오류)를 겪어도 한 번만 안전 정지하고 양쪽 회복 후 재개한다.
def test_both_robots_simultaneous_faults_pause_and_recover(ctx):
    node, clock = ctx
    stops = capture_stops(node)
    clock.now += 3.2  # robot1/robot2 위치·비전 동시 타임아웃 + 카메라 오류
    node._on_perception_status('robot2', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    node._fault_tick()
    assert node.state == 'PAUSED_FAULT'
    assert commands(node, 'robot1') == [NavControl.Request.CMD_STOP]
    assert commands(node, 'robot2') == [NavControl.Request.CMD_STOP]
    reply(stops)
    # robot1만 회복되고 robot2 오류가 남으면 재개를 거절한다.
    feed(node, 'robot1')
    clock.now += 3.5
    assert not node.control(ControlMission.Request.CMD_RESUME).success
    # 두 로봇 모두 정상 신호가 안정화되면 재개한다.
    stabilize(node, clock)
    assert node.control(ControlMission.Request.CMD_RESUME).success
    assert node.state == 'SEARCHING'
