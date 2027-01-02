"""늦거나 순서가 바뀐 응답·상태가 안전 판단을 뒤집지 않는지 확인한다(가짜 Future와 시계)."""

from types import SimpleNamespace

import pytest

from test_resume_retry import ACTIVE, ctx, PAUSE, RESUME, STOP  # noqa: F401  같은 시험 도구를 쓴다.
from trace_coordinator.coordinator_node import ROBOTS
from trace_interfaces.msg import DetectionEvent, SystemHealth
from trace_interfaces.srv import SetPerceptionMode

OK, WARN, CRITICAL = (
    SystemHealth.SEVERITY_OK, SystemHealth.SEVERITY_WARN, SystemHealth.SEVERITY_CRITICAL)


# 기능: 모니터를 쓰고 현재 시각이 100초인 탐색 중 관제를 만든다.
@pytest.fixture
def monitored(ctx):  # noqa: F811
    node = ctx.node
    node.use_health_monitor = True
    node.health_timeout_sec = 6.0
    node.seconds = 100.0
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(node.seconds * 1e9)))
    node._evaluate_faults_locked = lambda: None  # 이 시험은 모니터 판단만 본다.
    return node


# 기능: 발행 시각과 심각도를 정해 상태를 전달한다. 시각이 None이면 stamp를 비운다.
def health(node, sec, severity, robot='robot1'):
    msg = SystemHealth(robot_id=robot, severity=severity, error_code='ERR_TEST')
    if sec is not None:
        msg.header.stamp.sec = int(sec)
        msg.header.stamp.nanosec = int(round((sec - int(sec)) * 1e9))
    node._on_system_health(msg)


# 기능: H2. 먼저 발행된 정상·경고가 늦게 와도 최신 중대 장애를 풀지 않고, 더 새로운 정상만 푼다.
@pytest.mark.parametrize('old', [OK, WARN])
def test_old_ok_does_not_clear_newer_critical(monitored, old):
    health(monitored, 99.0, CRITICAL)
    monitored.last_health_time = None
    health(monitored, 98.5, old)
    assert 'robot1' in monitored.health_faults
    assert monitored.last_health_time is None  # 과거 메시지는 모니터 생존 근거도 아니다.
    health(monitored, 99.5, OK)
    assert 'robot1' not in monitored.health_faults


# 기능: 늦게 온 과거 CRITICAL도 이미 확인한 최신 정상을 뒤집지 않는다.
def test_old_critical_does_not_override_newer_ok(monitored):
    health(monitored, 99.0, OK)
    health(monitored, 98.0, CRITICAL)
    assert 'robot1' not in monitored.health_faults


# 기능: 같은 시각이면 도착 순서와 상관없이 CRITICAL을 따르고, 대상이 다르면 서로 영향을 주지 않는다.
@pytest.mark.parametrize('order', [(OK, CRITICAL), (CRITICAL, OK)])
def test_same_stamp_prefers_critical_per_robot(monitored, order):
    for severity in order:
        health(monitored, 99.0, severity)
    health(monitored, 98.0, OK, robot='robot2')
    assert list(monitored.health_faults) == ['robot1']


# 기능: 시각이 없는 정상은 시각이 있는 장애를 풀지 못하고, 시각이 없는 장애는 받는다.
def test_unstamped_message_cannot_clear_fault(monitored):
    health(monitored, 99.0, CRITICAL)
    health(monitored, None, OK)
    assert 'robot1' in monitored.health_faults
    health(monitored, 99.5, OK)
    health(monitored, None, CRITICAL)
    assert 'robot1' in monitored.health_faults


# 기능: 시각 없는 장애 뒤에 도착한 정상이 장애보다 먼저 발행된 것이면 몇 번이 와도 장애를 풀지 못한다.
@pytest.mark.parametrize('late', [99.0, 99.5, 100.0, None])
@pytest.mark.parametrize('severity', [OK, WARN])
def test_unstamped_critical_survives_late_ok(monitored, late, severity):
    health(monitored, 99.0, OK)
    health(monitored, None, CRITICAL)  # 현재 시각 100초에 받음
    for _ in range(2):
        health(monitored, late, severity)
    assert 'robot1' in monitored.health_faults


# 기능: 시각 없는 장애를 받은 뒤 새로 발행된 정상 관측은 장애를 풀고, 다른 대상에는 영향을 주지 않는다.
def test_unstamped_critical_cleared_by_new_observation(monitored):
    health(monitored, None, CRITICAL)
    health(monitored, None, CRITICAL, robot='robot2')
    monitored.seconds = 101.0
    health(monitored, 100.5, SystemHealth.SEVERITY_UNKNOWN)  # 판단할 수 없다는 관측은 정상이 아니다.
    assert 'robot1' in monitored.health_faults
    health(monitored, 100.8, OK)
    assert list(monitored.health_faults) == ['robot2']


# 기능: 첫 메시지가 시각 없는 장애여도 시각 없는 정상은 순서를 알 수 없어 장애를 풀지 못한다.
def test_unstamped_ok_cannot_clear_first_unstamped_critical(monitored):
    health(monitored, None, CRITICAL)
    health(monitored, None, OK)
    assert 'robot1' in monitored.health_faults


# 기능: 시각이 다시 앞서도 이전 구간과 새 구간을 구별할 수 없어 장애를 유지한다.
def test_unstamped_critical_after_clock_moved_back(monitored):
    health(monitored, None, CRITICAL)
    monitored.seconds = 50.0
    health(monitored, 50.0, OK)
    assert 'robot1' in monitored.health_faults
    monitored.seconds = 51.0
    health(monitored, 51.0, OK)
    assert 'robot1' in monitored.health_faults
    monitored.seconds = 101.0
    health(monitored, 100.6, OK)
    assert 'robot1' in monitored.health_faults


# 기능: 시계가 역행해도 시각이 있는 중대 장애의 시각 경계까지 삭제하지 않는다.
def test_clock_moved_back_keeps_stamped_critical(monitored):
    health(monitored, 99.0, CRITICAL)
    monitored.seconds = 50.0
    health(monitored, 50.0, OK)
    assert 'robot1' in monitored.health_faults
    monitored.seconds = 101.0
    health(monitored, 100.01, OK)  # 역행 전 마지막 수신 경계와 허용 오차 안
    assert 'robot1' in monitored.health_faults
    health(monitored, 100.30, OK)
    assert 'robot1' in monitored.health_faults


# 기능: R-1. RESUME 응답 전에 다른 로봇의 새 후보가 오면 응답을 받은 뒤 PAUSE를 보낸다.
def test_new_candidate_waits_for_inflight_resume(ctx):  # noqa: F811
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')  # robot1만 재개 완료. robot2의 RESUME은 응답 전이다.
    ctx.node._call_set_perception_mode.reset_mock()
    ctx.mission.detect('robot1')
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE]
    assert ctx.commands('robot2') == [PAUSE, RESUME]  # 두 명령을 동시에 띄우지 않는다.
    ctx.reply('robot2')
    assert ctx.commands('robot2') == [PAUSE, RESUME, PAUSE]
    assert ctx.searching_robots() == []  # 새 후보 확인 중이므로 비전을 켜지 않는다.
    for robot in ROBOTS:
        ctx.reply(robot)
        assert ctx.node.recovery.holds[robot].paused
    assert ctx.mission.confirm(False).processed  # 이후 재개도 정상이다.
    for robot in ROBOTS:
        ctx.reply(robot)
    assert ctx.node.state == 'SEARCHING'


# 기능: R-1. 기다리던 RESUME이 거부되면 PAUSE로 재확인하고, 답이 없으면 원래 기한에 정지한다.
@pytest.mark.parametrize('silent', [False, True])
def test_inflight_resume_failure_after_new_candidate(ctx, silent):  # noqa: F811
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')
    ctx.now += 10.0
    ctx.mission.detect('robot1')
    if silent:
        ctx.reply('robot1')
        ctx.now += 5.1  # RESUME을 보낸 지 15.1초다. 새 후보가 기한을 늘리지 않는다.
        ctx.node._watchdog_tick()
        ctx.assert_safe_stop()
    else:
        ctx.reply('robot2', False)
        ctx.node._watchdog_tick()
        assert ctx.commands('robot2')[-1] == PAUSE


# 기능: R-1. RESUME을 기다리는 동안 거절하면 그 재개를 그대로 인정하고 PAUSE를 끼워 넣지 않는다.
def test_reject_again_while_resume_inflight(ctx):  # noqa: F811
    ctx.detect(paused=True)
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')
    ctx.mission.detect('robot1')
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')  # PAUSE 성공
    ctx.reply('robot1')  # RESUME 성공
    ctx.reply('robot2')
    assert ctx.commands('robot2') == [PAUSE, RESUME]
    assert ctx.node.state == 'SEARCHING'


# 기능: 기한 직전의 성공은 인정하고, 기한에 닿은 뒤의 성공은 STOP과 같은 규칙으로 시간 초과 처리한다.
@pytest.mark.parametrize('command', [PAUSE, RESUME])
@pytest.mark.parametrize('offset, accepted', [(-0.001, True), (0.0, False), (0.1, False)])
def test_hold_reply_deadline_boundary(ctx, command, offset, accepted):  # noqa: F811
    ctx.detect(paused=command == RESUME)
    if command == RESUME:
        assert ctx.mission.confirm(False).processed
    ctx.reply('robot2')  # 한 대는 제때 답해, 늦은 한 대의 응답만 판정에 영향을 준다.
    ctx.now = ctx.node.recovery.holds['robot1'].deadline + offset
    ctx.reply('robot1')
    if accepted:
        assert STOP not in ctx.commands('robot1') + ctx.commands('robot2')
        assert ctx.node.state == ('SEARCHING' if command == RESUME else 'WAITING_USER_CONFIRM')
    else:
        ctx.assert_safe_stop()


# 기능: STOP 거부·무응답이면 정지 확인으로 표시하지 않고 재개도 받지 않는다.
@pytest.mark.parametrize('silent', [False, True])
def test_refused_or_silent_stop_never_moves(ctx, silent):  # noqa: F811
    ctx.detect()
    ctx.now += ctx.node.stop_response_timeout_sec + 0.1
    ctx.node._watchdog_tick()  # PAUSE 무응답으로 안전 정지를 시작한다.
    ctx.assert_safe_stop()
    goals = len(ctx.mission.goals)
    if silent:
        ctx.now += ctx.node.stop_response_timeout_sec + 0.1
        ctx.node._watchdog_tick()
    else:
        for robot in ROBOTS:
            ctx.reply(robot, False)
    assert not ctx.node.recovery.stop_confirmed
    assert ctx.node.state == 'PAUSED_FAULT'
    assert len(ctx.mission.goals) == goals
    assert all(RESUME not in ctx.commands(robot) for robot in ROBOTS)


# 기능: 경로를 끝낸 로봇이 끝나기 직전에 본 후보는 다른 로봇이 탐색하는 동안 받고, 남은 로봇만 재개한다.
def test_finished_robot_late_detection_while_searching(ctx):  # noqa: F811
    ctx.mission.finish(1)
    assert ctx.node.state == 'SEARCHING'
    ctx.mission.detect('robot2')
    assert ctx.node.pending_candidate is not None
    ctx.node._call_set_perception_mode.reset_mock()  # 출발 때의 비전 설정은 세지 않는다.
    ctx.node._watchdog_tick()
    ctx.reply('robot1')
    assert ctx.mission.confirm(False).processed
    ctx.reply('robot1')
    assert ctx.node.state == 'SEARCHING'
    assert ctx.searching_robots() == ['robot1']


# 기능: 미션이 끝난 뒤 도착한 완료 로봇의 후보는 상태를 되돌리거나 명령을 보내지 않는다.
def test_late_detection_after_search_end_is_ignored(ctx):  # noqa: F811
    ctx.mission.finish(0)
    ctx.mission.finish(1)
    assert ctx.node.state == 'NOT_FOUND'
    ctx.mission.detect('robot2')
    assert ctx.node.state == 'NOT_FOUND' and ctx.node.pending_candidate is None
    assert all(PAUSE not in ctx.commands(robot) for robot in ROBOTS)


# 기능: 완료한 robot2의 후보를 만든다. 입력: 시험 객체, x 좌표(m), 비전 모드. 출력: DetectionEvent.
def late_message(ctx, x=3.0, mode=ACTIVE):
    msg = DetectionEvent()
    msg.header.frame_id = ctx.node.map_frame
    msg.mission_id, msg.candidate_id = ctx.node.mission_id, 'late'
    msg.robot_id, msg.zone_id, msg.mode = 'robot2', 'zone_b', mode
    msg.object_pose.x, msg.confidence = x, 0.9
    return msg


# 기능: robot2가 경로를 마친 뒤 robot1의 후보를 거절하고, 재개를 확인하는 동안 robot2의 후보를 전달한다.
# 입력: 시험 객체, 후보 x 좌표(m), 비전 모드. 출력: 없음. 거절한 후보는 지도 원점에 있다.
def late_while_resuming(ctx, x=3.0, mode=ACTIVE):
    ctx.mission.finish(1)
    ctx.detect(paused=True)
    ctx.node.pending_candidate.header.frame_id = ctx.node.map_frame
    assert ctx.mission.confirm(False).processed
    ctx.node._on_detection('robot2', late_message(ctx, x, mode))
    assert ctx.node.pending_candidate is None and ctx.node.recovery.resuming


# 기능: 재개 확인 중에는 받지 않고, 재개를 마친 다음 감시 주기에 완료 로봇의 후보를 띄우며 두 로봇을 멈춘다.
def test_finished_robot_late_detection_is_kept_until_resumed(ctx):  # noqa: F811
    late_while_resuming(ctx)
    ctx.node._watchdog_tick()
    assert ctx.node.pending_candidate is None and PAUSE not in ctx.commands('robot1')[1:]
    ctx.reply('robot1')
    assert ctx.node.state == 'SEARCHING'
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    assert ctx.node.pending_candidate.candidate_id == 'late'
    assert ctx.commands('robot1') == [PAUSE, RESUME, PAUSE]


# 기능: 재개 확인 중 남은 경로까지 끝나도, 보관한 후보를 확인하기 전에는 미발견으로 끝내지 않는다.
def test_kept_detection_is_checked_before_not_found(ctx):  # noqa: F811
    late_while_resuming(ctx)
    ctx.mission.finish(0)
    ctx.node._watchdog_tick()
    ctx.node._watchdog_tick()
    assert ctx.node.pending_candidate.candidate_id == 'late'
    assert ctx.node.state == 'WAITING_USER_CONFIRM'


# 기능: 거절한 위치의 중복 후보는 보관했더라도 띄우지 않고, 미뤄 둔 탐색 완료를 처리한다.
def test_kept_duplicate_is_dropped_and_search_completes(ctx):  # noqa: F811
    late_while_resuming(ctx, x=0.3)
    ctx.mission.finish(0)
    ctx.node._watchdog_tick()
    ctx.node._watchdog_tick()
    assert ctx.node.pending_candidate is None and ctx.node.state == 'NOT_FOUND'


# 기능: 순찰 관측은 보관하지 않고, 재개 확인 중 장애가 나면 보관한 후보를 버려 정지 상태를 유지한다.
def test_kept_detection_is_dropped_on_fault(ctx):  # noqa: F811
    late_while_resuming(ctx, mode=SetPerceptionMode.Request.MODE_PATROL)
    assert ctx.node.recovery.late_detection is None
    ctx.node._on_detection('robot2', late_message(ctx))
    assert ctx.node.recovery.late_detection is not None
    ctx.now += ctx.node.stop_response_timeout_sec
    ctx.node._watchdog_tick()
    ctx.assert_safe_stop()
    assert ctx.node.recovery.late_detection is None
    ctx.node._watchdog_tick()
    assert ctx.node.pending_candidate is None


# 기능: 보관한 후보를 처리하기 직전에 남은 경로가 끝나도 미발견으로 바꾸지 않고 후보를 띄운다.
def test_route_finishing_during_replay_keeps_detection(ctx):  # noqa: F811
    late_while_resuming(ctx)
    ctx.reply('robot1')
    handle = ctx.node._on_detection

    def finish_first(robot, msg):
        ctx.mission.finish(0)  # 다른 스레드의 경로 완료가 먼저 처리된 경우다.
        handle(robot, msg)

    ctx.node._on_detection = finish_first
    ctx.node._watchdog_tick()
    assert ctx.node.state == 'WAITING_USER_CONFIRM'
    assert ctx.node.pending_candidate.candidate_id == 'late'


def test_future_ok_keeps_unstamped_critical(monitored):
    """현재 시각보다 조금 앞선 정상은 중대 장애를 해제하지 못한다."""
    health(monitored, None, CRITICAL)
    health(monitored, 100.025, OK)
    assert 'robot1' in monitored.health_faults


def test_clock_rollback_keeps_critical_boundary(monitored):
    """관제 시계 역행 뒤 원래 장애보다 먼저 발행된 정상은 거부한다."""
    health(monitored, None, CRITICAL)
    monitored.seconds = 99.95
    health(monitored, 99.94, OK)
    monitored.seconds = 99.99
    health(monitored, 99.98, OK)
    assert 'robot1' in monitored.health_faults


def test_late_ok_inside_clock_margin_keeps_critical(monitored):
    """미래는 아니어도 시계 차이로 장애 뒤처럼 보일 수 있는 정상을 거부한다."""
    health(monitored, None, CRITICAL)
    monitored.seconds = 100.20
    health(monitored, 100.03, OK)
    assert 'robot1' in monitored.health_faults
    health(monitored, 100.20, OK)
    assert 'robot1' not in monitored.health_faults


def test_pre_rewind_ok_never_clears_later_fault(monitored):
    """이전 시계 구간에서 만든 OK를 역행 뒤 지연·중복 전달한다."""
    health(monitored, 99.9, OK)  # 수신자가 마지막으로 확인한 ROS 시각은 100.0초
    monitored.seconds = 99.90
    health(monitored, None, CRITICAL)  # 100.20초에 발행된 OK는 아직 도착하지 않음
    monitored.seconds = 100.25
    for _ in range(2):
        health(monitored, 100.20, OK)
        assert 'robot1' in monitored.health_faults


def test_coordinator_restart_keeps_clock_block_without_fault_cache(monitored, tmp_path):
    """시계 구간이 불명인 상태로 재시작하면 기존 장애 메모리 없이도 재개·신고를 차단한다."""
    from trace_storage.safety_clock import SafetyClock

    path = tmp_path / 'health-clock.sqlite3'
    monitored._health_clock = SafetyClock(path, steady_ns=lambda: int(monitored.seconds * 1e9))
    health(monitored, 99.9, OK)
    monitored.seconds = 99.90
    health(monitored, None, CRITICAL)
    monitored.seconds = 100.25
    monitored._health_clock = SafetyClock(path, steady_ns=lambda: int(monitored.seconds * 1e9))
    monitored._health_clear_after = {}  # 새 프로세스처럼 휘발성 장애 경계를 비운다.
    monitored._health_stamps = {}
    monitored.health_faults = {}
    monitored.last_health_time = None
    for _ in range(2):
        health(monitored, 100.20, OK)
        assert monitored.last_health_time is None
    # 위치·비전은 정상이라고 가정해 두 게이트가 시각 불신만으로 닫히는지 확인한다.
    monitored.last_pose_time = dict.fromkeys(monitored.robot_roles, 100.0)
    monitored.last_perc_time = dict.fromkeys(monitored.robot_roles, 100.0)
    monitored.robot_localized = dict.fromkeys(monitored.robot_roles, True)
    monitored.perception_error_code = dict.fromkeys(monitored.robot_roles, '')
    assert monitored._runtime_issues_locked() == ['시스템: 모니터 시계 연속성 미확인']
    assert monitored._health_fault_issues_locked() == ['시스템: 모니터 시계 연속성 미확인']
