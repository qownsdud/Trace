"""trace_monitor.health_evaluator 단위 테스트(UT-09 포함)이다."""

import math

from trace_monitor.health_evaluator import (
    ERR_CAMERA_LOST,
    ERR_COMM_LOST,
    ERR_DETECTOR_FAILURE,
    ERR_LOCALIZATION_LOST,
    ERR_NONE,
    HealthConfig,
    HealthEvaluator,
    MODULE_AI,
    MODULE_CAMERA,
    MODULE_COMM,
    MODULE_LOCALIZATION,
    MODULE_NONE,
    SEVERITY_CRITICAL,
    SEVERITY_OK,
    SEVERITY_UNKNOWN,
    SEVERITY_WARN,
)


def _make_evaluator(**overrides) -> HealthEvaluator:
    """테스트용 기본 설정(짧은 타임아웃)으로 HealthEvaluator를 생성한다."""
    cfg = HealthConfig(
        robot_namespaces=('robot1', 'robot2'),
        heartbeat_timeout_sec=overrides.get('heartbeat_timeout_sec', 3.0),
        camera_timeout_sec=overrides.get('camera_timeout_sec', 3.0),
        infer_timeout_sec=overrides.get('infer_timeout_sec', 5.0),
        max_amcl_cov=overrides.get('max_amcl_cov', 0.5),
        warn_amcl_cov=overrides.get('warn_amcl_cov', 0.3),
        stale_data_warn_sec=overrides.get('stale_data_warn_sec', 1.5),
        recovery_stabilization_sec=overrides.get('recovery_stabilization_sec', 2.0),
        clock_skew_tolerance_sec=overrides.get('clock_skew_tolerance_sec', 0.0),
    )
    return HealthEvaluator(cfg)


def _feed_healthy(
    ev: HealthEvaluator,
    t: float,
    robots: tuple[str, ...] = ('robot1', 'robot2'),
    cov: float = 0.05,
) -> None:
    """지정한 시각 t에 정상 RobotPose와 PerceptionStatus를 주입한다."""
    for robot_id in robots:
        ev.update_robot_pose(robot_id, recv_mono=t, stamp_ros=t, is_localized=True, position_covariance=cov)
        ev.update_perception_status(
            robot_id,
            recv_mono=t,
            header_stamp_ros=t,
            last_frame_stamp_ros=t,
            last_infer_stamp_ros=t,
            error_code='',
        )


def test_initial_unknown_and_partial_signal() -> None:
    """초기 미수신 상태는 UNKNOWN이며 한쪽 토픽만 와도 READY가 되지 않는다."""
    ev = _make_evaluator()
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=10.0, now_ros=100.0)}

    assert snaps[''].severity == SEVERITY_UNKNOWN
    assert snaps[''].is_ready is False
    assert snaps[''].last_seen_sec == -1.0
    assert snaps['robot1'].severity == SEVERITY_UNKNOWN
    assert snaps['robot1'].last_seen_sec == -1.0

    # robot1은 위치만 수신, robot2는 정상 수신 -> 전체는 여전히 UNKNOWN
    ev.update_robot_pose('robot1', recv_mono=10.0, stamp_ros=100.0, is_localized=True, position_covariance=0.05)
    _feed_healthy(ev, t=10.0, robots=('robot2',))
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=10.1, now_ros=10.1)}
    assert snaps['robot1'].severity == SEVERITY_UNKNOWN
    assert snaps['robot2'].severity == SEVERITY_OK
    assert snaps[''].severity == SEVERITY_UNKNOWN
    assert snaps[''].is_ready is False


def test_all_healthy_transitions_to_ok() -> None:
    """두 로봇 모두 정상 신호를 받으면 즉시 OK 및 is_ready=True로 전환된다."""
    ev = _make_evaluator()
    _feed_healthy(ev, t=10.0)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=10.2, now_ros=10.2)}

    assert snaps[''].severity == SEVERITY_OK
    assert snaps[''].is_ready is True
    assert snaps[''].fault_module == MODULE_NONE
    assert snaps[''].error_code == ERR_NONE
    assert snaps[''].fault_since_sec is None
    assert snaps[''].last_seen_sec == -1.0
    assert snaps['robot1'].severity == SEVERITY_OK
    assert snaps['robot2'].severity == SEVERITY_OK


def test_ut09_heartbeat_timeout_triggers_critical_comm_lost() -> None:
    """UT-09: RobotPose 수신이 heartbeat_timeout_sec을 초과하면 ERR_COMM_LOST CRITICAL이 발생한다."""
    ev = _make_evaluator(heartbeat_timeout_sec=3.0)
    _feed_healthy(ev, t=10.0)
    ev.evaluate_health(now_mono=10.1, now_ros=10.1)

    # robot2만 계속 정상 갱신하고 robot1은 멈춘 상황
    _feed_healthy(ev, t=13.5, robots=('robot2',))
    ev.update_perception_status('robot1', recv_mono=13.5, header_stamp_ros=13.5, last_frame_stamp_ros=13.5, last_infer_stamp_ros=13.5, error_code='')

    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=13.5, now_ros=13.5)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].fault_module == MODULE_COMM
    assert snaps['robot1'].error_code == ERR_COMM_LOST
    assert snaps['robot1'].changed is True
    assert snaps['robot1'].fault_since_sec == 13.5
    assert snaps[''].severity == SEVERITY_CRITICAL
    assert snaps[''].is_ready is False
    assert snaps[''].error_code == ERR_COMM_LOST


def test_stale_data_warn_and_frozen_stamp_critical() -> None:
    """데이터 지연은 WARN으로 경고하고, 메시지 스탬프가 멈춘 경우도 CRITICAL로 감지한다."""
    ev = _make_evaluator(heartbeat_timeout_sec=3.0, stale_data_warn_sec=1.5)
    _feed_healthy(ev, t=10.0)
    ev.evaluate_health(now_mono=10.1, now_ros=10.1)

    # 2.0초 경과: WARN (아직 timeout 3.0초 미만)
    _feed_healthy(ev, t=12.0, robots=('robot2',))
    ev.update_perception_status('robot1', recv_mono=12.0, header_stamp_ros=12.0, last_frame_stamp_ros=12.0, last_infer_stamp_ros=12.0, error_code='')
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=12.0, now_ros=12.0)}
    assert snaps['robot1'].severity == SEVERITY_WARN
    assert snaps['robot1'].fault_module == MODULE_COMM
    assert snaps[''].severity == SEVERITY_WARN

    # 메시지는 계속 도착하지만 header.stamp가 10.0초에 고정된 경우(stale data) -> CRITICAL
    ev.update_robot_pose('robot1', recv_mono=14.0, stamp_ros=10.0, is_localized=True, position_covariance=0.05)
    ev.update_perception_status('robot1', recv_mono=14.0, header_stamp_ros=14.0, last_frame_stamp_ros=14.0, last_infer_stamp_ros=14.0, error_code='')
    _feed_healthy(ev, t=14.0, robots=('robot2',))
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=14.0, now_ros=14.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].error_code == ERR_COMM_LOST


def test_localization_and_covariance_thresholds() -> None:
    """공분산 경고(WARN)·임계 초과(CRITICAL)·비정상(NaN)·비수렴을 정확히 판정한다."""
    ev = _make_evaluator(warn_amcl_cov=0.3, max_amcl_cov=0.5)
    _feed_healthy(ev, t=10.0)
    ev.evaluate_health(now_mono=10.0, now_ros=10.0)

    # 공분산 0.4 -> WARN
    _feed_healthy(ev, t=11.0, robots=('robot1',), cov=0.4)
    _feed_healthy(ev, t=11.0, robots=('robot2',), cov=0.05)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=11.0, now_ros=11.0)}
    assert snaps['robot1'].severity == SEVERITY_WARN
    assert snaps['robot1'].fault_module == MODULE_LOCALIZATION

    # 공분산 0.6 -> CRITICAL
    _feed_healthy(ev, t=12.0, robots=('robot1',), cov=0.6)
    _feed_healthy(ev, t=12.0, robots=('robot2',), cov=0.05)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=12.0, now_ros=12.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].error_code == ERR_LOCALIZATION_LOST

    # NaN 공분산 -> CRITICAL
    _feed_healthy(ev, t=13.0, robots=('robot1',), cov=math.nan)
    _feed_healthy(ev, t=13.0, robots=('robot2',), cov=0.05)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=13.0, now_ros=13.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].error_code == ERR_LOCALIZATION_LOST


def test_camera_and_ai_faults_and_priority() -> None:
    """카메라·추론 이상 감지와 다중 장애 시 최우선 1건 대표 보고를 검증한다."""
    ev = _make_evaluator(camera_timeout_sec=3.0, infer_timeout_sec=5.0)
    _feed_healthy(ev, t=10.0)
    ev.evaluate_health(now_mono=10.0, now_ros=10.0)

    # 1) 카메라 프레임 타임스탬프 정지 -> ERR_CAMERA_LOST
    ev.update_robot_pose('robot1', recv_mono=14.0, stamp_ros=14.0, is_localized=True, position_covariance=0.05)
    ev.update_perception_status(
        'robot1', recv_mono=14.0, header_stamp_ros=14.0,
        last_frame_stamp_ros=10.0, last_infer_stamp_ros=14.0, error_code='',
    )
    _feed_healthy(ev, t=14.0, robots=('robot2',))
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=14.0, now_ros=14.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].fault_module == MODULE_CAMERA
    assert snaps['robot1'].error_code == ERR_CAMERA_LOST

    # 2) 동일 로봇에 localization + camera 동시 발생 시 localization 우선
    ev.update_robot_pose('robot1', recv_mono=15.0, stamp_ros=15.0, is_localized=False, position_covariance=0.8)
    ev.update_perception_status(
        'robot1', recv_mono=15.0, header_stamp_ros=15.0,
        last_frame_stamp_ros=10.0, last_infer_stamp_ros=15.0, error_code=ERR_CAMERA_LOST,
    )
    _feed_healthy(ev, t=15.0, robots=('robot2',))
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=15.0, now_ros=15.0)}
    assert snaps['robot1'].fault_module == MODULE_LOCALIZATION
    assert snaps['robot1'].error_code == ERR_LOCALIZATION_LOST

    # 3) 추론 타임아웃 -> ERR_DETECTOR_FAILURE
    _feed_healthy(ev, t=16.0, robots=('robot1', 'robot2'))
    ev.update_perception_status(
        'robot2', recv_mono=16.0, header_stamp_ros=16.0,
        last_frame_stamp_ros=16.0, last_infer_stamp_ros=10.0, error_code='',
    )
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=16.0, now_ros=16.0)}
    assert snaps['robot2'].severity == SEVERITY_CRITICAL
    assert snaps['robot2'].fault_module == MODULE_AI
    assert snaps['robot2'].error_code == ERR_DETECTOR_FAILURE


def test_duplicate_suppression_and_recovery_stabilization() -> None:
    """중복 장애 이벤트를 억제하고, 복구 안정화 조건 충족 시에만 OK로 복귀하며 타임스탬프를 기록한다."""
    ev = _make_evaluator(heartbeat_timeout_sec=3.0, recovery_stabilization_sec=2.0)
    _feed_healthy(ev, t=10.0)
    ev.evaluate_health(now_mono=10.0, now_ros=10.0)

    # 장애 발생 (t=13.5)
    _feed_healthy(ev, t=13.5, robots=('robot2',))
    ev.update_perception_status('robot1', recv_mono=13.5, header_stamp_ros=13.5, last_frame_stamp_ros=13.5, last_infer_stamp_ros=13.5, error_code='')
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=13.5, now_ros=13.5)}
    assert snaps['robot1'].changed is True
    assert snaps['robot1'].fault_since_sec == 13.5

    # 동일 장애 지속 (t=14.0) -> changed=False, fault_since 유지, 이력 1건 유지
    _feed_healthy(ev, t=14.0, robots=('robot2',))
    ev.update_perception_status('robot1', recv_mono=14.0, header_stamp_ros=14.0, last_frame_stamp_ros=14.0, last_infer_stamp_ros=14.0, error_code='')
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=14.0, now_ros=14.0)}
    assert snaps['robot1'].changed is False
    assert snaps['robot1'].fault_since_sec == 13.5
    assert len(ev.fault_history) == 1

    # 정상 신호 재개 (t=15.0): 아직 안정화 2.0초 미달이므로 CRITICAL 유지
    _feed_healthy(ev, t=15.0)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=15.0, now_ros=15.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL
    assert snaps['robot1'].recovered is False

    # 1.0초 후 (t=16.0): 여전히 안정화 중
    _feed_healthy(ev, t=16.0)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=16.0, now_ros=16.0)}
    assert snaps['robot1'].severity == SEVERITY_CRITICAL

    # 2.0초 경과 (t=17.0): 안정화 완료 -> OK 복귀 및 복구 시각 기록
    _feed_healthy(ev, t=17.0)
    snaps = {s.robot_id: s for s in ev.evaluate_health(now_mono=17.0, now_ros=17.0)}
    assert snaps['robot1'].severity == SEVERITY_OK
    assert snaps['robot1'].changed is True
    assert snaps['robot1'].recovered is True
    assert snaps['robot1'].recovered_at_sec == 17.0
    assert snaps['robot1'].fault_since_sec is None
    assert snaps[''].severity == SEVERITY_OK
    assert snaps[''].is_ready is True

    # 이력에 장애/복구 타임스탬프가 모두 남아 있는지 검증한다.
    assert len(ev.fault_history) == 1
    rec = ev.fault_history[0]
    assert rec.fault_since_ros == 13.5
    assert rec.recovered_at_ros == 17.0
    assert rec.duration_sec == 3.5
