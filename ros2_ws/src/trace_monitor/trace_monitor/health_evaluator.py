"""TRACE 로봇·비전 건전성 판정 및 장애/복구 이력 관리 모듈이다.

ROS 2 통신 계층과 분리된 순수 Python 판정기(HealthEvaluator)를 제공해
단위 테스트(UT-09 등)와 실제 노드(health_monitor_node)가 동일한 기준을 쓰도록 한다.
"""

from __future__ import annotations

from dataclasses import dataclass  # 상태와 설정을 구조화해 다룬다.
import math  # 공분산 NaN/Inf 검사를 수행한다.

# SystemHealth.msg 상수와 1:1로 일치하는 심각도 등급이다.
SEVERITY_OK = 0
SEVERITY_WARN = 1
SEVERITY_CRITICAL = 2
SEVERITY_UNKNOWN = 3

# SystemHealth.msg 및 04_detailed_design.md에 정의된 모듈/오류 코드 상수다.
MODULE_NONE = ''
MODULE_COMM = 'comm'
MODULE_LOCALIZATION = 'localization'
MODULE_CAMERA = 'camera'
MODULE_AI = 'ai'

ERR_NONE = ''
ERR_COMM_LOST = 'ERR_COMM_LOST'
ERR_LOCALIZATION_LOST = 'ERR_LOCALIZATION_LOST'
ERR_CAMERA_LOST = 'ERR_CAMERA_LOST'
ERR_DETECTOR_FAILURE = 'ERR_DETECTOR_FAILURE'

# 심각도 우선순위(숫자가 클수록 심각)다.
_SEVERITY_PRIORITY = {
    SEVERITY_OK: 0,
    SEVERITY_UNKNOWN: 1,
    SEVERITY_WARN: 2,
    SEVERITY_CRITICAL: 3,
}

# 동일 심각도 내 모듈 우선순위다(통신 > 위치 > 카메라 > AI).
_MODULE_PRIORITY = {
    MODULE_COMM: 4,
    MODULE_LOCALIZATION: 3,
    MODULE_CAMERA: 2,
    MODULE_AI: 1,
    MODULE_NONE: 0,
}


# 기능: 건전성 판정에 사용하는 임계값과 타임아웃 설정을 보관한다.
# 입력: 타임아웃·공분산·복구 안정화 시간 파라미터. 출력: HealthConfig 인스턴스.
# 주의: recovery_stabilization_sec은 장애 복귀 시 오실레이션을 막기 위한 최소 정상 유지 시간이다.
@dataclass(frozen=True)
class HealthConfig:
    """건전성 평가기 임계값 설정이다."""

    robot_namespaces: tuple[str, ...] = ('robot1', 'robot2')
    heartbeat_timeout_sec: float = 3.0
    camera_timeout_sec: float = 3.0
    infer_timeout_sec: float = 5.0
    max_amcl_cov: float = 0.5
    warn_amcl_cov: float = 0.3
    stale_data_warn_sec: float = 1.5
    recovery_stabilization_sec: float = 2.0
    clock_skew_tolerance_sec: float = 0.5


# 기능: 로봇별 또는 시스템 전체의 건전성 평가 결과 1건을 표현한다.
# 입력: 각 필드 값. 출력: SystemHealth.msg로 변환 가능한 HealthSnapshot 인스턴스.
@dataclass(frozen=True)
class HealthSnapshot:
    """SystemHealth.msg 1건에 대응하는 건전성 평가 스냅샷이다."""

    robot_id: str
    is_ready: bool
    severity: int
    fault_module: str
    error_code: str
    fault_since_sec: float | None
    last_seen_sec: float
    recoverable: bool
    message: str
    changed: bool = False
    recovered: bool = False
    recovered_at_sec: float | None = None


# 기능: 발생한 장애와 복구 완료 시각을 감사·분석용으로 기록한다.
# 입력: 로봇 ID, 모듈, 오류 코드, 심각도, 발생/복구 시각. 출력: FaultEventRecord 인스턴스.
@dataclass
class FaultEventRecord:
    """장애 발생 및 복구 타임스탬프 이력 레코드이다."""

    robot_id: str
    severity: int
    fault_module: str
    error_code: str
    fault_since_mono: float
    fault_since_ros: float
    recovered_at_mono: float | None = None
    recovered_at_ros: float | None = None

    # 기능: 장애가 복구될 때까지 걸린 시간(초)을 계산한다.
    # 입력: 없음. 출력: 복구 완료 시 경과 시간(초), 미복구 시 None.
    @property
    def duration_sec(self) -> float | None:
        if self.recovered_at_mono is None:
            return None
        return max(0.0, self.recovered_at_mono - self.fault_since_mono)


# 기능: 로봇 1대의 최신 수신 데이터와 상태 전이 추적 정보를 보관한다.
# 입력: 없음. 출력: _RobotState 인스턴스.
@dataclass
class _RobotState:
    """로봇 1대의 수신 이력과 장애/복구 추적 상태다."""

    # RobotPose 최신 수신 정보
    last_pose_recv_mono: float | None = None
    last_pose_stamp_ros: float | None = None
    is_localized: bool = False
    position_covariance: float = 0.0

    # PerceptionStatus 최신 수신 정보
    last_perc_recv_mono: float | None = None
    last_perc_stamp_ros: float | None = None
    last_frame_stamp_ros: float | None = None
    last_infer_stamp_ros: float | None = None
    perc_error_code: str = ''

    # 현재 확정된 건전성 상태(중복 억제 및 복구 안정화용)
    severity: int = SEVERITY_UNKNOWN
    fault_module: str = MODULE_NONE
    error_code: str = ERR_NONE
    message: str = '초기 위치 및 비전 상태 수신 대기 중'
    recoverable: bool = True
    fault_since_mono: float | None = None
    fault_since_ros: float | None = None
    healthy_since_mono: float | None = None
    last_recovery_mono: float | None = None
    last_recovery_ros: float | None = None
    active_record: FaultEventRecord | None = None


# 기능: 후보 장애 목록 중 가장 심각하고 우선순위가 높은 1건을 고른다.
# 입력: (severity, fault_module, error_code, recoverable, message) 튜플 목록.
# 출력: 최우선 장애 튜플 1건.
def _pick_worst_fault(
    candidates: list[tuple[int, str, str, bool, str]],
) -> tuple[int, str, str, bool, str]:
    if not candidates:
        return (SEVERITY_OK, MODULE_NONE, ERR_NONE, True, '')
    return max(
        candidates,
        key=lambda item: (_SEVERITY_PRIORITY.get(item[0], 0), _MODULE_PRIORITY.get(item[1], 0)),
    )


# 기능: 로봇별 위치·비전 상태의 타임아웃, 신선도, 공분산, 복구 안정화를 통합 평가한다.
# 입력: HealthConfig 설정 객체.
# 출력: evaluate() 호출 시 로봇별 및 시스템 전체 HealthSnapshot 목록과 장애 이력.
# 주의: 제어 명령(주행·정지 등)을 전혀 생성하지 않는 순수 관측·판정기다.
class HealthEvaluator:
    """로봇별·전체 시스템 건전성 판정 및 중복 억제·복구 안정화 관리기다."""

    # 기능: 설정을 검증하고 로봇별 내부 상태를 초기화한다.
    # 입력: config(HealthConfig, 생략 시 기본값 사용). 출력: 없음.
    def __init__(self, config: HealthConfig | None = None) -> None:
        self.config = config or HealthConfig()
        self._robots: dict[str, _RobotState] = {
            robot_id: _RobotState() for robot_id in self.config.robot_namespaces
        }
        self._system_state: tuple[int, str, str, bool, bool] | None = None
        self._system_fault_since_ros: float | None = None
        self._fault_history: list[FaultEventRecord] = []

    # 기능: 기록된 장애 및 복구 타임스탬프 이력 사본을 돌려준다.
    # 입력: 없음. 출력: FaultEventRecord 리스트.
    @property
    def fault_history(self) -> list[FaultEventRecord]:
        return list(self._fault_history)

    # 기능: 특정 로봇의 최신 RobotPose 수신 정보를 갱신한다.
    # 입력: robot_id, recv_mono(단조 시계 초), stamp_ros(메시지 헤더 ROS 시각 초),
    #       is_localized(AMCL 수렴 여부), position_covariance(위치 공분산).
    # 출력: 없음.
    def update_robot_pose(
        self,
        robot_id: str,
        recv_mono: float,
        stamp_ros: float | None,
        is_localized: bool,
        position_covariance: float,
    ) -> None:
        state = self._robots.get(robot_id)
        if state is None:
            return
        state.last_pose_recv_mono = float(recv_mono)
        state.last_pose_stamp_ros = float(stamp_ros) if stamp_ros and stamp_ros > 0.0 else None
        state.is_localized = bool(is_localized)
        state.position_covariance = float(position_covariance)

    # 기능: 특정 로봇의 최신 PerceptionStatus(1Hz) 수신 정보를 갱신한다.
    # 입력: robot_id, recv_mono(단조 시계 초), header_stamp_ros, last_frame_stamp_ros,
    #       last_infer_stamp_ros, error_code(비전 오류 코드).
    # 출력: 없음.
    def update_perception_status(
        self,
        robot_id: str,
        recv_mono: float,
        header_stamp_ros: float | None,
        last_frame_stamp_ros: float | None,
        last_infer_stamp_ros: float | None,
        error_code: str,
    ) -> None:
        state = self._robots.get(robot_id)
        if state is None:
            return
        state.last_perc_recv_mono = float(recv_mono)
        state.last_perc_stamp_ros = (
            float(header_stamp_ros) if header_stamp_ros and header_stamp_ros > 0.0 else None
        )
        state.last_frame_stamp_ros = (
            float(last_frame_stamp_ros)
            if last_frame_stamp_ros and last_frame_stamp_ros > 0.0
            else None
        )
        state.last_infer_stamp_ros = (
            float(last_infer_stamp_ros)
            if last_infer_stamp_ros and last_infer_stamp_ros > 0.0
            else None
        )
        state.perc_error_code = (error_code or '').strip()

    # 기능: 로봇 1대의 현재 원시 장애 후보를 계산한다(안정화·중복 억제 전 단계).
    # 입력: robot_id, state(_RobotState), now_mono, now_ros.
    # 출력: ((severity, fault_module, error_code, recoverable, message), last_seen_sec).
    def _evaluate_raw_robot(
        self,
        robot_id: str,
        state: _RobotState,
        now_mono: float,
        now_ros: float,
    ) -> tuple[tuple[int, str, str, bool, str], float]:
        cfg = self.config
        faults: list[tuple[int, str, str, bool, str]] = []

        # 마지막 신호 수신 경과 시간(초)을 계산한다.
        seen_ages: list[float] = []
        if state.last_pose_recv_mono is not None:
            seen_ages.append(max(0.0, now_mono - state.last_pose_recv_mono))
        if state.last_perc_recv_mono is not None:
            seen_ages.append(max(0.0, now_mono - state.last_perc_recv_mono))
        last_seen_sec = max(seen_ages) if seen_ages else -1.0

        # 필수 토픽 중 하나라도 한 번도 수신되지 않았으면 초기 UNKNOWN 상태를 유지한다.
        if state.last_pose_recv_mono is None or state.last_perc_recv_mono is None:
            missing = []
            if state.last_pose_recv_mono is None:
                missing.append('위치(RobotPose)')
            if state.last_perc_recv_mono is None:
                missing.append('비전(PerceptionStatus)')
            return (
                (
                    SEVERITY_UNKNOWN,
                    MODULE_NONE,
                    ERR_NONE,
                    True,
                    f'{robot_id} 초기 신호 대기 중: {", ".join(missing)}',
                ),
                last_seen_sec,
            )

        # 1) RobotPose 하트비트 및 타임스탬프 신선도 검사
        pose_recv_age = max(0.0, now_mono - state.last_pose_recv_mono)
        pose_stamp_age = (
            max(0.0, now_ros - state.last_pose_stamp_ros - cfg.clock_skew_tolerance_sec)
            if state.last_pose_stamp_ros is not None
            else 0.0
        )
        pose_age = max(pose_recv_age, pose_stamp_age)
        if pose_age > cfg.heartbeat_timeout_sec:
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_COMM,
                ERR_COMM_LOST,
                True,
                f'{robot_id} 위치 신호 타임아웃 ({pose_age:.1f}s > {cfg.heartbeat_timeout_sec:.1f}s)',
            ))
        elif pose_age > cfg.stale_data_warn_sec:
            faults.append((
                SEVERITY_WARN,
                MODULE_COMM,
                ERR_COMM_LOST,
                True,
                f'{robot_id} 위치 신호 지연 경고 ({pose_age:.1f}s)',
            ))

        # 2) AMCL 위치 추정 수렴 및 공분산 검사
        cov = state.position_covariance
        if not math.isfinite(cov) or cov < 0.0:
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_LOCALIZATION,
                ERR_LOCALIZATION_LOST,
                True,
                f'{robot_id} 위치 공분산 값이 비정상입니다({cov}).',
            ))
        elif not state.is_localized:
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_LOCALIZATION,
                ERR_LOCALIZATION_LOST,
                True,
                f'{robot_id} AMCL 위치 추정이 수렴되지 않았습니다.',
            ))
        elif cov > cfg.max_amcl_cov:
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_LOCALIZATION,
                ERR_LOCALIZATION_LOST,
                True,
                f'{robot_id} AMCL 공분산 임계 초과 ({cov:.3f} > {cfg.max_amcl_cov:.3f})',
            ))
        elif cov > cfg.warn_amcl_cov:
            faults.append((
                SEVERITY_WARN,
                MODULE_LOCALIZATION,
                ERR_LOCALIZATION_LOST,
                True,
                f'{robot_id} AMCL 공분산 상승 경고 ({cov:.3f} > {cfg.warn_amcl_cov:.3f})',
            ))

        # 3) PerceptionStatus 수신 타임아웃, 오류 코드, 카메라/AI 타임스탬프 신선도 검사
        perc_recv_age = max(0.0, now_mono - state.last_perc_recv_mono)
        perc_stamp_age = (
            max(0.0, now_ros - state.last_perc_stamp_ros - cfg.clock_skew_tolerance_sec)
            if state.last_perc_stamp_ros is not None
            else 0.0
        )
        perc_age = max(perc_recv_age, perc_stamp_age)

        if state.perc_error_code:
            is_cam_err = 'CAMERA' in state.perc_error_code.upper()
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_CAMERA if is_cam_err else MODULE_AI,
                state.perc_error_code,
                True,
                f'{robot_id} 비전 모듈 오류 보고: {state.perc_error_code}',
            ))

        if perc_age > cfg.camera_timeout_sec:
            faults.append((
                SEVERITY_CRITICAL,
                MODULE_AI,
                ERR_DETECTOR_FAILURE,
                True,
                f'{robot_id} 비전 상태 수신 타임아웃 ({perc_age:.1f}s > {cfg.camera_timeout_sec:.1f}s)',
            ))

        if state.last_frame_stamp_ros is not None:
            frame_age = max(0.0, now_ros - state.last_frame_stamp_ros - cfg.clock_skew_tolerance_sec)
            if frame_age > cfg.camera_timeout_sec:
                faults.append((
                    SEVERITY_CRITICAL,
                    MODULE_CAMERA,
                    ERR_CAMERA_LOST,
                    True,
                    f'{robot_id} 카메라 프레임 갱신 중단 ({frame_age:.1f}s > {cfg.camera_timeout_sec:.1f}s)',
                ))
            elif frame_age > cfg.stale_data_warn_sec:
                faults.append((
                    SEVERITY_WARN,
                    MODULE_CAMERA,
                    ERR_CAMERA_LOST,
                    True,
                    f'{robot_id} 카메라 프레임 지연 경고 ({frame_age:.1f}s)',
                ))

        if state.last_infer_stamp_ros is not None:
            infer_age = max(0.0, now_ros - state.last_infer_stamp_ros - cfg.clock_skew_tolerance_sec)
            if infer_age > cfg.infer_timeout_sec:
                faults.append((
                    SEVERITY_CRITICAL,
                    MODULE_AI,
                    ERR_DETECTOR_FAILURE,
                    True,
                    f'{robot_id} AI 추론 응답 지연 초과 ({infer_age:.1f}s > {cfg.infer_timeout_sec:.1f}s)',
                ))

        return _pick_worst_fault(faults), last_seen_sec

    # 기능: 로봇 1대의 상태 전이(중복 억제, 장애/복구 타임스탬프, 복구 안정화)를 적용한다.
    # 입력: robot_id, now_mono(단조 시계 초), now_ros(ROS 시각 초).
    # 출력: HealthSnapshot 인스턴스.
    def _evaluate_robot(self, robot_id: str, now_mono: float, now_ros: float) -> HealthSnapshot:
        state = self._robots[robot_id]
        raw, last_seen_sec = self._evaluate_raw_robot(robot_id, state, now_mono, now_ros)
        raw_sev, raw_mod, raw_err, raw_rec, raw_msg = raw

        prev_sig = (state.severity, state.fault_module, state.error_code)
        changed = False
        recovered = False
        recovered_at_ros: float | None = None

        if raw_sev == SEVERITY_UNKNOWN:
            state.severity = SEVERITY_UNKNOWN
            state.fault_module = MODULE_NONE
            state.error_code = ERR_NONE
            state.recoverable = True
            state.message = raw_msg
            state.healthy_since_mono = None
            changed = prev_sig != (SEVERITY_UNKNOWN, MODULE_NONE, ERR_NONE)

        elif raw_sev == SEVERITY_OK:
            # 이전 상태가 장애(WARN/CRITICAL)였다면 복구 안정화 시간 동안 정상 유지를 확인한다.
            if state.severity in (SEVERITY_WARN, SEVERITY_CRITICAL):
                if state.healthy_since_mono is None:
                    state.healthy_since_mono = now_mono
                elapsed_healthy = now_mono - state.healthy_since_mono
                if elapsed_healthy >= self.config.recovery_stabilization_sec:
                    # 안정화 완료: 정상 상태로 복귀하고 복구 타임스탬프를 기록한다.
                    if state.active_record is not None:
                        state.active_record.recovered_at_mono = now_mono
                        state.active_record.recovered_at_ros = now_ros
                        state.active_record = None
                    state.last_recovery_mono = now_mono
                    state.last_recovery_ros = now_ros
                    recovered_at_ros = now_ros
                    recovered = True
                    changed = True

                    state.severity = SEVERITY_OK
                    state.fault_module = MODULE_NONE
                    state.error_code = ERR_NONE
                    state.fault_since_mono = None
                    state.fault_since_ros = None
                    state.healthy_since_mono = None
                    state.recoverable = True
                    state.message = f'{robot_id} 정상 복구 완료'
                else:
                    # 아직 안정화 대기 중이므로 기존 장애 상태를 유지한다.
                    remaining = max(0.0, self.config.recovery_stabilization_sec - elapsed_healthy)
                    state.message = f'{robot_id} 정상 신호 복구 안정화 확인 중 ({remaining:.1f}s 남음)'
            else:
                # UNKNOWN -> OK는 기동 직후 즉시 READY로 전환한다.
                state.severity = SEVERITY_OK
                state.fault_module = MODULE_NONE
                state.error_code = ERR_NONE
                state.fault_since_mono = None
                state.fault_since_ros = None
                state.healthy_since_mono = None
                state.recoverable = True
                state.message = f'{robot_id} 정상 동작 중'
                changed = prev_sig != (SEVERITY_OK, MODULE_NONE, ERR_NONE)

        else:
            # WARN 또는 CRITICAL 장애 상태: 복구 안정화 타이머를 초기화한다.
            state.healthy_since_mono = None
            new_sig = (raw_sev, raw_mod, raw_err)
            if new_sig != prev_sig:
                # 새 장애가 시작되었거나 심각도/원인이 바뀐 경우에만 변경 이벤트를 발생시킨다.
                changed = True
                if state.severity not in (SEVERITY_WARN, SEVERITY_CRITICAL) or state.fault_since_mono is None:
                    state.fault_since_mono = now_mono
                    state.fault_since_ros = now_ros
                elif (raw_mod, raw_err) != (state.fault_module, state.error_code):
                    # 다른 원인 장애로 전환되면 새 이력을 열기 위해 기존 이력을 닫고 갱신한다.
                    if state.active_record is not None:
                        state.active_record.recovered_at_mono = now_mono
                        state.active_record.recovered_at_ros = now_ros
                    state.fault_since_mono = now_mono
                    state.fault_since_ros = now_ros

                if state.active_record is None or (raw_mod, raw_err) != (
                    state.active_record.fault_module,
                    state.active_record.error_code,
                ):
                    record = FaultEventRecord(
                        robot_id=robot_id,
                        severity=raw_sev,
                        fault_module=raw_mod,
                        error_code=raw_err,
                        fault_since_mono=state.fault_since_mono,
                        fault_since_ros=state.fault_since_ros,
                    )
                    state.active_record = record
                    self._fault_history.append(record)
                else:
                    # 동일 원인에서 심각도만 바뀐 경우 최신 심각도로 갱신한다.
                    state.active_record.severity = raw_sev

            state.severity = raw_sev
            state.fault_module = raw_mod
            state.error_code = raw_err
            state.recoverable = raw_rec
            state.message = raw_msg

        is_ready = state.severity == SEVERITY_OK
        return HealthSnapshot(
            robot_id=robot_id,
            is_ready=is_ready,
            severity=state.severity,
            fault_module=state.fault_module,
            error_code=state.error_code,
            fault_since_sec=state.fault_since_ros,
            last_seen_sec=last_seen_sec,
            recoverable=state.recoverable,
            message=state.message,
            changed=changed,
            recovered=recovered,
            recovered_at_sec=recovered_at_ros,
        )

    # 기능: 등록된 모든 로봇과 시스템 전체(robot_id="") 건전성 스냅샷을 계산한다.
    # 입력: now_mono(단조 시계 초), now_ros(ROS 시각 초, 생략 시 now_mono 사용).
    # 출력: [시스템 전체 스냅샷, 로봇1 스냅샷, 로봇2 스냅샷, ...] 리스트.
    def evaluate_health(
        self,
        now_mono: float,
        now_ros: float | None = None,
    ) -> list[HealthSnapshot]:
        ros_sec = float(now_mono if now_ros is None else now_ros)
        robot_snapshots = [
            self._evaluate_robot(robot_id, float(now_mono), ros_sec)
            for robot_id in self.config.robot_namespaces
        ]

        # 시스템 전체(robot_id="") 상태는 모든 로봇 중 가장 심각한 상태를 대표로 반영한다.
        all_ok = all(snap.severity == SEVERITY_OK for snap in robot_snapshots)
        criticals = [s for s in robot_snapshots if s.severity == SEVERITY_CRITICAL]
        warns = [s for s in robot_snapshots if s.severity == SEVERITY_WARN]
        unknowns = [s for s in robot_snapshots if s.severity == SEVERITY_UNKNOWN]

        if criticals:
            worst = max(criticals, key=lambda s: _MODULE_PRIORITY.get(s.fault_module, 0))
            sys_sev = SEVERITY_CRITICAL
            sys_mod = worst.fault_module
            sys_err = worst.error_code
            sys_rec = all(s.recoverable for s in criticals)
            sys_msg = worst.message
            earliest_fault = min(
                (s.fault_since_sec for s in criticals if s.fault_since_sec is not None),
                default=ros_sec,
            )
            self._system_fault_since_ros = earliest_fault
        elif warns:
            worst = max(warns, key=lambda s: _MODULE_PRIORITY.get(s.fault_module, 0))
            sys_sev = SEVERITY_WARN
            sys_mod = worst.fault_module
            sys_err = worst.error_code
            sys_rec = all(s.recoverable for s in warns)
            sys_msg = worst.message
            earliest_fault = min(
                (s.fault_since_sec for s in warns if s.fault_since_sec is not None),
                default=ros_sec,
            )
            self._system_fault_since_ros = earliest_fault
        elif unknowns:
            sys_sev = SEVERITY_UNKNOWN
            sys_mod = MODULE_NONE
            sys_err = ERR_NONE
            sys_rec = True
            sys_msg = f'초기 신호 대기 중 ({", ".join(s.robot_id for s in unknowns)})'
            self._system_fault_since_ros = None
        else:
            sys_sev = SEVERITY_OK
            sys_mod = MODULE_NONE
            sys_err = ERR_NONE
            sys_rec = True
            sys_msg = '시스템 정상 동작 중'
            self._system_fault_since_ros = None

        new_sys_sig = (sys_sev, sys_mod, sys_err, all_ok, sys_rec)
        sys_changed = self._system_state != new_sys_sig
        sys_recovered = (
            self._system_state is not None
            and self._system_state[0] in (SEVERITY_WARN, SEVERITY_CRITICAL)
            and sys_sev == SEVERITY_OK
        )
        self._system_state = new_sys_sig

        system_snapshot = HealthSnapshot(
            robot_id='',
            is_ready=all_ok,
            severity=sys_sev,
            fault_module=sys_mod,
            error_code=sys_err,
            fault_since_sec=self._system_fault_since_ros,
            last_seen_sec=-1.0,  # SystemHealth.msg 규약: 전체 상태는 -1.0 고정
            recoverable=sys_rec,
            message=sys_msg,
            changed=sys_changed,
            recovered=sys_recovered,
            recovered_at_sec=ros_sec if sys_recovered else None,
        )
        return [system_snapshot, *robot_snapshots]
