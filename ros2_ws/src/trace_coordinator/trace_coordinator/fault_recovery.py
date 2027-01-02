"""ROS에 의존하지 않는 미션 중 장애 판정과 복구 상태."""

from dataclasses import dataclass, field  # 장애 복구에 필요한 값을 한곳에 묶는다.

from trace_coordinator.readiness import robot_signal_issues  # 준비 판단과 같은 기준을 쓴다.


# 기능: 후보 거절 뒤 로봇 한 대의 재개가 확인될 때까지 필요한 상태를 보관한다.
# 입력: CMD_PAUSE 응답 Future(보내지 못했으면 None), 재개할 경로 토큰, 단조 시계 기준 마감 시각(초).
# 주의: 관제 잠금 안에서만 수정한다.
@dataclass
class ResumeRetry:
    pause: object | None  # 이 응답이 성공한 뒤에만 재개를 다시 보낸다.
    token: object  # 경로가 바뀌면 재시도를 버린다.
    deadline: float  # 이 시각까지 재개되지 않으면 두 로봇을 안전 정지한다.
    future: object | None = None  # 응답을 기다리는 RESUME이다. 한 번에 하나만 보낸다.


# 기능: 일시 정지 성공 응답을 받았는지 확인한다.
# 입력: CMD_PAUSE 응답 Future 또는 None.
# 출력: 성공 응답이면 True, 보내지 못했거나 무응답·거부·응답 오류이면 False.
def pause_confirmed(pause) -> bool:
    if pause is None or not pause.done():
        return False
    try:
        return bool(pause.result().success)
    except Exception:  # noqa: BLE001  응답 오류도 정지가 확인되지 않은 것으로 본다.
        return False


# 기능: 장애 감시, 안전 정지, 재개에 필요한 미션별 상태를 보관한다.
# 주의: 관제 잠금 안에서만 수정하고, 미션이 끝나면 새 객체로 바꾼다.
@dataclass
class RecoveryState:
    prev_state: str = ''  # 장애 직전 관제 상태다.
    prev_fc_stage: str = ''  # 장애 직전 흐름 단계다.
    prev_status: str = ''  # 장애 직전 화면 문구다.
    reasons: list[str] = field(default_factory=list)  # 현재 표시 중인 장애 원인이다.
    stable_since: float | None = None  # 모든 신호가 정상이 된 단조 시각(초)이다.
    stable_logged: bool = False  # 안정화 시각을 한 번만 기록한다.
    stop_confirmed: bool = False  # 두 로봇의 정지 성공 응답을 모두 받았는지다.
    stop_retried: bool = False  # 신호가 정상인 동안 STOP을 자동으로 다시 보냈는지다.
    hide_result: bool = False  # 장애 화면에서 종료해 화면에 미션 결과를 내지 않는지다.
    routes_stopped: bool = False  # STOP으로 탐색 경로가 취소돼 다시 보내야 하는지다.
    remaining_zones: dict[str, list[str]] = field(default_factory=dict)  # 로봇별 미확인 구역이다.
    pickup: tuple | None = None  # 픽업 Goal을 다시 보낼 인자다.
    pending_search: dict[str, list[str]] | None = None  # 재개 때 시작할 일반 탐색 배정이다.
    guard_target: object | None = None  # GUARD 모드를 다시 설정할 물품 좌표다.
    goal_handles: dict[str, object] = field(default_factory=dict)  # 취소할 수 있는 수락된 Goal이다.
    pause_requests: dict[str, object] = field(default_factory=dict)  # 현재 후보의 로봇별 PAUSE 응답이다.
    resume_retries: dict[str, ResumeRetry] = field(default_factory=dict)  # 로봇별 재개 재시도다.


# 기능: 두 로봇의 신호와 모니터의 중대 장애에서 현재 장애 사유를 모은다.
# 입력: 현재 단조 시각(초), 허용 경과 시간(초), 로봇별 신호(robot_signal_issues 인자 순서),
#       모니터가 CRITICAL로 알린 {robot_id: error_code}. robot_id ''는 시스템 전체다.
# 출력: 사유 목록. 빈 목록이면 정상이다.
def runtime_issues(
    now: float,
    fresh_sec: float,
    signals: dict[str, tuple],
    health_faults: dict[str, str],
) -> list[str]:
    issues = [
        f'{robot}: {reason}'
        for robot, values in signals.items()
        for reason in robot_signal_issues(now, fresh_sec, *values)
    ]
    issues.extend(
        f'{robot_id or "시스템"}: 모니터 중대 장애({error_code or "코드 없음"})'
        for robot_id, error_code in sorted(health_faults.items())
    )
    return issues


# 기능: 확인 중이던 구역부터 남은 탐색 구역을 구한다.
# 입력: 순서가 있는 구역 목록, 마지막 피드백의 현재 구역(없으면 '').
# 출력: 남은 구역 목록. 현재 구역을 알 수 없으면 전체를 다시 탐색한다.
def unverified_zones(zones: list[str], current_zone_id: str) -> list[str]:
    if current_zone_id not in zones:
        return list(zones)
    return list(zones[zones.index(current_zone_id):])


# 기능: 일시 중단 중 받은 비전 상태에 맞춰 바꿔야 할 비전 모드를 정한다.
# 입력: 오류 코드와 비전 노드가 보고한 모드가 쉬기인지 여부.
# 출력: 'infer'(추론 모드 전송), 'idle'(쉬기 전송), None(유지).
# 주의: 탐지 오류는 추론에 성공해야 풀리며 쉬기 모드에서는 추론하지 않는다.
def paused_vision_action(error_code: str, is_idle: bool) -> str | None:
    if error_code == 'ERR_DETECTOR_FAILURE':
        return 'infer' if is_idle else None
    if not error_code:
        return None if is_idle else 'idle'
    return None  # 카메라 오류 등은 탐지 오류를 가릴 수 있어 그대로 둔다.
