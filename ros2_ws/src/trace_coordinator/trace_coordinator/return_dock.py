"""ROS에 의존하지 않는 도크 앞 복귀의 상태와 판정."""

from dataclasses import dataclass  # 진행 중인 복귀 한 건의 상태를 묶는다.

# 도크 앞 위치로 보낼 때 쓰는 구역 ID다. 파트 1 통합 시험(T7)과 같은 값이다.
DOCK_ZONE_ID = 'dock_approach'
# 로봇 한 대의 최대 시도 횟수다. 처음 1회와 재시도 1회다.
MAX_ATTEMPTS = 2
# 한 번의 복귀 시도 제한 시간(초)이다. 실물 T7 성공 기록(두 대 동시, 약 15~41초)의 두 배 남짓이다.
# 근거: experiments/p1_08_part1_integration/*/results.csv. 한 대씩의 최장 시간을 따로 잰 값은 아니다.
DEFAULT_RETURN_TIMEOUT_SEC = 90.0


# 기능: 진행 중인 복귀를 기록한다. 로봇은 robots의 앞에서부터 한 대씩 보낸다.
@dataclass
class ReturnJob:
    mission_id: str  # 복귀를 시작하게 한 미션이다. 미션이 끝난 뒤에도 취소 확인에 쓴다.
    robots: list[str]  # 아직 도착하지 않은 로봇이며 첫 항목이 현재 순서다.
    attempts: int = 0  # 현재 로봇에 Goal을 보낸 횟수다.
    token: object | None = None  # 현재 Goal의 식별자다. 정지 확인 중에는 None이다.
    awaiting_accept: bool = False  # Goal 수락 응답을 기다리는지 나타낸다.
    deadline: float = 0.0  # 현재 시도의 단조 시계 기준 마감 시각이다.


# 기능: 로봇을 움직이면 안 되는 위치·모니터 사유를 찾는다.
# 입력: 관제의 단조 시각(초), 허용 경과 시간(초), 로봇별 위치 수신 시각과 추정 상태, 모니터 상태.
# 출력: 사유 목록. 빈 목록이면 두 로봇 모두 정상이다.
# 주의: 주행하지 않는 로봇도 장애물이자 정지 대상이므로 두 대를 모두 본다. 비전 상태는 보지 않는다.
def return_signal_issues(
    now: float,
    fresh_sec: float,
    pose_times: dict[str, float | None],
    localized: dict[str, bool],
    use_monitor: bool,
    monitor_ready: bool,
) -> list[str]:
    issues = []  # 로봇마다 위치 관련 사유를 최대 한 건 기록한다.
    for robot, pose_time in pose_times.items():
        if pose_time is None:
            issues.append(f'{robot}: 위치 신호 미수신')
        elif now - pose_time > fresh_sec:
            issues.append(f'{robot}: 위치 신호 시간 초과')
        elif not localized[robot]:
            issues.append(f'{robot}: 위치 추정 미완료')
    if use_monitor and not monitor_ready:
        issues.append('시스템 모니터 준비 미확인')
    return issues
