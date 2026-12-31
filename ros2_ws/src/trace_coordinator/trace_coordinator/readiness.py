"""ROS에 의존하지 않는 로봇별 준비 신호 판정."""

# 기능: 위치와 비전의 최신 수신 시각과 상태 값으로 준비를 막는 사유를 찾는다.
# 입력: 관제의 단조 시각(초), 허용 경과 시간(초), 로봇별 최신 신호. 미수신 시각은 None.
# 출력: 화면에 표시할 사유 목록. 빈 목록이면 두 신호가 모두 정상이다.
def robot_signal_issues(
    now: float,
    fresh_sec: float,
    pose_time: float | None,
    is_localized: bool,
    perception_time: float | None,
    error_code: str,
) -> list[str]:
    issues = []  # 위치와 비전에서 각각 현재 원인을 최대 한 건씩 기록한다.
    if pose_time is None:
        issues.append('위치 신호 미수신')
    elif now - pose_time > fresh_sec:
        issues.append('위치 신호 시간 초과')
    elif not is_localized:
        issues.append('위치 추정 미완료(is_localized=false)')

    if perception_time is None:
        issues.append('비전 상태 미수신')
    elif now - perception_time > fresh_sec:
        issues.append('비전 상태 시간 초과')
    elif error_code != '':
        issues.append(f'비전 오류({error_code})')
    return issues
