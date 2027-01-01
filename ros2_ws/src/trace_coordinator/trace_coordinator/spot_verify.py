"""과거 관측 기록으로 현장 재확인 대상을 고른다. ROS 없이 호출할 수 있다.

기록은 어디를 다시 볼지만 정한다. 물품이 지금 있는지는 비전의 재검출과 이용객 확인으로만 정한다.
"""

from collections.abc import Collection, Mapping, Sequence  # 입력 목록의 자료형이다.
from datetime import datetime  # 기록의 관측 시각을 읽는다.
import math  # 좌표를 검사하고 거리와 방향을 계산한다.

from trace_coordinator.detection_zone import resolve_detection_zone  # 좌표가 구역 안인지 본다.


# 기능: 저장된 물품명에서 찾을 단어를 만든다. 자유 입력인 특징은 물품명에 없으므로 쓰지 않는다.
# 입력: 신고의 색상과 종류. 출력: PatrolStore.find_observations의 words. 종류가 없으면 빈 문자열.
# 주의: 번역하지 않는다. 저장된 물품명과 신고 언어가 다르면 기록을 찾지 못한다.
def query_words(color: str, item_type: str) -> str:
    item_type = item_type.strip()
    return f'{color.strip()} {item_type}'.strip() if item_type else ''


# 기능: 재확인에 쓸 수 있는 첫 기록을 고른다. 조회 결과는 최신 순이므로 가장 최근 것이 선택된다.
# 입력: 기록 목록, 시간대가 있는 현재 시각, 유효 시간(초), 허용 구역, 구역 범위(m).
# 출력: 기록 또는 None. 오래됐거나 시각·좌표·구역이 잘못된 기록은 건너뛴다.
def select_record(
    records: Sequence[Mapping],
    now: datetime,
    max_age_sec: float,
    zones: Collection[str],
    areas: dict[str, list[list[float]]],
) -> Mapping | None:
    for row in records:
        try:
            # 시간대가 없거나 형식이 틀린 시각은 예외가 된다.
            age = (now - datetime.fromisoformat(row['last_seen_at'])).total_seconds()
            x, y, z = float(row['x']), float(row['y']), float(row['z'])
        except (KeyError, TypeError, ValueError):
            continue
        if not 0.0 <= age <= max_age_sec:  # 미래 시각도 믿지 않는다.
            continue
        if not all(map(math.isfinite, (x, y, z))):
            continue
        zone_id = row.get('zone_id')
        # 기록의 구역이 허용 구역이고 좌표도 그 구역 범위 안이어야 한다.
        if zone_id in zones and resolve_detection_zone('', (x, y), '', [zone_id], areas) == zone_id:
            return row
    return None


# 기능: 물품에 직선거리로 가장 가까운 로봇을 고른다. 거리가 같으면 먼저 적힌 로봇이다.
# 입력: 후보 로봇별 위치 (x, y)와 물품 위치 (x, y), 단위 m. 출력: 로봇 이름. 후보가 없으면 None.
# 주의: 벽을 고려한 주행 거리가 아니다.
def nearest_robot(
    positions: Mapping[str, tuple[float, float]], target: tuple[float, float],
) -> str | None:
    return min(positions, key=lambda robot: math.dist(positions[robot], target), default=None)


# 기능: 재확인 로봇이 서 있는 구역을 다른 로봇이 받지 않게 두 로봇의 배정 목록을 맞바꾼다.
# 입력: 두 로봇의 일반 탐색 배정, 재확인 로봇, 재확인 구역. 출력: 새 배정(입력은 바꾸지 않는다).
# 주의: 재확인 구역이 다른 로봇의 목록에 없으면 그대로 둔다.
def swap_for_spot_robot(
    assignments: Mapping[str, list[str]], robot: str, zone_id: str,
) -> dict[str, list[str]]:
    first, second = assignments
    other = second if robot == first else first
    if zone_id not in assignments[other]:
        return dict(assignments)
    return {robot: assignments[other], other: assignments[robot]}


# 기능: 지점에서 물품을 바라보는 방향을 구한다.
# 입력: 지점 dict(x, y, yaw)와 물품 위치. 출력: yaw(rad). 두 위치가 같으면 지점의 원래 yaw.
def facing_yaw(waypoint: Mapping[str, float], target: tuple[float, float]) -> float:
    dx, dy = target[0] - waypoint['x'], target[1] - waypoint['y']
    return math.atan2(dy, dx) if dx or dy else waypoint['yaw']
