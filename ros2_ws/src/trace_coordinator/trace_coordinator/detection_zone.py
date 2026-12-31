"""지도 좌표로 탐지 구역을 판정한다. ROS 메시지 없이 호출할 수 있다."""

from collections.abc import Collection  # 등록 구역 ID를 조회할 수 있는 자료형이다.
from pathlib import Path  # 패키지에 함께 설치한 임시 범위 파일을 찾는다.

import yaml  # 사각형 목록을 읽는다.


# 기능: UI에서 가져온 임시 구역 범위를 읽는다.
# 출력: 구역별 [왼쪽, 아래, 오른쪽, 위] 사각형 목록(m).
def load_detection_areas() -> dict[str, list[list[float]]]:
    path = Path(__file__).with_name('zone_areas.yaml')  # 설치한 모듈과 같은 위치다.
    with path.open(encoding='utf-8') as stream:
        return yaml.safe_load(stream)['areas']


# 기능: 등록된 탐지 구역, 지도 좌표, 발견 로봇의 탐색 구역 순으로 판정한다.
# 입력: 구역 ID, 지도 좌표(m) 또는 None, 피드백 구역, 등록 구역과 임시 범위.
# 출력: 등록된 구역 ID 또는 빈 문자열. 좌표 판정은 UI와 같은 반개구간을 쓴다.
def resolve_detection_zone(
    reported_zone: str,
    map_xy: tuple[float, float] | None,
    search_zone: str,
    valid_zones: Collection[str],
    areas: dict[str, list[list[float]]],
) -> str:
    if reported_zone in valid_zones:
        return reported_zone  # 등록된 탐지 구역을 우선한다.
    if map_xy is not None:
        x, y = map_xy  # 브라우저와 같은 경계 규칙으로 공유 모서리를 처리한다.
        for zone_id, rectangles in areas.items():
            if zone_id in valid_zones and any(
                left <= x < right and bottom <= y < top
                for left, bottom, right, top in rectangles
            ):
                return zone_id  # 안전 도착점이 등록된 구역만 쓴다.
    return search_zone if search_zone in valid_zones else ''  # 유효한 피드백만 쓴다.
