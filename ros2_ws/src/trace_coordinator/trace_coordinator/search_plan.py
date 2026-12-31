"""탐색 구역의 확대 대상과 확인 상태를 계산한다. ROS 없이 호출할 수 있다."""

from collections.abc import Iterable, Sequence  # 구역 ID 목록의 자료형이다.


# 기능: 지정 구역을 뺀 확대 탐색 대상을 구한다.
# 입력: 전체 구역 순서와 이미 배정한 구역. 출력: 전체 순서를 유지한 남은 구역 목록.
# 주의: 빈 목록이면 확대할 곳이 없다. split_zones_in_order에 빈 목록을 넘기면 전체가 배정된다.
def remaining_zones(zone_order: Sequence[str], assigned: Iterable[str]) -> list[str]:
    excluded = set(assigned)  # 이미 배정한 구역은 다시 보내지 않는다.
    return [zone for zone in zone_order if zone not in excluded]


# 기능: 경로 결과 하나를 미션의 확인·미확인 구역에 반영한다.
# 입력: 현재 확인·미확인 목록, 해당 로봇의 배정 구역, 결과의 확인·미확인 구역.
# 출력: (확인 목록, 미확인 목록, 배정 구역을 모두 확인했는지).
# 주의: 배정하지 않은 구역은 확인으로 인정하지 않으며, 양쪽에 모두 적힌 구역은 미확인이다.
def apply_route_zones(
    verified: Sequence[str],
    unverified: Sequence[str],
    assigned: Sequence[str],
    reported_verified: Sequence[str],
    reported_unverified: Sequence[str],
) -> tuple[list[str], list[str], bool]:
    failed = set(reported_unverified)  # 주행 노드가 확인하지 못했다고 알린 구역이다.
    passed = [zone for zone in assigned if zone in reported_verified and zone not in failed]
    # 처음 적힌 순서를 유지하면서 중복을 없앤다.
    new_verified = [zone for zone in dict.fromkeys([*verified, *passed]) if zone not in failed]
    new_unverified = [
        zone for zone in dict.fromkeys([*unverified, *reported_unverified])
        if zone not in new_verified
    ]
    return new_verified, new_unverified, len(passed) == len(assigned)
