"""구역 판정과 탐색 순서 단위테스트. 실제 지도와 임시 구역 범위를 사용한다."""

from itertools import permutations
from pathlib import Path
import sys

from PIL import Image
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from backend.contract import BRINGUP, load_zones  # noqa: E402
from backend.route import RoutePlanner, visited_zones, zone_at  # noqa: E402

ZONES = load_zones()["zones"]


@pytest.fixture(scope="module")
def planner():
    metadata = yaml.safe_load((BRINGUP / "maps/map.yaml").read_text(encoding="utf-8"))
    with Image.open(BRINGUP / "maps" / metadata["image"]) as image:
        return RoutePlanner(ZONES, image, metadata)


def test_waypoints_are_inside_their_zone():
    for zone in ZONES:
        assert {zone_at(ZONES, p["x"], p["y"]) for p in zone["search_waypoints"]} == {zone["zone_id"]}
    assert zone_at(ZONES, 9, 9) is None


# 구역 범위는 서로 겹치지 않아야 한다. 가운데 광장은 어느 구역도 아니다.
def test_zones_do_not_overlap(planner):
    for cell in planner.free:
        point = planner.point(cell)
        assert sum(zone_at([zone], point["x"], point["y"]) is not None for zone in ZONES) <= 1, point
    assert zone_at(ZONES, -1.4, 1.1) is None


def test_points_are_merged_in_visit_order():
    b, c = (-0.621, 4.513), (-2.147, -1.169)
    assert visited_zones(ZONES, [], [b, c, b]) == ["zone_b", "zone_c"]
    assert visited_zones(ZONES, ["zone_c"], [b, c]) == ["zone_c", "zone_b"]


@pytest.mark.parametrize("visited", [["zone_a"], ["zone_b", "zone_a"], ["zone_c", "zone_a", "zone_b"],
                                     ["zone_c", "zone_b"]])
def test_shortest_order_keeps_visits_first(planner, visited):
    route = planner.plan(visited)
    order = route["sequence"]
    assert order[:len(visited)] == visited and sorted(order) == sorted(planner.zones)
    # 전체 순서를 따로 만들어 비교해도 더 짧은 것이 없어야 한다.
    every = [list(o) for o in permutations(planner.zones) if list(o[:len(visited)]) == visited]
    assert route["compared"] == len(every)
    assert planner.distance(order) == min(map(planner.distance, every))


# 선은 첫 구역 입구에서 시작하고, 꺾이는 점 사이에서도 벽을 지나지 않는다.
def test_path_avoids_walls(planner):
    path = planner.plan(["zone_a", "zone_b"])["path"]
    assert planner.cell(path[0]) == planner.cell(ZONES[0]["search_waypoints"][0])
    for start, end in zip(path, path[1:]):
        (x, y), (last_x, last_y) = planner.cell(start), planner.cell(end)
        steps = max(abs(last_x - x), abs(last_y - y))
        for step in range(steps + 1):
            assert (x + (last_x - x) * step // max(steps, 1), y + (last_y - y) * step // max(steps, 1)) in planner.free


# AMR에는 A, B, C의 순서만 딕셔너리로 보낸다.
def test_order_is_a_dictionary_of_three_zones(planner):
    assert planner.zones == ["zone_a", "zone_b", "zone_c"]
    route = planner.plan(["zone_b"])
    assert route["order"] == {name: index for index, name in enumerate(route["sequence"], 1)}
    assert route["order"]["zone_b"] == 1 and sorted(route["order"].values()) == [1, 2, 3]
