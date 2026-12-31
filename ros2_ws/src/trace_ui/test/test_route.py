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

ZONES = load_zones(provisional=True)["zones"]


@pytest.fixture(scope="module")
def planner():
    metadata = yaml.safe_load((BRINGUP / "maps/map.yaml").read_text(encoding="utf-8"))
    with Image.open(BRINGUP / "maps" / metadata["image"]) as image:
        return RoutePlanner(ZONES, image, metadata)


def test_waypoints_are_inside_their_zone():
    for zone in ZONES:
        assert {zone_at(ZONES, p["x"], p["y"]) for p in zone["search_waypoints"]} == {zone["zone_id"]}
    assert zone_at(ZONES, 9, 9) is None


# 로봇이 갈 수 있는 모든 칸은 정확히 한 구역에 속해야 한다.
def test_open_cells_belong_to_one_zone(planner):
    for cell in planner.free:
        point = planner.point(cell)
        assert sum(zone_at([zone], point["x"], point["y"]) is not None for zone in ZONES) == 1, point


def test_points_are_merged_in_visit_order():
    b, c = (-0.621, 4.513), (-2.147, -1.169)
    assert visited_zones(ZONES, [], [b, c, b]) == ["zone_b", "zone_c"]
    assert visited_zones(ZONES, ["zone_c"], [b, c]) == ["zone_c", "zone_b"]


@pytest.mark.parametrize("visited", [["zone_a"], ["zone_b", "zone_a"], ["zone_c", "zone_a", "zone_b"],
                                     ["zone_d", "zone_c", "zone_b", "zone_a"]])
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


# 임시 구역은 실제 ROS 모드에 넣지 않는다.
def test_provisional_zone_is_mock_only():
    assert "zone_d" not in {zone["zone_id"] for zone in load_zones()["zones"]}
