"""고객이 방문한 구역으로 탐색 순서를 정한다. 실제 주행 경로는 AMR의 Nav2가 만든다."""

from heapq import heappop, heappush
from itertools import permutations
from math import hypot, inf

# 벽에서 이만큼 떨어진 칸만 지난다고 보고 거리를 잰다(m).
# TurtleBot 4 반지름 약 0.18 m를 넘기도록 정한 임시값이며 Nav2 설정과 다르다.
CLEARANCE = 0.2
# 흰색(254)인 칸만 빈 곳으로 본다. 회색(205)은 측정하지 않은 곳이다.
FREE = 250


# 좌표가 들어 있는 구역 ID를 찾는다. 없으면 None이다.
def zone_at(zones, x, y):
    for zone in zones:
        for left, bottom, right, top in zone["area"]:
            if left <= x < right and bottom <= y < top:
                return zone["zone_id"]
    return None


# 고른 구역과 좌표를 처음 나온 순서대로 한 번씩만 남긴다.
def visited_zones(zones, selected, points):
    return list(dict.fromkeys([*selected, *(zone_at(zones, x, y) for x, y in points)]))


# 지도에서 구역 사이 거리를 미리 재고 가능한 순서를 모두 비교한다.
class RoutePlanner:
    def __init__(self, zones, image, metadata):
        self.width, self.height = image.size
        self.resolution = metadata["resolution"]
        self.origin = metadata["origin"]
        if self.origin[2]:
            raise ValueError("회전된 지도는 지원하지 않습니다.")
        self.free = self.open_cells(image.convert("L").tobytes())
        self.zones = [zone["zone_id"] for zone in zones]
        first = {zone["zone_id"]: self.cell(zone["search_waypoints"][0]) for zone in zones}
        last = {zone["zone_id"]: self.cell(zone["search_waypoints"][-1]) for zone in zones}
        # legs[a, b]는 a의 마지막 지점에서 b의 입구까지, legs[a, a]는 a 안에서 움직인 (거리, 칸 목록)이다.
        self.legs = {}
        for name in self.zones:
            self.legs[name, name] = self.search(first[name], {name: last[name]})[name]
            others = {other: first[other] for other in self.zones if other != name}
            for other, leg in self.search(last[name], others).items():
                self.legs[name, other] = leg

    # map 좌표를 (열, 행)으로 바꾼다. 행은 이미지 위쪽부터 센다.
    def cell(self, point):
        return (int((point["x"] - self.origin[0]) / self.resolution),
                self.height - 1 - int((point["y"] - self.origin[1]) / self.resolution))

    # 칸의 가운데를 map 좌표로 바꾼다.
    def point(self, cell):
        return {"x": round(self.origin[0] + (cell[0] + 0.5) * self.resolution, 3),
                "y": round(self.origin[1] + (self.height - cell[1] - 0.5) * self.resolution, 3)}

    # 벽과 CLEARANCE 이상 떨어진 칸만 남긴다.
    def open_cells(self, pixels):
        reach = round(CLEARANCE / self.resolution)
        near = [(dx, dy) for dx in range(-reach, reach + 1) for dy in range(-reach, reach + 1)
                if hypot(dx, dy) <= reach]
        blocked = {(index % self.width + dx, index // self.width + dy)
                   for index, value in enumerate(pixels) if value < FREE for dx, dy in near}
        return {(x, y) for x in range(self.width) for y in range(self.height)} - blocked

    # 한 칸에서 여러 목적지까지 벽을 피한 최단 거리와 지나는 칸을 구한다(다익스트라).
    def search(self, start, targets):
        costs, previous, queue = {start: 0.0}, {}, [(0.0, start)]
        waiting = set(targets.values())
        while queue and waiting:
            cost, here = heappop(queue)
            if cost > costs[here]:
                continue
            waiting.discard(here)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    there = (here[0] + dx, here[1] + dy)
                    if there not in self.free:
                        continue
                    new = cost + hypot(dx, dy)
                    if new < costs.get(there, inf):
                        costs[there], previous[there] = new, here
                        heappush(queue, (new, there))
        if waiting:
            raise ValueError("지도에서 구역 사이를 잇는 길을 찾지 못했습니다. zones.yaml과 지도를 확인해 주세요.")
        result = {}
        for name, target in targets.items():
            cells = [target]
            while cells[-1] != start:
                cells.append(previous[cells[-1]])
            result[name] = (costs[target] * self.resolution, cells[::-1])
        return result

    # 첫 구역 입구부터 마지막 구역의 끝까지 거리를 더한다.
    def distance(self, order):
        return (sum(self.legs[name, name][0] for name in order)
                + sum(self.legs[pair][0] for pair in zip(order, order[1:])))

    # 고객이 방문한 순서는 지키고, 나머지 구역은 가능한 순서를 모두 비교해 가장 짧은 것을 붙인다.
    # 나머지가 n곳이면 n!가지다. 지금은 최대 2가지이며 구역이 9곳을 넘으면 다른 방법이 필요하다.
    def plan(self, visited):
        rest = [name for name in self.zones if name not in visited]
        orders = [[*visited, *order] for order in permutations(rest)]
        best = min(orders, key=self.distance)
        cells = []
        for index, name in enumerate(best):
            if index:
                cells += self.legs[best[index - 1], name][1]
            cells += self.legs[name, name][1]
        # 방향이 바뀌는 칸만 남겨 화면에 보낼 점을 줄인다.
        turns = [cell for index, cell in enumerate(cells) if index in (0, len(cells) - 1)
                 or (cell[0] - cells[index - 1][0], cell[1] - cells[index - 1][1])
                 != (cells[index + 1][0] - cell[0], cells[index + 1][1] - cell[1])]
        return {"visited": list(visited), "sequence": best,
                "order": {name: index for index, name in enumerate(best, 1)}, "distance_m": round(self.distance(best), 2),
                "compared": len(orders), "path": [self.point(cell) for cell in turns]}
