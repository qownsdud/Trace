"""공유 커버리지 격자(`CoverageGrid`) 및 시간 효율 기반 다음 시점 선택기.

기존 `zones.yaml` 고정 웨이포인트 + 360도 제자리 회전의 한계(전역 로비 미탐색, 중복 회전,
동적 멀티로봇 변수·가림·사람 가로막힘 취약성)를 대체하기 위한 무-하드코딩 순수 Python 엔진이다.

재사용 유틸:
- `trace_navigation.path_validator`의 `bresenham_cells`, `grid_to_world`.

핵심 불변조건:
- 구역 분할은 사각형 좌표 하드코딩 없이 `zones.yaml` 내부점·방 밖 안전점 사이의
  측지선(Geodesic) 최단 거리 비교로 수행한다. `zones.yaml`이 없으면 전체 자유 바닥을
  단일 `zone_lobby`(`allow_multi_robot=True`)로 취급한다.
- 시야 누적(`seen_time`)은 저속/정지 조건을 만족할 때만, 정적 벽과 실시간 `blocked_mask`
  (두 로봇 `global_costmap` 합집합)에 가리지 않은 전방 카메라 부채꼴 셀에만 누적한다.
- 임의 퍼센트(%) 종료 조건을 쓰지 않는다. 최대 신규 관측 이득이 `min_gain_cells`
  (터틀봇 4 footprint 면적 ≈ 0.112 m² → 0.20 m 격자 3셀) 미만이면 종료한다.
- `allow_multi_robot=False`인 방(`zone_a/b/c`)에는 동시에 1대의 로봇만 진입·배정한다.
- 방 진입(잠금) 중에는 해당 방이 완료될 때까지 `interior_mask`(문턱 여백 안쪽) 후보를 우선 선택하며,
  내부 후보가 소진된 경우에만 방 잠금을 유지한 채 문 밖(로비) 시점에서 들여다본다.
"""
from collections import deque
from dataclasses import dataclass, field
import heapq
import math
from typing import Dict, List, Optional, Set, Tuple

from nav_msgs.msg import OccupancyGrid
from trace_navigation.path_validator import (
    bresenham_cells,
    grid_to_world,
    STATIC_MAP_OCCUPIED_MIN,
)

# 기본 로비 구역 ID (방 외 도달 가능 자유 바닥 전체)
LOBBY_ZONE_ID = 'zone_lobby'

# global_costmap에서 실제 물리 장애물(LETHAL)만 추출하기 위한 임계값
# (99=INSCRIBED 팽창 띠까지 포함하면 내부 min_clearance_m=0.40 m와 이중 팽창되어 좁은 방 문턱이 막힘)
COSTMAP_LETHAL_MIN = 100

# 기본 탐색 스코어링 모드 상수
SCORING_GAIN_RATE = 'gain_rate'   # A_new / T_est (m^2/s)
SCORING_EXP_DECAY = 'exp_decay'   # A_new * exp(-lambda * T_est)

# 8방향 이동 (열 변화, 행 변화)
_NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
# 시작점이 자유 셀이 아닐 때 대신할 자유 셀을 찾는 최대 반경(m): 벽 여유 0.40 m의 2배 이상
_SNAP_RADIUS_M = 1.0


@dataclass
class ZoneSpec:
    """자동 분할된 단일 탐색 구역(독립 방 또는 중앙 로비)의 메타정보."""

    zone_id: str                       # 구역 식별자 (예: zone_a, zone_lobby)
    allow_multi_robot: bool            # True면 다중 로봇 동시 진입 허용(로비), False면 1방 1로봇
    cells: Set[Tuple[int, int]] = field(default_factory=set)          # 구역 소속 자유 바닥 셀 집합
    interior_cells: Set[Tuple[int, int]] = field(default_factory=set)  # 문턱 여백 안쪽 셀 집합


@dataclass
class ViewpointCandidate:
    """후보 관측 위치·방향과 예상 신규 시야 정보."""

    col: int                           # 격자 열 인덱스
    row: int                           # 격자 행 인덱스
    x: float                           # map 기준 X 좌표(m)
    y: float                           # map 기준 Y 좌표(m)
    yaw: float                         # map 기준 바라볼 방향(rad)
    zone_id: str                       # 후보가 속한 구역 ID
    is_interior: bool                  # 문턱 여백 안쪽 후보 여부
    clearance_m: float                 # 정적 벽·실시간 장애물까지의 최소 여유 거리(m)
    visible_cells: Set[Tuple[int, int]] = field(default_factory=set)  # 정적 벽 기준 기본 가시 셀


@dataclass
class BlockedZoneEntry:
    """사람 가로막힘·일시 장애물로 차단된 위치의 지연 재방문 기록."""

    col: int                           # 차단 중심 격자 열
    row: int                           # 차단 중심 격자 행
    x: float                           # 차단 중심 X 좌표(m)
    y: float                           # 차단 중심 Y 좌표(m)
    retries: int = 0                   # 누적 차단 횟수
    cooldown_until_sec: float = 0.0    # 이 시각 전까지 재선택 제외(monotonic/시뮬 초)
    permanently_failed: bool = False   # 최대 재시도 초과 여부


def _normalize_angle(angle: float) -> float:
    """각도를 `[-pi, pi]` 범위로 정규화한다."""
    return math.atan2(math.sin(angle), math.cos(angle))


class CoverageGrid:
    """공유 바닥 커버리지 누적, 실시간 장애물 반영, 다음 시점 선택을 수행하는 엔진."""

    def __init__(
        self,
        origin_x: float,
        origin_y: float,
        resolution: float,
        width: int,
        height: int,
        floor_mask: List[bool],
        zones: Optional[Dict[str, ZoneSpec]] = None,
        min_clearance_m: float = 0.40,
        fallback_clearance_m: float = 0.30,
        candidate_spacing_m: float = 0.40,
        candidate_yaw_steps: int = 8,
        doorway_margin_m: float = 0.25,
        camera_fov_deg: float = 60.0,
        camera_min_range_m: float = 0.70,
        camera_max_range_m: float = 1.60,
        required_seen_sec: float = 1.5,
        max_linear_vel_mps: float = 0.30,
        max_angular_vel_radps: float = 0.60,
        nav_v_max_mps: float = 0.26,
        nav_w_max_radps: float = 1.0,
        dwell_sec: float = 1.5,
        min_gain_cells: int = 3,
        exp_decay_lambda: float = 0.15,
        min_robot_goal_sep_m: float = 0.80,
        blocked_radius_m: float = 0.60,
        blocked_cooldown_sec: float = 20.0,
        blocked_max_retries: int = 2,
        vantage_min_range_m: float = 0.70,
        vantage_max_range_m: float = 1.50,
    ):
        """다운샘플 격자와 파라미터를 초기화하고 벽 여유·구역·후보 정보를 준비한다.

        입력: 격자 원점·해상도·크기, 행 우선 `floor_mask`, 선택적 구역 dict와 물리 파라미터.
        """
        self.origin_x = float(origin_x)  # 격자 (0,0) 모서리의 map X(m)
        self.origin_y = float(origin_y)  # 격자 (0,0) 모서리의 map Y(m)
        self.resolution = float(resolution)  # 셀 한 변 길이(m)
        self.width = int(width)  # 열 개수
        self.height = int(height)  # 행 개수
        self.floor_mask = [bool(v) for v in floor_mask]  # 도달 가능 정적 바닥
        self.min_clearance_m = float(min_clearance_m)  # 기본 벽 여유
        self.fallback_clearance_m = float(fallback_clearance_m)  # 폴백 벽 여유
        self.candidate_spacing_m = float(candidate_spacing_m)  # 후보 간격
        self.candidate_yaw_steps = max(1, int(candidate_yaw_steps))  # 후보 방향 수
        self.doorway_margin_m = float(doorway_margin_m)  # 문턱 여백
        self.camera_fov_deg = float(camera_fov_deg)  # 수평 화각
        self.camera_min_range_m = float(camera_min_range_m)  # 최소 관측 거리
        self.camera_max_range_m = float(camera_max_range_m)  # 최대 관측 거리
        self.required_seen_sec = float(required_seen_sec)  # 확정 누적 시간
        self.max_linear_vel_mps = float(max_linear_vel_mps)  # 누적 허용 선속도
        self.max_angular_vel_radps = float(max_angular_vel_radps)  # 누적 허용 각속도
        self.nav_v_max_mps = float(nav_v_max_mps)  # 이동 시간 추정용 선속도
        self.nav_w_max_radps = float(nav_w_max_radps)  # 회전 시간 추정용 각속도
        self.dwell_sec = float(dwell_sec)  # 도착 후 관찰 시간
        self.min_gain_cells = int(min_gain_cells)  # 종료 기준 셀 수
        self.exp_decay_lambda = float(exp_decay_lambda)  # 지수 감쇠 계수
        self.min_robot_goal_sep_m = float(min_robot_goal_sep_m)  # 로봇 간 이격
        self.blocked_radius_m = float(blocked_radius_m)  # 차단 반경
        self.blocked_cooldown_sec = float(blocked_cooldown_sec)  # 1차 쿨다운
        self.blocked_max_retries = int(blocked_max_retries)  # 최대 재시도
        self.vantage_min_range_m = float(vantage_min_range_m)  # 긴급 확인 최소 거리
        self.vantage_max_range_m = float(vantage_max_range_m)  # 긴급 확인 최대 거리

        if zones is None:  # 구역 정보가 없으면 전체 바닥이 로비
            cells = {(i % self.width, i // self.width)
                     for i, free in enumerate(self.floor_mask) if free}
            zones = {LOBBY_ZONE_ID: ZoneSpec(LOBBY_ZONE_ID, True, cells, set(cells))}
        self.zones = zones  # 구역 ID -> ZoneSpec
        self._cell_zone = {  # 셀 -> 구역 ID 역매핑
            cell: zone_id for zone_id, spec in zones.items() for cell in spec.cells}
        self._include_lobby = True  # 로비를 탐색 대상에 포함할지 여부
        self.seen_time = [0.0] * (self.width * self.height)  # 셀별 누적 관측 시간(s)
        self._costmap_blocked: Dict[str, Set[Tuple[int, int]]] = {}  # 로봇별 점유 셀
        self.blocked_mask = [False] * (self.width * self.height)  # 점유 셀 합집합
        self._reserved_cells: Dict[str, Set[Tuple[int, int]]] = {}  # 로봇별 예약 시야
        self._reserved_goals: Dict[str, List[Tuple[float, float]]] = {}  # 로봇별 예약 목표
        self._active_zones: Dict[str, str] = {}  # 로봇별 배정/잠금 구역
        self._blocked_entries: List[BlockedZoneEntry] = []  # 지연 재방문 목록
        self._visited_viewpoints: Set[Tuple[int, int, int]] = set()  # 방문 완료 시점 (col, row, yaw_step)
        self._clearance_m: Dict[Tuple[int, int], float] = {}  # 셀별 장애물 여유 거리
        self._candidates: List[ViewpointCandidate] = []  # 현재 후보 시점
        self._static_visible: Dict[Tuple[int, int, int], Set[Tuple[int, int]]] = {}
        self._dynamic_visible: Dict[Tuple[int, int, float], Set[Tuple[int, int]]] = {}
        self.coverable_cells: Set[Tuple[int, int]] = set()  # 정책상 관측 가능한 바닥
        self._refresh_clearance_and_candidates()  # 장애물 없는 상태의 후보 생성
        self._rebuild_coverable()  # 정적 기준 관측 가능 바닥 산출

    @classmethod
    def from_occupancy_grid(
        cls,
        static_map: OccupancyGrid,
        zones_config: Optional[dict] = None,
        downsample_factor: int = 4,
        seed_xy: Optional[Tuple[float, float]] = None,
        **params,
    ) -> 'CoverageGrid':
        """ROS 2 정적 `OccupancyGrid`와 선택적 `zones.yaml` dict로부터 `CoverageGrid`를 생성한다.

        입력: 정적 지도, 구역 설정(선택), 다운샘플 배율, 연결 성분 시드 좌표(선택).
        출력: 도달 가능 바닥과 방/로비가 분할된 `CoverageGrid`.
        `include_lobby=False`를 주면 방이 있을 때에 한해 로비를 탐색에서 제외한다.
        """
        include_lobby = bool(params.pop('include_lobby', True))  # 생성자 인자가 아님
        factor = max(1, int(downsample_factor))  # 블록 한 변 픽셀 수
        src_w, src_h = static_map.info.width, static_map.info.height  # 원본 크기
        data = static_map.data  # 원본 점유값
        width = (src_w + factor - 1) // factor  # 다운샘플 열 수
        height = (src_h + factor - 1) // factor  # 다운샘플 행 수
        resolution = static_map.info.resolution * factor  # 다운샘플 해상도
        origin_x = static_map.info.origin.position.x  # 지도 원점 X
        origin_y = static_map.info.origin.position.y  # 지도 원점 Y
        free: Set[Tuple[int, int]] = set()  # 자유 판정 셀
        for row in range(height):
            for col in range(width):
                values = [data[r * src_w + c]
                          for r in range(row * factor, min((row + 1) * factor, src_h))
                          for c in range(col * factor, min((col + 1) * factor, src_w))]
                if any(v < 0 or v >= STATIC_MAP_OCCUPIED_MIN for v in values):
                    continue  # 미지·점유 픽셀이 하나라도 있으면 제외
                if 2 * len(values) >= factor * factor:  # 지도 끝 조각은 절반 이상일 때만
                    free.add((col, row))

        def _neighbors(cell):
            """코너 컷 없이 이동 가능한 8방향 이웃을 반환한다."""
            col, row = cell
            for dc, dr in _NEIGHBORS:
                nxt = (col + dc, row + dr)
                if nxt not in free:
                    continue
                if dc and dr and ((col + dc, row) not in free or (col, row + dr) not in free):
                    continue  # 대각선 틈 통과 금지
                yield nxt

        def _component(start):
            """시작 셀과 연결된 자유 셀 전체를 BFS로 구한다."""
            seen = {start}
            queue = deque([start])
            while queue:
                for nxt in _neighbors(queue.popleft()):
                    if nxt not in seen:
                        seen.add(nxt)
                        queue.append(nxt)
            return seen

        def _nearest(cells, x, y):
            """`cells` 중 실좌표에서 가장 가까운 셀과 거리를 반환한다."""
            def _distance(cell):
                """셀 중심과 `(x, y)` 사이 거리."""
                return math.hypot(origin_x + (cell[0] + 0.5) * resolution - x,
                                  origin_y + (cell[1] + 0.5) * resolution - y)
            best = min(sorted(cells), key=_distance, default=None)
            return best, (_distance(best) if best is not None else math.inf)

        floor: Set[Tuple[int, int]] = set()  # 도달 가능 바닥
        if seed_xy is not None:  # 로봇 위치가 있으면 그 연결 성분 사용
            seed, distance = _nearest(free, *seed_xy)
            if distance <= _SNAP_RADIUS_M:
                floor = _component(seed)
        if not floor:  # 시드가 없거나 멀면 최대 연결 성분
            remaining = set(free)
            while remaining:
                part = _component(min(remaining))
                remaining -= part
                if len(part) > len(floor):
                    floor = part
        free = floor  # 이후 거리 계산은 도달 가능 바닥만 사용
        floor_mask = [(c, r) in floor for r in range(height) for c in range(width)]

        room_configs = (zones_config or {}).get('zones') or []  # 방 설정 목록
        zones = None  # 구역 설정이 없으면 생성자가 로비 하나를 만듦
        if room_configs and floor:
            def _distances(x, y):
                """실좌표에서 모든 바닥 셀까지의 8방향 측지선 거리를 구한다."""
                start, _ = _nearest(floor, x, y)
                result = {start: 0.0}
                heap = [(0.0, start)]
                while heap:
                    dist, cell = heapq.heappop(heap)
                    if dist > result[cell]:
                        continue  # 이미 더 짧은 거리로 처리됨
                    for nxt in _neighbors(cell):
                        step = math.hypot(nxt[0] - cell[0], nxt[1] - cell[1]) * resolution
                        if dist + step < result.get(nxt, math.inf):
                            result[nxt] = dist + step
                            heapq.heappush(heap, (dist + step, nxt))
                return result

            margin_m = float(params.get('doorway_margin_m', 0.25))  # 문턱 여백
            best: Dict[Tuple[int, int], Tuple[float, str]] = {}  # 셀 -> (거리차, 방)
            rooms: List[str] = []  # 처리한 방 ID
            for zone in room_configs:
                if not zone.get('search_waypoints') or not zone.get('safe_arrival_pose'):
                    continue  # 안/밖 기준점이 없으면 방으로 분리하지 않음
                inner = zone['search_waypoints'][-1]  # 방 안 기준점
                outer = zone['safe_arrival_pose']  # 방 밖 기준점
                d_in = _distances(float(inner['x']), float(inner['y']))
                d_out = _distances(float(outer['x']), float(outer['y']))
                zone_id = str(zone['zone_id'])
                rooms.append(zone_id)
                for cell in floor:
                    margin = d_out[cell] - d_in[cell]  # 양수면 방 안쪽
                    if margin > best.get(cell, (1e-9, ''))[0]:  # 가장 안쪽인 방 선택
                        best[cell] = (margin, zone_id)
            zones = {}
            for zone_id in rooms:
                cells = {c for c, (_, z) in best.items() if z == zone_id}
                interior = {c for c in cells if best[c][0] >= 2.0 * margin_m - 1e-9}
                zones[zone_id] = ZoneSpec(zone_id, False, cells, interior or set(cells))
            lobby = floor - set(best)  # 어느 방에도 속하지 않는 바닥
            zones[LOBBY_ZONE_ID] = ZoneSpec(LOBBY_ZONE_ID, True, lobby, set(lobby))

        grid = cls(origin_x, origin_y, resolution, width, height, floor_mask,
                   zones=zones, **params)
        if not include_lobby and len(grid.zones) > 1:  # 방이 있을 때만 로비 제외
            grid._include_lobby = False
            grid._refresh_clearance_and_candidates()
            grid._rebuild_coverable()
        return grid

    def _to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """`map` 실좌표를 다운샘플 격자 `(col, row)`로 변환한다."""
        return (int(math.floor((x - self.origin_x) / self.resolution)),
                int(math.floor((y - self.origin_y) / self.resolution)))

    def _to_world(self, col: int, row: int) -> Tuple[float, float]:
        """다운샘플 격자 `(col, row)` 중심을 `map` 실좌표 `(x, y)`로 변환한다."""
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def _inside(self, col: int, row: int) -> bool:
        """격자 좌표가 범위 안인지 반환한다."""
        return 0 <= col < self.width and 0 <= row < self.height

    def _is_floor(self, col: int, row: int) -> bool:
        """정적 도달 가능 바닥인지 반환한다(실시간 장애물은 무시)."""
        return self._inside(col, row) and self.floor_mask[row * self.width + col]

    def _is_traversable(self, col: int, row: int) -> bool:
        """정적 자유 바닥이면서 실시간 장애물(`blocked_mask`)이 아닌지 반환한다."""
        return self._is_floor(col, row) and not self.blocked_mask[row * self.width + col]

    def _nearest_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """실좌표에서 `_SNAP_RADIUS_M` 안의 가장 가까운 통행 가능 셀을 반환한다(없으면 None)."""
        col, row = self._to_grid(x, y)
        if self._is_traversable(col, row):  # 이미 통행 가능하면 그대로 사용
            return col, row
        reach = int(math.ceil(_SNAP_RADIUS_M / self.resolution))
        best, best_distance = None, _SNAP_RADIUS_M
        for r in range(row - reach, row + reach + 1):
            for c in range(col - reach, col + reach + 1):
                if not self._is_traversable(c, r):
                    continue
                wx, wy = self._to_world(c, r)
                distance = math.hypot(wx - x, wy - y)
                if distance <= best_distance:
                    best, best_distance = (c, r), distance
        return best

    def _compute_visible_cells(
        self,
        origin_x: float,
        origin_y: float,
        yaw: float,
        use_dynamic_obstacles: bool = True,
    ) -> Set[Tuple[int, int]]:
        """전방 카메라 부채꼴 중 벽·장애물에 가리지 않은 가시 바닥 셀 집합을 계산한다.

        입력: 관측 위치·방향(map), 실시간 장애물 가림 적용 여부. 출력: `(col, row)` 집합.
        """
        check = self._is_traversable if use_dynamic_obstacles else self._is_floor
        start = self._to_grid(origin_x, origin_y)  # 관측 시작 셀
        reach = int(math.ceil(self.camera_max_range_m / self.resolution)) + 1
        half_fov = math.radians(self.camera_fov_deg) / 2.0
        visible: Set[Tuple[int, int]] = set()
        for row in range(start[1] - reach, start[1] + reach + 1):
            for col in range(start[0] - reach, start[0] + reach + 1):
                if not check(col, row):
                    continue  # 대상 자체가 바닥이 아니거나 점유됨
                x, y = self._to_world(col, row)
                distance = math.hypot(x - origin_x, y - origin_y)
                if not (self.camera_min_range_m - 1e-9 <= distance
                        <= self.camera_max_range_m + 1e-9):
                    continue  # 유효 거리 밖
                angle = _normalize_angle(math.atan2(y - origin_y, x - origin_x) - yaw)
                if abs(angle) > half_fov + 1e-9:
                    continue  # 화각 밖
                line = bresenham_cells(start[0], start[1], col, row)
                if not all(check(*cell) for cell in line[1:-1]):
                    continue  # 중간 셀에 가림
                if all(  # 대각선 벽 틈으로 새어 보이는 경우 제외
                        a[0] == b[0] or a[1] == b[1]
                        or check(a[0], b[1]) or check(b[0], a[1])
                        for a, b in zip(line, line[1:])):
                    visible.add((col, row))
        return visible

    def _compute_geodesic_distances(
        self,
        start_cell: Tuple[int, int],
        ignore_dynamic_obstacles: bool = False,
    ) -> Dict[Tuple[int, int], float]:
        """8방향 Dijkstra로 시작 셀에서 도달 가능한 모든 자유 셀까지의 최단 경로 거리(m)를 반환한다.

        주의: 대각선 코너 컷은 금지하며, 시작 셀은 점유여도 출발점으로 사용한다.
        """
        check = self._is_floor if ignore_dynamic_obstacles else self._is_traversable
        if not self._inside(*start_cell):
            return {}
        result = {start_cell: 0.0}
        heap = [(0.0, start_cell)]
        while heap:
            dist, cell = heapq.heappop(heap)
            if dist > result[cell]:
                continue  # 이미 더 짧은 경로로 처리됨
            col, row = cell
            for dc, dr in _NEIGHBORS:
                nxt = (col + dc, row + dr)
                if not check(*nxt):
                    continue
                if dc and dr and not (check(col + dc, row) and check(col, row + dr)):
                    continue  # 코너 컷 금지
                total = dist + math.hypot(dc, dr) * self.resolution
                if total < result.get(nxt, math.inf):
                    result[nxt] = total
                    heapq.heappush(heap, (total, nxt))
        return result

    def _refresh_clearance_and_candidates(self) -> None:
        """정적 벽 + 실시간 `blocked_mask` 기준 거리 변환과 후보 시점 캐시를 갱신한다.

        여유 거리는 셀 중심에서 장애물 셀 가장자리까지로 계산해 실제보다 크게 잡지 않는다.
        """
        reach = int(math.ceil(  # 여유 거리 탐색 창(기본 여유 + 1셀)
            max(self.min_clearance_m, self.fallback_clearance_m) / self.resolution)) + 1
        offsets = sorted(  # 가까운 순서의 (거리, 열 차이, 행 차이)
            (math.hypot(max(abs(dc) - 0.5, 0.0), max(abs(dr) - 0.5, 0.0))
             * self.resolution, dc, dr)
            for dc in range(-reach, reach + 1) for dr in range(-reach, reach + 1)
            if dc or dr)
        cap = reach * self.resolution  # 창 안에 장애물이 없을 때의 상한값
        self._clearance_m = {}
        for index, free in enumerate(self.floor_mask):
            if not free or self.blocked_mask[index]:
                continue
            col, row = index % self.width, index // self.width
            self._clearance_m[(col, row)] = next(
                (min(d, cap) for d, dc, dr in offsets
                 if not self._is_traversable(col + dc, row + dr)), cap)
        self._dynamic_visible = {}  # 장애물이 바뀌면 동적 가시 캐시 폐기
        self._candidates = []
        for zone_id, spec in self.zones.items():
            if zone_id == LOBBY_ZONE_ID and not self._include_lobby:
                continue
            # (안쪽 여부, 기본 여유 충족 여부) 등급: 같은 등급끼리만 간격을 비교
            grade = {
                c: (c in spec.interior_cells,
                    self._clearance_m[c] >= self.min_clearance_m - 1e-9)
                for c in spec.cells
                if self._clearance_m.get(c, 0.0) >= self.fallback_clearance_m - 1e-9}
            chosen: List[Tuple[int, int]] = []
            for cell in sorted(grade, key=lambda c: (c[1], c[0])):
                if any(grade[o] == grade[cell]
                       and math.hypot(cell[0] - o[0], cell[1] - o[1]) * self.resolution
                       < self.candidate_spacing_m - 1e-9
                       for o in chosen):
                    continue
                chosen.append(cell)
                x, y = self._to_world(*cell)
                for step in range(self.candidate_yaw_steps):
                    yaw = _normalize_angle(2.0 * math.pi * step / self.candidate_yaw_steps)
                    key = (cell[0], cell[1], step)  # 정적 가시 캐시 키
                    if key not in self._static_visible:
                        self._static_visible[key] = self._compute_visible_cells(
                            x, y, yaw, use_dynamic_obstacles=False)
                    self._candidates.append(ViewpointCandidate(
                        cell[0], cell[1], x, y, yaw, zone_id, grade[cell][0],
                        self._clearance_m[cell], self._static_visible[key]))

    def _selectable(
        self, candidates: List[ViewpointCandidate],
    ) -> List[ViewpointCandidate]:
        """한 구역의 후보에 방 내부 우선 및 계층적 벽 여유 폴백 규칙을 적용한다.

        입력: 동일 구역의 후보 시점 목록.
        출력: 넓은 구역(로비)은 기본 여유(`min_clearance_m`) 후보만 유지하고,
        좁은 방 등에서 0.70 m 근거리 사각 등으로 미커버 셀이 남을 때만
        해당 셀을 보완하는 폴백 여유(`fallback_clearance_m`) 후보를 추가한 목록.
        """
        if not candidates:  # 후보가 없으면 그대로 빈 목록 반환
            return []
        spec = self.zones[candidates[0].zone_id]  # 후보가 속한 구역 메타정보
        if not spec.allow_multi_robot:  # 독립 방은 문턱 여백 안쪽 후보를 우선(Active-Zone Lock 유지)
            pool = [c for c in candidates if c.is_interior] or candidates
        else:  # 로비는 전체 후보를 대상으로 검사
            pool = candidates
        wide = [c for c in pool if c.clearance_m >= self.min_clearance_m - 1e-9]  # 기본 여유 후보
        if not wide:  # 기본 여유 후보가 전혀 없으면 폴백 여유 후보 전체 허용
            return pool
        all_covered: Set[Tuple[int, int]] = set()  # 폴백 포함 시 구역 내 관측 가능 바닥
        for cand in pool:
            all_covered |= self._visible_now(cand) & spec.cells
        wide_covered: Set[Tuple[int, int]] = set()  # 기본 여유 후보만으로 관측 가능한 바닥
        for cand in wide:
            wide_covered |= self._visible_now(cand) & spec.cells
        missing = all_covered - wide_covered  # 기본 여유 후보로 못 보지만 폴백으로 보완 가능한 바닥
        if len(missing) < max(1, self.min_gain_cells):  # 최소 이득 미만이면 기본 여유 후보만 유지
            return wide
        extra = [  # 미커버 셀을 실제로 볼 수 있는 폴백 여유 후보만 추가
            c for c in pool
            if c.clearance_m < self.min_clearance_m - 1e-9
            and (self._visible_now(c) & missing)
        ]
        return wide + extra

    def _rebuild_coverable(self) -> None:
        """선택 가능한 후보가 자기 구역에서 볼 수 있는 바닥의 합집합을 계산한다."""
        self.coverable_cells = set()
        for zone_id, spec in self.zones.items():
            for cand in self._selectable(
                    [c for c in self._candidates if c.zone_id == zone_id]):
                self.coverable_cells |= cand.visible_cells & spec.cells

    def _visible_now(self, cand: ViewpointCandidate) -> Set[Tuple[int, int]]:
        """후보의 현재 장애물 기준 가시 셀을 캐시해 반환한다."""
        if not any(self.blocked_mask):
            return cand.visible_cells  # 장애물이 없으면 정적 결과와 같음
        key = (cand.col, cand.row, cand.yaw)
        if key not in self._dynamic_visible:
            self._dynamic_visible[key] = self._compute_visible_cells(
                cand.x, cand.y, cand.yaw, use_dynamic_obstacles=True)
        return self._dynamic_visible[key]

    def update_costmap(self, robot_ns: str, costmap: OccupancyGrid) -> None:
        """특정 로봇의 `global_costmap/costmap` 실제 장애물 셀(`>= 100`, LETHAL)을 합집합에 반영한다.

        입력: 로봇 네임스페이스와 해당 로봇의 전체 costmap.
        주의: 99(INSCRIBED 팽창 띠)는 내부 `min_clearance_m` 거리 변환과의 이중 팽창을 막기 위해 제외한다.
        """
        info = costmap.info
        cells: Set[Tuple[int, int]] = set()  # 이 로봇이 보고한 실제 점유 바닥 셀
        for index, value in enumerate(costmap.data):
            if value < COSTMAP_LETHAL_MIN:  # LETHAL(100)만 물리 장애물로 반영
                continue
            x, y = grid_to_world(costmap, index % info.width, index // info.width)  # 셀 중심
            cell = self._to_grid(x, y)  # 커버리지 격자 좌표로 변환
            if self._is_floor(*cell):
                cells.add(cell)
        self._costmap_blocked[robot_ns] = cells
        mask = [False] * (self.width * self.height)
        for blocked in self._costmap_blocked.values():  # 전체 로봇 합집합
            for col, row in blocked:
                mask[row * self.width + col] = True
        if mask != self.blocked_mask:  # 실제 변화가 있을 때만 재계산
            unblocked = {  # 이전에는 점유였지만 이번에 비워진 셀
                (index % self.width, index // self.width)
                for index, (old, new) in enumerate(zip(self.blocked_mask, mask))
                if old and not new}
            self.blocked_mask = mask
            if unblocked:  # 가려졌던 셀을 볼 수 있는 방문 시점만 다시 연다
                self._visited_viewpoints = {
                    entry for entry in self._visited_viewpoints
                    if not self._static_visible.get(entry, set()) & unblocked}
            self._refresh_clearance_and_candidates()

    def mark_visible(
        self,
        x: float,
        y: float,
        yaw: float,
        dt: float,
        linear_vel: float = 0.0,
        angular_vel: float = 0.0,
    ) -> int:
        """현재 로봇 위치·자세·속도에서 가시 바닥 셀에 관측 시간을 누적하고 새로 확정된 셀 수를 반환한다.

        입력: 위치·방향, 경과 시간(s), 선속도·각속도. 속도 상한을 넘으면 누적하지 않는다.
        """
        if (dt <= 0.0 or abs(linear_vel) > self.max_linear_vel_mps
                or abs(angular_vel) > self.max_angular_vel_radps):
            return 0  # 모션 블러 방지
        newly = 0  # 이번에 확정된 셀 수
        for col, row in self._compute_visible_cells(x, y, yaw, True):
            was_seen = self.is_cell_seen(col, row)
            self.seen_time[row * self.width + col] += dt
            if not was_seen and self.is_cell_seen(col, row):
                newly += 1
        return newly

    def is_cell_seen(self, col: int, row: int) -> bool:
        """셀의 누적 관측 시간이 확정 기준(`required_seen_sec`) 이상인지 반환한다."""
        return (self._inside(col, row)  # 부동소수 합산 오차 허용
                and self.seen_time[row * self.width + col] >= self.required_seen_sec - 1e-9)

    def zone_at(self, x: float, y: float) -> str:
        """실좌표 `(x, y)`가 속한 구역 ID를 반환한다(자유 바닥 밖이면 `''`)."""
        return self._cell_zone.get(self._to_grid(x, y), '')

    def is_zone_occupied_by_other(
        self,
        zone_id: str,
        robot_ns: str,
        other_robot_poses: Dict[str, Tuple[float, float, float]],
    ) -> bool:
        """`allow_multi_robot=False`인 방이 다른 로봇에 배정됐거나 현재 물리적으로 점유 중인지 확인한다."""
        spec = self.zones.get(zone_id)
        if spec is None or spec.allow_multi_robot:
            return False
        if any(ns != robot_ns and zone == zone_id
               for ns, zone in self._active_zones.items()):
            return True  # 다른 로봇이 배정·잠금 중
        return any(ns != robot_ns and self.zone_at(pose[0], pose[1]) == zone_id
                   for ns, pose in other_robot_poses.items())

    def compute_vantage_pose(
        self,
        target_x: float,
        target_y: float,
        robot_x: float,
        robot_y: float,
    ) -> Optional[Tuple[float, float, float]]:
        """선반·장애물 위일 수 있는 목표 좌표 `(target_x, target_y)`를 정면으로 볼 안전 바닥 시점을 계산한다.

        출력: 로봇에서 경로가 가장 짧은 `(vx, vy, yaw)`, 조건을 만족하는 곳이 없으면 None.
        """
        start = self._nearest_cell(robot_x, robot_y)
        if start is None:
            return None
        distances = self._compute_geodesic_distances(start)  # 로봇 기준 경로 거리
        target = self._to_grid(target_x, target_y)

        def _unobstructed(cell) -> bool:
            """시점에서 목표까지 가림이 없는지 확인한다."""
            middle = bresenham_cells(cell[0], cell[1], target[0], target[1])[1:-1]
            if not self._is_traversable(*target):
                # 목표가 놓인 장애물 자체(목표에 이어진 끝부분)는 가림으로 보지 않음
                while middle and not self._is_traversable(*middle[-1]):
                    middle.pop()
            return all(self._is_traversable(*c) for c in middle)

        for clearance in (self.min_clearance_m, self.fallback_clearance_m):
            options = []  # (경로 거리, 셀)
            for cell, path in distances.items():
                if self._clearance_m.get(cell, 0.0) < clearance - 1e-9:
                    continue
                x, y = self._to_world(*cell)
                gap = math.hypot(target_x - x, target_y - y)
                if (self.vantage_min_range_m <= gap <= self.vantage_max_range_m
                        and _unobstructed(cell)):
                    options.append((path, cell))
            if options:
                x, y = self._to_world(*min(options)[1])
                return x, y, math.atan2(target_y - y, target_x - x)
        return None

    def _yaw_step(self, yaw: float) -> int:
        """`yaw`(rad)를 `[0, candidate_yaw_steps)` 범위의 가장 가까운 방향 인덱스로 양자화한다."""
        interval = 2.0 * math.pi / self.candidate_yaw_steps  # 후보 방향 사이 각도
        angle = yaw % (2.0 * math.pi)  # [0, 2*pi)로 정규화
        return int(round(angle / interval)) % self.candidate_yaw_steps  # 한 바퀴는 0번과 같음

    def mark_viewpoint_visited(self, x: float, y: float, yaw: float) -> None:
        """도착·관찰 종료된 시점 `(x, y, yaw)`을 재선택 제외 집합(`_visited_viewpoints`)에 기록한다.

        입력: `map` 좌표 `(x, y)`와 방향 `yaw`(rad).
        주의: `xy_goal_tolerance` 조기 도착으로 미관측 셀이 남아도 같은 시점 무한 재선택을 막는다.
        """
        col, row = self._to_grid(x, y)  # 목표 시점의 격자 셀
        if self._inside(col, row):  # 격자 밖 좌표는 기록하지 않음
            self._visited_viewpoints.add((col, row, self._yaw_step(yaw)))

    def mark_temporarily_blocked(self, x: float, y: float, now_sec: float) -> bool:
        """`STATUS_BLOCKED` 발생 좌표에 지연 재방문 쿨다운을 설정한다.

        출력: 다시 시도할 수 있으면 True, 최대 재시도를 넘겨 영구 제외하면 False.
        """
        entry = next(
            (e for e in self._blocked_entries
             if math.hypot(e.x - x, e.y - y) <= self.blocked_radius_m), None)
        if entry is None:  # 새 차단 위치
            col, row = self._to_grid(x, y)
            entry = BlockedZoneEntry(col, row, x, y)
            self._blocked_entries.append(entry)
        entry.retries += 1
        if entry.retries > self.blocked_max_retries:
            entry.permanently_failed = True
            return False
        entry.cooldown_until_sec = (  # 재시도마다 쿨다운 2배
            now_sec + self.blocked_cooldown_sec * (2 ** (entry.retries - 1)))
        return True

    def reserve_viewpoints(
        self,
        robot_ns: str,
        poses: List[Tuple[float, float, float]],
        active_zone: str = '',
    ) -> None:
        """로봇에 배정된 목표 시점들의 예상 시야와 활성 방 잠금을 등록한다."""
        cells: Set[Tuple[int, int]] = set()
        for x, y, yaw in poses:
            cells |= self._compute_visible_cells(x, y, yaw, True)
        self._reserved_cells[robot_ns] = cells
        self._reserved_goals[robot_ns] = [(x, y) for x, y, _ in poses]
        if active_zone:
            self._active_zones[robot_ns] = active_zone
        else:
            self._active_zones.pop(robot_ns, None)

    def release_robot(self, robot_ns: str, keep_zone_lock: bool = False) -> None:
        """로봇의 예약 시야를 해제한다.

        주의: 통신 두절 시 로봇이 `allow_multi_robot=False`인 방 안에 멈춰 있을 수 있으므로
        `keep_zone_lock=True`이면 해당 방 배타 잠금은 유지해 타 로봇 교착을 방지한다.
        """
        self._reserved_cells.pop(robot_ns, None)
        self._reserved_goals.pop(robot_ns, None)
        if not keep_zone_lock:
            self._active_zones.pop(robot_ns, None)

    def reset_zones(self, zone_ids: Optional[List[str]] = None) -> None:
        """지정 구역(None이면 전체)의 `seen_time`·일시 차단·방문 시점 기록을 초기화한다.

        주의: 방문 시점은 시점이 위치한 셀의 구역을 기준으로 지운다.
        """
        targets = set(self.zones) if zone_ids is None else set(zone_ids)
        for zone_id in targets & set(self.zones):
            for col, row in self.zones[zone_id].cells:
                self.seen_time[row * self.width + col] = 0.0
        self._blocked_entries = [] if zone_ids is None else [
            e for e in self._blocked_entries
            if self._cell_zone.get((e.col, e.row), '') not in targets]
        if zone_ids is None:  # 전체 초기화는 방문 기록도 모두 삭제
            self._visited_viewpoints.clear()
        else:  # 지정 구역에 위치한 방문 시점만 삭제
            self._visited_viewpoints = {
                entry for entry in self._visited_viewpoints
                if self._cell_zone.get((entry[0], entry[1]), '') not in targets}

    def get_zone_stats(self) -> Dict[str, dict]:
        """구역별 전체/가시/완료 셀 수, 완료율, 배타 허용 여부를 반환한다."""
        stats = {}
        for zone_id, spec in self.zones.items():
            visible = [c for c in spec.cells & self.coverable_cells
                       if self._is_traversable(*c)]  # 현재 미차단 가시 바닥
            stats[zone_id] = {
                'total_cells': len(spec.cells),
                'visible_cells': len(visible),
                'seen_cells': sum(1 for c in visible if self.is_cell_seen(*c)),
                'ratio': self.coverage_ratio(zone_id),
                'allow_multi_robot': spec.allow_multi_robot,
            }
        return stats

    def coverage_ratio(self, zone_id: Optional[str] = None) -> float:
        """가시 가능한(현재 미차단) 바닥 중 `SEEN` 확정 비율(0.0~1.0)을 반환한다(대상이 없으면 1.0)."""
        cells = self.coverable_cells
        if zone_id is not None:
            spec = self.zones.get(zone_id)
            cells = cells & spec.cells if spec else set()
        open_cells = [c for c in cells if self._is_traversable(*c)]
        if not open_cells:
            return 1.0
        return sum(1 for c in open_cells if self.is_cell_seen(*c)) / len(open_cells)

    def select_next_batch(
        self,
        robot_ns: str,
        robot_pose: Tuple[float, float, float],
        other_robot_poses: Dict[str, Tuple[float, float, float]],
        priority_zones: List[str],
        current_locked_zone: str = '',
        now_sec: float = 0.0,
        batch_size: int = 2,
        scoring_mode: str = SCORING_GAIN_RATE,
    ) -> Tuple[List[Tuple[float, float, float, str]], str]:
        """로봇이 다음에 방문할 최적 시점 배치 `[(x, y, yaw, zone_id), ...]`와 잠금 구역 ID를 반환한다.

        선택 순서는 잠금 방 → `priority_zones` → 나머지 전체이며, 점수는 물리 추정 시간만 사용한다.
        반환 전에 선택 결과를 `reserve_viewpoints()`로 등록한다(빈 배치면 예약 해제).
        """
        others = {ns: p for ns, p in other_robot_poses.items() if ns != robot_ns}
        keep_out = [(p[0], p[1]) for p in others.values()]  # 타 로봇 현재 위치
        other_reserved: Set[Tuple[int, int]] = set()  # 타 로봇 예약 시야
        for ns, goals in self._reserved_goals.items():
            if ns != robot_ns:
                keep_out.extend(goals)  # 타 로봇 예약 목표
                other_reserved |= self._reserved_cells.get(ns, set())
        excluded = [e for e in self._blocked_entries  # 쿨다운·영구 실패 위치
                    if e.permanently_failed or now_sec < e.cooldown_until_sec]

        def _usable(cand: ViewpointCandidate) -> bool:
            """방문 완료 시점, 차단 위치, 타 로봇 주변의 후보를 제외한다."""
            key = (cand.col, cand.row, self._yaw_step(cand.yaw))  # 방문 기록 키
            if key in self._visited_viewpoints:  # 이미 관찰을 마친 시점
                return False
            if any(math.hypot(cand.x - e.x, cand.y - e.y) <= self.blocked_radius_m
                   for e in excluded):
                return False
            return all(math.hypot(cand.x - x, cand.y - y) >= self.min_robot_goal_sep_m
                       for x, y in keep_out)

        batch: List[Tuple[float, float, float, str]] = []
        chosen_cells: Set[Tuple[int, int]] = set()  # 이번 배치가 볼 예정인 셀
        state = {'pose': robot_pose, 'locked': ''}  # 가상 로봇 자세와 잠금 방

        def _pick(zone_ids: List[str]) -> bool:
            """주어진 구역들에서 점수가 가장 높은 후보 하나를 배치에 추가한다.

            내부 후보가 없으면 독립 방에 한해 문 밖(로비) 시점을 대신 평가한다.
            """

            def _score_candidate(cand, spec, distances, x, y, yaw):
                """후보의 `(점수, 신규 셀)`을 계산하고 종료 기준 미달이면 None을 반환한다.

                입력: 후보, 관측 대상 구역, 경로 거리, 현재 가상 자세.
                """
                new = {c for c in self._visible_now(cand)  # 대상 구역의 새 관측 셀
                       if c in spec.cells and c not in other_reserved
                       and c not in chosen_cells and not self.is_cell_seen(*c)}
                if len(new) < max(1, self.min_gain_cells):
                    return None  # 종료 기준 미달
                path = distances[(cand.col, cand.row)]  # 이동 경로 길이
                if path < 0.1:  # 제자리 회전만 필요
                    turn = abs(_normalize_angle(cand.yaw - yaw))
                else:  # 이동 방향으로 회전한 뒤 도착 방향으로 회전
                    heading = math.atan2(cand.y - y, cand.x - x)
                    turn = (abs(_normalize_angle(heading - yaw))
                            + abs(_normalize_angle(cand.yaw - heading)))
                t_est = (path / self.nav_v_max_mps  # 이동 + 회전 + 관찰 시간
                         + turn / self.nav_w_max_radps + self.dwell_sec)
                area = len(new) * self.resolution ** 2  # 신규 관측 면적(m^2)
                if scoring_mode == SCORING_EXP_DECAY:
                    return area * math.exp(-self.exp_decay_lambda * t_est), new
                return area / t_est, new

            x, y, yaw = state['pose']
            start = self._nearest_cell(x, y)
            if start is None:
                return False
            distances = self._compute_geodesic_distances(start)
            best, best_score, best_new = None, 0.0, set()
            best_zone = ''  # 선택 후보가 관측할 구역 ID
            for zone_id in zone_ids:  # 1단계: 구역 내부 후보
                spec = self.zones.get(zone_id)
                if spec is None or self.is_zone_occupied_by_other(zone_id, robot_ns, others):
                    continue
                pool = self._selectable([
                    c for c in self._candidates
                    if c.zone_id == zone_id and (c.col, c.row) in distances])
                for cand in pool:
                    if not _usable(cand):
                        continue
                    result = _score_candidate(cand, spec, distances, x, y, yaw)
                    if result is not None and (best is None or result[0] > best_score):
                        best, (best_score, best_new) = cand, result
                        best_zone = zone_id
            if best is None and self._include_lobby and LOBBY_ZONE_ID in self.zones:
                peeks = [  # 2단계: 기본 벽 여유를 지키는 도달 가능 로비 후보
                    c for c in self._candidates
                    if c.zone_id == LOBBY_ZONE_ID and (c.col, c.row) in distances
                    and c.clearance_m >= self.min_clearance_m - 1e-9 and _usable(c)]
                for zone_id in zone_ids:  # 들여다볼 독립 방
                    spec = self.zones.get(zone_id)
                    if (spec is None or spec.allow_multi_robot
                            or self.is_zone_occupied_by_other(zone_id, robot_ns, others)):
                        continue  # 로비와 타 로봇이 점유한 방은 제외
                    for cand in peeks:
                        result = _score_candidate(cand, spec, distances, x, y, yaw)
                        if result is not None and (best is None or result[0] > best_score):
                            best, (best_score, best_new) = cand, result
                            best_zone = zone_id  # 로비 위치여도 대상 방으로 기록
            if best is None:
                return False
            batch.append((best.x, best.y, best.yaw, best_zone))
            chosen_cells.update(best_new)
            state['pose'] = (best.x, best.y, best.yaw)
            if not self.zones[best_zone].allow_multi_robot:
                state['locked'] = best_zone  # 방을 관측하는 동안 잠금
            return True

        size = max(1, int(batch_size))
        locked = self.zones.get(current_locked_zone)
        if locked is not None and not locked.allow_multi_robot:  # 1) 잠금 방 우선
            while len(batch) < size and _pick([current_locked_zone]):
                pass
        if not batch:  # 2) 우선 구역
            for zone_id in priority_zones:
                while len(batch) < size and _pick([zone_id]):
                    pass
                if batch:
                    break
        if not batch:  # 3) 전체 구역 (방을 고르면 이후는 그 방으로 제한)
            while len(batch) < size:
                if not _pick([state['locked']] if state['locked'] else list(self.zones)):
                    break
        self.reserve_viewpoints(robot_ns, [p[:3] for p in batch], state['locked'])
        return batch, state['locked']

    def to_occupancy_grid(self, frame_id: str = 'map', stamp=None) -> OccupancyGrid:
        """시각화(RViz) `/navigation/coverage_map` 오버레이용 `OccupancyGrid` 메시지를 생성한다.

        값 매핑: 벽/미지/차단 `-1`, 미탐색 바닥 `0`, 예약 바닥 `50`, 탐색 완료 바닥 `100`.
        """
        msg = OccupancyGrid()
        msg.header.frame_id = frame_id  # 기준 프레임
        if stamp is not None:
            msg.header.stamp = stamp
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        reserved: Set[Tuple[int, int]] = set().union(*self._reserved_cells.values())
        data = []  # 행 우선 점유값
        for row in range(self.height):
            for col in range(self.width):
                if not self._is_traversable(col, row):
                    data.append(-1)
                elif self.is_cell_seen(col, row):
                    data.append(100)
                else:
                    data.append(50 if (col, row) in reserved else 0)
        msg.data = data
        return msg
