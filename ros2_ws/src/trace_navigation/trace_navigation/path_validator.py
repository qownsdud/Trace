"""`/navigation/validate_path` 서비스 구현 모듈 (Costmap 우선 + 정적 Map 폴백).

합의 정책(5A):
- `enable_path_validator=True`(PC A) 인스턴스에서만 전역 서비스 `/navigation/validate_path`를 노출한다.
- 입력 `raw_points[]`의 순서는 절대 변경하지 않는다(1:1 순서 보존).
- `/{ns}/global_costmap/costmap`이 수신된 경우 우선 사용(`0 <= cell < 99` 자유 셀).
  미수신 시 정적 `/{ns}/map`으로 폴백(`0 <= cell < 50` 자유 셀 + `fallback_clearance_m` 안전 반경).
- 클릭 지점이 점유 셀이면 BFS로 `snap_radius_m`(기본 `0.5 m`) 내 가장 가까운 자유 셀을 찾되,
  후보 자유 셀과 원래 지점을 잇는 직선(Bresenham) 상에서 **벽을 가로지르는 스냅은 제외**한다.
- 지도 밖 좌표거나 보정 불가 지점이 하나라도 있으면 `valid=False`와 한글 사유를 반환한다.
"""
from collections import deque
import math
import threading
from typing import List, Optional, Tuple

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from trace_interfaces.srv import ValidatePath

# global_costmap OccupancyGrid 기준: Costmap2D 253(INSCRIBED) -> 99, 254(LETHAL) -> 100
COSTMAP_OCCUPIED_MIN = 99
# 정적 map OccupancyGrid 기준: 50 이상을 벽/점유 셀로 간주
STATIC_MAP_OCCUPIED_MIN = 50


def bresenham_cells(
    x0: int,
    y0: int,
    x1: int,
    y1: int,
) -> List[Tuple[int, int]]:
    """두 격자 좌표 `(x0, y0)` → `(x1, y1)` 사이의 Bresenham 직선 셀 목록을 반환한다."""
    dx = abs(x1 - x0)  # x 이동량
    dy = -abs(y1 - y0)  # y 이동량(음수로 사용)
    step_x = 1 if x0 < x1 else -1
    step_y = 1 if y0 < y1 else -1
    error = dx + dy  # 누적 오차
    cells = [(x0, y0)]
    while (x0, y0) != (x1, y1):
        doubled = 2 * error
        if doubled >= dy:  # x 방향 한 칸
            error += dy
            x0 += step_x
        if doubled <= dx:  # y 방향 한 칸
            error += dx
            y0 += step_y
        cells.append((x0, y0))
    return cells


def grid_to_world(grid: OccupancyGrid, col: int, row: int) -> Tuple[float, float]:
    """격자 인덱스 `(col, row)`의 셀 중심을 `map` 실좌표 `(x, y)`로 변환한다."""
    res = grid.info.resolution
    ox = grid.info.origin.position.x
    oy = grid.info.origin.position.y
    return ox + (col + 0.5) * res, oy + (row + 0.5) * res


def world_to_grid(grid: OccupancyGrid, x: float, y: float) -> Tuple[int, int]:
    """`map` 실좌표 `(x, y)`를 격자 인덱스 `(col, row)`로 변환한다."""
    res = grid.info.resolution
    ox = grid.info.origin.position.x
    oy = grid.info.origin.position.y
    return int(math.floor((x - ox) / res)), int(math.floor((y - oy) / res))


def validate_points_against_grid(
    raw_points: List[Point],
    grid: OccupancyGrid,
    is_costmap: bool,
    snap_radius_m: float = 0.5,
    fallback_clearance_m: float = 0.30,
    map_frame: str = 'map',
) -> Tuple[bool, List[PoseStamped], str]:
    """`OccupancyGrid` 기준으로 좌표 목록을 순서 그대로 검증·보정한다.

    반환값: `(valid, valid_waypoints, message)`.
    """
    if not raw_points:
        return False, [], '검증할 좌표가 비어 있습니다.'
    width, height = grid.info.width, grid.info.height
    res = grid.info.resolution  # 셀 크기(m)
    if (res <= 0.0 or width == 0 or height == 0
            or len(grid.data) < width * height):
        return False, [], '지도 데이터가 올바르지 않습니다.'
    occupied_min = (
        COSTMAP_OCCUPIED_MIN if is_costmap else STATIC_MAP_OCCUPIED_MIN)
    clearance = 0.0 if is_costmap else fallback_clearance_m  # costmap은 팽창 반영
    reach = int(math.ceil(clearance / res))  # 안전 반경(셀)

    def _inside(col: int, row: int) -> bool:
        """격자 범위 안인지 확인한다."""
        return 0 <= col < width and 0 <= row < height

    def _occupied(col: int, row: int) -> bool:
        """점유 셀인지 확인한다(지도 밖은 False)."""
        return _inside(col, row) and grid.data[row * width + col] >= occupied_min

    def _free(col: int, row: int) -> bool:
        """주행 가능한 자유 셀인지 확인한다(미확인 -1은 불가)."""
        if not _inside(col, row):
            return False
        if not 0 <= grid.data[row * width + col] < occupied_min:
            return False
        for d_row in range(-reach, reach + 1):  # 정적 지도 안전 반경 검사
            for d_col in range(-reach, reach + 1):
                if (math.hypot(d_col, d_row) * res <= clearance + 1e-6
                        and _occupied(col + d_col, row + d_row)):
                    return False
        return True

    def _crosses_wall(cells: List[Tuple[int, int]]) -> bool:
        """원래 점에서 후보까지의 직선이 벽 너머로 넘어가는지 확인한다."""
        in_start_block = _occupied(*cells[0])  # 클릭한 장애물은 벽으로 안 봄
        entered = False  # 자유 영역에서 점유 영역에 들어갔는지
        for previous, current in zip(cells, cells[1:]):
            if (previous[0] != current[0] and previous[1] != current[1]
                    and not in_start_block
                    and _occupied(previous[0], current[1])
                    and _occupied(current[0], previous[1])):
                return True  # 대각선 벽 틈으로 빠져나가는 경우
            if _occupied(*current):
                entered = entered or not in_start_block
            else:
                in_start_block = False
                if entered:
                    return True  # 벽에 들어갔다가 반대편으로 나옴
        return False

    def _snap(x: float, y: float, start: Tuple[int, int]):
        """보정 반경 안에서 벽을 넘지 않는 가장 가까운 자유 셀 중심을 찾는다."""
        queue = deque([start])  # BFS 대기열
        visited = {start}
        candidates = []  # (거리, col, row)
        while queue:
            col, row = queue.popleft()
            world_x, world_y = grid_to_world(grid, col, row)
            distance = math.hypot(world_x - x, world_y - y)
            if distance > snap_radius_m + res:  # 탐색 범위 밖
                continue
            if distance <= snap_radius_m + 1e-6 and _free(col, row):
                candidates.append((distance, col, row))
            for next_cell in ((col + 1, row), (col - 1, row),
                              (col, row + 1), (col, row - 1)):
                if next_cell not in visited and _inside(*next_cell):
                    visited.add(next_cell)
                    queue.append(next_cell)
        for _, col, row in sorted(candidates):  # 가까운 순서
            line = bresenham_cells(start[0], start[1], col, row)
            if not _crosses_wall(line):
                return grid_to_world(grid, col, row)
        return None

    snapped = []  # 입력 순서 그대로의 (x, y)
    for index, point in enumerate(raw_points):
        if not (math.isfinite(point.x) and math.isfinite(point.y)):
            return False, [], f'{index}번 좌표가 유한한 값이 아닙니다.'
        cell = world_to_grid(grid, point.x, point.y)
        if not _inside(*cell):
            return False, [], f'{index}번 좌표가 지도 범위 밖입니다.'
        if _free(*cell):
            snapped.append((point.x, point.y))  # 원본 좌표 유지
            continue
        target = _snap(point.x, point.y, cell)
        if target is None:
            return False, [], f'{index}번 좌표를 주행 가능 셀로 보정 불가합니다.'
        snapped.append(target)

    waypoints = []
    yaw = 0.0  # 단일 점 기본 방향
    for index, (x, y) in enumerate(snapped):
        if index + 1 < len(snapped):  # 마지막 점은 직전 yaw 유지
            next_x, next_y = snapped[index + 1]
            yaw = math.atan2(next_y - y, next_x - x)
        pose = PoseStamped()
        pose.header.frame_id = map_frame
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        waypoints.append(pose)
    return True, waypoints, '좌표 검증을 완료했습니다.'


class PathValidator:
    """`/navigation/validate_path` 서비스와 지도/코스트맵 구독을 관리하는 클래스."""

    def __init__(
        self,
        node,
        enable_service: bool = True,
        map_frame: str = 'map',
        snap_radius_m: float = 0.5,
        fallback_clearance_m: float = 0.30,
        service_name: str = '/navigation/validate_path',
        costmap_topic_name: str = 'global_costmap/costmap',
        map_topic_name: str = 'map',
    ):
        """구독자를 생성하고 `enable_service=True`일 때만 전역 서비스를 등록한다."""
        self._node = node
        self._enable_service = bool(enable_service)
        self._map_frame = str(map_frame)
        self._snap_radius_m = max(0.0, float(snap_radius_m))
        self._fallback_clearance_m = max(0.0, float(fallback_clearance_m))

        self._cb_group = ReentrantCallbackGroup()
        self._grid_lock = threading.Lock()
        self._costmap: Optional[OccupancyGrid] = None
        self._static_map: Optional[OccupancyGrid] = None

        # 실물 Nav2와 동일하게 TRANSIENT_LOCAL + RELIABLE로 latched 지도/코스트맵 수신
        grid_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._costmap_sub = None
        self._map_sub = None
        self._service = None

        if self._enable_service:
            self._costmap_sub = node.create_subscription(
                OccupancyGrid,
                costmap_topic_name,
                self._on_costmap,
                grid_qos,
                callback_group=self._cb_group,
            )
            self._map_sub = node.create_subscription(
                OccupancyGrid,
                map_topic_name,
                self._on_map,
                grid_qos,
                callback_group=self._cb_group,
            )
            self._service = node.create_service(
                ValidatePath,
                service_name,
                self._handle_request,
                callback_group=self._cb_group,
            )

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        """최신 `global_costmap/costmap`을 저장한다."""
        with self._grid_lock:  # 서비스 스레드와 동시 접근 보호
            self._costmap = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        """최신 정적 `map`을 저장한다."""
        with self._grid_lock:  # 서비스 스레드와 동시 접근 보호
            self._static_map = msg

    def _handle_request(
        self,
        request: ValidatePath.Request,
        response: ValidatePath.Response,
    ) -> ValidatePath.Response:
        """`/navigation/validate_path` 서비스 요청을 처리한다."""
        with self._grid_lock:  # 최신 격자 참조를 가져옴
            costmap, static_map = self._costmap, self._static_map
        grid = costmap if costmap is not None else static_map  # costmap 우선
        if grid is None:
            response.valid = False
            response.message = '지도와 costmap이 아직 수신되지 않았습니다.'
            return response
        valid, waypoints, message = validate_points_against_grid(
            list(request.raw_points),
            grid,
            costmap is not None,
            self._snap_radius_m,
            self._fallback_clearance_m,
            self._map_frame,
        )
        response.valid = valid
        response.valid_waypoints = waypoints
        response.message = message
        return response
