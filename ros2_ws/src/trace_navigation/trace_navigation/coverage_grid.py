"""공유 커버리지 격자(`CoverageGrid`): 바닥 관측 누적 + 시간 효율 기반 다음 시점 선택.

격자 = 바닥을 정사각 셀로 분할. 셀 `(col, row)`: col=map +X, row=map +Y. 1차원은 `row*width+col`.
numpy 배열은 `[row, col]` 순서. `OccupancyGrid.data`는 -1=미지, 0~100=점유.
흐름: `from_occupancy_grid` -> `update_costmap` -> `mark_visible` -> `select_next_batch`
-> `to_occupancy_grid`. 좌표 하드코딩·퍼센트 종료 없음(신규 이득 < `min_gain_cells`면 종료).
"""
from dataclasses import dataclass, field  # 생성자 자동 생성, 객체별 새 기본값
import heapq  # list 기반 최소 힙
import math  # 거리·각도 계산
from typing import Callable, Dict, List, Optional, Set, Tuple  # 타입 힌트

from nav_msgs.msg import OccupancyGrid  # ROS 2 점유 격자 지도
import numpy as np  # 배열 일괄 연산
from scipy import ndimage  # 연결 성분 번호 매기기

LOBBY_ZONE_ID = 'zone_lobby'  # 방 밖 바닥 전체의 구역 ID

COSTMAP_LETHAL_MIN = 100  # 실물 장애물만(99 팽창 띠 포함 시 벽 여유와 이중 팽창 -> 문턱 막힘)
STATIC_MAP_OCCUPIED_MIN = 50  # 정적 지도 벽 판정 하한

SCORING_GAIN_RATE = 'gain_rate'  # 점수 방식명(신규 면적/시간), 이 파일 내 미사용

# 8-이웃 (dc, dr): 직교 4 + 대각 4
_NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))  # 8-이웃 오프셋
_SNAP_RADIUS_M = 1.0  # 비자유 시작점 -> 대체 셀 탐색 반경(m), 벽 여유 0.40의 2배 이상


@dataclass  # 필드 -> 생성자 자동 생성
class ZoneSpec:
    """탐색 구역(독립 방/중앙 로비)의 소속 셀과 동시 진입 정책.

    주의: 전달한 셀 집합은 복사 없이 참조.
    """

    zone_id: str                       # 예: zone_a, zone_lobby
    allow_multi_robot: bool            # True=로비(다중 진입), False=1방 1로봇
    cells: Set[Tuple[int, int]] = field(default_factory=set)           # 구역 바닥 셀
    interior_cells: Set[Tuple[int, int]] = field(default_factory=set)  # 문턱보다 안쪽 셀


@dataclass  # 필드 -> 생성자 자동 생성
class ViewpointCandidate:
    """관측 시점 1개(설 위치 + 바라볼 방향). 같은 위치도 방향별 별개 후보.

    주의: `visible_cells`는 정적 가시 캐시와 같은 객체 -> 직접 수정 금지.
    """

    col: int                           # 설 셀의 열
    row: int                           # 설 셀의 행
    x: float                           # 셀 중심 map X(m)
    y: float                           # 셀 중심 map Y(m)
    yaw: float                         # 방향(rad), 0=+X, 반시계 +
    zone_id: str                       # 설 셀의 구역
    is_interior: bool                  # `interior_cells` 소속
    clearance_m: float                 # 생성 시점 장애물 여유(m)
    visible_cells: Set[Tuple[int, int]] = field(default_factory=set)  # 벽만 고려한 가시 셀


@dataclass  # 필드 -> 생성자 자동 생성
class BlockedZoneEntry:
    """주행 실패 위치의 지연 재방문 기록.

    주의: `cooldown_until_sec`는 `now_sec`와 같은 시계. 지도 밖이면 col/row도 범위 밖.
    """

    col: int                           # 차단 중심 열
    row: int                           # 차단 중심 행
    x: float                           # 차단 중심 X(m)
    y: float                           # 차단 중심 Y(m)
    retries: int = 0                   # 누적 차단 횟수
    cooldown_until_sec: float = 0.0    # 재선택 허용 시각(s)
    permanently_failed: bool = False   # True=영구 제외


def _normalize_angle(angle: float) -> float:
    """각도(rad) -> `[-pi, pi]`. 두 방향 차에 적용하면 최단 회전각."""
    return math.atan2(math.sin(angle), math.cos(angle))  # 단위원 왕복으로 2π 배수 제거


def _bresenham_cells(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """정수 연산(Bresenham)으로 두 셀 사이 직선 셀 목록 생성.

    출력: 시작~끝 `(col, row)`(양 끝 포함), 연속 셀은 8-이웃.
    주의: 벽·격자 범위 미검사.
    """
    dx, dy = abs(x1 - x0), -abs(y1 - y0)  # 열 이동량(+), 행 이동량(-)
    step_x, step_y = 1 if x0 < x1 else -1, 1 if y0 < y1 else -1  # 축별 진행 방향
    error = dx + dy  # 이상 직선 대비 누적 오차
    cells = [(x0, y0)]  # 시작 셀 포함
    while (x0, y0) != (x1, y1):  # 끝 셀까지(x0, y0=현재 위치)
        doubled = 2 * error  # 반 칸(0.5) 비교를 정수화, 두 조건에 공통
        if doubled >= dy:  # 열 전진 필요(행과 동시 참=대각)
            error += dy  # 오차 감소
            x0 += step_x  # 열 1칸
        if doubled <= dx:  # 행 전진 필요
            error += dx  # 오차 증가
            y0 += step_y  # 행 1칸
        cells.append((x0, y0))  # 경로 기록
    return cells  # 직선 셀 목록


def _grid_to_world(grid: OccupancyGrid, col: int, row: int) -> Tuple[float, float]:
    """`OccupancyGrid` 셀 중심 -> map `(x, y)`(m), 원점 회전 반영.

    주의: 지도 범위 미검사, roll/pitch 무시.
    """
    origin, q = grid.info.origin.position, grid.info.origin.orientation  # 원점 위치·쿼터니언
    # 쿼터니언 -> Z축 회전각(rad)
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))  # 평면 yaw(rad)
    dx = (col + 0.5) * grid.info.resolution  # 지도 가로 거리(m), +0.5=셀 중심
    dy = (row + 0.5) * grid.info.resolution  # 지도 세로 거리(m)
    return (origin.x + dx * math.cos(yaw) - dy * math.sin(yaw),  # 2D 회전 + 원점: map X
            origin.y + dx * math.sin(yaw) + dy * math.cos(yaw))  # map Y


def _geodesic_distances(
    start_cell: Tuple[int, int],  # 출발 셀(통행 불가여도 사용)
    passable: Callable[[int, int], bool],  # (col, row) 통행 판정, 격자 밖=False
    resolution: float,  # 셀 한 변(m), 양수
) -> Dict[Tuple[int, int], float]:
    """8방향 Dijkstra: 벽을 돌아가는 최단(측지선) 거리.

    출력: `{셀: 거리(m)}`, 도달 불가 셀은 키 없음.
    주의: 대각 이동은 옆 직교 2셀 모두 통행 가능해야 함(코너컷 금지).
    """
    result = {start_cell: 0.0}  # 셀별 현재 최단 거리
    heap = [(0.0, start_cell)]  # (거리, 셀) 최소 힙
    while heap:  # 힙 소진까지
        dist, cell = heapq.heappop(heap)  # 최단 거리 항목
        if dist > result[cell]:  # 이미 더 짧은 경로로 확정된 힙 구버전 항목
            continue
        col, row = cell  # 현재 열·행
        for dc, dr in _NEIGHBORS:  # 8방향
            nxt = (col + dc, row + dr)  # 이웃 셀
            if not passable(*nxt):  # 통행 불가(*=col, row 풀기)
                continue
            if dc and dr and not (passable(col + dc, row) and passable(col, row + dr)):  # 대각
                continue  # 코너컷
            total = dist + math.hypot(dc, dr) * resolution  # 직교 1칸, 대각 √2칸
            if total < result.get(nxt, math.inf):  # 첫 방문 또는 단축
                result[nxt] = total  # 거리 갱신
                heapq.heappush(heap, (total, nxt))  # 낮춤 대신 재삽입
    return result  # 시작 셀 기준 거리표


class CoverageGrid:
    """여러 로봇 공유 관측 기록·장애물·예약 + 다음 시점 선택 엔진.

    주의: 내부 lock 없음 -> 동시 접근은 호출자가 보호.
    """

    def __init__(
        self,
        origin_x: float,  # 셀 (0,0) 바깥 모서리 map X(m), 원점 회전 0 가정
        origin_y: float,  # 같은 모서리 map Y(m)
        resolution: float,  # 셀 한 변(m), 양수
        width: int,  # 열 수
        height: int,  # 행 수
        floor_mask: List[bool],  # 도달 가능 바닥, 1차원 width*height(길이 미검사)
        zones: Optional[Dict[str, ZoneSpec]] = None,  # None=전체 로비 1개
        min_clearance_m: float = 0.40,  # 후보의 기본 장애물 여유(m)
        fallback_clearance_m: float = 0.30,  # 폴백 여유(m)
        candidate_spacing_m: float = 0.40,  # 후보 위치 최소 간격(m)
        candidate_yaw_steps: int = 8,  # 위치당 방향 수(8=45°)
        doorway_margin_m: float = 0.25,  # 문턱 여백(m), 여기선 저장만
        camera_fov_deg: float = 60.0,  # 수평 화각(deg)
        camera_min_range_m: float = 0.70,  # 관측 최소 거리(m)
        camera_max_range_m: float = 1.60,  # 관측 최대 거리(m)
        required_seen_sec: float = 1.5,  # 셀 확정 누적 시간(s)
        max_linear_vel_mps: float = 0.30,  # 누적 허용 선속도(m/s), 블러 방지
        max_angular_vel_radps: float = 0.60,  # 누적 허용 각속도(rad/s)
        nav_v_max_mps: float = 0.26,  # 이동 시간 추정 속도(m/s), 양수
        nav_w_max_radps: float = 1.0,  # 회전 시간 추정 속도(rad/s), 양수
        dwell_sec: float = 1.5,  # 도착 후 정지 관찰(s)
        min_gain_cells: int = 3,  # 최소 신규 셀(1 미만=1), 3셀≈TB4 footprint 0.112 m²
        min_robot_goal_sep_m: float = 0.80,  # 타 로봇 위치·목표와 최소 이격(m)
        blocked_radius_m: float = 0.60,  # 주행 실패 차단 반경(m)
        blocked_cooldown_sec: float = 20.0,  # 1차 재시도 대기(s)
        blocked_max_retries: int = 2,  # 최대 재시도(회)
        vantage_min_range_m: float = 0.70,  # 목표 확인 시점 최소 거리(m)
        vantage_max_range_m: float = 1.50,  # 목표 확인 시점 최대 거리(m)
    ):
        """설정 저장 -> 구역 -> 빈 상태 -> 여유 거리·후보 -> 관측 가능 바닥 순 초기화."""
        self.origin_x = float(origin_x)  # 원점 X
        self.origin_y = float(origin_y)  # 원점 Y
        self.resolution = float(resolution)  # 셀 크기
        self.width = int(width)  # 열 수
        self.height = int(height)  # 행 수
        self.floor_mask = [bool(v) for v in floor_mask]  # 정적 바닥(bool 통일)
        self.min_clearance_m = float(min_clearance_m)  # 기본 여유
        self.fallback_clearance_m = float(fallback_clearance_m)  # 폴백 여유
        self.candidate_spacing_m = float(candidate_spacing_m)  # 후보 간격
        self.candidate_yaw_steps = max(1, int(candidate_yaw_steps))  # 방향 수 ≥1
        self.doorway_margin_m = float(doorway_margin_m)  # 문턱 여백
        self.camera_fov_deg = float(camera_fov_deg)  # 화각
        self.camera_min_range_m = float(camera_min_range_m)  # 최소 거리
        self.camera_max_range_m = float(camera_max_range_m)  # 최대 거리
        self.required_seen_sec = float(required_seen_sec)  # 확정 시간
        self.max_linear_vel_mps = float(max_linear_vel_mps)  # 선속도 상한
        self.max_angular_vel_radps = float(max_angular_vel_radps)  # 각속도 상한
        self.nav_v_max_mps = float(nav_v_max_mps)  # 추정 선속도
        self.nav_w_max_radps = float(nav_w_max_radps)  # 추정 각속도
        self.dwell_sec = float(dwell_sec)  # 관찰 시간
        self.min_gain_cells = int(min_gain_cells)  # 종료 기준
        self.min_robot_goal_sep_m = float(min_robot_goal_sep_m)  # 로봇 이격
        self.blocked_radius_m = float(blocked_radius_m)  # 차단 반경
        self.blocked_cooldown_sec = float(blocked_cooldown_sec)  # 쿨다운
        self.blocked_max_retries = int(blocked_max_retries)  # 재시도 상한
        self.vantage_min_range_m = float(vantage_min_range_m)  # 확인 최소 거리
        self.vantage_max_range_m = float(vantage_max_range_m)  # 확인 최대 거리

        if zones is None:  # 구역 정보 없음
            cells = {(i % self.width, i // self.width)  # 인덱스 -> (col, row)
                     for i, free in enumerate(self.floor_mask) if free}  # 바닥만
            zones = {LOBBY_ZONE_ID: ZoneSpec(LOBBY_ZONE_ID, True, cells, set(cells))}  # 로비 1개
        self.zones = zones  # 구역 ID -> ZoneSpec
        self._cell_zone = {  # 셀 -> 구역 ID 역매핑
            cell: zone_id for zone_id, spec in zones.items() for cell in spec.cells}  # O(1) 구역 조회용
        self._include_lobby = True  # 로비 탐색 여부
        self.seen_time = [0.0] * (self.width * self.height)  # 셀별 누적 관측(s)
        self._costmap_blocked: Dict[str, Set[Tuple[int, int]]] = {}  # 로봇별 점유 셀
        self.blocked_mask = [False] * (self.width * self.height)  # 점유 합집합(1차원)
        self._reserved_cells: Dict[str, Set[Tuple[int, int]]] = {}  # 로봇별 관측 예정 셀
        self._reserved_goals: Dict[str, List[Tuple[float, float]]] = {}  # 로봇별 목표 (x, y)
        self._active_zones: Dict[str, str] = {}  # 로봇별 잠금 구역
        self._blocked_entries: List[BlockedZoneEntry] = []  # 주행 실패 기록
        # 방문 완료 키 (col, row, 방향 번호): 실수 오차 회피
        self._visited_viewpoints: Set[Tuple[int, int, int]] = set()  # 완료 시점 집합
        self._clearance_m: Dict[Tuple[int, int], float] = {}  # 통행 셀별 장애물 여유(m)
        self._candidates: List[ViewpointCandidate] = []  # 후보 시점
        # (col, row, 방향 번호) -> 벽만 고려한 가시 셀
        self._static_visible: Dict[Tuple[int, int, int], Set[Tuple[int, int]]] = {}  # 정적 가시 캐시
        # (col, row, yaw) -> 실시간 장애물 반영 가시 셀
        self._dynamic_visible: Dict[Tuple[int, int, float], Set[Tuple[int, int]]] = {}  # 동적 가시 캐시
        self.coverable_cells: Set[Tuple[int, int]] = set()  # 관측 가능 바닥(완료율 분모)
        self._refresh_clearance_and_candidates()  # 후보 생성
        self._rebuild_coverable()  # 관측 가능 바닥 산출

    @classmethod  # 대체 생성자
    def from_occupancy_grid(
        cls,
        static_map: OccupancyGrid,  # 정적 지도(원점 회전 미반영)
        zones_config: Optional[dict] = None,  # zones.yaml dict
        downsample_factor: int = 4,  # factor x factor 픽셀 -> 셀 1개
        seed_xy: Optional[Tuple[float, float]] = None,  # 로봇 map (x, y)(m)
        **params,  # `__init__` 인수 + include_lobby(bool)
    ) -> 'CoverageGrid':
        """지도 다운샘플 -> 도달 가능 바닥 추출 -> 방/로비 분할 -> `CoverageGrid` 생성.

        zones_config: `{'zones': [{'zone_id', 'search_waypoints', 'safe_arrival_pose'}]}`, 점은 x, y.
        주의: 항목 형식 오류 시 `KeyError`/`TypeError`/`ValueError`.
        """
        include_lobby = bool(params.pop('include_lobby', True))  # `__init__`에 없는 인수라 분리
        factor = max(1, int(downsample_factor))  # 블록 한 변(px)
        src_w, src_h = static_map.info.width, static_map.info.height  # 원본 크기(px)
        width = (src_w + factor - 1) // factor  # 열 수(올림)
        height = (src_h + factor - 1) // factor  # 행 수(올림)
        resolution = static_map.info.resolution * factor  # 셀 한 변(m)
        origin_x = static_map.info.origin.position.x  # 원점 X
        origin_y = static_map.info.origin.position.y  # 원점 Y
        data = np.asarray(static_map.data, dtype=np.int16).reshape(src_h, src_w)  # [행, 열]
        padding = ((0, height * factor - src_h), (0, width * factor - src_w))  # 끝만 덧대 배수화
        blocks = (height, factor, width, factor)  # [블록 행, 내부 행, 블록 열, 내부 열]
        bad = np.pad((data < 0) | (data >= STATIC_MAP_OCCUPIED_MIN), padding)  # 미지·벽, 패딩 False
        pixels = np.pad(np.ones(data.shape, dtype=np.int32), padding)  # 실제 픽셀 1, 패딩 0
        free_mask = (~bad.reshape(blocks).any(axis=(1, 3))  # 블록에 미지·벽 없음
                     & (2 * pixels.reshape(blocks).sum(axis=(1, 3)) >= factor * factor))  # 실제≥절반
        labels, count = ndimage.label(free_mask.T)  # (col,row) 4-이웃(=코너컷 금지 8-이웃) 성분 번호

        def _nearest(cells, x, y):
            """`cells` 중 map `(x, y)` 최근접 셀 탐색(거리 상한·벽 무시).

            출력: `(셀, 거리 m)`, 빈 모음이면 `(None, inf)`.
            """
            def _distance(cell):
                """셀 중심 ~ `(x, y)` 직선 거리(m)."""
                return math.hypot(origin_x + (cell[0] + 0.5) * resolution - x,  # X 차
                                  origin_y + (cell[1] + 0.5) * resolution - y)  # Y 차
            best = min(sorted(cells), key=_distance, default=None)  # 동률=좌표순 첫 셀
            return best, (_distance(best) if best is not None else math.inf)  # 셀 없으면 inf

        chosen = 0  # 채택 성분 번호(0=배경, 미선택)
        if seed_xy is not None:  # 로봇 위치 우선
            free = {tuple(cell) for cell in np.argwhere(free_mask.T).tolist()}  # 자유 (col, row)
            seed, distance = _nearest(free, *seed_xy)  # 로봇 최근접 자유 셀
            if distance <= _SNAP_RADIUS_M:  # 반경 밖·빈 집합 제외
                chosen = labels[seed]  # 그 셀의 성분
        if not chosen and count:  # 시드 실패 -> 최대 성분
            chosen = int(np.argmax(np.bincount(labels.ravel())[1:])) + 1  # 배경 제외 -> +1 보정
        floor: Set[Tuple[int, int]] = (  # 도달 가능 바닥
            {tuple(cell) for cell in np.argwhere(labels == chosen).tolist()} if chosen else set())  # 선택 성분만
        floor_mask = [(c, r) in floor for r in range(height) for c in range(width)]  # 1차원화

        room_configs = (zones_config or {}).get('zones') or []  # 방 설정(None -> [])
        zones = None  # None=생성자가 로비 생성
        if room_configs and floor:  # 설정·바닥 모두 있을 때 분할
            def _distances(x, y):
                """`(x, y)` 최근접 바닥 셀에서 전체 바닥까지 측지선 거리표(m)."""
                start, _ = _nearest(floor, x, y)  # 출발 셀
                return _geodesic_distances(start, lambda c, r: (c, r) in floor, resolution)  # 바닥만

            margin_m = float(params.get('doorway_margin_m', 0.25))  # pop 아님 -> 생성자에도 전달
            best: Dict[Tuple[int, int], Tuple[float, str]] = {}  # 셀 -> (거리차 m, 방 ID)
            rooms: List[str] = []  # 처리한 방 ID
            for zone in room_configs:  # 방별 판정
                if not zone.get('search_waypoints') or not zone.get('safe_arrival_pose'):  # 누락
                    continue  # 방 분리 불가
                inner = zone['search_waypoints'][-1]  # 방 안 기준점
                outer = zone['safe_arrival_pose']  # 방 밖 기준점
                d_in = _distances(float(inner['x']), float(inner['y']))  # 안 기준 거리
                d_out = _distances(float(outer['x']), float(outer['y']))  # 밖 기준 거리
                zone_id = str(zone['zone_id'])  # ID 문자열화
                rooms.append(zone_id)  # 방 기록
                for cell in floor:  # 셀별 안/밖 판정
                    margin = d_out[cell] - d_in[cell]  # 양수=안쪽(안 기준점이 더 가까움)
                    if margin > best.get(cell, (1e-9, ''))[0]:  # 양수 + 중복 시 더 큰 방
                        best[cell] = (margin, zone_id)  # 소속 갱신
            zones = {}  # 방 ID -> ZoneSpec
            for zone_id in rooms:  # 방별 셀 정리
                cells = {c for c, (_, z) in best.items() if z == zone_id}  # 방 셀
                # 경계에서 s m 진입 시 거리차 2s -> 2*margin_m 이상이면 안쪽
                interior = {c for c in cells if best[c][0] >= 2.0 * margin_m - 1e-9}  # 문턱 여백 적용 안쪽 셀
                zones[zone_id] = ZoneSpec(zone_id, False, cells, interior or set(cells))  # 1대 전용
            lobby = floor - set(best)  # 방 밖 바닥
            zones[LOBBY_ZONE_ID] = ZoneSpec(LOBBY_ZONE_ID, True, lobby, set(lobby))  # 다중 허용

        grid = cls(origin_x, origin_y, resolution, width, height, floor_mask,  # 객체 생성
                   zones=zones, **params)
        if not include_lobby and len(grid.zones) > 1:  # 방이 있을 때만 로비 제외
            grid._include_lobby = False  # 로비 끄기
            grid._refresh_clearance_and_candidates()  # 후보 재생성
            grid._rebuild_coverable()  # 분모 재계산
        return grid  # 완성 객체

    def _to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """map `(x, y)`(m) -> `(col, row)`. 지도 밖은 범위 밖 값 그대로."""
        return (int(math.floor((x - self.origin_x) / self.resolution)),  # floor: 음수 0쪽 절삭 방지
                int(math.floor((y - self.origin_y) / self.resolution)))  # 행

    def _to_world(self, col: int, row: int) -> Tuple[float, float]:
        """`(col, row)` -> 셀 중심 map `(x, y)`(m). 범위 미검사."""
        return (self.origin_x + (col + 0.5) * self.resolution,  # 중심 X
                self.origin_y + (row + 0.5) * self.resolution)  # 중심 Y

    def _inside(self, col: int, row: int) -> bool:
        """격자 범위 안 여부. 음수 인덱스 오조회 방지용 선검사."""
        return 0 <= col < self.width and 0 <= row < self.height  # 양쪽 경계

    def _is_floor(self, col: int, row: int) -> bool:
        """정적 도달 가능 바닥 여부(격자 밖=False)."""
        return self._inside(col, row) and self.floor_mask[row * self.width + col]  # 단락 평가

    def _is_traversable(self, col: int, row: int) -> bool:
        """현재 통행 가능(정적 바닥 + 실시간 비점유) 여부. 벽 여유는 미검사."""
        return self._is_floor(col, row) and not self.blocked_mask[row * self.width + col]  # 판정

    def _nearest_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """위치가 벽·장애물에 걸려도 출발할 수 있게 통행 셀로 스냅.

        출력: `_SNAP_RADIUS_M` 안의 최근접 `(col, row)` 또는 None.
        주의: 동률은 나중 셀, 벽 너머 여부 미검사.
        """
        col, row = self._to_grid(x, y)  # 현재 셀
        if self._is_traversable(col, row):  # 통행 가능 -> 그대로
            return col, row
        reach = int(math.ceil(_SNAP_RADIUS_M / self.resolution))  # 반경(셀, 올림)
        best, best_distance = None, _SNAP_RADIUS_M  # 초기 상한=반경
        for r in range(row - reach, row + reach + 1):  # 주변 행
            for c in range(col - reach, col + reach + 1):  # 주변 열
                if not self._is_traversable(c, r):  # 통행 불가
                    continue
                wx, wy = self._to_world(c, r)  # 셀 중심
                distance = math.hypot(wx - x, wy - y)  # 요청점 거리
                if distance <= best_distance:  # 원형 반경 안 + 갱신
                    best, best_distance = (c, r), distance  # 최선 교체
        return best  # 없으면 None

    def _compute_visible_cells(
        self,
        origin_x: float,  # 카메라 map X(m)
        origin_y: float,  # 카메라 map Y(m)
        yaw: float,  # 시선 방향(rad)
        use_dynamic_obstacles: bool = True,  # True=실시간 장애물도 가림
    ) -> Set[Tuple[int, int]]:
        """카메라 부채꼴(거리·화각) 안에서 가림 없는 바닥 셀 집합.

        주의: 최소 거리 이내는 비가시, 높이 미고려, 셀 단위 근사.
        """
        check = self._is_traversable if use_dynamic_obstacles else self._is_floor  # 판정 함수 선택
        start = self._to_grid(origin_x, origin_y)  # 관측 시작 셀
        reach = int(math.ceil(self.camera_max_range_m / self.resolution)) + 1  # 탐색 창, +1 여유
        half_fov = math.radians(self.camera_fov_deg) / 2.0  # 좌우 반화각(rad)
        visible: Set[Tuple[int, int]] = set()  # 가시 셀
        for row in range(start[1] - reach, start[1] + reach + 1):  # 창의 행
            for col in range(start[0] - reach, start[0] + reach + 1):  # 창의 열
                if not check(col, row):  # 비바닥·점유
                    continue
                x, y = self._to_world(col, row)  # 대상 중심
                distance = math.hypot(x - origin_x, y - origin_y)  # 대상 거리
                if not (self.camera_min_range_m - 1e-9 <= distance  # 최소 이상(1e-9=실수 오차)
                        <= self.camera_max_range_m + 1e-9):  # 최대 이하
                    continue
                angle = _normalize_angle(math.atan2(y - origin_y, x - origin_x) - yaw)  # 정면 기준각
                if abs(angle) > half_fov + 1e-9:  # 화각 밖
                    continue
                line = _bresenham_cells(start[0], start[1], col, row)  # 시선 셀
                if not all(check(*cell) for cell in line[1:-1]):  # 양 끝 제외 중간 가림
                    continue
                if all(  # 대각 틈(양옆 벽) 투시 차단
                        a[0] == b[0] or a[1] == b[1]  # 직교 이동은 통과
                        or check(a[0], b[1]) or check(b[0], a[1])  # 대각은 옆 1칸 이상 개방
                        for a, b in zip(line, line[1:])):  # 인접 셀 쌍
                    visible.add((col, row))  # 가시 확정
        return visible  # 가시 셀 반환

    def _refresh_clearance_and_candidates(self) -> None:
        """정적 벽 + `blocked_mask` 기준 여유 거리(`_clearance_m`)·후보(`_candidates`) 재생성.

        주의: 동적 가시 캐시 폐기, 정적 캐시 재사용. 전체 재계산이라 장애물 변경 시만 호출.
        """
        reach = int(math.ceil(  # 장애물 탐색 창(셀) = 큰 여유 + 1
            max(self.min_clearance_m, self.fallback_clearance_m) / self.resolution)) + 1
        cap = reach * self.resolution  # 창 안 장애물 없을 때 값(m)
        shape = (self.height, self.width)  # (행, 열)
        traversable = (np.array(self.floor_mask, dtype=bool).reshape(shape)  # 정적 바닥
                       & ~np.array(self.blocked_mask, dtype=bool).reshape(shape))  # AND 비점유
        obstacle = np.pad(~traversable, reach, constant_values=True)  # 지도 밖 reach칸=장애물
        clearance = np.full(shape, cap)  # 상한으로 초기화
        for dc in range(-reach, reach + 1):  # 열 오프셋
            for dr in range(-reach, reach + 1):  # 행 오프셋
                if not (dc or dr):  # 자기 셀
                    continue
                gap = (math.hypot(max(abs(dc) - 0.5, 0.0), max(abs(dr) - 0.5, 0.0))  # 반 칸 차감
                       * self.resolution)  # 내 중심 -> 장애물 가장자리(m)
                hit = obstacle[reach + dr:reach + dr + self.height,  # (dc, dr) 떨어진 셀이
                               reach + dc:reach + dc + self.width]  # 장애물인가, [행, 열] 일괄
                clearance[hit] = np.minimum(clearance[hit], gap)  # 해당 셀만 최솟값
        rows, cols = np.nonzero(traversable)  # 통행 셀의 (행들, 열들)
        self._clearance_m = dict(zip(  # (col, row) -> 여유(m)
            zip(cols.tolist(), rows.tolist()), clearance[rows, cols].tolist()))  # 키·값 짝짓기
        self._dynamic_visible = {}  # 동적 캐시 폐기
        self._candidates = []  # 후보 초기화
        for zone_id, spec in self.zones.items():  # 구역별
            if zone_id == LOBBY_ZONE_ID and not self._include_lobby:  # 로비 제외
                continue
            grade = {  # 셀 -> (안쪽, 기본 여유 충족) 등급
                c: (c in spec.interior_cells,  # 안쪽
                    self._clearance_m[c] >= self.min_clearance_m - 1e-9)  # 기본 여유
                for c in spec.cells  # 구역 셀
                if self._clearance_m.get(c, 0.0) >= self.fallback_clearance_m - 1e-9}  # 점유=0 제외
            chosen: List[Tuple[int, int]] = []  # 채택 위치
            for cell in sorted(grade, key=lambda c: (c[1], c[0])):  # 행->열 순 고정
                if any(grade[o] == grade[cell]  # 같은 등급끼리만(낮은 등급의 밀어내기 방지)
                       and math.hypot(cell[0] - o[0], cell[1] - o[1]) * self.resolution  # 간격(m)
                       < self.candidate_spacing_m - 1e-9  # 너무 가까움
                       for o in chosen):  # 기채택 위치와 비교
                    continue
                chosen.append(cell)  # 위치 채택
                x, y = self._to_world(*cell)  # 셀 중심
                for step in range(self.candidate_yaw_steps):  # 방향별 후보
                    yaw = _normalize_angle(2.0 * math.pi * step / self.candidate_yaw_steps)  # 균등
                    key = (cell[0], cell[1], step)  # 정적 캐시 키
                    if key not in self._static_visible:  # 벽 불변 -> 1회만 계산
                        self._static_visible[key] = self._compute_visible_cells(  # 벽만 고려
                            x, y, yaw, use_dynamic_obstacles=False)
                    self._candidates.append(ViewpointCandidate(  # 후보 등록
                        cell[0], cell[1], x, y, yaw, zone_id, grade[cell][0],  # 위치·방향·구역·안쪽
                        self._clearance_m[cell], self._static_visible[key]))  # 여유·가시 셀

    def _selectable(
        self, candidates: List[ViewpointCandidate],  # 동일 구역 후보
    ) -> List[ViewpointCandidate]:
        """방 안쪽 우선 + 기본 여유 우선, 못 보는 셀만 폴백 후보로 보충.

        주의: 기본 여유 후보가 없으면 대상 전체. 입력 목록을 그대로 반환할 수 있음.
        """
        if not candidates:  # 후보 없음
            return []
        spec = self.zones[candidates[0].zone_id]  # 첫 후보 구역=전체 구역
        if not spec.allow_multi_robot:  # 독립 방
            pool = [c for c in candidates if c.is_interior] or candidates  # 안쪽 우선
        else:
            pool = candidates  # 로비는 전체
        wide = [c for c in pool if c.clearance_m >= self.min_clearance_m - 1e-9]  # 기본 여유
        if not wide:  # 전부 폴백
            return pool
        all_covered: Set[Tuple[int, int]] = set()  # 폴백 포함 가시 바닥
        for cand in pool:  # 전체 후보
            all_covered |= self._visible_now(cand) & spec.cells  # 자기 구역만 합집합
        wide_covered: Set[Tuple[int, int]] = set()  # 기본 여유만의 가시 바닥
        for cand in wide:  # 기본 여유 후보
            wide_covered |= self._visible_now(cand) & spec.cells  # 합집합
        missing = all_covered - wide_covered  # 폴백으로만 보이는 셀
        if len(missing) < max(1, self.min_gain_cells):  # 보충 가치 없음
            return wide
        extra = [  # 보충 후보
            c for c in pool  # 대상 중
            if c.clearance_m < self.min_clearance_m - 1e-9  # 폴백 여유이면서
            and (self._visible_now(c) & missing)  # 누락 셀을 보는 것
        ]
        return wide + extra  # 기본 + 보충

    def _rebuild_coverable(self) -> None:
        """선택 가능 후보가 자기 구역에서 보는 셀의 합집합 -> `coverable_cells`.

        안 보이는 구석을 분모에서 빼야 100% 도달 가능. 벽만 고려, 로비→방 시야는 미합산.
        """
        self.coverable_cells = set()  # 초기화
        for zone_id, spec in self.zones.items():  # 구역별
            for cand in self._selectable(  # 선택 규칙 통과분
                    [c for c in self._candidates if c.zone_id == zone_id]):  # 해당 구역
                self.coverable_cells |= cand.visible_cells & spec.cells  # 누적

    def _visible_now(self, cand: ViewpointCandidate) -> Set[Tuple[int, int]]:
        """후보의 현재 장애물 기준 가시 셀(캐시).

        주의: 캐시 원본 반환 -> 수정 금지.
        """
        if not any(self.blocked_mask):  # 점유 셀 없음
            return cand.visible_cells  # 정적 결과 재사용
        key = (cand.col, cand.row, cand.yaw)  # 동적 캐시 키
        if key not in self._dynamic_visible:  # 미계산
            self._dynamic_visible[key] = self._compute_visible_cells(  # 실시간 가림 반영
                cand.x, cand.y, cand.yaw, use_dynamic_obstacles=True)
        return self._dynamic_visible[key]  # 캐시 값

    def update_costmap(self, robot_ns: str, costmap: OccupancyGrid) -> None:
        """로봇의 `global_costmap` 장애물(>=100)을 반영해 `blocked_mask` 갱신.

        마스크가 바뀔 때만 후보 재계산, 비워진 셀을 보는 방문 시점은 재개방.
        주의: `coverable_cells`는 재계산 안 함.
        """
        info = costmap.info  # 지도 크기·해상도
        cells: Set[Tuple[int, int]] = set()  # 이 로봇의 점유 바닥
        lethal = np.flatnonzero(  # LETHAL의 1차원 인덱스
            np.asarray(costmap.data, dtype=np.int16) >= COSTMAP_LETHAL_MIN)  # 팽창 99 제외, 실물 장애물만
        for index in lethal.tolist():  # 점유 픽셀별
            x, y = _grid_to_world(costmap, index % info.width, index // info.width)  # 열·행 -> map
            cell = self._to_grid(x, y)  # 커버리지 셀로 투영
            if self._is_floor(*cell):  # 바닥 위만
                cells.add(cell)  # 점유 기록
        self._costmap_blocked[robot_ns] = cells  # 이 로봇분 교체
        mask = [False] * (self.width * self.height)  # 새 합집합
        for blocked in self._costmap_blocked.values():  # 전 로봇
            for col, row in blocked:  # 점유 셀
                mask[row * self.width + col] = True  # 표시
        if mask != self.blocked_mask:  # 변화 있을 때만
            unblocked = {  # 새로 비워진 셀
                (index % self.width, index // self.width)  # (col, row)
                for index, (old, new) in enumerate(zip(self.blocked_mask, mask))  # 이전/이후 비교
                if old and not new}  # 점유 -> 해제
            self.blocked_mask = mask  # 적용
            if unblocked:  # 재개방 대상 있음
                self._visited_viewpoints = {  # 무관한 방문 기록만 유지
                    entry for entry in self._visited_viewpoints  # 기존 기록 중
                    if not self._static_visible.get(entry, set()) & unblocked}  # 시야 안 겹침
            self._refresh_clearance_and_candidates()  # 여유·후보 갱신

    def mark_visible(
        self,
        x: float,  # 로봇 map X(m)
        y: float,  # 로봇 map Y(m)
        yaw: float,  # 로봇 방향(rad)
        dt: float,  # 직전 호출 후 경과(s)
        linear_vel: float = 0.0,  # 현재 선속도(m/s)
        angular_vel: float = 0.0,  # 현재 각속도(rad/s)
    ) -> int:
        """지금 보이는 셀에 `dt` 누적(불연속 합산).

        출력: 이번에 새로 확정된 셀 수. 경과 0 이하·과속이면 0.
        """
        if (dt <= 0.0 or abs(linear_vel) > self.max_linear_vel_mps  # 시간 없음·과속
                or abs(angular_vel) > self.max_angular_vel_radps):  # 과회전(상한값은 허용)
            return 0
        newly = 0  # 신규 확정 수
        for col, row in self._compute_visible_cells(x, y, yaw, True):  # 가시 셀
            was_seen = self.is_cell_seen(col, row)  # 누적 전 상태
            self.seen_time[row * self.width + col] += dt  # 누적
            if not was_seen and self.is_cell_seen(col, row):  # 이번에 확정
                newly += 1
        return newly  # 신규 확정 수

    def is_cell_seen(self, col: int, row: int) -> bool:
        """누적 시간이 `required_seen_sec` 이상(확정)인지. 격자 밖=False."""
        return (self._inside(col, row)  # 범위 선검사
                and self.seen_time[row * self.width + col] >= self.required_seen_sec - 1e-9)  # 확정

    def zone_at(self, x: float, y: float) -> str:
        """map `(x, y)`의 구역 ID, 바닥 밖이면 `''`(실시간 장애물 무관)."""
        return self._cell_zone.get(self._to_grid(x, y), '')  # 셀 -> 구역

    def is_zone_occupied_by_other(
        self,
        zone_id: str,  # 확인할 구역
        robot_ns: str,  # 요청 로봇
        other_robot_poses: Dict[str, Tuple[float, float, float]],  # {ns: (x, y, yaw)}, 자기 것 무시
    ) -> bool:
        """독립 방을 타 로봇이 잠갔거나 실제로 그 안에 있는지.

        주의: 없는 구역·다중 허용 구역은 항상 False.
        """
        spec = self.zones.get(zone_id)  # 구역 정보
        if spec is None or spec.allow_multi_robot:  # 배타 대상 아님
            return False
        if any(ns != robot_ns and zone == zone_id  # 논리 점유(잠금)
               for ns, zone in self._active_zones.items()):
            return True
        return any(ns != robot_ns and self.zone_at(pose[0], pose[1]) == zone_id  # 물리 점유
                   for ns, pose in other_robot_poses.items())

    def compute_vantage_pose(
        self,
        target_x: float,  # 확인 목표 X(m), 선반·장애물 위 가능
        target_y: float,  # 확인 목표 Y(m)
        robot_x: float,  # 로봇 X(m)
        robot_y: float,  # 로봇 Y(m)
    ) -> Optional[Tuple[float, float, float]]:
        """목표를 정면으로 볼 최단 경로 시점 계산(기본 여유 -> 폴백).

        출력: `(x, y, yaw)` 또는 None.
        주의: 화각 아닌 거리·벽 여유·직선 가림으로 판정, 상태 불변.
        """
        start = self._nearest_cell(robot_x, robot_y)  # 출발 셀
        if start is None:  # 출발 불가
            return None
        distances = _geodesic_distances(  # 로봇 기준 경로 거리
            start, self._is_traversable, self.resolution)
        target = self._to_grid(target_x, target_y)  # 목표 셀

        def _unobstructed(cell) -> bool:
            """시점 `cell` -> `target` 중간 가림 없음 여부(대각 틈 미검사)."""
            middle = _bresenham_cells(cell[0], cell[1], target[0], target[1])[1:-1]  # 중간 셀
            if not self._is_traversable(*target):  # 목표가 장애물 안
                while middle and not self._is_traversable(*middle[-1]):  # 목표에 붙은 막힘
                    middle.pop()  # 가림에서 제외
            return all(self._is_traversable(*c) for c in middle)  # 나머지 모두 개방

        for clearance in (self.min_clearance_m, self.fallback_clearance_m):  # 기본 -> 폴백
            options = []  # (경로 거리, 셀)
            for cell, path in distances.items():  # 도달 가능 셀
                if self._clearance_m.get(cell, 0.0) < clearance - 1e-9:  # 여유 부족
                    continue
                x, y = self._to_world(*cell)  # 셀 중심
                gap = math.hypot(target_x - x, target_y - y)  # 목표 직선 거리
                if (self.vantage_min_range_m <= gap <= self.vantage_max_range_m  # 거리 범위
                        and _unobstructed(cell)):  # 가림 없음
                    options.append((path, cell))  # 후보 추가
            if options:  # 이 여유에서 발견
                x, y = self._to_world(*min(options)[1])  # 최단 경로(동률=작은 셀)
                return x, y, math.atan2(target_y - y, target_x - x)  # yaw=목표 방향
        return None  # 후보 없음

    def _yaw_step(self, yaw: float) -> int:
        """yaw(rad) -> 최근접 방향 번호 `0~steps-1`(방문 키용 양자화)."""
        interval = 2.0 * math.pi / self.candidate_yaw_steps  # 방향 간격
        angle = yaw % (2.0 * math.pi)  # 음수 -> [0, 2π)
        return int(round(angle / interval)) % self.candidate_yaw_steps  # 2π -> 0번

    def mark_viewpoint_visited(self, x: float, y: float, yaw: float) -> None:
        """관찰 끝난 시점을 재선택에서 제외.

        도착 허용 오차로 미관측 셀이 남아도 무한 재선택 방지.
        주의: 장애물 해제·`reset_zones()`로 재개방 가능.
        """
        col, row = self._to_grid(x, y)  # 시점 셀
        if self._inside(col, row):  # 격자 밖 무시
            self._visited_viewpoints.add((col, row, self._yaw_step(yaw)))  # 방문 키

    def mark_temporarily_blocked(self, x: float, y: float, now_sec: float) -> bool:
        """주행 실패(`STATUS_ABORTED`) 위치에 지수 백오프 쿨다운(20 -> 40 s).

        출력: 재시도 가능 True, 횟수 초과(영구 제외) False.
        주의: `blocked_radius_m` 안 반복 실패는 합산.
        """
        entry = next(  # 반경 안 기존 기록(없으면 None)
            (e for e in self._blocked_entries  # 기록 중
             if math.hypot(e.x - x, e.y - y) <= self.blocked_radius_m), None)  # 첫 근접
        if entry is None:  # 새 위치
            col, row = self._to_grid(x, y)  # 셀
            entry = BlockedZoneEntry(col, row, x, y)  # 새 기록
            self._blocked_entries.append(entry)  # 등록
        entry.retries += 1  # 횟수 증가
        if entry.retries > self.blocked_max_retries:  # 초과
            entry.permanently_failed = True  # 영구 제외
            return False
        entry.cooldown_until_sec = (  # 해제 시각
            now_sec + self.blocked_cooldown_sec * (2 ** (entry.retries - 1)))  # 회차마다 2배
        return True

    def reserve_viewpoints(
        self,
        robot_ns: str,  # 예약 로봇
        poses: List[Tuple[float, float, float]],  # [(x, y, yaw)] (m, rad)
        active_zone: str = '',  # 잠글 방 ID, ''=해제
    ) -> None:
        """로봇 간 중복 방지: 예상 시야·목표·방 잠금 등록.

        주의: 기존 예약 덮어씀, 타 로봇 잠금 여부 미검사.
        """
        cells: Set[Tuple[int, int]] = set()  # 예약 시야
        for x, y, yaw in poses:  # 목표별
            cells |= self._compute_visible_cells(x, y, yaw, True)  # 예상 시야 합산
        self._reserved_cells[robot_ns] = cells  # 시야 예약
        self._reserved_goals[robot_ns] = [(x, y) for x, y, _ in poses]  # 목표 예약
        if active_zone:  # 잠금 지정
            self._active_zones[robot_ns] = active_zone  # 잠금
        else:
            self._active_zones.pop(robot_ns, None)  # 해제

    def release_robot(self, robot_ns: str, keep_zone_lock: bool = False) -> None:
        """로봇 예약 해제.

        통신 두절 로봇이 방 안에 남았을 수 있으면 `keep_zone_lock=True`(교착 방지).
        """
        self._reserved_cells.pop(robot_ns, None)  # 시야 예약 삭제(없어도 무오류)
        self._reserved_goals.pop(robot_ns, None)  # 목표 예약 삭제
        if not keep_zone_lock:  # 잠금 유지 아님
            self._active_zones.pop(robot_ns, None)  # 잠금 해제

    def reset_zones(self, zone_ids: Optional[List[str]] = None) -> None:
        """재탐색용 초기화: 관측 시간·차단 기록·방문 시점.

        입력: 구역 ID 목록, None=전체, []=없음.
        주의: 방문 시점은 선 위치의 구역 기준, 예약·잠금 유지.
        """
        targets = set(self.zones) if zone_ids is None else set(zone_ids)  # 대상 ID
        for zone_id in targets & set(self.zones):  # 실존 구역만
            for col, row in self.zones[zone_id].cells:  # 구역 셀
                self.seen_time[row * self.width + col] = 0.0  # 시간 0
        self._blocked_entries = [] if zone_ids is None else [  # 전체=모두 삭제
            e for e in self._blocked_entries  # 부분=대상 밖만 유지
            if self._cell_zone.get((e.col, e.row), '') not in targets]  # 셀 구역 판정
        if zone_ids is None:  # 전체
            self._visited_viewpoints.clear()  # 방문 모두 삭제
        else:
            self._visited_viewpoints = {  # 대상 밖만 유지
                entry for entry in self._visited_viewpoints  # 기존 키
                if self._cell_zone.get((entry[0], entry[1]), '') not in targets}  # (col, row) 구역

    def get_zone_stats(self) -> Dict[str, dict]:
        """구역별 진행 통계(현재 장애물에 덮인 셀 제외).

        출력: `{ID: {total_cells, visible_cells, seen_cells, ratio, allow_multi_robot}}`.
        """
        stats = {}  # 구역 ID -> 통계
        for zone_id, spec in self.zones.items():  # 구역별
            visible = [c for c in spec.cells & self.coverable_cells  # 관측 가능 중
                       if self._is_traversable(*c)]  # 미차단
            stats[zone_id] = {  # 저장
                'total_cells': len(spec.cells),  # 전체 바닥 수
                'visible_cells': len(visible),  # 관측 가능 수
                'seen_cells': sum(1 for c in visible if self.is_cell_seen(*c)),  # 확정 수
                'ratio': self.coverage_ratio(zone_id),  # 완료율
                'allow_multi_robot': spec.allow_multi_robot,  # 다중 허용
            }
        return stats  # 전체 통계

    def coverage_ratio(self, zone_id: Optional[str] = None) -> float:
        """확정 셀 / 현재 통행 가능한 관측 대상 셀(0.0~1.0).

        입력: None=전체. 대상 없음(없는 ID 포함)=1.0.
        주의: 장애물 변화로 비율 등락 가능.
        """
        cells = self.coverable_cells  # 기본=전체
        if zone_id is not None:  # 구역 지정
            spec = self.zones.get(zone_id)  # 구역 정보
            cells = cells & spec.cells if spec else set()  # 없으면 빈 집합
        open_cells = [c for c in cells if self._is_traversable(*c)]  # 분모: 미차단
        if not open_cells:  # 0 나눗셈 방지
            return 1.0
        return sum(1 for c in open_cells if self.is_cell_seen(*c)) / len(open_cells)  # 비율

    def select_next_batch(
        self,
        robot_ns: str,  # 요청 로봇
        robot_pose: Tuple[float, float, float],  # 현재 (x, y, yaw) (m, rad)
        other_robot_poses: Dict[str, Tuple[float, float, float]],  # 로봇별 자세, 자기 것 무시
        priority_zones: List[str],  # 우선 구역(앞이 높음)
        current_locked_zone: str = '',  # 직전 잠금 방, ''=없음
        now_sec: float = 0.0,  # 쿨다운 판정 시각(s)
        batch_size: int = 2,  # 최대 시점 수(1 미만=1)
    ) -> Tuple[List[Tuple[float, float, float, str]], str]:
        """탐욕 선택(점수=신규 면적/예상 시간, m²/s): 잠금 방 -> 우선 구역 -> 전체.

        출력: `([(x, y, yaw, 관측 구역 ID)], 잠금 방 ID)`, 빈 배치=이득 후보 없음.
        주의: 반환 전에 결과를 `reserve_viewpoints()`로 등록(빈 배치=예약 해제).
        """
        others = {ns: p for ns, p in other_robot_poses.items() if ns != robot_ns}  # 타 로봇
        keep_out = [(p[0], p[1]) for p in others.values()]  # 접근 금지점: 타 로봇 위치
        other_reserved: Set[Tuple[int, int]] = set()  # 타 로봇 예약 시야
        for ns, goals in self._reserved_goals.items():  # 로봇별 예약
            if ns != robot_ns:  # 타 로봇만
                keep_out.extend(goals)  # 목표도 금지점
                other_reserved |= self._reserved_cells.get(ns, set())  # 시야 합침
        excluded = [e for e in self._blocked_entries  # 현재 차단 기록
                    if e.permanently_failed or now_sec < e.cooldown_until_sec]  # 영구·쿨다운 중

        def _usable(cand: ViewpointCandidate) -> bool:
            """방문 완료·차단 반경·타 로봇 이격 필터(True=선택 가능)."""
            key = (cand.col, cand.row, self._yaw_step(cand.yaw))  # 방문 키
            if key in self._visited_viewpoints:  # 방문 완료
                return False
            if any(math.hypot(cand.x - e.x, cand.y - e.y) <= self.blocked_radius_m  # 차단 반경
                   for e in excluded):
                return False
            return all(math.hypot(cand.x - x, cand.y - y) >= self.min_robot_goal_sep_m  # 이격
                       for x, y in keep_out)

        batch: List[Tuple[float, float, float, str]] = []  # 선택 결과
        chosen_cells: Set[Tuple[int, int]] = set()  # 배치의 관측 예정 셀
        state = {'pose': robot_pose, 'locked': ''}  # 가상 자세·잠금(중첩 함수가 갱신)

        def _pick(zone_ids: List[str]) -> bool:
            """`zone_ids` 중 최고점 후보 1개를 배치에 추가(성공=True).

            구역 내부 후보 -> 없으면 문 밖 로비에서 방 들여다보기. 동점은 먼저 평가한 후보.
            주의: `batch`·`chosen_cells`·`state` 갱신.
            """

            def _score_candidate(cand, spec, distances, x, y, yaw):
                """`(x, y, yaw)` 출발 시 후보의 `(점수 m²/s, 신규 셀)`, 이득 미달=None.

                신규 = `spec` 셀 중 타 예약·배치·확정 제외.
                """
                new = {c for c in self._visible_now(cand)  # 가시 셀 중
                       if c in spec.cells and c not in other_reserved  # 대상 구역·미예약
                       and c not in chosen_cells and not self.is_cell_seen(*c)}  # 미선택·미확정
                if len(new) < max(1, self.min_gain_cells):  # 종료 기준 미달
                    return None
                path = distances[(cand.col, cand.row)]  # 경로(m)
                if path < 0.1:  # 거의 제자리
                    turn = abs(_normalize_angle(cand.yaw - yaw))  # 회전 1회
                else:
                    heading = math.atan2(cand.y - y, cand.x - x)  # 진행 방향
                    turn = (abs(_normalize_angle(heading - yaw))  # 출발 회전
                            + abs(_normalize_angle(cand.yaw - heading)))  # 도착 회전
                t_est = (path / self.nav_v_max_mps  # 이동(s)
                         + turn / self.nav_w_max_radps + self.dwell_sec)  # 회전 + 관찰
                area = len(new) * self.resolution ** 2  # 신규 면적(m²)
                return area / t_est, new

            x, y, yaw = state['pose']  # 출발 자세
            start = self._nearest_cell(x, y)  # 출발 셀
            if start is None:  # 출발 불가
                return False
            distances = _geodesic_distances(start, self._is_traversable, self.resolution)  # 1회
            best, best_score, best_new = None, 0.0, set()  # 최선 후보·점수·신규 셀
            best_zone = ''  # 최선의 관측 구역
            for zone_id in zone_ids:  # 1단계: 내부 후보
                spec = self.zones.get(zone_id)  # 구역 정보
                if spec is None or self.is_zone_occupied_by_other(zone_id, robot_ns, others):  # 불가
                    continue
                pool = self._selectable([  # 여유 규칙 적용
                    c for c in self._candidates  # 전체 후보 중
                    if c.zone_id == zone_id and (c.col, c.row) in distances])  # 구역·도달 가능
                for cand in pool:  # 후보 평가
                    if not _usable(cand):  # 필터 탈락
                        continue
                    result = _score_candidate(cand, spec, distances, x, y, yaw)  # 점수
                    if result is not None and (best is None or result[0] > best_score):  # 갱신
                        best, (best_score, best_new) = cand, result  # 최선 교체
                        best_zone = zone_id  # 관측 구역
            if best is None and self._include_lobby and LOBBY_ZONE_ID in self.zones:  # 2단계 조건
                peeks = [  # 로비 시점
                    c for c in self._candidates  # 전체 중
                    if c.zone_id == LOBBY_ZONE_ID and (c.col, c.row) in distances  # 로비·도달
                    and c.clearance_m >= self.min_clearance_m - 1e-9 and _usable(c)]  # 기본 여유
                for zone_id in zone_ids:  # 들여다볼 방
                    spec = self.zones.get(zone_id)  # 구역 정보
                    if (spec is None or spec.allow_multi_robot  # 방이 아니거나
                            or self.is_zone_occupied_by_other(zone_id, robot_ns, others)):  # 점유
                        continue
                    for cand in peeks:  # 로비 시점별
                        result = _score_candidate(cand, spec, distances, x, y, yaw)  # 방 안 평가
                        if result is not None and (best is None or result[0] > best_score):  # 갱신
                            best, (best_score, best_new) = cand, result  # 최선 교체
                            best_zone = zone_id  # 위치는 로비, 대상은 방
            if best is None:  # 후보 없음
                return False
            batch.append((best.x, best.y, best.yaw, best_zone))  # 배치 추가
            chosen_cells.update(best_new)  # 중복 계산 방지
            state['pose'] = (best.x, best.y, best.yaw)  # 다음 출발점
            if not self.zones[best_zone].allow_multi_robot:  # 방 관측
                state['locked'] = best_zone  # 방 잠금
            return True

        size = max(1, int(batch_size))  # 배치 크기
        locked = self.zones.get(current_locked_zone)  # 잠금 방 정보
        if locked is not None and not locked.allow_multi_robot:  # 1) 잠금 방
            while len(batch) < size and _pick([current_locked_zone]):  # 채우기
                pass
        if not batch:  # 2) 우선 구역
            for zone_id in priority_zones:  # 우선순위순
                while len(batch) < size and _pick([zone_id]):  # 한 구역에서 채우기
                    pass
                if batch:  # 확보 시 종료
                    break
        if not batch:  # 3) 전체
            while len(batch) < size:  # 채우기
                if not _pick([state['locked']] if state['locked'] else list(self.zones)):  # 방 고정
                    break
        self.reserve_viewpoints(robot_ns, [p[:3] for p in batch], state['locked'])  # p[:3]=자세
        return batch, state['locked']  # 배치, 잠금 방

    def to_occupancy_grid(self, frame_id: str = 'map', stamp=None) -> OccupancyGrid:
        """RViz `/navigation/coverage_map`용 상태 지도 생성(발행은 호출자).

        값: -1=벽·장애물, 0=미탐색, 50=예약, 100=완료(예약보다 우선).
        """
        msg = OccupancyGrid()  # 빈 메시지
        msg.header.frame_id = frame_id  # 좌표 프레임
        if stamp is not None:  # 시각 지정 시
            msg.header.stamp = stamp  # 시각 기록
        msg.info.resolution = self.resolution  # 셀 크기
        msg.info.width = self.width  # 열 수
        msg.info.height = self.height  # 행 수
        msg.info.origin.position.x = self.origin_x  # 원점 X
        msg.info.origin.position.y = self.origin_y  # 원점 Y
        msg.info.origin.orientation.w = 1.0  # 회전 없음
        reserved: Set[Tuple[int, int]] = set().union(*self._reserved_cells.values())  # 전 로봇 예약
        data = []  # 1차원 표시값
        for row in range(self.height):  # 행
            for col in range(self.width):  # 열
                if not self._is_traversable(col, row):  # 벽·미지·장애물
                    data.append(-1)
                elif self.is_cell_seen(col, row):  # 완료
                    data.append(100)
                else:
                    data.append(50 if (col, row) in reserved else 0)  # 예약/미탐색
        msg.data = data  # 값 저장
        return msg  # 완성 메시지
