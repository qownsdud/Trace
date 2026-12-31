"""`CoverageGrid` 및 `CoverageCoordinatorNode` 단위·시뮬레이션·가짜 통합 테스트 모음.

검증 시나리오 (12종):
1. 실제 `map.pgm` + `zones.yaml` 측지선(Geodesic) 무-하드코딩 구역 분할 및 `zones.yaml` 없음 전역 바닥 동작
2. 벽/실시간 장애물 가림(`bresenham_cells`) 우회 관측 및 동적 장애물(사람) 제거 후 바닥 복원
3. 고속 이동/회전 시 모션 블러 방지(`seen_time` 미누적) 및 저속/정지 `1.5s` 확정
4. 계층적 벽 여유 준수(로비 `0.40 m`, 좁은 방 폴백 `0.30 m`) 및 방 내부 탐색 중 미완료 문 밖 이탈 0건(`Active-Zone Lock`)
5. 독립 방 배타 점유(`1방 = 최대 1로봇`) 및 로비 2대 동시 비겹침(`reserved` + `0.80 m` 이격)
6. 1대 단독 / 2대 동시 / 1대 진행 중 2호기 동적 합류 / 1대 이탈 인계 + Gain-Rate vs Bircher 지수 감쇠 정량 비교
7. 선반/장애물 위 특정 좌표 `compute_vantage_pose()` 안전 관측 위치·정면 yaw 역산
8. 일시 차단(`STATUS_BLOCKED`) 쿨다운 우회 탐색 후 지연 재방문 복구
9. ROS 2 `CoverageCoordinatorNode` + Fake 환경 동적 스팟 선점(`/clicked_point`), `set_priority`, 완료 검증
10. 비전 하한 `0.70 m` 근거리 사각 미완료 처리, 실제 지도 좁은 방 커버리지 및 `spot_inspect` 거리 범위 검증
11. 조기 도착으로 미관측 셀이 남아도 방문 시점 재선택 차단 및 장애물 제거 후 해당 시점 재개방
12. 좁은 방 중앙 장애물에서 내부 후보 소진 후 문 밖 들여다보기 폴백과 `Active-Zone Lock` 유지
"""
import json  # 명령 JSON 생성
import math  # 각도·거리 계산
import os  # 경로·프로세스 번호
import threading  # 실행기 스레드
import time  # 대기 제한 시간
from typing import Dict, List, Tuple  # 타입 표기

from geometry_msgs.msg import PointStamped  # 긴급 확인 좌표
from nav_msgs.msg import OccupancyGrid  # 지도 메시지
import pytest  # 테스트 도구
import rclpy  # ROS 2 파이썬 클라이언트
from rclpy.executors import MultiThreadedExecutor  # 다중 스레드 실행기
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # QoS
from std_msgs.msg import String  # 명령 메시지
from trace_navigation.coverage_coordinator_node import CoverageCoordinatorNode  # 검증 대상 노드
from trace_navigation.coverage_grid import (  # 검증 대상 격자 엔진
    CoverageGrid,
    LOBBY_ZONE_ID,
    SCORING_EXP_DECAY,
    SCORING_GAIN_RATE,
)
from trace_navigation.part1_integration_runner import FakePart1Harness, load_zones_config
import yaml  # map.yaml 읽기

BRINGUP_DIR = os.path.abspath(  # trace_bringup 패키지 폴더
    os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'trace_bringup'))
MAP_YAML = os.path.join(BRINGUP_DIR, 'maps', 'map.yaml')  # 실제 지도 설정
ZONES_YAML = os.path.join(BRINGUP_DIR, 'config', 'zones.yaml')  # 실제 구역 설정


def load_real_map_occupancy_grid() -> OccupancyGrid:
    """저장소의 실제 `map.yaml`/`map.pgm`을 ROS 2 `OccupancyGrid` 메시지로 변환한다."""
    with open(MAP_YAML, encoding='utf-8') as stream:
        meta = yaml.safe_load(stream)  # 해상도·원점·이미지 이름
    with open(os.path.join(os.path.dirname(MAP_YAML), meta['image']), 'rb') as stream:
        raw = stream.read()  # PGM 전체 바이트
    tokens, index = [], 0  # 헤더: P5, 너비, 높이, 최댓값
    while len(tokens) < 4:
        while raw[index:index + 1].isspace():
            index += 1  # 공백 건너뛰기
        if raw[index:index + 1] == b'#':  # 주석 줄 건너뛰기
            index = raw.index(b'\n', index) + 1
            continue
        end = index
        while not raw[end:end + 1].isspace():
            end += 1  # 항목 끝 찾기
        tokens.append(raw[index:end])
        index = end
    assert tokens[0] == b'P5'  # 이진 PGM만 지원
    width, height = int(tokens[1]), int(tokens[2])
    pixels = raw[index + 1:index + 1 + width * height]  # 헤더 뒤 공백 1바이트 제외
    assert len(pixels) == width * height

    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = float(meta['resolution'])
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = float(meta['origin'][0])
    grid.info.origin.position.y = float(meta['origin'][1])
    grid.info.origin.orientation.w = 1.0
    data = []  # ROS 점유값
    for row in range(height - 1, -1, -1):  # PGM은 위→아래, ROS는 아래→위
        for value in pixels[row * width:(row + 1) * width]:
            data.append(100 if value < 50 else 0 if value > 220 else -1)  # 벽/자유/미지
    grid.data = data
    return grid


def _real_grid(with_zones: bool = True, **params) -> CoverageGrid:
    """실제 지도로 커버리지 격자를 만든다."""
    zones = load_zones_config(ZONES_YAML) if with_zones else None  # 무설정 시험이면 None
    return CoverageGrid.from_occupancy_grid(load_real_map_occupancy_grid(), zones, **params)


def _open_grid(size: int = 20, wall_cells=()) -> CoverageGrid:
    """테두리가 벽인 `size`×`size` 합성 격자(0.2 m 셀)를 만든다."""
    mask = [0 < c < size - 1 and 0 < r < size - 1 and (c, r) not in wall_cells
            for r in range(size) for c in range(size)]
    return CoverageGrid(0.0, 0.0, 0.2, size, size, mask)


def _costmap(size: int, cells) -> OccupancyGrid:
    """합성 격자와 같은 좌표계의 costmap을 만든다."""
    costmap = OccupancyGrid()
    costmap.info.resolution = 0.2
    costmap.info.width = size
    costmap.info.height = size
    data = [0] * (size * size)  # 모두 자유
    for col, row in cells:
        data[row * size + col] = 100  # 지정 셀만 장애물
    costmap.data = data
    return costmap


def _start_poses(grid: CoverageGrid) -> Dict[str, Tuple[float, float, float]]:
    """로비의 양 끝 셀을 두 로봇의 시작 위치로 쓴다."""
    cells = sorted(grid.zones[LOBBY_ZONE_ID].cells, key=lambda c: (c[1], c[0]))
    return {'robot1': (*grid._to_world(*cells[0]), 0.0),
            'robot2': (*grid._to_world(*cells[-1]), math.pi)}


def _simulate(
    grid: CoverageGrid,
    robots: List[str],
    scoring_mode: str = SCORING_GAIN_RATE,
    join_after: int = 0,
    drop_after: int = 0,
) -> dict:
    """이동 중 관측은 무시하고 도착 후 정지 관찰만 누적하는 간단한 시간 시뮬레이션.

    `join_after`: 첫 로봇이 이 횟수만큼 배치를 받은 뒤 나머지 합류.
    `drop_after`: 이 횟수만큼 배치가 배정된 뒤 마지막 로봇 이탈.
    """
    starts = _start_poses(grid)
    poses = {robots[0]: starts['robot1']}  # 참여 중인 로봇 위치
    pending = list(robots[1:])  # 아직 합류하지 않은 로봇
    if not join_after:  # 처음부터 함께 시작
        for name in pending:
            poses[name] = starts['robot2']
        pending = []
    clock = {name: 0.0 for name in robots}  # 로봇별 가상 시각
    distance = 0.0  # 총 이동 거리
    locked = {name: '' for name in robots}  # 로봇별 잠금 방
    batches, idle = 0, set()
    while len(idle) < len(poses) and batches < 500:  # 모두 할 일이 없을 때까지
        name = min((n for n in poses if n not in idle), key=lambda n: (clock[n], n))
        others = {n: p for n, p in poses.items() if n != name}
        batch, locked[name] = grid.select_next_batch(
            name, poses[name], others, [], locked[name], clock[name], 2, scoring_mode)
        if not batch:
            idle.add(name)
            if pending:  # 첫 로봇이 먼저 끝나면 바로 합류
                join_after = batches
        else:
            idle.clear()  # 상황이 바뀌었으니 다시 확인
            batches += 1
            for x, y, yaw, _ in batch:
                px, py, pyaw = poses[name]
                leg = math.hypot(x - px, y - py)  # 직선 이동 거리(추정)
                turn = abs(math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw)))
                clock[name] += leg / grid.nav_v_max_mps + turn / grid.nav_w_max_radps
                clock[name] += grid.dwell_sec
                distance += leg
                poses[name] = (x, y, yaw)
                grid.mark_visible(x, y, yaw, grid.dwell_sec)  # 도착 후 정지 관찰
            grid.release_robot(name, keep_zone_lock=bool(locked[name]))
        if pending and batches >= join_after:  # 동적 합류
            for joined in pending:
                poses[joined] = starts['robot2']
                clock[joined] = clock[robots[0]]
            pending = []
            idle.clear()
        if drop_after and batches >= drop_after and len(poses) > 1:  # 이탈
            gone = robots[-1]
            poses.pop(gone)
            idle.discard(gone)
            grid.release_robot(gone)  # 예약·잠금 모두 해제해 인계
            drop_after = 0
    assert batches < 500, '탐색이 종료되지 않았습니다.'
    return {'time_s': max(clock.values()), 'distance_m': distance,
            'coverage': grid.coverage_ratio(), 'batches': batches}


def test_real_map_geodesic_zone_partition_and_map_only_fallback():
    """시나리오 1: 실제 지도 측지선 구역 분할 및 `zones.yaml` 없는 무설정 로비 전역 바닥 동작."""
    config = load_zones_config(ZONES_YAML)
    grid = _real_grid()
    assert set(grid.zones) == {'zone_a', 'zone_b', 'zone_c', LOBBY_ZONE_ID}
    for zone in config['zones']:
        spec = grid.zones[zone['zone_id']]
        inner = zone['search_waypoints'][-1]  # 방 안 기준점
        outer = zone['safe_arrival_pose']  # 방 밖 기준점
        assert not spec.allow_multi_robot
        assert spec.cells and spec.interior_cells <= spec.cells
        assert grid.zone_at(inner['x'], inner['y']) == zone['zone_id']
        assert grid.zone_at(outer['x'], outer['y']) != zone['zone_id']
    assert grid.zones[LOBBY_ZONE_ID].allow_multi_robot
    total = sum(len(spec.cells) for spec in grid.zones.values())
    assert total == sum(grid.floor_mask)  # 구역은 겹치지 않고 바닥 전체를 덮음

    plain = _real_grid(with_zones=False)  # 구역 파일이 없는 경우
    assert set(plain.zones) == {LOBBY_ZONE_ID}
    assert len(plain.zones[LOBBY_ZONE_ID].cells) == sum(plain.floor_mask)
    batch, locked = plain.select_next_batch(
        'robot1', _start_poses(plain)['robot1'], {}, [])
    assert batch and locked == ''


def test_dynamic_obstacle_occlusion_and_floor_restoration():
    """시나리오 2: 장애물 뒤 미탐색 바닥 유지·우회 시점 선택 및 장애물 제거 후 바닥 복원."""
    grid = _open_grid()
    pose = (*grid._to_world(3, 10), 0.0)  # 오른쪽을 보는 로봇
    behind = (8, 10)  # 장애물 뒤 셀
    assert behind in grid._compute_visible_cells(*pose)
    wall = [(6, r) for r in range(8, 13)]  # 사람처럼 시야를 가로막는 장애물
    grid.update_costmap('robot1', _costmap(20, wall))
    assert behind not in grid._compute_visible_cells(*pose)
    grid.mark_visible(*pose, 2.0)
    assert not grid.is_cell_seen(*behind)

    batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=20)
    assert any(behind in grid._compute_visible_cells(x, y, yaw) for x, y, yaw, _ in batch)

    grid.update_costmap('robot1', _costmap(20, []))  # 장애물 제거
    assert not any(grid.blocked_mask)
    assert behind in grid._compute_visible_cells(*pose)
    grid.mark_visible(*pose, 2.0)
    assert grid.is_cell_seen(*behind)

    # INSCRIBED 팽창 띠(cost=99)는 이중 팽창 방지를 위해 물리 장애물로 반영하지 않음
    inflated = _costmap(20, [])
    inflated.data[10 * 20 + 6] = 99
    grid.update_costmap('robot1', inflated)
    assert not any(grid.blocked_mask)


def test_motion_blur_guard_and_dwell_accumulation():
    """시나리오 3: 고속 이동·회전 중 누적 차단 및 저속/정지 `1.5s` 확정."""
    grid = _open_grid()
    pose = (*grid._to_world(3, 10), 0.0)
    assert grid.mark_visible(*pose, 2.0, linear_vel=0.5) == 0  # 빠른 이동
    assert grid.mark_visible(*pose, 2.0, angular_vel=1.0) == 0  # 빠른 회전
    assert grid.mark_visible(*pose, 0.0) == 0  # 경과 시간 없음
    assert max(grid.seen_time) == 0.0
    assert grid.mark_visible(*pose, 0.5, linear_vel=0.1) == 0  # 누적 0.5초
    assert grid.mark_visible(*pose, 0.5) == 0  # 누적 1.0초
    assert grid.mark_visible(*pose, 0.5) > 0  # 누적 1.5초에 확정
    assert grid.coverage_ratio() > 0.0


def test_clearance_and_active_zone_lock_no_early_exit():
    """시나리오 4: 계층적 벽 여유(로비 `0.40 m`, 좁은 방 폴백 `0.30 m`) 준수 및 방 미완료 중 문 밖 이탈 0건."""
    grid = _real_grid()
    pose = _start_poses(grid)['robot1']
    locked, visited, now = '', [], 0.0  # visited: 연속 중복을 뺀 방문 구역 순서
    for _ in range(500):
        batch, locked = grid.select_next_batch('robot1', pose, {}, [], locked, now)
        if not batch:
            break
        for x, y, yaw, zone_id in batch:
            cell = grid._to_grid(x, y)
            if zone_id == LOBBY_ZONE_ID:  # 넓은 로비는 기본 여유(0.40 m) 후보만 유지
                required = grid.min_clearance_m
            else:  # 좁은 방은 0.70 m 사각 보완 폴백(0.30 m)까지 허용
                required = grid.fallback_clearance_m
            assert grid._clearance_m[cell] >= required - 1e-9, (zone_id, grid._clearance_m[cell])
            if not visited or visited[-1] != zone_id:
                visited.append(zone_id)
            grid.mark_visible(x, y, yaw, grid.dwell_sec)
            pose = (x, y, yaw)
    assert not batch  # 정상 종료
    rooms = [z for z in visited if z != LOBBY_ZONE_ID]
    assert rooms and len(rooms) == len(set(rooms))  # 한 번 나온 방에는 다시 들어가지 않음


def test_room_exclusive_occupancy_and_lobby_dual_separation():
    """시나리오 5: 1방 1로봇 배타 점유 및 로비 2대 동시 비겹침·이격 거리 검증."""
    grid = _real_grid()
    poses = _start_poses(grid)
    first, locked = grid.select_next_batch(
        'robot1', poses['robot1'], {'robot2': poses['robot2']}, ['zone_a'])
    assert first and locked == 'zone_a'
    assert grid.is_zone_occupied_by_other('zone_a', 'robot2', {})
    second, other_locked = grid.select_next_batch(
        'robot2', poses['robot2'], {'robot1': poses['robot1']}, ['zone_a'])
    assert other_locked != 'zone_a'
    assert all(goal[3] != 'zone_a' for goal in second)
    grid.release_robot('robot1', keep_zone_lock=True)  # 두절 상황: 잠금 유지
    assert grid.is_zone_occupied_by_other('zone_a', 'robot2', {})
    grid.release_robot('robot1')  # 완전 해제
    assert not grid.is_zone_occupied_by_other('zone_a', 'robot2', {})

    lobby = _open_grid(30)  # 방 없는 넓은 로비
    a, b = (*lobby._to_world(3, 3), 0.0), (*lobby._to_world(26, 26), math.pi)
    goals_a, _ = lobby.select_next_batch('robot1', a, {'robot2': b}, [])
    reserved_a = set(lobby._reserved_cells['robot1'])
    goals_b, _ = lobby.select_next_batch('robot2', b, {'robot1': a}, [])
    assert goals_a and goals_b
    for ax, ay, _, _ in goals_a:
        for bx, by, _, _ in goals_b:
            assert math.hypot(ax - bx, ay - by) >= lobby.min_robot_goal_sep_m
    for x, y, yaw, _ in goals_b:  # 예약되지 않은 새 바닥을 최소 기준 이상 관측
        assert len(lobby._compute_visible_cells(x, y, yaw) - reserved_a) >= lobby.min_gain_cells


def test_multi_robot_simulations_and_gain_rate_vs_bircher_comparison():
    """시나리오 6: 1대/2대/동적합류/이탈인계 시뮬레이션 및 실제 지도 이득률 vs 지수 감쇠 정량 비교."""
    two = ['robot1', 'robot2']
    results = {
        'single_gain_rate': _simulate(_real_grid(), ['robot1']),
        'single_exp_decay': _simulate(_real_grid(), ['robot1'], SCORING_EXP_DECAY),
        'dual': _simulate(_real_grid(), two),
        'join': _simulate(_real_grid(), two, join_after=3),
        'drop': _simulate(_real_grid(), two, drop_after=3),
    }
    for name, result in results.items():  # 비교표 출력
        print(f"{name}: 추정 {result['time_s']:.1f} s, 이동 {result['distance_m']:.2f} m, "
              f"커버리지 {result['coverage']:.3f}, 배치 {result['batches']}")
        assert result['coverage'] >= 0.85, name  # 잔여 3셀 미만 조각을 감안한 시험 하한
    assert results['dual']['time_s'] < results['single_gain_rate']['time_s']


def test_compute_vantage_pose_for_occupied_target():
    """시나리오 7: 벽/선반 위 목표 좌표를 가림 없이 정면으로 보는 안전 시점 역산."""
    shelf = {(c, r) for c in range(14, 17) for r in range(13, 17)}  # 3x4칸 선반
    grid = _open_grid(30, shelf)
    tx, ty = grid._to_world(14, 15)  # 선반 왼쪽 면
    rx, ry = grid._to_world(4, 15)  # 선반 왼쪽의 로봇
    pose = grid.compute_vantage_pose(tx, ty, rx, ry)
    assert pose is not None
    vx, vy, yaw = pose
    cell = grid._to_grid(vx, vy)
    assert grid._is_traversable(*cell)
    assert grid._clearance_m[cell] >= grid.min_clearance_m - 1e-9
    assert grid.vantage_min_range_m <= math.hypot(tx - vx, ty - vy) <= grid.vantage_max_range_m
    assert yaw == pytest.approx(math.atan2(ty - vy, tx - vx))  # 목표를 정면으로
    assert vx < tx  # 로봇 쪽 면에서 관측
    assert grid.compute_vantage_pose(100.0, 100.0, rx, ry) is None  # 도달 불가 목표


def test_temporary_blocked_cooldown_and_deferred_retry():
    """시나리오 8: 차단 위치 쿨다운 우회 후 만료 시 지연 재방문 및 최대 횟수 초과 처리."""
    grid = _open_grid()
    pose = (*grid._to_world(3, 3), 0.0)

    def _first(now):
        """지정 시각의 첫 배정 목표를 반환한다."""
        batch, _ = grid.select_next_batch('robot1', pose, {}, [], now_sec=now, batch_size=1)
        return batch[0]

    def _near(a, b):
        """두 목표가 차단 반경 안인지 확인한다."""
        return math.hypot(a[0] - b[0], a[1] - b[1]) <= grid.blocked_radius_m

    goal = _first(0.0)
    assert grid.mark_temporarily_blocked(goal[0], goal[1], 0.0)  # 1차 차단
    assert not _near(_first(1.0), goal)
    assert _first(21.0) == goal  # 20초 뒤 재선택
    assert grid.mark_temporarily_blocked(goal[0], goal[1], 21.0)  # 2차 차단
    assert not _near(_first(60.0), goal)  # 2차 쿨다운은 40초
    assert _first(62.0) == goal
    assert not grid.mark_temporarily_blocked(goal[0], goal[1], 62.0)  # 재시도 초과
    assert not _near(_first(1e9), goal)  # 영구 제외


def _wait(condition, timeout_sec: float, label: str) -> None:
    """조건이 참이 될 때까지 기다리고 시간 초과 시 실패한다."""
    deadline = time.monotonic() + timeout_sec
    while not condition():
        assert time.monotonic() < deadline, f'시간 초과: {label}'
        time.sleep(0.05)  # CPU 점유 완화


def test_coordinator_node_dynamic_inspect_and_priority_with_fake_harness(monkeypatch):
    """시나리오 9: `CoverageCoordinatorNode` + `FakePart1Harness` 스팟 선점 및 우선순위 변경 검증."""
    # 실물 로봇과 분리: 별도 도메인, 로컬 호스트 한정, discovery server 미사용
    monkeypatch.setenv('ROS_DOMAIN_ID', str(60 + os.getpid() % 40))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    harness = FakePart1Harness(ZONES_YAML, nav_exec_duration_sec=0.5)
    node, helper, executor, thread = None, None, None, None  # 정리 대상
    rclpy.init()
    try:
        harness.start()  # 가짜 로봇 2대 실행
        node = CoverageCoordinatorNode(parameter_overrides=[
            rclpy.Parameter('zones_file', value=ZONES_YAML),
            rclpy.Parameter('control_period_sec', value=0.2),
        ])
        helper = rclpy.create_node('coverage_test_helper')  # 입력 발행용
        latched = QoSProfile(  # 지도 latched QoS
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        map_pub = helper.create_publisher(OccupancyGrid, '/robot1/map', latched)
        point_pub = helper.create_publisher(PointStamped, '/clicked_point', 10)
        command_pub = helper.create_publisher(String, '/coverage/command', 10)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.add_node(helper)
        thread = threading.Thread(target=executor.spin, daemon=True)  # 백그라운드 실행
        thread.start()
        map_pub.publish(load_real_map_occupancy_grid())  # 하네스는 정적 지도를 발행하지 않음

        def _status():
            """노드의 현재 상태 요약을 읽는다."""
            return node.build_status_dict()

        _wait(lambda: _status()['completed_routes'] >= 1, 60.0, '첫 탐색 경로 완료')

        _wait(lambda: point_pub.get_subscription_count() > 0, 10.0, '좌표 구독 연결')
        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x, point.point.y = -0.66, -0.58  # zones.yaml 안내 데스크 앞 지점
        point_pub.publish(point)
        _wait(lambda: _status()['completed_inspects'] >= 1, 60.0, '긴급 확인 완료')
        assert not _status()['failed_inspects']

        _wait(lambda: command_pub.get_subscription_count() > 0, 10.0, '명령 구독 연결')
        command_pub.publish(String(data=json.dumps(  # 우선 구역 변경
            {'cmd': 'set_priority', 'zones': ['zone_c'], 'preempt': True})))
        _wait(lambda: any(goal[3] == 'zone_c'
                          for robot in _status()['robots'].values()
                          for goal in robot['goals']), 60.0, '우선 구역 배정')
        before = _status()['completed_routes']
        _wait(lambda: _status()['completed_routes'] > before, 60.0, '우선 구역 경로 완료')
    finally:  # 실패해도 모두 정리
        if executor is not None:
            executor.shutdown(timeout_sec=5.0)
        if thread is not None:
            thread.join(timeout=5.0)
        for item in (node, helper):
            if item is not None:
                item.destroy_node()
        harness.stop()
        rclpy.try_shutdown()


def test_min_range_070_blind_spot_and_narrow_room_coverage():
    """시나리오 10: 비전 하한 `0.70 m` 근거리 사각 미완료 처리, 좁은 방 커버리지, 긴급 확인 거리 검증."""
    # 1) 합성 격자에서 거리별 가시성 및 SEEN 확정 여부 확인 (셀 크기 0.20 m)
    open_grid = _open_grid()
    pose = (*open_grid._to_world(3, 10), 0.0)  # +X 방향을 정면으로 보는 로봇
    visible = open_grid._compute_visible_cells(*pose)
    blind_040 = (5, 10)  # 전방 0.40 m (2칸): 비전 하한 미만
    blind_060 = (6, 10)  # 전방 0.60 m (3칸): 비전 하한 미만
    valid_080 = (7, 10)  # 전방 0.80 m (4칸): 유효 구간
    valid_140 = (10, 10)  # 전방 1.40 m (7칸): 유효 구간
    far_180 = (12, 10)  # 전방 1.80 m (9칸): 최대 거리 초과

    assert blind_040 not in visible
    assert blind_060 not in visible
    assert valid_080 in visible
    assert valid_140 in visible
    assert far_180 not in visible

    open_grid.mark_visible(*pose, 2.0)  # 확정 시간(1.5 s) 이상 정지 관측
    assert not open_grid.is_cell_seen(*blind_040)
    assert not open_grid.is_cell_seen(*blind_060)
    assert open_grid.is_cell_seen(*valid_080)
    assert open_grid.is_cell_seen(*valid_140)
    assert not open_grid.is_cell_seen(*far_180)

    # 2) 실제 지도에서 계층적 벽 여유 폴백이 좁은 방 커버리지 급락을 방지하는지 확인
    real = _real_grid()
    for zone_id in ('zone_a', 'zone_b', 'zone_c', LOBBY_ZONE_ID):
        spec = real.zones[zone_id]  # 구역 소속 전체 바닥 셀
        coverable_count = len(spec.cells & real.coverable_cells)  # 선택 가능 후보 기준 가시 셀
        coverable_ratio = coverable_count / len(spec.cells)
        print(f"coverable {zone_id}: {coverable_count}/{len(spec.cells)} ({coverable_ratio:.3f})")
        assert coverable_ratio >= 0.85, (zone_id, coverable_ratio)

    # 3) 2대 시뮬레이션 후 전체 바닥 및 각 방의 실제 SEEN 비율 확인
    sim_grid = _real_grid()
    sim_result = _simulate(sim_grid, ['robot1', 'robot2'])
    total_floor = sum(sim_grid.floor_mask)  # 정적 도달 가능 전체 바닥 셀 수
    total_seen = sum(
        1 for spec in sim_grid.zones.values() for cell in spec.cells
        if sim_grid.is_cell_seen(*cell)
    )
    total_seen_ratio = total_seen / total_floor
    print(f"sim_total_seen: {total_seen}/{total_floor} ({total_seen_ratio:.3f}), "
          f"time={sim_result['time_s']:.1f} s")
    assert total_seen_ratio >= 0.85, total_seen_ratio
    for room_id in ('zone_a', 'zone_b', 'zone_c'):
        spec = sim_grid.zones[room_id]
        room_seen = sum(1 for cell in spec.cells if sim_grid.is_cell_seen(*cell))
        room_ratio = room_seen / len(spec.cells)
        print(f"sim_seen {room_id}: {room_seen}/{len(spec.cells)} ({room_ratio:.3f})")
        assert room_ratio >= 0.80, (room_id, room_ratio)

    # 4) 실제 지도 안내 데스크 앞 긴급 확인 시점이 0.70~1.50 m 범위 안에 있는지 확인
    target_x, target_y = -0.66, -0.58  # zones.yaml wait_desk 기준 좌표
    vantage = real.compute_vantage_pose(target_x, target_y, -0.714, -0.026)
    assert vantage is not None
    vantage_x, vantage_y, _ = vantage
    vantage_dist = math.hypot(target_x - vantage_x, target_y - vantage_y)
    print(f"vantage wait_desk: ({vantage_x:.2f}, {vantage_y:.2f}), dist={vantage_dist:.2f} m")
    assert 0.70 - 1e-9 <= vantage_dist <= 1.50 + 1e-9, vantage_dist


def test_visited_guard_prevents_early_arrival_infinite_loop():
    """시나리오 11: 조기 도착 시 방문 시점 재선택 차단 및 장애물 제거 후 선택적 재개방."""
    grid = _open_grid()
    pose = (*grid._to_world(3, 3), 0.0)  # 시작 위치

    def _key(x, y, yaw):
        """시점의 방문 기록 키를 만든다."""
        return (*grid._to_grid(x, y), grid._yaw_step(yaw))

    def _observe_early(x, y, yaw):
        """목표보다 0.22 m 덜 들어간 곳에서만 관측한다."""
        grid.mark_visible(x - 0.22 * math.cos(yaw), y - 0.22 * math.sin(yaw), yaw, 2.0)

    batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=1)
    x, y, yaw, _ = batch[0]
    target = _key(x, y, yaw)
    _observe_early(x, y, yaw)
    remaining = [c for c in grid._static_visible[target] if not grid.is_cell_seen(*c)]
    assert len(remaining) >= grid.min_gain_cells  # 가드가 없으면 다시 고를 수 있는 상태
    grid.mark_viewpoint_visited(x, y, yaw)

    selected = {target}  # 지금까지 방문한 시점
    pose = (x, y, yaw)
    for _ in range(500):
        batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=1)
        if not batch:
            break
        x, y, yaw, _ = batch[0]
        assert _key(x, y, yaw) not in selected  # 같은 시점 재선택 금지
        selected.add(_key(x, y, yaw))
        _observe_early(x, y, yaw)
        grid.mark_viewpoint_visited(x, y, yaw)
        pose = (x, y, yaw)
    assert not batch  # 정상 종료

    blocker = min(grid._static_visible[target])  # 대상 시점이 보는 셀 하나
    other = next(  # 장애물 위치를 보지 않는 다른 시점
        key for key, cells in sorted(grid._static_visible.items())
        if cells and blocker not in cells)
    grid._visited_viewpoints.clear()
    grid.mark_viewpoint_visited(*grid._to_world(*target[:2]),
                                2.0 * math.pi * target[2] / grid.candidate_yaw_steps)
    grid.mark_viewpoint_visited(*grid._to_world(*other[:2]),
                                2.0 * math.pi * other[2] / grid.candidate_yaw_steps)
    grid.update_costmap('robot1', _costmap(20, [blocker]))  # 장애물 추가는 기록 유지
    assert grid._visited_viewpoints == {target, other}
    grid.update_costmap('robot1', _costmap(20, []))  # 제거하면 관련 시점만 재개방
    assert grid._visited_viewpoints == {other}


def test_room_center_obstacle_doorway_peek_fallback():
    """시나리오 12: `zone_b` 중앙 장애물에서 문 밖 들여다보기 폴백과 방 잠금 유지."""
    grid = _real_grid()
    room = grid.zones['zone_b']
    col = round(sum(c for c, _ in room.cells) / len(room.cells) - 0.5)  # 중앙 2칸의 시작 열
    row = round(sum(r for _, r in room.cells) / len(room.cells) - 0.5)  # 중앙 2칸의 시작 행
    costmap = OccupancyGrid()  # 커버리지 격자와 같은 좌표계
    costmap.info.resolution = grid.resolution
    costmap.info.width = grid.width
    costmap.info.height = grid.height
    costmap.info.origin.position.x = grid.origin_x
    costmap.info.origin.position.y = grid.origin_y
    data = [0] * (grid.width * grid.height)
    for dc in range(2):  # 0.2 m 셀 2x2 = 40x40 cm
        for dr in range(2):
            data[(row + dr) * grid.width + col + dc] = 100
    costmap.data = data
    grid.update_costmap('robot1', costmap)
    assert any(grid.blocked_mask)

    def _room_ratio():
        """`zone_b`의 통행 가능 바닥 중 관측 완료 비율을 구한다."""
        cells = [c for c in room.cells if grid._is_traversable(*c)]
        return sum(1 for c in cells if grid.is_cell_seen(*c)) / len(cells)

    pose = _start_poses(grid)['robot1']
    locked = ''
    phases = []  # zone_b 목표의 종류: 'inside' 또는 'peek'
    left_room = False  # zone_b 탐색을 끝냈는지 여부
    before_peek = None  # 첫 폴백 직전 비율
    after_peek = None  # 마지막 폴백 직후 비율
    for _ in range(500):
        batch, locked = grid.select_next_batch(
            'robot1', pose, {}, ['zone_b'], locked, 0.0, batch_size=1)
        if not batch:
            break
        x, y, yaw, zone_id = batch[0]
        is_peek = False
        if zone_id == 'zone_b':
            assert not left_room  # 방을 마치기 전에는 다른 구역으로 가지 않음
            assert locked == 'zone_b'
            is_peek = grid.zone_at(x, y) == LOBBY_ZONE_ID
            if not is_peek:
                assert grid.zone_at(x, y) == 'zone_b'
            phases.append('peek' if is_peek else 'inside')
            if is_peek and before_peek is None:
                before_peek = _room_ratio()
        else:
            left_room = True
        grid.mark_visible(x, y, yaw, grid.dwell_sec)
        grid.mark_viewpoint_visited(x, y, yaw)
        grid.release_robot('robot1', keep_zone_lock=bool(locked))
        if is_peek:
            after_peek = _room_ratio()
        pose = (x, y, yaw)
    assert not batch  # 무한 루프 없이 종료
    assert 'peek' in phases, phases
    first_peek = phases.index('peek')
    assert all(p == 'peek' for p in phases[first_peek:])  # 폴백은 내부 후보 소진 후에만
    print(f"zone_b peek: inside={first_peek}, peek={len(phases) - first_peek}, "
          f"ratio {before_peek:.3f} -> {after_peek:.3f}")
    assert after_peek > before_peek
