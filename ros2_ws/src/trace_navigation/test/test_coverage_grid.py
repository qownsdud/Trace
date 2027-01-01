"""`CoverageGrid`·`CoverageNode` 시험 12종(S1~S12). ROS 통신은 S9만 사용.

셀=(col,row), 자세=(map x·y m, yaw rad), 배치=목표 (x,y,yaw,zone_id) 목록.
통과는 시뮬레이션·모의 결과이며 실물 검증 아님.
"""
from functools import partial  # 콜백 인자 고정
import json  # 명령 JSON 생성
import math  # 각도·거리 계산
import os  # 경로·프로세스 번호
import threading  # 실행기 스레드
import time  # 대기 제한 시간
from typing import Dict, List, Tuple  # 타입 표기

from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TransformStamped  # 좌표·TF
from nav2_msgs.action import NavigateToPose  # 순정 Nav2 액션
from nav_msgs.msg import OccupancyGrid  # 지도(0 자유, 100 점유, -1 미지)
import pytest  # 테스트 도구
import rclpy  # ROS 2 파이썬 클라이언트
from rclpy.action import ActionServer, CancelResponse  # 모의 액션 서버
from rclpy.callback_groups import ReentrantCallbackGroup  # 콜백 동시 실행
from rclpy.executors import MultiThreadedExecutor  # 다중 스레드 실행기
from rclpy.node import Node  # 모의 서버 노드
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # QoS
from std_msgs.msg import String  # 명령 메시지
from tf2_msgs.msg import TFMessage  # 로봇별 TF
from trace_navigation.coverage_grid import CoverageGrid, LOBBY_ZONE_ID  # 검증 대상 격자 엔진
from trace_navigation.coverage_node import CoverageNode  # 검증 대상 노드
import yaml  # map.yaml·zones.yaml 읽기

BRINGUP_DIR = os.path.abspath(  # 소스 트리의 trace_bringup
    os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'trace_bringup'))  # test/→src/
MAP_YAML = os.path.join(BRINGUP_DIR, 'maps', 'map.yaml')  # 실제 지도 설정
ZONES_YAML = os.path.join(BRINGUP_DIR, 'config', 'zones.yaml')  # 실제 구역 설정


def load_real_map_occupancy_grid() -> OccupancyGrid:
    """실제 지도(`MAP_YAML`)를 `OccupancyGrid`로 변환.

    주의: 고정 임계값(50, 220) 사용, map_server와 경계 픽셀 판정이 다를 수 있음.
    """
    import numpy as np  # 격자 변환 배열 연산
    from PIL import Image  # 표준 PGM 이미지 로더

    with open(MAP_YAML, encoding='utf-8') as stream:  # 지도 설정 열기
        meta = yaml.safe_load(stream)  # 해상도·원점·이미지 이름
    with Image.open(os.path.join(os.path.dirname(MAP_YAML), meta['image'])) as img:  # yaml 기준 경로
        pixels = np.flipud(np.asarray(img.convert('L'), dtype=np.uint8))  # 회색조, 첫 행=아래
    height, width = pixels.shape  # 지도 크기(셀)
    grid = OccupancyGrid()  # 빈 지도 메시지
    grid.header.frame_id = 'map'  # 좌표계
    grid.info.resolution = float(meta['resolution'])  # 셀 크기(m)
    grid.info.width = int(width)  # 가로 셀 수
    grid.info.height = int(height)  # 세로 셀 수
    grid.info.origin.position.x = float(meta['origin'][0])  # 원점 x(m)
    grid.info.origin.position.y = float(meta['origin'][1])  # 원점 y(m)
    grid.info.origin.orientation.w = 1.0  # 회전 없음
    occ = np.where(pixels < 50, 100, np.where(pixels > 220, 0, -1))  # 벽/자유/미지
    grid.data = occ.ravel().tolist()  # 행 우선 1차원 int 목록
    return grid  # 변환한 지도


def load_zones_config(path: str) -> dict:
    """`path`의 구역 yaml을 dict로 반환(파일 없으면 예외)."""
    with open(path, encoding='utf-8') as stream:  # UTF-8로 열기
        return yaml.safe_load(stream)  # 안전한 파싱


class _MinimalNav2Harness(Node):
    """S9용 최소 모의 Nav2: 로봇별 이동 액션·TF·AMCL, 정적 지도.

    주의: 직선 보간 이동뿐이며 costmap·회피·복구는 없음.
    """

    def __init__(self, map_msg: OccupancyGrid, starts: Dict[str, Tuple[float, float, float]]):
        """`map_msg`와 `starts`(로봇→(x,y,yaw))로 서버·발행기·타이머 생성."""
        super().__init__('minimal_nav2_harness')  # 노드 생성
        self.travel_sec = 0.3  # 목표당 이동 시간 s(합성값)
        self.active_travel: Dict[str, float] = {}  # 이동 중 목표의 소요 시간
        self.canceled_goals = 0  # 취소된 목표 수
        self._poses = dict(starts)  # 현재 자세
        self._current: Dict[str, bytes] = {}  # 로봇별 최신 목표 ID
        self._state_lock = threading.Lock()  # 액션·타이머 스레드 공유 보호
        group = ReentrantCallbackGroup()  # 이동 중 취소 처리용
        latched = QoSProfile(  # 늦은 구독자에게도 전달
            depth=1, reliability=ReliabilityPolicy.RELIABLE,  # 1개 보관, 재전송
            durability=DurabilityPolicy.TRANSIENT_LOCAL)  # latched
        self._tf_pubs = {  # 로봇별 TF 발행기
            ns: self.create_publisher(TFMessage, f'/{ns}/tf', 100) for ns in starts}  # 큐 100
        self._amcl_pubs = {  # 로봇별 AMCL 자세 발행기
            ns: self.create_publisher(PoseWithCovarianceStamped, f'/{ns}/amcl_pose', latched)
            for ns in starts}  # 로봇 순회
        self._map_pub = self.create_publisher(OccupancyGrid, '/robot1/map', latched)  # 지도 발행기
        self._map_pub.publish(map_msg)  # 지도 1회 발행
        self._nav_servers = [  # 이동 액션 서버(목표는 기본 전부 수락)
            ActionServer(
                self, NavigateToPose, f'/{ns}/navigate_to_pose',  # 로봇별 액션 이름
                execute_callback=partial(self._execute, ns),  # 로봇 이름 고정
                cancel_callback=lambda _: CancelResponse.ACCEPT,  # 취소 항상 수락
                callback_group=group)  # 동시 실행
            for ns in starts]  # 로봇 순회
        self.create_timer(0.05, self._publish_state, callback_group=group)  # 20 Hz 상태 발행

    def _execute(self, ns: str, goal_handle):
        """로봇 `ns`를 목표까지 시간 비례로 보간 이동, 빈 Result 반환.

        주의: 취소 시 `canceled`, 같은 로봇의 새 목표 도착 시 `abort`.
        """
        goal_id = bytes(goal_handle.goal_id.uuid)  # 비교 가능한 목표 ID
        target = goal_handle.request.pose.pose  # 목표 자세
        goal_yaw = 2.0 * math.atan2(target.orientation.z, target.orientation.w)  # 평면 yaw
        travel = self.travel_sec  # 이 목표의 이동 시간
        with self._state_lock:  # 상태 갱신 보호
            self._current[ns] = goal_id  # 최신 목표 등록
            self.active_travel[ns] = travel  # 이동 중 표시
            x, y, yaw = self._poses[ns]  # 출발 자세
        turn = math.atan2(math.sin(goal_yaw - yaw), math.cos(goal_yaw - yaw))  # -π~π 최단 회전
        began = time.monotonic()  # 시작 시각
        while True:  # 취소→교체→이동 순 확인
            ratio = min(1.0, (time.monotonic() - began) / travel)  # 진행률 0~1
            with self._state_lock:  # 상태 확인 보호
                if goal_handle.is_cancel_requested:  # 취소 요청
                    self.canceled_goals += 1  # 취소 수 누적
                    goal_handle.canceled()  # CANCELED 통지, 현 위치 정지
                    break  # 이동 중단
                if self._current[ns] != goal_id:  # 새 목표에 밀림
                    goal_handle.abort()  # 실패 처리
                    break  # 이동 중단
                self._poses[ns] = (  # 보간한 현재 자세
                    x + (target.position.x - x) * ratio,  # x 선형 보간
                    y + (target.position.y - y) * ratio,  # y 선형 보간
                    yaw + turn * ratio)  # yaw 보간
                if ratio >= 1.0:  # 도착
                    goal_handle.succeed()  # 성공 처리
                    break  # 이동 종료
            time.sleep(0.02)  # TF 주기 0.05 s보다 짧게
        with self._state_lock:  # 마무리 보호
            if self._current[ns] == goal_id:  # 새 목표의 표시는 보존
                self.active_travel.pop(ns, None)  # 이동 중 표시 해제
        return NavigateToPose.Result()  # 빈 결과

    def _publish_state(self) -> None:
        """로봇별 `map->odom->base_link` TF와 같은 값의 AMCL 자세 발행."""
        with self._state_lock:  # 복사만 잠금, 발행은 밖
            poses = dict(self._poses)  # 현재 자세 사본
        stamp = self.get_clock().now().to_msg()  # 공통 시각
        for ns, (x, y, yaw) in poses.items():  # 로봇별 발행
            map_odom = TransformStamped()  # 항등 변환(추정 오차 없음)
            map_odom.header.stamp = stamp  # 시각
            map_odom.header.frame_id = 'map'  # 부모 좌표계
            map_odom.child_frame_id = 'odom'  # 자식 좌표계
            map_odom.transform.rotation.w = 1.0  # 회전 없음
            odom_base = TransformStamped()  # 현재 모의 자세
            odom_base.header.stamp = stamp  # 시각
            odom_base.header.frame_id = 'odom'  # 부모 좌표계
            odom_base.child_frame_id = 'base_link'  # 로봇 좌표계
            odom_base.transform.translation.x = float(x)  # 위치 x
            odom_base.transform.translation.y = float(y)  # 위치 y
            odom_base.transform.rotation.z = math.sin(yaw / 2.0)  # 쿼터니언 z
            odom_base.transform.rotation.w = math.cos(yaw / 2.0)  # 쿼터니언 w
            self._tf_pubs[ns].publish(TFMessage(transforms=[map_odom, odom_base]))  # TF 발행
            amcl = PoseWithCovarianceStamped()  # AMCL 자세 메시지
            amcl.header.stamp = stamp  # 시각
            amcl.header.frame_id = 'map'  # 좌표계
            amcl.pose.pose.position.x = float(x)  # 위치 x
            amcl.pose.pose.position.y = float(y)  # 위치 y
            amcl.pose.pose.orientation.z = math.sin(yaw / 2.0)  # 쿼터니언 z
            amcl.pose.pose.orientation.w = math.cos(yaw / 2.0)  # 쿼터니언 w
            amcl.pose.covariance[0] = 0.05  # x 분산 m²(합성값)
            amcl.pose.covariance[7] = 0.05  # y 분산, yaw 분산은 0
            self._amcl_pubs[ns].publish(amcl)  # 자세 발행

    def destroy_node(self) -> None:
        """액션 서버 해제 후 노드 해제(실행기 종료 뒤 호출)."""
        for server in self._nav_servers:  # 서버 순회
            server.destroy()  # 서버 해제
        super().destroy_node()  # 노드 해제


def _real_grid(with_zones: bool = True, **params) -> CoverageGrid:
    """실제 지도의 새 `CoverageGrid` 반환(시험 간 상태 분리).

    입력: `with_zones`(False면 구역 없음), `params`(생성 함수에 전달).
    """
    zones = load_zones_config(ZONES_YAML) if with_zones else None  # 무설정 시험이면 None
    return CoverageGrid.from_occupancy_grid(load_real_map_occupancy_grid(), zones, **params)  # 생성


def _open_grid(size: int = 20, wall_cells=()) -> CoverageGrid:
    """테두리가 벽인 `size`칸 정사각 합성 격자(0.2 m 셀, 구역 없음).

    입력: `wall_cells`(추가 벽 셀). 셀 거리로 결과를 손계산 가능.
    """
    mask = [0 < c < size - 1 and 0 < r < size - 1 and (c, r) not in wall_cells  # True=바닥
            for r in range(size) for c in range(size)]  # 행 우선
    return CoverageGrid(0.0, 0.0, 0.2, size, size, mask)  # 원점, 해상도, 크기, 마스크


def _costmap(size: int, cells) -> OccupancyGrid:
    """`cells`만 장애물(100)인 합성 격자용 costmap(빈 목록=제거)."""
    costmap = OccupancyGrid()  # 빈 costmap
    costmap.info.resolution = 0.2  # 셀 크기(m)
    costmap.info.width = size  # 가로 셀 수
    costmap.info.height = size  # 세로 셀 수
    data = [0] * (size * size)  # 모두 자유
    for col, row in cells:  # 장애물 셀 순회
        data[row * size + col] = 100  # 행 우선 인덱스
    costmap.data = data  # 데이터 설정
    return costmap  # 완성한 costmap


def _start_poses(grid: CoverageGrid) -> Dict[str, Tuple[float, float, float]]:
    """로비 양 끝의 두 로봇 시작 자세 dict(결정적, 실물 위치 아님)."""
    cells = sorted(grid.zones[LOBBY_ZONE_ID].cells, key=lambda c: (c[1], c[0]))  # 집합→행 우선
    return {'robot1': (*grid._to_world(*cells[0]), 0.0),  # 첫 셀(m), yaw 0
            'robot2': (*grid._to_world(*cells[-1]), math.pi)}  # 끝 셀, yaw π


def _simulate(
    grid: CoverageGrid,  # 시험 대상 격자
    robots: List[str],  # 로봇 이름 목록
    join_after: int = 0,  # 합류 시점(배치 수)
    drop_after: int = 0,  # 이탈 시점(배치 수)
) -> dict:
    """ROS 없는 사건 순서 모의(도착 후 정지 관찰만 누적, 500배치면 실패).

    입력: `join_after`/`drop_after`(합류/이탈까지 배치 수, 0=없음). `grid` 기록 변경.
    출력: time_s·distance_m·coverage·batches. 시간은 직선거리 추정, 충돌·대기 제외.
    """
    starts = _start_poses(grid)  # 시작 자세
    poses = {robots[0]: starts['robot1']}  # 참여 중인 로봇 위치
    pending = list(robots[1:])  # 아직 합류하지 않은 로봇
    if not join_after:  # 처음부터 함께 시작
        for name in pending:  # 대기 로봇 순회
            poses[name] = starts['robot2']  # 시작 위치 배정
        pending = []  # 대기 없음
    clock = {name: 0.0 for name in robots}  # 로봇별 가상 시각
    distance = 0.0  # 총 이동 거리
    locked = {name: '' for name in robots}  # 로봇별 잠금 방
    batches, idle = 0, set()  # 배정 횟수, 할 일 없는 로봇
    while len(idle) < len(poses) and batches < 500:  # 모두 할 일이 없을 때까지
        name = min((n for n in poses if n not in idle), key=lambda n: (clock[n], n))  # 가장 이른 로봇
        others = {n: p for n, p in poses.items() if n != name}  # 다른 로봇 위치
        batch, locked[name] = grid.select_next_batch(  # 반환: 목표, 잠금 방
            name, poses[name], others, [], locked[name], clock[name], 2)  # 우선 없음, 크기 2
        if not batch:  # 배정할 목표 없음
            idle.add(name)  # 유휴 표시
            if pending:  # 첫 로봇이 먼저 끝나면 바로 합류
                join_after = batches  # 합류 시점 앞당김
        else:  # 목표가 있는 경우
            idle.clear()  # 상황이 바뀌었으니 다시 확인
            batches += 1  # 배치 수 증가
            for x, y, yaw, _ in batch:  # 목표 순서대로 이동
                px, py, pyaw = poses[name]  # 현재 자세
                leg = math.hypot(x - px, y - py)  # 직선 이동 거리(추정)
                turn = abs(math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw)))  # 회전량
                clock[name] += leg / grid.nav_v_max_mps + turn / grid.nav_w_max_radps  # 가감속 무시
                clock[name] += grid.dwell_sec  # 관찰 시간
                distance += leg  # 거리 누적
                poses[name] = (x, y, yaw)  # 위치 갱신
                grid.mark_visible(x, y, yaw, grid.dwell_sec)  # 도착 후 정지 관찰
            grid.release_robot(name, keep_zone_lock=bool(locked[name]))  # 예약만 해제, 방 잠금 유지
        if pending and batches >= join_after:  # 동적 합류
            for joined in pending:  # 합류 로봇 순회
                poses[joined] = starts['robot2']  # 시작 위치
                clock[joined] = clock[robots[0]]  # 첫 로봇 시각에 맞춤
            pending = []  # 합류 완료
            idle.clear()  # 유휴 재확인
        if drop_after and batches >= drop_after and len(poses) > 1:  # 이탈
            gone = robots[-1]  # 마지막 로봇
            poses.pop(gone)  # 참여 목록에서 제거
            idle.discard(gone)  # 유휴 목록에서 제거
            grid.release_robot(gone)  # 예약·잠금 모두 해제해 인계
            drop_after = 0  # 한 번만 이탈
    assert batches < 500, '탐색이 종료되지 않았습니다.'  # 무한 반복 방지
    return {'time_s': max(clock.values()), 'distance_m': distance,  # 결과 요약
            'coverage': grid.coverage_ratio(), 'batches': batches}  # 관측률·횟수


def test_real_map_geodesic_zone_partition_and_map_only_fallback():
    """S1: 실제 지도 측지선 구역 분할(좌표 하드코딩 없음)·무설정 동작.

    방지: 벽 너머 셀 오분류, 구역 누락·중복, 구역 파일 없을 때 목표 0개.
    """
    config = load_zones_config(ZONES_YAML)  # 구역 설정
    grid = _real_grid()  # 구역 포함 격자
    assert set(grid.zones) == {'zone_a', 'zone_b', 'zone_c', LOBBY_ZONE_ID}  # 방 3개+로비
    for zone in config['zones']:  # 방별 확인
        spec = grid.zones[zone['zone_id']]  # 분할 결과
        inner = zone['search_waypoints'][-1]  # 방 안 기준점
        outer = zone['safe_arrival_pose']  # 방 밖 기준점
        assert not spec.allow_multi_robot  # 방은 1대만
        assert spec.cells and spec.interior_cells <= spec.cells  # 내부 셀은 부분집합
        assert grid.zone_at(inner['x'], inner['y']) == zone['zone_id']  # 안쪽 점 판정
        assert grid.zone_at(outer['x'], outer['y']) != zone['zone_id']  # 바깥 점 판정
    assert grid.zones[LOBBY_ZONE_ID].allow_multi_robot  # 로비는 여러 대 허용
    total = sum(len(spec.cells) for spec in grid.zones.values())  # 구역 셀 합
    assert total == sum(grid.floor_mask)  # 구역은 겹치지 않고 바닥 전체를 덮음

    plain = _real_grid(with_zones=False)  # 구역 파일이 없는 경우
    assert set(plain.zones) == {LOBBY_ZONE_ID}  # 로비 하나
    assert len(plain.zones[LOBBY_ZONE_ID].cells) == sum(plain.floor_mask)  # 전체 바닥
    batch, locked = plain.select_next_batch(  # 목표 선택
        'robot1', _start_poses(plain)['robot1'], {}, [])  # 타 로봇·우선 구역 없음
    assert batch and locked == ''  # 목표 있음, 방 잠금 없음


def test_dynamic_obstacle_occlusion_and_floor_restoration():
    """S2: 같은 자세·셀을 장애물 전/중/후 비교(가림·우회·복원).

    방지: 장애물 투시, 지나간 사람의 영구 잔존, 팽창 비용의 통로 차단.
    """
    grid = _open_grid()  # 20x20 격자
    pose = (*grid._to_world(3, 10), 0.0)  # 오른쪽을 보는 로봇
    behind = (8, 10)  # 장애물 뒤 셀
    assert behind in grid._compute_visible_cells(*pose)  # 처음엔 보임
    wall = [(6, r) for r in range(8, 13)]  # 사람처럼 시야를 가로막는 장애물
    grid.update_costmap('robot1', _costmap(20, wall))  # 장애물 반영
    assert behind not in grid._compute_visible_cells(*pose)  # 가려짐
    grid.mark_visible(*pose, 2.0)  # 2초 관찰
    assert not grid.is_cell_seen(*behind)  # 뒤쪽은 미탐색

    batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=20)  # 후보 여럿 요청
    assert any(behind in grid._compute_visible_cells(x, y, yaw) for x, y, yaw, _ in batch)  # 우회

    grid.update_costmap('robot1', _costmap(20, []))  # 장애물 제거
    assert not any(grid.blocked_mask)  # 차단 셀 없음
    assert behind in grid._compute_visible_cells(*pose)  # 다시 보임
    grid.mark_visible(*pose, 2.0)  # 다시 관찰
    assert grid.is_cell_seen(*behind)  # 관측 완료

    inflated = _costmap(20, [])  # 빈 costmap
    inflated.data[10 * 20 + 6] = 99  # 정면 (6,10)에 팽창 비용(이중 팽창 방지)
    grid.update_costmap('robot1', inflated)  # 반영
    assert not any(grid.blocked_mask)  # 장애물로 보지 않음


def test_motion_blur_guard_and_dwell_accumulation():
    """S3: 고속 중 누적 차단, 저속/정지 `1.5s` 확정(흔들린 영상 방지).

    주의: 호출 순서대로 누적. `mark_visible`은 새 확정 셀 수 반환, 속도 경계는 미검증.
    """
    grid = _open_grid()  # 합성 격자
    pose = (*grid._to_world(3, 10), 0.0)  # 관찰 자세
    assert grid.mark_visible(*pose, 2.0, linear_vel=0.5) == 0  # 0.5 m/s 거부
    assert grid.mark_visible(*pose, 2.0, angular_vel=1.0) == 0  # 1.0 rad/s 거부
    assert grid.mark_visible(*pose, 0.0) == 0  # 경과 시간 없음
    assert max(grid.seen_time) == 0.0  # 누적 없음
    assert grid.mark_visible(*pose, 0.5, linear_vel=0.1) == 0  # 누적 0.5초
    assert grid.mark_visible(*pose, 0.5) == 0  # 누적 1.0초
    assert grid.mark_visible(*pose, 0.5) > 0  # 누적 1.5초에 확정
    assert grid.coverage_ratio() > 0.0  # 커버리지 증가


def test_clearance_and_active_zone_lock_no_early_exit():
    """S4: 전 목표의 벽 여유(로비 0.40/방 0.30 m), 미완료 방 이탈 0건.

    방지: 벽 밀착 정체, 방 왕복. 1대, 순간 이동 모의.
    """
    grid = _real_grid()  # 실제 지도 격자
    pose = _start_poses(grid)['robot1']  # 시작 자세
    locked, visited, now = '', [], 0.0  # visited: 연속 중복을 뺀 방문 구역 순서
    for _ in range(500):  # 반복 상한
        batch, locked = grid.select_next_batch('robot1', pose, {}, [], locked, now)  # 목표 선택
        if not batch:  # 탐색 완료
            break  # 종료
        for x, y, yaw, zone_id in batch:  # 목표 순회
            cell = grid._to_grid(x, y)  # 목표 셀
            if zone_id == LOBBY_ZONE_ID:  # 넓은 로비
                required = grid.min_clearance_m  # 기본 여유
            else:  # 좁은 방(근거리 사각 보완)
                required = grid.fallback_clearance_m  # 폴백 여유
            assert grid._clearance_m[cell] >= required - 1e-9, (zone_id, grid._clearance_m[cell])
            if not visited or visited[-1] != zone_id:  # 구역이 바뀐 경우
                visited.append(zone_id)  # 방문 순서 기록
            grid.mark_visible(x, y, yaw, grid.dwell_sec)  # 도착 후 관찰
            pose = (x, y, yaw)  # 위치 갱신
    assert not batch  # 정상 종료
    rooms = [z for z in visited if z != LOBBY_ZONE_ID]  # 방 방문만 추출
    assert rooms and len(rooms) == len(set(rooms))  # 한 번 나온 방에는 다시 들어가지 않음


def test_room_exclusive_occupancy_and_lobby_dual_separation():
    """S5: 1방 1로봇(우선 요청도 거절), 로비 2대 0.80 m 이격·비겹침.

    방지: 방 안 교착, 두절 로봇의 방 인계. 방=실제 지도, 로비=합성 격자.
    """
    grid = _real_grid()  # 실제 지도 격자
    poses = _start_poses(grid)  # 두 로봇 자세
    first, locked = grid.select_next_batch(  # robot1이 zone_a 선점
        'robot1', poses['robot1'], {'robot2': poses['robot2']}, ['zone_a'])  # zone_a 우선
    assert first and locked == 'zone_a'  # 방 잠금
    assert grid.is_zone_occupied_by_other('zone_a', 'robot2', {})  # robot2에게는 점유 중
    second, other_locked = grid.select_next_batch(  # robot2도 같은 우선순위로 요청
        'robot2', poses['robot2'], {'robot1': poses['robot1']}, ['zone_a'])  # 같은 방 요청
    assert other_locked != 'zone_a'  # 같은 방 잠금 불가
    assert all(goal[3] != 'zone_a' for goal in second)  # 같은 방 목표 없음
    grid.release_robot('robot1', keep_zone_lock=True)  # 두절 상황: 잠금 유지
    assert grid.is_zone_occupied_by_other('zone_a', 'robot2', {})  # 여전히 점유
    grid.release_robot('robot1')  # 완전 해제
    assert not grid.is_zone_occupied_by_other('zone_a', 'robot2', {})  # 점유 해제

    lobby = _open_grid(30)  # 방 없는 넓은 로비
    a, b = (*lobby._to_world(3, 3), 0.0), (*lobby._to_world(26, 26), math.pi)  # 대각 배치
    goals_a, _ = lobby.select_next_batch('robot1', a, {'robot2': b}, [])  # robot1 목표
    reserved_a = set(lobby._reserved_cells['robot1'])  # robot1 예약 셀
    goals_b, _ = lobby.select_next_batch('robot2', b, {'robot1': a}, [])  # robot2 목표
    assert goals_a and goals_b  # 둘 다 배정
    for ax, ay, _, _ in goals_a:  # robot1 목표 순회
        for bx, by, _, _ in goals_b:  # robot2 목표 순회
            assert math.hypot(ax - bx, ay - by) >= lobby.min_robot_goal_sep_m  # 최소 이격
    for x, y, yaw, _ in goals_b:  # robot1 예약 외 새 셀이 최소치 이상
        assert len(lobby._compute_visible_cells(x, y, yaw) - reserved_a) >= lobby.min_gain_cells


def test_multi_robot_simulations_and_gain_rate_vs_bircher_comparison():
    """S6: 1대/2대/합류/이탈 모두 커버리지 0.85 이상, 2대가 1대보다 빠름.

    주의: 시간은 추정값(`pytest -s`로 확인). 이름과 달리 bircher 비교는 없음.
    """
    two = ['robot1', 'robot2']  # 2대 구성
    results = {  # 시나리오별 결과
        'single_gain_rate': _simulate(_real_grid(), ['robot1']),  # 1대
        'dual': _simulate(_real_grid(), two),  # 2대 동시
        'join': _simulate(_real_grid(), two, join_after=3),  # 중간 합류
        'drop': _simulate(_real_grid(), two, drop_after=3),  # 중간 이탈
    }
    for name, result in results.items():  # 비교표 출력
        print(f"{name}: 추정 {result['time_s']:.1f} s, 이동 {result['distance_m']:.2f} m, "  # 시간
              f"커버리지 {result['coverage']:.3f}, 배치 {result['batches']}")  # 관측률
        assert result['coverage'] >= 0.85, name  # 3셀 미만 잔여 조각 감안
    assert results['dual']['time_s'] < results['single_gain_rate']['time_s']  # 2대가 빨라야 함


def test_compute_vantage_pose_for_occupied_target():
    """S7: 선반 위 목표의 관측 시점(통행·여유·거리·정면·로봇 쪽 면) 검증.

    방지: 선반 좌표로 직접 주행, 반대편 관측. 도달 불가면 None.
    """
    shelf = {(c, r) for c in range(14, 17) for r in range(13, 17)}  # 3x4칸 선반
    grid = _open_grid(30, shelf)  # 선반이 있는 격자
    tx, ty = grid._to_world(14, 15)  # 선반 왼쪽 면
    rx, ry = grid._to_world(4, 15)  # 선반 왼쪽의 로봇
    pose = grid.compute_vantage_pose(tx, ty, rx, ry)  # 목표·로봇 위치→시점
    assert pose is not None  # 시점 존재
    vx, vy, yaw = pose  # 위치와 방향
    cell = grid._to_grid(vx, vy)  # 시점 셀
    assert grid._is_traversable(*cell)  # 통행 가능
    assert grid._clearance_m[cell] >= grid.min_clearance_m - 1e-9  # 벽 여유 확보
    # 거리 범위
    assert grid.vantage_min_range_m <= math.hypot(tx - vx, ty - vy) <= grid.vantage_max_range_m
    assert yaw == pytest.approx(math.atan2(ty - vy, tx - vx))  # 목표를 정면으로
    assert vx < tx  # 로봇 쪽 면에서 관측
    assert grid.compute_vantage_pose(100.0, 100.0, rx, ry) is None  # 도달 불가 목표


def test_temporary_blocked_cooldown_and_deferred_retry():
    """S8: ABORTED 목표의 쿨다운(20→40 s) 우회·재방문, 초과 시 영구 제외.

    방지: 즉시 무한 재시도, 1회 실패 후 폐기. 시각은 가상 `now_sec`.
    """
    grid = _open_grid()  # 합성 격자
    pose = (*grid._to_world(3, 3), 0.0)  # 로봇 자세

    def _first(now):
        """시각 `now`(s)의 첫 목표 반환(없으면 IndexError)."""
        batch, _ = grid.select_next_batch('robot1', pose, {}, [], now_sec=now, batch_size=1)  # 1개
        return batch[0]  # 첫 목표

    def _near(a, b):
        """목표 `a`, `b`가 차단 반경 안이면 True(yaw 무시, 이웃도 실패)."""
        return math.hypot(a[0] - b[0], a[1] - b[1]) <= grid.blocked_radius_m  # 반경 비교

    goal = _first(0.0)  # 최초 목표
    assert grid.mark_temporarily_blocked(goal[0], goal[1], 0.0)  # 1차 차단(20 s)
    assert not _near(_first(1.0), goal)  # 우회
    assert _first(21.0) == goal  # 20초 뒤 재선택
    assert grid.mark_temporarily_blocked(goal[0], goal[1], 21.0)  # 2차 차단
    assert not _near(_first(60.0), goal)  # 39 s 경과, 아직 차단
    assert _first(62.0) == goal  # 41 s 경과, 해제
    assert not grid.mark_temporarily_blocked(goal[0], goal[1], 62.0)  # 재시도 초과
    assert not _near(_first(1e9), goal)  # 영구 제외


def _wait(condition, timeout_sec: float, label: str) -> None:
    """`condition()`이 참일 때까지 대기(고정 sleep 대신 조건 확인).

    입력: `timeout_sec`(초과 시 AssertionError), `label`(실패 설명).
    """
    deadline = time.monotonic() + timeout_sec  # 마감 시각
    while not condition():  # 조건 충족까지 반복
        assert time.monotonic() < deadline, f'시간 초과: {label}'  # 제한 시간 확인
        time.sleep(0.05)  # CPU 점유 완화


def test_coverage_node_direct_nav2_inspect_priority_and_commands(monkeypatch):
    """S9: `CoverageNode`↔모의 Nav2: 탐색→긴급 선점→zone_c 우선→stop.

    방지: 이름 불일치, 선점·명령 미반영, 정지 후 재전송.
    주의: 상태·서버 기록으로 판정. 대기 상한 60/10 s(느린 PC 감안).
    """
    monkeypatch.setenv('ROS_DOMAIN_ID', str(60 + os.getpid() % 40))  # 실물 분리, 60~99
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')  # 로컬만 검색
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)  # discovery server 해제
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)  # 고정 peer 해제
    node, harness, helper, executor, thread = None, None, None, None, None  # 정리 대상
    starts = _start_poses(_real_grid())  # 로비 양 끝에서 시작
    rclpy.init()  # ROS 2 초기화
    try:  # 실패해도 정리
        harness = _MinimalNav2Harness(load_real_map_occupancy_grid(), starts)  # 모의 Nav2
        node = CoverageNode(parameter_overrides=[  # 시간 단축용 파라미터 덮어쓰기
            rclpy.Parameter('zones_file', value=ZONES_YAML),  # 실제 구역
            rclpy.Parameter('control_period_sec', value=0.2),  # 제어 주기
            rclpy.Parameter('publish_period_sec', value=0.5),  # 상태 발행 주기
            rclpy.Parameter('dwell_sec', value=0.3),  # 관찰 시간
        ])
        helper = rclpy.create_node('coverage_test_helper')  # 입력 발행용
        point_pub = helper.create_publisher(PointStamped, '/clicked_point', 10)  # 좌표 발행
        command_pub = helper.create_publisher(String, '/coverage/command', 10)  # 명령 발행
        executor = MultiThreadedExecutor(num_threads=8)  # 이동 중에도 타이머·취소 처리
        for item in (harness, node, helper):  # 노드 순회
            executor.add_node(item)  # 실행기에 등록
        thread = threading.Thread(target=executor.spin, daemon=True)  # 백그라운드 실행
        thread.start()  # spin 시작

        status = node.build_status_dict  # 상태 조회 함수
        _wait(lambda: status()['completed_goals'] >= 1, 60.0, '첫 탐색 시점 완료')  # 1차 목표

        _wait(lambda: point_pub.get_subscription_count() > 0, 10.0, '좌표 구독 연결')  # 유실 방지
        harness.travel_sec = 3.0  # 이동 중 선점되도록 늘림
        _wait(lambda: all(harness.active_travel.get(ns) == 3.0 and robot['state'] == 'MOVING'
                          for ns, robot in status()['robots'].items()),  # 둘 다 새 목표
              60.0, '두 로봇 이동 중')  # 대기 상한
        canceled = harness.canceled_goals  # 선점 전 취소 수
        point = PointStamped()  # 긴급 확인 좌표
        point.header.frame_id = 'map'  # 지도 좌표계
        point.point.x, point.point.y = -0.66, -0.58  # zones.yaml 안내 데스크 앞 지점
        point_pub.publish(point)  # 긴급 확인 요청
        _wait(lambda: harness.canceled_goals > canceled, 10.0, '탐색 목표 선점 취소')  # 선점
        harness.travel_sec = 0.3  # 이동 시간 복원
        _wait(lambda: status()['completed_inspects'] >= 1, 60.0, '긴급 확인 완료')  # 도착
        assert status()['failed_inspects'] == 0  # 실패 없음

        _wait(lambda: command_pub.get_subscription_count() > 0, 10.0, '명령 구독 연결')  # 연결 확인
        command_pub.publish(String(data=json.dumps(  # JSON 명령
            {'cmd': 'set_priority', 'zones': ['zone_c'], 'preempt': True})))  # 진행 목표 선점
        _wait(lambda: any(robot['goal'] and robot['goal'][3] == 'zone_c'  # goal[3]=zone_id
                          for robot in status()['robots'].values()), 60.0, '우선 구역 배정')
        assert status()['priority_zones'] == ['zone_c']  # 우선순위 반영

        command_pub.publish(String(data=json.dumps({'cmd': 'stop'})))  # 정지 명령
        _wait(lambda: status()['paused'], 10.0, '정지')  # 일시정지 확인
        time.sleep(0.6)  # 제어 3주기 동안 재배정 없어야 함
        assert all(robot['state'] == 'IDLE' for robot in status()['robots'].values())  # 모두 대기
    finally:  # 실행기→스레드→노드→rclpy 순
        if executor is not None:  # 생성된 경우
            executor.shutdown(timeout_sec=5.0)  # 실행기 종료
        if thread is not None:  # 시작한 경우
            thread.join(timeout=5.0)  # 스레드 종료 대기
        for item in (node, harness, helper):  # 노드 순회
            if item is not None:  # 생성된 노드만
                item.destroy_node()  # 노드 해제
        rclpy.try_shutdown()  # ROS 2 종료


def test_min_range_070_blind_spot_and_narrow_room_coverage():
    """S10: 비전 하한 0.70 m 사각, 좁은 방 커버리지, 긴급 확인 0.70~1.50 m.

    주의: 비율 하한 0.85/0.80은 회귀용(산정 근거 없음), 실물 비전 성능 아님.
    """
    open_grid = _open_grid()  # 1) 거리별 가시·확정(셀 0.2 m)
    pose = (*open_grid._to_world(3, 10), 0.0)  # +X 방향을 정면으로 보는 로봇
    visible = open_grid._compute_visible_cells(*pose)  # 보이는 셀
    blind_040 = (5, 10)  # 전방 0.40 m (2칸): 비전 하한 미만
    blind_060 = (6, 10)  # 전방 0.60 m (3칸): 비전 하한 미만
    valid_080 = (7, 10)  # 전방 0.80 m (4칸): 유효 구간
    valid_140 = (10, 10)  # 전방 1.40 m (7칸): 유효 구간
    far_180 = (12, 10)  # 전방 1.80 m (9칸): 최대 거리 초과

    assert blind_040 not in visible  # 근거리 사각
    assert blind_060 not in visible  # 근거리 사각
    assert valid_080 in visible  # 유효
    assert valid_140 in visible  # 유효
    assert far_180 not in visible  # 너무 멂

    open_grid.mark_visible(*pose, 2.0)  # 확정 시간(1.5 s) 이상 정지 관측
    assert not open_grid.is_cell_seen(*blind_040)  # 미완료
    assert not open_grid.is_cell_seen(*blind_060)  # 미완료
    assert open_grid.is_cell_seen(*valid_080)  # 완료
    assert open_grid.is_cell_seen(*valid_140)  # 완료
    assert not open_grid.is_cell_seen(*far_180)  # 미완료

    real = _real_grid()  # 2) 벽 여유 폴백의 좁은 방 후보 확보
    for zone_id in ('zone_a', 'zone_b', 'zone_c', LOBBY_ZONE_ID):  # 구역별 확인
        spec = real.zones[zone_id]  # 구역 소속 전체 바닥 셀
        coverable_count = len(spec.cells & real.coverable_cells)  # 선택 가능 후보 기준 가시 셀
        coverable_ratio = coverable_count / len(spec.cells)  # 관측 가능 비율
        # 구역별 값 출력
        print(f"coverable {zone_id}: {coverable_count}/{len(spec.cells)} ({coverable_ratio:.3f})")
        assert coverable_ratio >= 0.85, (zone_id, coverable_ratio)  # 하한 85%

    sim_grid = _real_grid()  # 3) 2대 모의 후 SEEN 비율
    sim_result = _simulate(sim_grid, ['robot1', 'robot2'])  # 2대 탐색
    total_floor = sum(sim_grid.floor_mask)  # 정적 도달 가능 전체 바닥 셀 수
    total_seen = sum(  # 관측 완료 셀 수
        1 for spec in sim_grid.zones.values() for cell in spec.cells  # 전 구역 셀
        if sim_grid.is_cell_seen(*cell)  # 완료만
    )
    total_seen_ratio = total_seen / total_floor  # 전체 관측 비율
    print(f"sim_total_seen: {total_seen}/{total_floor} ({total_seen_ratio:.3f}), "  # 전체
          f"time={sim_result['time_s']:.1f} s")  # 추정 시간
    assert total_seen_ratio >= 0.85, total_seen_ratio  # 하한 85%
    for room_id in ('zone_a', 'zone_b', 'zone_c'):  # 방별 확인
        spec = sim_grid.zones[room_id]  # 방 정보
        room_seen = sum(1 for cell in spec.cells if sim_grid.is_cell_seen(*cell))  # 완료 셀 수
        room_ratio = room_seen / len(spec.cells)  # 방 관측 비율
        print(f"sim_seen {room_id}: {room_seen}/{len(spec.cells)} ({room_ratio:.3f})")  # 방 값
        assert room_ratio >= 0.80, (room_id, room_ratio)  # 하한 80%

    target_x, target_y = -0.66, -0.58  # 4) 긴급 확인: zones.yaml wait_desk
    vantage = real.compute_vantage_pose(target_x, target_y, -0.714, -0.026)  # 관측 시점
    assert vantage is not None  # 시점 존재
    vantage_x, vantage_y, _ = vantage  # 시점 위치
    vantage_dist = math.hypot(target_x - vantage_x, target_y - vantage_y)  # 목표까지 거리
    print(f"vantage wait_desk: ({vantage_x:.2f}, {vantage_y:.2f}), dist={vantage_dist:.2f} m")  # 값
    assert 0.70 - 1e-9 <= vantage_dist <= 1.50 + 1e-9, vantage_dist  # 허용 거리 범위


def test_visited_guard_prevents_early_arrival_infinite_loop():
    """S11: 조기 도착 후 같은 시점 재선택 차단, 장애물 제거 시 재개방.

    방지: 잔여 셀로 인한 무한 반복, 치운 뒤 영구 미방문.
    """
    grid = _open_grid()  # 합성 격자
    pose = (*grid._to_world(3, 3), 0.0)  # 시작 위치

    def _key(x, y, yaw):
        """자세를 방문 기록 키 `(col, row, yaw_step)`로 변환(격자 형식)."""
        return (*grid._to_grid(x, y), grid._yaw_step(yaw))  # 셀+방향 단계

    def _observe_early(x, y, yaw):
        """목표 0.22 m 뒤(합성 오차)에서 2초 관찰, 방문 기록 없음."""
        grid.mark_visible(x - 0.22 * math.cos(yaw), y - 0.22 * math.sin(yaw), yaw, 2.0)  # 조기 도착

    batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=1)  # 첫 목표
    x, y, yaw, _ = batch[0]  # 목표 자세
    target = _key(x, y, yaw)  # 방문 키
    _observe_early(x, y, yaw)  # 조기 도착 관찰
    remaining = [c for c in grid._static_visible[target] if not grid.is_cell_seen(*c)]  # 미관측
    assert len(remaining) >= grid.min_gain_cells  # 가드 없으면 재선택될 조건
    grid.mark_viewpoint_visited(x, y, yaw)  # 방문 기록

    selected = {target}  # 지금까지 방문한 시점
    pose = (x, y, yaw)  # 위치 갱신
    for _ in range(500):  # 반복 상한
        batch, _ = grid.select_next_batch('robot1', pose, {}, [], batch_size=1)  # 다음 목표
        if not batch:  # 목표 소진
            break  # 종료
        x, y, yaw, _ = batch[0]  # 목표 자세
        assert _key(x, y, yaw) not in selected  # 같은 시점 재선택 금지
        selected.add(_key(x, y, yaw))  # 선택 기록
        _observe_early(x, y, yaw)  # 조기 도착 관찰
        grid.mark_viewpoint_visited(x, y, yaw)  # 방문 기록
        pose = (x, y, yaw)  # 위치 갱신
    assert not batch  # 정상 종료

    blocker = min(grid._static_visible[target])  # 대상 시점의 정적 가시 셀 1개
    other = next(  # 장애물 위치를 보지 않는 다른 시점
        key for key, cells in sorted(grid._static_visible.items())  # 키→가시 셀
        if cells and blocker not in cells)  # 무관 조건
    grid._visited_viewpoints.clear()  # 방문 기록 초기화
    grid.mark_viewpoint_visited(*grid._to_world(*target[:2]),  # 대상 시점 기록
                                2.0 * math.pi * target[2] / grid.candidate_yaw_steps)  # 단계→rad
    grid.mark_viewpoint_visited(*grid._to_world(*other[:2]),  # 비교 시점 기록
                                2.0 * math.pi * other[2] / grid.candidate_yaw_steps)  # yaw 복원
    grid.update_costmap('robot1', _costmap(20, [blocker]))  # 장애물 추가는 기록 유지
    assert grid._visited_viewpoints == {target, other}  # 둘 다 유지
    grid.update_costmap('robot1', _costmap(20, []))  # 제거하면 관련 시점만 재개방
    assert grid._visited_viewpoints == {other}  # 무관한 시점만 남음


def test_room_center_obstacle_doorway_peek_fallback():
    """S12: `zone_b` 내부 후보 소진 후 문 밖 관측(peek) 폴백, 잠금 유지.

    판정: peek 발생, 이후 전부 peek, 비율 증가. 장애물 40×40 cm는 합성값.
    """
    grid = _real_grid()  # 실제 지도 격자
    room = grid.zones['zone_b']  # 대상 방
    col = round(sum(c for c, _ in room.cells) / len(room.cells) - 0.5)  # 중앙 2칸의 시작 열
    row = round(sum(r for _, r in room.cells) / len(room.cells) - 0.5)  # 중앙 2칸의 시작 행
    costmap = OccupancyGrid()  # 커버리지 격자와 같은 좌표계
    costmap.info.resolution = grid.resolution  # 셀 크기
    costmap.info.width = grid.width  # 가로 셀 수
    costmap.info.height = grid.height  # 세로 셀 수
    costmap.info.origin.position.x = grid.origin_x  # 원점 x
    costmap.info.origin.position.y = grid.origin_y  # 원점 y
    data = [0] * (grid.width * grid.height)  # 모두 자유
    for dc in range(2):  # 0.2 m 셀 2x2 = 40x40 cm
        for dr in range(2):  # 세로 2칸
            data[(row + dr) * grid.width + col + dc] = 100  # 장애물 표시
    costmap.data = data  # 데이터 설정
    grid.update_costmap('robot1', costmap)  # 장애물 반영
    assert any(grid.blocked_mask)  # 차단 셀 존재

    def _room_ratio():
        """`zone_b` 통행 가능 셀(막힌 셀 제외) 중 관측 비율 0~1."""
        cells = [c for c in room.cells if grid._is_traversable(*c)]  # 통행 가능 셀
        return sum(1 for c in cells if grid.is_cell_seen(*c)) / len(cells)  # 완료 비율

    pose = _start_poses(grid)['robot1']  # 시작 자세
    locked = ''  # 방 잠금 없음
    phases = []  # zone_b 목표의 종류: 'inside' 또는 'peek'
    left_room = False  # zone_b 탐색을 끝냈는지 여부
    before_peek = None  # 첫 폴백 직전 비율
    after_peek = None  # 마지막 폴백 직후 비율
    for _ in range(500):  # 반복 상한
        batch, locked = grid.select_next_batch(  # zone_b 우선 목표 선택
            'robot1', pose, {}, ['zone_b'], locked, 0.0, batch_size=1)  # 시각 고정, 1개
        if not batch:  # 탐색 완료
            break  # 종료
        x, y, yaw, zone_id = batch[0]  # 목표와 구역
        is_peek = False  # 문 밖 관측 여부
        if zone_id == 'zone_b':  # 대상 방 목표
            assert not left_room  # 방을 마치기 전에는 다른 구역으로 가지 않음
            assert locked == 'zone_b'  # 방 잠금 유지
            is_peek = grid.zone_at(x, y) == LOBBY_ZONE_ID  # 로비에서 들여다보기
            if not is_peek:  # 내부 관측
                assert grid.zone_at(x, y) == 'zone_b'  # 방 안 위치
            phases.append('peek' if is_peek else 'inside')  # 종류 기록
            if is_peek and before_peek is None:  # 첫 폴백
                before_peek = _room_ratio()  # 직전 비율
        else:  # 다른 구역 목표
            left_room = True  # 방 탐색 종료
        grid.mark_visible(x, y, yaw, grid.dwell_sec)  # 도착 후 관찰
        grid.mark_viewpoint_visited(x, y, yaw)  # 방문 기록
        grid.release_robot('robot1', keep_zone_lock=bool(locked))  # 예약 해제
        if is_peek:  # 폴백이었던 경우
            after_peek = _room_ratio()  # 직후 비율
        pose = (x, y, yaw)  # 위치 갱신
    assert not batch  # 무한 루프 없이 종료
    assert 'peek' in phases, phases  # 폴백 발생
    first_peek = phases.index('peek')  # 첫 폴백 위치
    assert all(p == 'peek' for p in phases[first_peek:])  # 폴백은 내부 후보 소진 후에만
    print(f"zone_b peek: inside={first_peek}, peek={len(phases) - first_peek}, "  # 횟수
          f"ratio {before_peek:.3f} -> {after_peek:.3f}")  # 비율 변화
    assert after_peek > before_peek  # 폴백으로 비율 증가
