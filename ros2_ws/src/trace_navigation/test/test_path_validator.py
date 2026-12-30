"""`PathValidator` 단위 테스트 (`NAV-F05`, costmap 우선/map 폴백, 벽 넘음 스냅 차단, 스위치)."""
import time
import uuid

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.srv import ValidatePath

from trace_navigation.navigation_node import TraceNavigationNode
from trace_navigation.path_validator import bresenham_cells, validate_points_against_grid

WIDTH = 40  # 격자 가로 셀 수
HEIGHT = 20  # 격자 세로 셀 수
RES = 0.1  # 셀 크기(m)


def _grid(occupied_cols=(), occupied_cells=()) -> OccupancyGrid:
    """지정한 세로줄과 셀을 점유(100)로 채운 격자를 만든다."""
    grid = OccupancyGrid()
    grid.info.width = WIDTH
    grid.info.height = HEIGHT
    grid.info.resolution = RES
    data = [0] * (WIDTH * HEIGHT)
    for col in occupied_cols:
        for row in range(HEIGHT):
            data[row * WIDTH + col] = 100
    for col, row in occupied_cells:
        data[row * WIDTH + col] = 100
    grid.data = data
    return grid


def _point(col: int, row: int) -> Point:
    """셀 중심의 map 좌표 점을 만든다."""
    return Point(x=(col + 0.5) * RES, y=(row + 0.5) * RES)


def test_bresenham_cells():
    """직선 셀 목록의 시작·끝과 연속성을 확인한다."""
    cells = bresenham_cells(0, 0, 5, 2)
    assert cells[0] == (0, 0)
    assert cells[-1] == (5, 2)
    assert len(cells) == 6


def test_free_cells_preserve_order():
    """자유 셀 좌표는 순서와 값을 그대로 유지한다."""
    points = [_point(30, 10), _point(5, 5), _point(20, 15)]
    valid, poses, _ = validate_points_against_grid(points, _grid(), True)
    assert valid
    assert [(p.pose.position.x, p.pose.position.y) for p in poses] == [
        (p.x, p.y) for p in points]
    assert all(p.header.frame_id == 'map' for p in poses)


def test_occupied_cell_snaps_to_nearest_free():
    """장애물 위 클릭은 반경 안의 바로 옆 자유 셀로 보정한다."""
    block = [(c, r) for c in range(9, 12) for r in range(9, 12)]
    valid, poses, _ = validate_points_against_grid(
        [_point(10, 10)], _grid(occupied_cells=block), True)
    assert valid
    dx = poses[0].pose.position.x - _point(10, 10).x
    dy = poses[0].pose.position.y - _point(10, 10).y
    assert 0.1 < (dx * dx + dy * dy) ** 0.5 <= 0.5


def test_wall_crossing_snap_rejected():
    """벽 너머의 자유 셀로는 보정하지 않는다."""
    # 왼쪽 블록(10~15열)과 얇은 벽(20열) 사이의 좁은 틈(18열)을 클릭한다.
    grid = _grid(occupied_cols=list(range(10, 16)) + [20])
    valid, poses, _ = validate_points_against_grid(
        [_point(18, 10)], grid, False, snap_radius_m=0.7)
    assert not valid
    assert poses == []


@pytest.mark.parametrize('points, grid', [
    ([], _grid()),                                        # 빈 요청
    ([Point(x=-1.0, y=0.5)], _grid()),                    # 지도 밖
    ([_point(20, 10)], _grid(occupied_cols=range(10, 31))),  # 반경 밖
])
def test_invalid_requests(points, grid):
    """빈 요청, 지도 밖, 보정 불가는 valid=False다."""
    valid, poses, message = validate_points_against_grid(points, grid, True)
    assert not valid
    assert poses == []
    assert message


def test_static_map_fallback_clearance():
    """정적 지도에서는 벽에서 0.30 m보다 멀리 보정한다."""
    valid, poses, _ = validate_points_against_grid(
        [_point(18, 10)], _grid(occupied_cols=[20]), False)
    assert valid
    wall_x = _point(20, 10).x
    assert wall_x - poses[0].pose.position.x > 0.30


def test_enable_path_validator_toggle_on_node():
    """활성화한 노드만 검증 서비스를 노출하고 응답한다."""
    rclpy.init()
    suffix = uuid.uuid4().hex[:8]
    nodes = [
        TraceNavigationNode(
            namespace=f'/{name}_{suffix}',
            parameter_overrides=[
                Parameter('enable_path_validator', value=enabled)],
        )
        for name, enabled in (('on', True), ('off', False))
    ]
    executor = MultiThreadedExecutor(num_threads=4)
    for node in nodes:
        executor.add_node(node)
    try:
        def _services(node):
            """노드가 제공하는 서비스 이름 목록을 반환한다."""
            return [name for name, _ in node.get_service_names_and_types_by_node(
                node.get_name(), node.get_namespace())]

        client = nodes[1].create_client(
            ValidatePath, '/navigation/validate_path')
        assert client.wait_for_service(timeout_sec=5.0)  # discovery 완료 대기
        assert '/navigation/validate_path' in _services(nodes[0])
        assert '/navigation/validate_path' not in _services(nodes[1])

        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        publisher = nodes[1].create_publisher(
            OccupancyGrid, f'/on_{suffix}/map', latched)
        publisher.publish(_grid())
        deadline = time.monotonic() + 5.0
        while (nodes[0].path_validator._static_map is None
               and time.monotonic() < deadline):
            executor.spin_once(timeout_sec=0.05)
        future = client.call_async(
            ValidatePath.Request(raw_points=[_point(5, 5)]))
        executor.spin_until_future_complete(future, timeout_sec=5.0)
        assert future.result().valid
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()
