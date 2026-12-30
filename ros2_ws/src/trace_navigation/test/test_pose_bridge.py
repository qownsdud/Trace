"""`PoseBridge` 단위 테스트 (`NAV-F01`, 미래 타임스탬프 TF, 공분산, 구역 매칭)."""
import time
import uuid

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
from trace_interfaces.msg import RobotPose

from trace_navigation.pose_bridge import load_zone_points, PoseBridge, match_zone_id


@pytest.fixture
def node():
    """고유 네임스페이스의 노드를 만든다."""
    rclpy.init()
    test_node = Node('pose_test', namespace=f'/t{uuid.uuid4().hex[:8]}')
    yield test_node
    test_node.destroy_node()
    rclpy.shutdown()


def _set_tf(node, buffer, offset_sec: float) -> None:
    """현재 시각에서 `offset_sec`만큼 어긋난 map->base_link TF를 넣는다."""
    stamp_ns = node.get_clock().now().nanoseconds + int(offset_sec * 1e9)
    transform = TransformStamped()
    transform.header.stamp.sec = stamp_ns // 1_000_000_000
    transform.header.stamp.nanosec = stamp_ns % 1_000_000_000
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_link'
    transform.transform.translation.x = 1.0
    transform.transform.rotation.w = 1.0
    buffer.set_transform(transform, 'test')


def _amcl(cov: float) -> PoseWithCovarianceStamped:
    """x, y 분산이 `cov`인 AMCL 메시지를 만든다."""
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.covariance[0] = cov
    msg.pose.covariance[7] = cov
    return msg


def _bridge(node, offset_sec=None, cov=None) -> PoseBridge:
    """TF와 공분산을 주입한 `PoseBridge`를 만든다."""
    buffer = tf2_ros.Buffer()
    bridge = PoseBridge(node, 'robot1', tf_buffer=buffer)
    if offset_sec is not None:
        _set_tf(node, buffer, offset_sec)
    if cov is not None:
        bridge._on_amcl_pose(_amcl(cov))
    return bridge


def test_match_zone_id_within_and_outside_radius():
    """반경 안이면 가장 가까운 구역, 밖이면 빈 문자열이다."""
    points = [('zone_a', 0.0, 0.0), ('zone_b', 2.0, 0.0)]
    assert match_zone_id(0.3, 0.0, points) == 'zone_a'
    assert match_zone_id(1.8, 0.0, points) == 'zone_b'
    assert match_zone_id(5.0, 5.0, points) == ''


def test_future_stamped_amcl_tf_accepted(node):
    """+1.0초 미래 스탬프 TF는 정합 상태로 인정한다."""
    msg = _bridge(node, offset_sec=1.0, cov=0.1).build_robot_pose()
    assert msg.is_localized
    assert msg.header.frame_id == 'map'
    assert msg.map_pose.header.frame_id == 'map'
    assert msg.map_pose.pose.position.x == 1.0


def test_missing_tf_reports_unlocalized(node):
    """TF가 없으면 예외 없이 미정합이다."""
    msg = _bridge(node, cov=0.1).build_robot_pose()
    assert not msg.is_localized
    assert msg.position_covariance == -1.0


@pytest.mark.parametrize('offset_sec, cov', [
    (0.0, 0.9),    # 공분산 초과
    (-10.0, 0.1),  # 오래된 TF
    (0.0, None),   # AMCL 미수신
])
def test_bad_state_reports_unlocalized(node, offset_sec, cov):
    """공분산 초과, 오래된 TF, AMCL 미수신은 미정합이다."""
    msg = _bridge(node, offset_sec=offset_sec, cov=cov).build_robot_pose()
    assert not msg.is_localized


def test_transient_local_amcl_pose_received_when_stationary(node):
    """먼저 한 번 발행된 latched AMCL만으로 연속 발행한다."""
    latched = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    publisher = node.create_publisher(
        PoseWithCovarianceStamped, 'amcl_pose', latched)
    publisher.publish(_amcl(0.1))  # 브리지 생성 전에 1회 발행
    buffer = tf2_ros.Buffer()
    bridge = PoseBridge(node, 'robot1', tf_buffer=buffer)
    _set_tf(node, buffer, 1.0)
    received = []
    best_effort = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )
    node.create_subscription(
        RobotPose, 'robot_pose', received.append, best_effort)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    executor.shutdown()
    assert bridge._has_amcl
    assert len(received) >= 10  # 10 Hz 이상
    assert received[-1].is_localized


def test_load_zone_points_includes_safe_arrival_and_excludes_dock(tmp_path):
    """`load_zone_points()`가 `safe_arrival_pose`를 포함하고 `dock_approach_poses`는 제외한다."""
    zones_file = tmp_path / 'zones.yaml'  # 합성 좌표 파일
    zones_file.write_text(
        'zones:\n'
        '  - zone_id: zone_a\n'
        '    search_waypoints:\n'
        '      - { x: 1.0, y: 2.0 }\n'
        '    safe_arrival_pose: { x: 3.0, y: 4.0 }\n'
        '  - zone_id: zone_b\n'  # safe_arrival_pose가 없는 구역
        '    search_waypoints:\n'
        '      - { x: 5.0, y: 6.0 }\n'
        'dock_approach_poses:\n'
        '  - robot_ns: robot1\n'
        '    pose: { x: 9.0, y: 9.0 }\n',
        encoding='utf-8')
    points = load_zone_points(str(zones_file))
    assert points == [
        ('zone_a', 1.0, 2.0), ('zone_a', 3.0, 4.0), ('zone_b', 5.0, 6.0)]
    assert match_zone_id(9.0, 9.0, points) == ''  # 도크 위치는 구역이 아님
