"""trace_health_monitor_node ROS 2 통합·가짜 신호 테스트다.

고립된 rclpy Context를 사용하여 노드 이름, QoS 계약, 주행 명령 미발행,
초기 UNKNOWN -> 정상 OK -> 타임아웃 CRITICAL -> 안정화 복구 OK 흐름을 검증한다.
"""

import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.msg import PerceptionStatus, RobotPose, SystemHealth

from trace_monitor.health_evaluator import (
    ERR_COMM_LOST,
    SEVERITY_CRITICAL,
    SEVERITY_OK,
    SEVERITY_UNKNOWN,
)
from trace_monitor.health_monitor_node import HealthMonitorNode


def _spin_until(executor, predicate, timeout_sec: float = 3.0) -> bool:
    """조건이 참이 될 때까지 executor를 돌린다."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


@pytest.fixture
def ros_harness():
    """고립된 Context에 HealthMonitorNode와 테스트용 퍼블리셔/구독자를 띄운다."""
    ctx = Context()
    rclpy.init(context=ctx)

    monitor = HealthMonitorNode(
        context=ctx,
        parameter_overrides=[
            Parameter('heartbeat_timeout_sec', Parameter.Type.DOUBLE, 0.5),
            Parameter('camera_timeout_sec', Parameter.Type.DOUBLE, 0.5),
            Parameter('stale_data_warn_sec', Parameter.Type.DOUBLE, 0.25),
            Parameter('recovery_stabilization_sec', Parameter.Type.DOUBLE, 0.3),
            Parameter('publish_hz', Parameter.Type.DOUBLE, 5.0),
            Parameter('eval_hz', Parameter.Type.DOUBLE, 10.0),
        ],
    )

    tester = Node('monitor_test_harness', context=ctx)
    received: list[SystemHealth] = []

    health_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    pose_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )
    status_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )

    tester.create_subscription(SystemHealth, '/system/health_status', received.append, health_qos)
    pose_pubs = {
        r: tester.create_publisher(RobotPose, f'/{r}/robot_pose', pose_qos)
        for r in ('robot1', 'robot2')
    }
    perc_pubs = {
        r: tester.create_publisher(PerceptionStatus, f'/{r}/perception/status', status_qos)
        for r in ('robot1', 'robot2')
    }

    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(monitor)
    executor.add_node(tester)

    try:
        yield monitor, tester, executor, received, pose_pubs, perc_pubs
    finally:
        executor.shutdown()
        tester.destroy_node()
        monitor.destroy_node()
        ctx.try_shutdown()


def _publish_healthy_pair(tester: Node, pose_pubs, perc_pubs, robots=('robot1', 'robot2')) -> None:
    """테스트용 정상 RobotPose와 PerceptionStatus를 발행한다."""
    now_msg = tester.get_clock().now().to_msg()
    for robot_id in robots:
        pose = RobotPose()
        pose.header.stamp = now_msg
        pose.header.frame_id = 'map'
        pose.robot_id = robot_id
        pose.is_localized = True
        pose.position_covariance = 0.05
        pose_pubs[robot_id].publish(pose)

        perc = PerceptionStatus()
        perc.header.stamp = now_msg
        perc.robot_id = robot_id
        perc.last_frame_stamp = now_msg
        perc.last_infer_stamp = now_msg
        perc.error_code = ''
        perc_pubs[robot_id].publish(perc)


def test_node_contract_and_no_driving_commands(ros_harness) -> None:
    """노드 이름, 구독/발행 토픽 및 주행 명령 미발행 계약을 검증한다."""
    monitor, _tester, executor, received, _pose_pubs, _perc_pubs = ros_harness

    assert monitor.get_name() == 'trace_health_monitor_node'

    # 초기 TRANSIENT_LOCAL UNKNOWN 메시지가 수신되는지 확인한다.
    assert _spin_until(executor, lambda: any(m.robot_id == '' for m in received))
    latest_sys = [m for m in received if m.robot_id == ''][-1]
    assert latest_sys.severity == SEVERITY_UNKNOWN
    assert latest_sys.is_ready is False
    assert latest_sys.last_seen_sec == -1.0

    # 주행·정지 관련 토픽/서비스/액션 클라이언트가 전혀 없음을 확인한다.
    pub_topics = {name for name, _types in monitor.get_publisher_names_and_types_by_node(
        monitor.get_name(), monitor.get_namespace()
    )}
    assert '/system/health_status' in pub_topics
    forbidden = ('cmd_vel', 'navigate_to_pose', 'execute_route', 'nav_control')
    for topic in pub_topics:
        assert not any(key in topic for key in forbidden)

    svc_clients = monitor.get_client_names_and_types_by_node(
        monitor.get_name(), monitor.get_namespace()
    )
    for svc_name, _types in svc_clients:
        assert not any(key in svc_name for key in forbidden)


def test_end_to_end_healthy_fault_and_recovery(ros_harness) -> None:
    """정상 -> 통신 끊김(CRITICAL) -> 복구 안정화(OK) 전이와 이력 기록을 검증한다."""
    monitor, tester, executor, received, pose_pubs, perc_pubs = ros_harness

    # 1) 두 로봇 정상 신호 발행 -> OK 및 is_ready=True
    _publish_healthy_pair(tester, pose_pubs, perc_pubs)
    assert _spin_until(
        executor,
        lambda: any(m.robot_id == '' and m.severity == SEVERITY_OK and m.is_ready for m in received),
        timeout_sec=2.0,
    )

    # 2) robot1 위치 중단, robot2만 유지 -> 0.5초 후 robot1 ERR_COMM_LOST CRITICAL
    received.clear()
    deadline = time.monotonic() + 0.8
    while time.monotonic() < deadline:
        _publish_healthy_pair(tester, pose_pubs, perc_pubs, robots=('robot2',))
        perc = PerceptionStatus()
        perc.header.stamp = tester.get_clock().now().to_msg()
        perc.robot_id = 'robot1'
        perc.last_frame_stamp = perc.header.stamp
        perc.last_infer_stamp = perc.header.stamp
        perc_pubs['robot1'].publish(perc)
        executor.spin_once(timeout_sec=0.05)

    crit_r1 = [m for m in received if m.robot_id == 'robot1' and m.severity == SEVERITY_CRITICAL]
    assert crit_r1
    assert crit_r1[-1].error_code == ERR_COMM_LOST
    assert crit_r1[-1].fault_since.sec > 0 or crit_r1[-1].fault_since.nanosec > 0

    # 3) 두 로봇 모두 정상 재개 -> 0.3초 안정화 후 OK 복귀
    received.clear()
    recover_deadline = time.monotonic() + 1.5
    recovered_ok = False
    while time.monotonic() < recover_deadline:
        _publish_healthy_pair(tester, pose_pubs, perc_pubs)
        executor.spin_once(timeout_sec=0.05)
        if any(m.robot_id == '' and m.severity == SEVERITY_OK and m.is_ready for m in received):
            recovered_ok = True
            break

    assert recovered_ok is True
    history = monitor.get_fault_history()
    assert len(history) >= 1
    assert history[-1].error_code == ERR_COMM_LOST
    assert history[-1].recovered_at_ros is not None
