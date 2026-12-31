"""TRACE 중앙 건전성 감시 노드(trace_health_monitor_node) 구현 모듈이다.

설계 문서(03_high_level_design.md, 04_detailed_design.md) 및 SystemHealth.msg 계약에 따라:
- `/robot{1,2}/robot_pose` (`BEST_EFFORT`, `KEEP_LAST(5)`)와
  `/robot{1,2}/perception/status` (`RELIABLE`, `KEEP_LAST(5)`)를 구독한다.
- 로봇별(`"robot1"`, `"robot2"`) 및 시스템 전체(`""`) 건전성을 평가해
  `/system/health_status` (`RELIABLE`, `TRANSIENT_LOCAL`, `KEEP_LAST(10)`)로 발행한다.
- 상태 변경 시 즉시 발행하고, 변경이 없어도 주기적으로 발행한다.
- 주행·정지 명령(NavControl, ExecuteRoute, cmd_vel 등)은 직접 발행하지 않는다.
"""

from __future__ import annotations

import sys  # 프로세스 종료 코드를 돌려준다.
import threading  # 콜백 간 평가기 접근을 안전하게 보호한다.
import time  # 단조 시계 기반 수신 경과 시간을 측정한다.

from builtin_interfaces.msg import Time as RosTime  # 장애 최초 감지 시각 메시지 타입이다.
import rclpy  # ROS 2 Python 클라이언트 라이브러리다.
from rclpy.callback_groups import ReentrantCallbackGroup  # 구독·타이머 콜백을 병렬 처리한다.
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # 다중 스레드 실행기다.
from rclpy.node import Node  # ROS 2 기본 노드 클래스다.
from rclpy.qos import (  # 계약에 맞는 QoS 프로필을 구성한다.
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from trace_interfaces.msg import (  # 모니터가 구독·발행하는 공통 메시지다.
    PerceptionStatus,
    RobotPose,
    SystemHealth,
)

from trace_monitor.health_evaluator import (  # 순수 Python 건전성 판정기다.
    HealthConfig,
    HealthEvaluator,
    HealthSnapshot,
    SEVERITY_CRITICAL,
    SEVERITY_OK,
    SEVERITY_UNKNOWN,
    SEVERITY_WARN,
)

# 기본 감시 대상 로봇 네임스페이스 목록이다.
DEFAULT_ROBOTS: tuple[str, ...] = ('robot1', 'robot2')


# 기능: builtin_interfaces/Time 메시지를 초(float) 단위로 변환한다.
# 입력: stamp(RosTime). 출력: 초 단위 실수(0초이면 0.0).
def _stamp_to_sec(stamp: RosTime) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


# 기능: 초(float) 단위 시각을 builtin_interfaces/Time 메시지로 변환한다.
# 입력: sec_val(초 단위 실수 또는 None). 출력: RosTime(None이면 sec=0, nanosec=0).
def _sec_to_stamp(sec_val: float | None) -> RosTime:
    msg = RosTime()
    if sec_val is None or sec_val <= 0.0:
        return msg
    sec_int = int(sec_val)
    nanosec_int = int(round((sec_val - sec_int) * 1_000_000_000))
    if nanosec_int >= 1_000_000_000:
        sec_int += 1
        nanosec_int -= 1_000_000_000
    msg.sec = sec_int
    msg.nanosec = max(0, nanosec_int)
    return msg


# 기능: 로봇별 위치·비전 상태를 감시해 /system/health_status를 발행하는 ROS 2 노드다.
# 입력: ROS 파라미터(heartbeat_timeout_sec, camera_timeout_sec, max_amcl_cov 등).
# 출력: /system/health_status 토픽 발행.
# 주의: 제어 명령을 직접 내리지 않으며 상태 판정 및 전파만 수행한다.
class HealthMonitorNode(Node):
    """TRACE 중앙 건전성 감시 노드(MOD-05)."""

    # 기능: 파라미터 선언, HealthEvaluator 초기화, 구독·발행·타이머를 구성한다.
    # 입력: Node 옵션(**kwargs, 테스트 시 context 등 전달용). 출력: 없음.
    def __init__(self, **kwargs) -> None:
        # central_system.launch.py의 CENTRAL_NODES['use_health_monitor']['name']과 일치시킨다.
        super().__init__('trace_health_monitor_node', **kwargs)
        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        # --- 1) ROS 2 파라미터 선언 및 읽기 ---
        self.declare_parameter('robot_namespaces', list(DEFAULT_ROBOTS))
        self.declare_parameter('heartbeat_timeout_sec', 3.0)
        self.declare_parameter('camera_timeout_sec', 3.0)
        self.declare_parameter('infer_timeout_sec', 5.0)
        self.declare_parameter('max_amcl_cov', 0.5)
        self.declare_parameter('warn_amcl_cov', 0.3)
        self.declare_parameter('stale_data_warn_sec', 1.5)
        self.declare_parameter('recovery_stabilization_sec', 2.0)
        self.declare_parameter('clock_skew_tolerance_sec', 0.5)
        self.declare_parameter('publish_hz', 1.0)
        self.declare_parameter('eval_hz', 2.0)
        # central_system.launch.py가 공통으로 넘기는 zones_file 인자를 수용한다.
        self.declare_parameter('zones_file', 'zones.yaml')

        robot_ns_param = list(self.get_parameter('robot_namespaces').value or DEFAULT_ROBOTS)
        robot_namespaces = tuple(str(ns).strip('/') for ns in robot_ns_param if str(ns).strip('/'))
        if not robot_namespaces:
            robot_namespaces = DEFAULT_ROBOTS

        config = HealthConfig(
            robot_namespaces=robot_namespaces,
            heartbeat_timeout_sec=max(0.1, float(self.get_parameter('heartbeat_timeout_sec').value)),
            camera_timeout_sec=max(0.1, float(self.get_parameter('camera_timeout_sec').value)),
            infer_timeout_sec=max(0.1, float(self.get_parameter('infer_timeout_sec').value)),
            max_amcl_cov=max(0.01, float(self.get_parameter('max_amcl_cov').value)),
            warn_amcl_cov=max(0.0, float(self.get_parameter('warn_amcl_cov').value)),
            stale_data_warn_sec=max(0.0, float(self.get_parameter('stale_data_warn_sec').value)),
            recovery_stabilization_sec=max(
                0.0, float(self.get_parameter('recovery_stabilization_sec').value)
            ),
            clock_skew_tolerance_sec=max(
                0.0, float(self.get_parameter('clock_skew_tolerance_sec').value)
            ),
        )
        self._evaluator = HealthEvaluator(config)

        publish_hz = max(0.2, float(self.get_parameter('publish_hz').value))
        eval_hz = max(0.5, float(self.get_parameter('eval_hz').value))
        self._publish_period_sec = 1.0 / publish_hz
        self._last_periodic_pub_mono = 0.0

        # --- 2) Publisher: /system/health_status (RELIABLE + TRANSIENT_LOCAL) ---
        health_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.health_pub = self.create_publisher(SystemHealth, '/system/health_status', health_qos)

        # --- 3) Subscriptions: RobotPose & PerceptionStatus ---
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
        for robot_id in robot_namespaces:
            self.create_subscription(
                RobotPose,
                f'/{robot_id}/robot_pose',
                lambda msg, r=robot_id: self._on_robot_pose(r, msg),
                pose_qos,
                callback_group=self.cb_group,
            )
            self.create_subscription(
                PerceptionStatus,
                f'/{robot_id}/perception/status',
                lambda msg, r=robot_id: self._on_perception_status(r, msg),
                status_qos,
                callback_group=self.cb_group,
            )

        # --- 4) 평가 및 주기 발행 타이머 ---
        self.create_timer(1.0 / eval_hz, self._evaluate_and_publish_tick, callback_group=self.cb_group)

        # 기동 직후 초기 UNKNOWN 상태를 발행해 TRANSIENT_LOCAL 캐시를 채운다.
        self._evaluate_and_publish_tick(force_publish=True)
        self.get_logger().info(
            f'[모니터] trace_health_monitor_node 시작 '
            f'(robots={list(robot_namespaces)}, hb={config.heartbeat_timeout_sec}s, '
            f'cam={config.camera_timeout_sec}s, max_cov={config.max_amcl_cov})'
        )

    # 기능: HealthEvaluator의 장애 이력(타임스탬프 포함)을 조회한다.
    # 입력: 없음. 출력: FaultEventRecord 리스트.
    def get_fault_history(self):
        with self._lock:
            return self._evaluator.fault_history

    # 기능: 로봇의 RobotPose 메시지를 받아 최신 위치·수렴·공분산 정보를 갱신한다.
    # 입력: robot_id, RobotPose 메시지. 출력: 없음.
    def _on_robot_pose(self, robot_id: str, msg: RobotPose) -> None:
        now_mono = time.monotonic()
        stamp_ros = _stamp_to_sec(msg.header.stamp)
        with self._lock:
            self._evaluator.update_robot_pose(
                robot_id=robot_id,
                recv_mono=now_mono,
                stamp_ros=stamp_ros,
                is_localized=bool(msg.is_localized),
                position_covariance=float(msg.position_covariance),
            )
        # 초기 UNKNOWN -> OK 또는 복구 직후 상태 변화를 빠르게 반영한다.
        self._evaluate_and_publish_tick(force_publish=False)

    # 기능: 로봇의 PerceptionStatus 메시지를 받아 비전 생존·카메라·추론 시각을 갱신한다.
    # 입력: robot_id, PerceptionStatus 메시지. 출력: 없음.
    def _on_perception_status(self, robot_id: str, msg: PerceptionStatus) -> None:
        now_mono = time.monotonic()
        header_ros = _stamp_to_sec(msg.header.stamp)
        frame_ros = _stamp_to_sec(msg.last_frame_stamp)
        infer_ros = _stamp_to_sec(msg.last_infer_stamp)
        with self._lock:
            self._evaluator.update_perception_status(
                robot_id=robot_id,
                recv_mono=now_mono,
                header_stamp_ros=header_ros,
                last_frame_stamp_ros=frame_ros,
                last_infer_stamp_ros=infer_ros,
                error_code=str(msg.error_code),
            )
        self._evaluate_and_publish_tick(force_publish=False)

    # 기능: HealthSnapshot을 SystemHealth ROS 메시지로 변환한다.
    # 입력: snap(HealthSnapshot), now_ros_msg(RosTime). 출력: SystemHealth 메시지.
    def _to_ros_msg(self, snap: HealthSnapshot, now_ros_msg: RosTime) -> SystemHealth:
        msg = SystemHealth()
        msg.header.stamp = now_ros_msg
        msg.header.frame_id = 'map'
        msg.robot_id = snap.robot_id
        msg.is_ready = bool(snap.is_ready)
        msg.severity = int(snap.severity)
        msg.fault_module = snap.fault_module
        msg.error_code = snap.error_code
        msg.fault_since = _sec_to_stamp(snap.fault_since_sec)
        msg.last_seen_sec = float(snap.last_seen_sec)
        msg.recoverable = bool(snap.recoverable)
        msg.message = snap.message
        return msg

    # 기능: 건전성을 평가하고, 상태 변경 시 즉시 발행하며 변경이 없어도 주기적으로 발행한다.
    # 입력: force_publish(True이면 주기와 무관하게 즉시 발행). 출력: 없음.
    def _evaluate_and_publish_tick(self, force_publish: bool = False) -> None:
        now_mono = time.monotonic()
        now_ros_time = self.get_clock().now()
        now_ros_msg = now_ros_time.to_msg()
        now_ros_sec = float(now_ros_time.nanoseconds) * 1e-9

        with self._lock:
            snapshots = self._evaluator.evaluate_health(now_mono=now_mono, now_ros=now_ros_sec)
            any_changed = any(snap.changed for snap in snapshots)
            periodic_due = (now_mono - self._last_periodic_pub_mono) >= self._publish_period_sec
            should_publish = force_publish or any_changed or periodic_due
            if not should_publish:
                return
            self._last_periodic_pub_mono = now_mono

        # 상태 변경 로그를 기록한다(중복 장애 로그 폭주 방지).
        for snap in snapshots:
            if not snap.changed:
                continue
            target = snap.robot_id or 'SYSTEM'
            if snap.recovered:
                self.get_logger().info(
                    f'[모니터] 복구 완료 [{target}] at={snap.recovered_at_sec:.3f}: {snap.message}'
                )
            elif snap.severity in (SEVERITY_WARN, SEVERITY_CRITICAL):
                sev_label = 'CRITICAL' if snap.severity == SEVERITY_CRITICAL else 'WARN'
                self.get_logger().warning(
                    f'[모니터] 장애 감지 [{target}] ({sev_label}, {snap.fault_module}/{snap.error_code}, '
                    f'fault_since={snap.fault_since_sec}): {snap.message}'
                )
            elif snap.severity == SEVERITY_OK:
                self.get_logger().info(f'[모니터] 정상 전환 [{target}]: {snap.message}')
            elif snap.severity == SEVERITY_UNKNOWN:
                self.get_logger().info(f'[모니터] 초기 상태 [{target}]: {snap.message}')

        # 로봇별·전체 건전성 메시지를 순서대로 발행한다.
        for snap in snapshots:
            self.health_pub.publish(self._to_ros_msg(snap, now_ros_msg))


# 기능: trace_health_monitor_node를 기동하고 종료 시 자원을 정리한다.
# 입력: args(명령행 인자). 출력: 종료 코드(0=정상).
def main(args=None) -> int:
    rclpy.init(args=args)
    node = HealthMonitorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
