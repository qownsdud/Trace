"""Direct-Nav2(2차 AMR 최적화) 연동을 전담하는 관제 주행·위치 어댑터 모듈이다.

- 위치·정합 구독: `/{ns}/amcl_pose` (`RELIABLE + TRANSIENT_LOCAL`, 마지막 값 캐시 · 타임아웃 금지)
- 생존 감지(Heartbeat) 구독: `/{ns}/odom` (`BEST_EFFORT + VOLATILE`, 3초 타임아웃 · 정지 속도 확인)
- 동적 탐색 제어: `/coverage/command` (JSON), `/coverage/inspect_point` (`PointStamped`), `/navigation/coverage_status`
- 안내·도크 복귀 직접 주행: 순정 `/{ns}/navigate_to_pose` + 공유기 지연 수락 차단용 세대 번호(`seq`) 가드
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import threading
import time
from typing import Any, Callable

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

DEFAULT_MAX_AMCL_COV = 0.5
DEFAULT_ODOM_TIMEOUT_SEC = 3.0
DEFAULT_STOP_LINEAR_EPS = 0.02
DEFAULT_STOP_ANGULAR_EPS = 0.05


# 기능: 쿼터니언(x, y, z, w)을 평면 회전각 yaw(라디안)로 변환한다.
def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# 기능: amcl_pose에서 PoseStamped·yaw·공분산·정합 여부(localized)를 안전하게 추출한다.
def parse_amcl_pose(
    msg: PoseWithCovarianceStamped, default_frame: str = 'map', max_cov: float = DEFAULT_MAX_AMCL_COV,
) -> tuple[PoseStamped, float, float, bool] | None:
    cx, cy = float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
    if not (math.isfinite(cx) and math.isfinite(cy)):
        return None
    cov = max(cx, cy)
    pose_stamped = PoseStamped()
    pose_stamped.header.stamp = msg.header.stamp
    pose_stamped.header.frame_id = msg.header.frame_id or default_frame
    pose_stamped.pose = msg.pose.pose
    q = msg.pose.pose.orientation
    yaw = quaternion_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
    return pose_stamped, yaw, cov, (0.0 <= cov <= max_cov)


# 기능: odom 마지막 수신 시각 기준으로 로봇 생존(Heartbeat) 여부를 판정한다.
def is_odom_alive(last_odom_sec: float, now_sec: float, timeout_sec: float = DEFAULT_ODOM_TIMEOUT_SEC) -> bool:
    return last_odom_sec > 0.0 and (now_sec - last_odom_sec) <= timeout_sec


# 기능: odom 선속도·각속도 기준으로 정지 상태 여부를 판정한다.
def is_odom_stopped(
    linear_vel: float, angular_vel: float,
    lin_eps: float = DEFAULT_STOP_LINEAR_EPS, ang_eps: float = DEFAULT_STOP_ANGULAR_EPS,
) -> bool:
    return abs(linear_vel) <= lin_eps and abs(angular_vel) <= ang_eps


# 기능: coverage_search_node가 구독하는 /coverage/command JSON 문자열을 생성한다.
def build_coverage_command(
    cmd: str, priority_zones: list[str] | None = None,
    reset: bool | None = None, preempt: bool | None = None,
) -> str:
    payload: dict[str, Any] = {'cmd': cmd}
    if priority_zones is not None:
        payload['priority_zones' if cmd == 'start' else 'zones'] = list(priority_zones)
    if reset is not None:
        payload['reset'] = bool(reset)
    if preempt is not None:
        payload['preempt'] = bool(preempt)
    return json.dumps(payload, ensure_ascii=False)


# 기능: /navigation/coverage_status JSON 문자열을 딕셔너리로 안전하게 파싱한다.
def parse_coverage_status(raw_text: str) -> dict[str, Any] | None:
    try:
        data = json.loads(raw_text)
    except (ValueError, TypeError):
        return None
    return data if isinstance(data, dict) else None


# 기능: coverage_status 딕셔너리에서 해당 로봇의 탐색 제어권이 비워졌는지 판정한다(중복 제거 헬퍼).
def _is_robot_idle_in_coverage(status: dict[str, Any] | None, robot_id: str) -> bool:
    if not status:
        return True
    if not bool(status.get('paused', False)):
        return False
    robots_map = status.get('robots')
    if not isinstance(robots_map, dict):
        return True
    robot_info = robots_map.get(robot_id)
    return (not isinstance(robot_info, dict)) or str(robot_info.get('state', 'IDLE')).upper() == 'IDLE'


# 기능: 로봇 1대의 AMCL 캐시, Odom Heartbeat, NavigateToPose 목표·세대 번호 상태다.
@dataclass
class RobotNavState:
    """로봇별 위치·생존·목표 추적 상태."""

    pose: PoseStamped
    yaw: float = 0.0
    has_amcl: bool = False
    amcl_cov: float = -1.0
    localized: bool = False
    last_odom_sec: float = 0.0
    linear_vel: float = 0.0
    angular_vel: float = 0.0
    goal_seq: int = 0
    active_goal_handle: Any = None
    active_task: str = ''
    active_mission_id: str = ''
    target_pose: PoseStamped | None = None
    paused_pose: PoseStamped | None = None


# 기능: trace_coordinator가 Direct-Nav2 및 coverage_search_node와 통신하도록 감싸는 어댑터다.
class DirectNav2Adapter:
    """Direct-Nav2(amcl_pose + odom + coverage_search_node + navigate_to_pose) 통신 어댑터."""

    def __init__(
        self, node: Node, cb_group: CallbackGroup, robots: tuple[str, ...], map_frame: str,
        initial_poses: dict[str, PoseStamped], max_amcl_cov: float = DEFAULT_MAX_AMCL_COV,
        odom_timeout_sec: float = DEFAULT_ODOM_TIMEOUT_SEC,
        on_robot_signal: Callable[[str], None] | None = None,
        on_coverage_status: Callable[[dict[str, Any]], None] | None = None,
        on_nav_result: Callable[[str, str, str, int], None] | None = None,
    ) -> None:
        self.node = node
        self.cb_group = cb_group
        self.robots = tuple(robots)
        self.map_frame = map_frame
        self.max_amcl_cov = float(max_amcl_cov)
        self.odom_timeout_sec = float(odom_timeout_sec)
        self._on_robot_signal_cb = on_robot_signal
        self._on_coverage_status_cb = on_coverage_status
        self._on_nav_result_cb = on_nav_result

        self._lock = threading.Lock()
        self._states = {r: RobotNavState(pose=initial_poses[r]) for r in self.robots}
        self._coverage_status: dict[str, Any] | None = None
        self._last_coverage_status_sec = 0.0
        self._pending_after_stop: list[tuple[str, float, Callable[[], None]]] = []

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=1,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=10,
        )

        # 동적 탐색(coverage_search_node) 토픽 발행·구독이다.
        self.coverage_cmd_pub = node.create_publisher(String, '/coverage/command', 10)
        self.inspect_point_pub = node.create_publisher(PointStamped, '/coverage/inspect_point', 10)
        node.create_subscription(
            String, '/navigation/coverage_status', self._handle_coverage_status, 10, callback_group=cb_group,
        )

        # 로봇별 AMCL 위치, Odom 생존감지 구독 및 NavigateToPose 클라이언트다.
        self.nav_pose_cli: dict[str, ActionClient] = {}
        for robot in self.robots:
            node.create_subscription(
                PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                lambda msg, r=robot: self._handle_amcl_pose(r, msg), amcl_qos, callback_group=cb_group,
            )
            node.create_subscription(
                Odometry, f'/{robot}/odom',
                lambda msg, r=robot: self._handle_odom(r, msg), odom_qos, callback_group=cb_group,
            )
            self.nav_pose_cli[robot] = ActionClient(
                node, NavigateToPose, f'/{robot}/navigate_to_pose', callback_group=cb_group,
            )

    # --- 구독 콜백 ---

    def _handle_amcl_pose(self, robot_id: str, msg: PoseWithCovarianceStamped) -> None:
        parsed = parse_amcl_pose(msg, default_frame=self.map_frame, max_cov=self.max_amcl_cov)
        if parsed is None:
            return
        pose_stamped, yaw, cov, localized = parsed
        with self._lock:
            st = self._states[robot_id]
            st.pose, st.yaw, st.has_amcl, st.amcl_cov, st.localized = pose_stamped, yaw, True, cov, localized
        if self._on_robot_signal_cb is not None:
            self._on_robot_signal_cb(robot_id)

    def _handle_odom(self, robot_id: str, msg: Odometry) -> None:
        now = time.monotonic()
        with self._lock:
            st = self._states[robot_id]
            st.last_odom_sec = now
            st.linear_vel = float(msg.twist.twist.linear.x)
            st.angular_vel = float(msg.twist.twist.angular.z)
        if self._on_robot_signal_cb is not None:
            self._on_robot_signal_cb(robot_id)

    def _handle_coverage_status(self, msg: String) -> None:
        data = parse_coverage_status(msg.data)
        if data is None:
            self.node.get_logger().warn(f'[관제/Nav] coverage_status JSON 파싱 실패: {msg.data[:120]}')
            return
        with self._lock:
            self._coverage_status = data
            self._last_coverage_status_sec = time.monotonic()
        self.flush_pending_after_stop()
        if self._on_coverage_status_cb is not None:
            self._on_coverage_status_cb(data)

    # --- 위치·준비·커버리지 상태 조회 ---

    def get_pose(self, robot_id: str) -> PoseStamped:
        with self._lock:
            return self._states[robot_id].pose

    def is_robot_ready(self, robot_id: str, now_sec: float | None = None) -> bool:
        now = time.monotonic() if now_sec is None else now_sec
        with self._lock:
            st = self._states[robot_id]
            return st.has_amcl and st.localized and is_odom_alive(st.last_odom_sec, now, self.odom_timeout_sec)

    def has_active_coverage_node(self, max_age_sec: float = 5.0) -> bool:
        with self._lock:
            return self._last_coverage_status_sec > 0.0 and (time.monotonic() - self._last_coverage_status_sec) <= max_age_sec

    def is_coverage_stopped_for(self, robot_id: str) -> bool:
        with self._lock:
            return _is_robot_idle_in_coverage(self._coverage_status, robot_id)

    # --- 동적 탐색(coverage_search_node) 명령 발행 ---

    def send_coverage_command(
        self, cmd: str, priority_zones: list[str] | None = None,
        reset: bool | None = None, preempt: bool | None = None,
    ) -> str:
        raw = build_coverage_command(cmd, priority_zones=priority_zones, reset=reset, preempt=preempt)
        self.coverage_cmd_pub.publish(String(data=raw))
        self.node.get_logger().info(f'[관제/Nav] /coverage/command 발행: {raw}')
        return raw

    def send_inspect_point(self, point: Point, frame_id: str | None = None) -> None:
        msg = PointStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = frame_id or self.map_frame
        msg.point = point
        self.inspect_point_pub.publish(msg)
        self.node.get_logger().info(f'[관제/Nav] /coverage/inspect_point 발행: ({point.x:.2f}, {point.y:.2f})')

    # 기능: coverage 탐색을 즉시 중단하고, 제어권이 비워진 뒤 콜백을 실행해 충돌을 막는다.
    def stop_coverage_then(self, robot_id: str, callback: Callable[[], None], max_wait_sec: float = 1.5) -> None:
        self.send_coverage_command('stop')
        if not self.has_active_coverage_node() or self.is_coverage_stopped_for(robot_id):
            callback()
            return
        with self._lock:
            self._pending_after_stop.append((robot_id, time.monotonic() + max_wait_sec, callback))

    def flush_pending_after_stop(self) -> None:
        now = time.monotonic()
        ready_callbacks: list[Callable[[], None]] = []
        with self._lock:
            remaining: list[tuple[str, float, Callable[[], None]]] = []
            for robot_id, deadline, cb in self._pending_after_stop:
                if _is_robot_idle_in_coverage(self._coverage_status, robot_id) or now >= deadline:
                    ready_callbacks.append(cb)
                else:
                    remaining.append((robot_id, deadline, cb))
            self._pending_after_stop = remaining
        for cb in ready_callbacks:
            cb()

    def clear_pending_after_stop(self) -> None:
        with self._lock:
            self._pending_after_stop.clear()

    # --- 순정 Nav2 NavigateToPose 직접 호출 (취소 세대 번호 seq 가드 포함) ---

    def send_nav_pose(self, robot_id: str, mission_id: str, task_name: str, target_pose: PoseStamped) -> int:
        cli = self.nav_pose_cli[robot_id]
        if not cli.server_is_ready():
            self.node.get_logger().warn(f'[관제/Nav] /{robot_id}/navigate_to_pose 액션 서버 미준비 (task={task_name})')
            return 0

        with self._lock:
            st = self._states[robot_id]
            st.goal_seq += 1
            seq = st.goal_seq
            prev_handle = st.active_goal_handle
            st.active_goal_handle = None
            st.active_task, st.active_mission_id = task_name, mission_id
            st.target_pose, st.paused_pose = target_pose, None

        if prev_handle is not None:
            self._cancel_handle_safe(robot_id, prev_handle, '이전 목표')

        goal = NavigateToPose.Goal(pose=target_pose)
        fut = cli.send_goal_async(goal)
        fut.add_done_callback(lambda f, r=robot_id, m=mission_id, t=task_name, s=seq: self._on_goal_response(r, m, t, s, f))
        self.node.get_logger().info(
            f'[관제/Nav] /{robot_id}/navigate_to_pose 전송 '
            f'(task={task_name}, seq={seq}, xy=({target_pose.pose.position.x:.2f}, {target_pose.pose.position.y:.2f}))'
        )
        return seq

    def _on_goal_response(self, robot_id: str, mission_id: str, task_name: str, goal_seq: int, fut: Any) -> None:
        try:
            goal_handle = fut.result()
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().error(f'[관제/Nav] {robot_id} NavigateToPose 전송 예외: {exc}')
            self._notify_if_current(robot_id, mission_id, task_name, goal_seq, GoalStatus.STATUS_ABORTED)
            return

        if not goal_handle or not goal_handle.accepted:
            self.node.get_logger().warn(f'[관제/Nav] {robot_id} NavigateToPose 거절됨 (task={task_name}, seq={goal_seq})')
            self._notify_if_current(robot_id, mission_id, task_name, goal_seq, GoalStatus.STATUS_ABORTED)
            return

        # [핵심 취소 안전 가드] 공유기 지연 등으로 뒤늦게 수락된 구 세대 Goal은 즉시 취소한다.
        with self._lock:
            st = self._states[robot_id]
            stale = goal_seq != st.goal_seq
            if not stale:
                st.active_goal_handle = goal_handle

        if stale:
            self.node.get_logger().warn(f'[관제/Nav] {robot_id} 지연 수락된 구 세대 Goal 즉시 취소 (seq={goal_seq})')
            self._cancel_handle_safe(robot_id, goal_handle, '지연 목표')
            return

        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(lambda f, r=robot_id, m=mission_id, t=task_name, s=goal_seq: self._on_goal_result(r, m, t, s, f))

    def _on_goal_result(self, robot_id: str, mission_id: str, task_name: str, goal_seq: int, fut: Any) -> None:
        try:
            status_code = int(fut.result().status)
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().error(f'[관제/Nav] {robot_id} NavigateToPose 결과 예외: {exc}')
            status_code = GoalStatus.STATUS_ABORTED
        self._notify_if_current(robot_id, mission_id, task_name, goal_seq, status_code)

    def _notify_if_current(self, robot_id: str, mission_id: str, task_name: str, goal_seq: int, status_code: int) -> None:
        with self._lock:
            st = self._states[robot_id]
            should_notify = goal_seq == st.goal_seq
            if should_notify:
                st.active_goal_handle = None
                st.active_task = ''
                st.active_mission_id = ''
        if should_notify and self._on_nav_result_cb is not None:
            self._on_nav_result_cb(robot_id, mission_id, task_name, status_code)

    def _cancel_handle_safe(self, robot_id: str, handle: Any, label: str) -> None:
        try:
            handle.cancel_goal_async()
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().warn(f'[관제/Nav] {robot_id} {label} 취소 예외: {exc}')

    def cancel_nav_pose(self, robot_id: str, reason: str = '', keep_for_resume: bool = False) -> None:
        with self._lock:
            st = self._states[robot_id]
            st.goal_seq += 1
            handle = st.active_goal_handle
            st.active_goal_handle = None
            st.paused_pose = st.target_pose if (keep_for_resume and st.target_pose is not None) else None
            if not keep_for_resume:
                st.target_pose = None
            st.active_task = ''
            st.active_mission_id = ''
        if handle is not None:
            self._cancel_handle_safe(robot_id, handle, '활성 목표')
        if reason:
            self.node.get_logger().info(f'[관제/Nav] {robot_id} NavigateToPose 취소 ({reason})')

    def resume_nav_pose(self, robot_id: str, mission_id: str, task_name: str) -> int:
        with self._lock:
            paused = self._states[robot_id].paused_pose
        return 0 if paused is None else self.send_nav_pose(robot_id, mission_id, task_name, paused)

    def stop_all_navigation(self, reason: str = '') -> None:
        self.clear_pending_after_stop()
        self.send_coverage_command('stop')
        for robot in self.robots:
            self.cancel_nav_pose(robot, reason=reason, keep_for_resume=False)
