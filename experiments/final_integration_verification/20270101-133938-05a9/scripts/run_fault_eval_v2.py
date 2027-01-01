#!/usr/bin/env python3
"""5대 장애 시나리오(미발견, 주행 막힘, 정지 명령 실패, 카메라 단절, 위치 신호 끊김) 평가 하네스.

동일 조건·동일 판정 기준으로 베이스라인(48e5d2d)과 개선 브랜치(Monitor 포함)를
격리된 ROS 2 가상 환경(ROS_LOCALHOST_ONLY=1, 별도 ROS_DOMAIN_ID)에서 반복 측정한다.
"""

from __future__ import annotations

import argparse  # 명령행 인자를 읽는다.
import csv  # 측정 결과를 CSV로 저장한다.
import json  # 시도별 타임라인 로그를 JSON으로 저장한다.
import math  # 로봇 이동 거리를 계산한다.
import os  # 격리 환경변수와 경로를 다룬다.
from pathlib import Path  # 파일 경로를 안전하게 조합한다.
import signal  # 실행 중인 ROS 2 프로세스 그룹을 종료한다.
import subprocess  # central_system.launch.py 또는 노드를 자식 프로세스로 실행한다.
import sys  # 종료 코드를 반환한다.
import tempfile  # 시도별 임시 SQLite DB 경로를 만든다.
import threading  # 정지 실패 주입 노드의 상태를 보호한다.
import time  # 단조 시계로 MTTD/MTTR/정지 시간을 잰다.

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # 동적 파라미터 변경용 메시지다.
from rcl_interfaces.srv import SetParameters  # 가짜 노드의 장애 주입 파라미터를 바꾼다.
import rclpy  # ROS 2 클라이언트 노드를 만든다.
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # 정지 실패 주입용 가짜 주행 서버다.
from rclpy.callback_groups import ReentrantCallbackGroup  # 콜백 동시 처리를 허용한다.
from rclpy.context import Context  # 시도마다 독립된 ROS 2 컨텍스트를 쓴다.
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # 콜백을 실행한다.
from rclpy.node import Node  # ROS 2 노드 기본 클래스다.
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # 계약 QoS를 맞춘다.
from trace_interfaces.action import ExecuteRoute  # 경로 실행 액션이다.
from trace_interfaces.msg import MissionUiState, RobotPose, SystemHealth  # 관제·위치·건전성 메시지다.
from trace_interfaces.srv import ControlMission, NavControl, SubmitLostItem  # UI 제어 및 주행 제어 서비스다.

# 평가 대상 5개 장애 시나리오 목록이다.
SCENARIOS = (
    'not_found',
    'nav_blocked',
    'stop_cmd_fail',
    'camera_disconnect',
    'localization_loss',
)

# 두 로봇의 기본 네임스페이스다.
ROBOTS = ('robot1', 'robot2')
# 장애 주입 후 관찰 창(초)이다.
OBSERVE_WINDOW_SEC = 12.0
# 복구 신호를 다시 켠 뒤 안정화를 기다리는 시간(초)이다.
RECOVER_WINDOW_SEC = 8.0
# 로봇이 정지했다고 판단하는 위치 변화 임계값(m)이다.
STOP_MOVE_EPS_M = 0.01
# 정지 상태를 확정하기 위해 연속으로 멈춰 있어야 하는 시간(초)이다.
STOP_HOLD_SEC = 0.6


# 기능: 두 점 사이의 유클리드 거리를 계산한다.
# 입력: p1(x, y), p2(x, y). 출력: 거리(m).
def dist_2d(p1: tuple[float, float], p2: tuple[float, float]) -> float:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


# 기능: ROS 2 격리 환경변수(LOCALHOST + 지정 도메인)를 구성한다.
# 입력: domain_id 문자열. 출력: 복사된 환경변수 딕셔너리.
def build_isolated_env(domain_id: str, patrol_db_path: str) -> dict[str, str]:
    env = os.environ.copy()
    for key in (
        'ROS_DISCOVERY_SERVER',
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        'FASTDDS_DEFAULT_PROFILES_FILE',
    ):
        env.pop(key, None)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['TRACE_PATROL_DB'] = patrol_db_path
    return env


# 기능: 정지 명령 실패(`stop_cmd_fail`) 시나리오에서 일정 시간(fail_duration_sec) 동안 정지 요청을 거부하다가
#       이후 정상으로 돌아와 정지 명령을 수락하는 평가용 robot1 가짜 주행 노드다.
# 입력: ROS 2 컨텍스트, fail_duration_sec(정지 거부 지속 시간, 초).
# 출력: /robot1/robot_pose 발행, /robot1/nav_control 및 /robot1/execute_route 제공.
# 주의: 실제 로봇과 무관한 평가 전용 가상 노드이며, ros2_ws/src/ 코드를 수정하지 않고 독립 실행된다.
class StopFailRobot1Node(Node):
    """일정 시간 정지 명령을 거부하다가 정상 복귀하는 평가용 robot1 가짜 주행 노드."""

    def __init__(self, context: Context, fail_duration_sec: float = 5.0) -> None:
        super().__init__('fake_navigation_node', namespace='robot1', context=context)
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._pose = [-0.714, -0.026, 0.0]
        self._moving = False
        self._target = (-2.21, 2.88)
        self._stop_cmd_count = 0
        self._fail_duration_sec = fail_duration_sec
        self._fail_until: float | None = None

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._pose_pub = self.create_publisher(RobotPose, 'robot_pose', pose_qos)
        self.create_service(NavControl, 'nav_control', self._on_nav_control, callback_group=self._cb_group)
        self._action_srv = ActionServer(
            self,
            ExecuteRoute,
            'execute_route',
            execute_callback=self._on_execute_route,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self.create_timer(0.1, self._tick_pose, callback_group=self._cb_group)

    # 기능: 10Hz로 robot1 위치를 발행하며 이동 중이면 목표 쪽으로 계속 전진한다.
    def _tick_pose(self) -> None:
        with self._lock:
            if self._moving:
                dx = self._target[0] - self._pose[0]
                dy = self._target[1] - self._pose[1]
                d = math.hypot(dx, dy)
                if d > 0.05:
                    step = min(0.05, d)
                    self._pose[0] += step * (dx / d)
                    self._pose[1] += step * (dy / d)
                    self._pose[2] = math.atan2(dy, dx)
                else:
                    # 목표에 닿으면 왕복 이동해 정지 실패 상태를 지속시킨다.
                    self._target = (-0.714, -0.026) if self._target[0] < -1.5 else (-2.21, 2.88)
            x, y, yaw = self._pose

        msg = RobotPose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.robot_id = 'robot1'
        msg.map_pose.header = msg.header
        msg.map_pose.pose.position.x = x
        msg.map_pose.pose.position.y = y
        msg.map_pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.map_pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.is_localized = True
        msg.position_covariance = 0.02
        self._pose_pub.publish(msg)

    # 기능: 일정 시간 동안만 정지 명령을 실패(success=False) 처리하고, 이후에는 정상 정지(success=True)시킨다.
    def _on_nav_control(self, req: NavControl.Request, res: NavControl.Response) -> NavControl.Response:
        now = time.monotonic()
        with self._lock:
            self._stop_cmd_count += 1
            if self._fail_until is None:
                self._fail_until = now + self._fail_duration_sec
            if now < self._fail_until:
                res.success = False
                res.message = f'평가용 정지 명령 실패 주입 중 (command={req.command})'
                return res
            # 거부 지속 시간이 지나면 정상 복귀하여 정지를 수락한다.
            if req.command in (NavControl.Request.CMD_STOP, NavControl.Request.CMD_PAUSE):
                self._moving = False
            res.success = True
            res.message = f'정지 명령 정상 복귀 수락 (command={req.command})'
            return res

    # 기능: ExecuteRoute 목표를 수락해 이동 상태를 켜고, 정지되거나 관찰 기간이 끝날 때까지 유지한다.
    def _on_execute_route(self, goal_handle):
        wps = goal_handle.request.waypoints
        with self._lock:
            self._moving = True
            if wps:
                self._target = (wps[0].pose.position.x, wps[0].pose.position.y)
        deadline = time.monotonic() + 30.0
        while rclpy.ok(context=self.context) and time.monotonic() < deadline:
            with self._lock:
                moving = self._moving
            if not moving or goal_handle.is_cancel_requested:
                break
            time.sleep(0.1)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result = ExecuteRoute.Result()
            result.status = ExecuteRoute.Result.STATUS_CANCELED
            result.verified_zones = []
            result.unverified_zones = list(goal_handle.request.zone_ids)
            result.message = 'stop_cmd_fail 취소 완료'
            return result
        goal_handle.succeed()
        result = ExecuteRoute.Result()
        result.status = ExecuteRoute.Result.STATUS_COMPLETED
        result.verified_zones = list(goal_handle.request.zone_ids)
        result.unverified_zones = []
        result.message = 'stop_cmd_fail 평가 종료'
        return result


# 기능: /mission/ui_state, /system/health_status, /robot{1,2}/robot_pose를 구독하고 UI 서비스를 호출하는 측정 프로브다.
class FaultEvalProbe:
    """장애 평가용 ROS 2 관측 및 서비스 호출 클라이언트."""

    def __init__(self, context: Context) -> None:
        self.context = context
        self.node = Node('fault_eval_probe', context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)

        self.ui_events: list[tuple[float, MissionUiState]] = []
        self.health_events: list[tuple[float, SystemHealth]] = []
        self.pose_events: dict[str, list[tuple[float, float, float]]] = {'robot1': [], 'robot2': []}

        ui_qos = QoSProfile(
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
        self.node.create_subscription(MissionUiState, '/mission/ui_state', self._on_ui, ui_qos)
        self.node.create_subscription(SystemHealth, '/system/health_status', self._on_health, ui_qos)
        for robot in ROBOTS:
            self.node.create_subscription(
                RobotPose,
                f'/{robot}/robot_pose',
                lambda msg, r=robot: self._on_pose(r, msg),
                pose_qos,
            )

        self.submit_cli = self.node.create_client(SubmitLostItem, '/ui/submit_request')
        self.ctrl_cli = self.node.create_client(ControlMission, '/ui/control_mission')

    # 기능: /mission/ui_state 메시지를 단조 시각과 함께 기록한다.
    def _on_ui(self, msg: MissionUiState) -> None:
        self.ui_events.append((time.monotonic(), msg))

    # 기능: /system/health_status 메시지를 단조 시각과 함께 기록한다.
    def _on_health(self, msg: SystemHealth) -> None:
        self.health_events.append((time.monotonic(), msg))

    # 기능: /robot{1,2}/robot_pose 좌표를 단조 시각과 함께 기록한다.
    def _on_pose(self, robot: str, msg: RobotPose) -> None:
        p = msg.map_pose.pose.position
        self.pose_events[robot].append((time.monotonic(), float(p.x), float(p.y)))

    # 기능: 지정한 시간 동안 이벤트를 수집한다.
    def spin_for(self, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)

    # 기능: 조건을 만족하는 UI 상태가 올 때까지 기다린다.
    def wait_ui(self, predicate, timeout_sec: float, desc: str) -> MissionUiState:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            for _ts, msg in reversed(self.ui_events):
                if predicate(msg):
                    return msg
        raise TimeoutError(f'UI 상태 대기 시간 초과: {desc}')

    # 기능: ROS 2 서비스를 동기 호출한다.
    def call(self, client, req, timeout_sec: float = 10.0):
        deadline = time.monotonic() + timeout_sec
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'서비스 준비 시간 초과: {client.srv_name}')
            self.executor.spin_once(timeout_sec=0.05)
        fut = client.call_async(req)
        while not fut.done():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'서비스 응답 시간 초과: {client.srv_name}')
            self.executor.spin_once(timeout_sec=0.05)
        return fut.result()

    # 기능: 대상 노드의 bool 파라미터를 동적으로 바꾼다.
    def set_bool_param(self, node_name: str, param_name: str, value: bool) -> bool:
        cli = self.node.create_client(SetParameters, f'{node_name}/set_parameters')
        req = SetParameters.Request()
        p = Parameter()
        p.name = param_name
        p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        req.parameters = [p]
        resp = self.call(cli, req, timeout_sec=5.0)
        return bool(resp.results and resp.results[0].successful)

    # 기능: 프로브 노드와 컨텍스트를 정리한다.
    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()


# 기능: launch 프로세스 그룹을 안전하게 종료한다.
def terminate_process(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5.0)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:  # noqa: BLE001
            pass


# 기능: t_fault 이후(선택적 t_end 이전) 로봇들이 실제로 정지한 시각을 계산한다.
# 입력: robot별 (ts, x, y) 목록, t_fault, t_end(선택). 출력: 정지 확인까지 걸린 초(미정지면 None).
def compute_stop_confirm_sec(
    pose_events: dict[str, list[tuple[float, float, float]]],
    t_fault: float,
    t_end: float | None = None,
) -> float | None:
    robot_stop_times: list[float] = []
    for robot in ROBOTS:
        samples = [
            item for item in pose_events[robot]
            if item[0] >= t_fault and (t_end is None or item[0] <= t_end)
        ]
        if len(samples) < 2:
            continue
        anchor_ts, anchor_x, anchor_y = samples[0]
        stopped_at: float | None = None
        for ts, x, y in samples[1:]:
            if dist_2d((anchor_x, anchor_y), (x, y)) >= STOP_MOVE_EPS_M:
                anchor_ts, anchor_x, anchor_y = ts, x, y
                stopped_at = None
            elif ts - anchor_ts >= STOP_HOLD_SEC:
                stopped_at = anchor_ts
                break
        if stopped_at is None:
            return None
        robot_stop_times.append(stopped_at)
    if len(robot_stop_times) < 2:
        return None
    return max(robot_stop_times) - t_fault


# 기능: t_fault 이후(선택적 t_end 이전) 관제 상태 변화로 신규 이동 명령 구간 수를 센다.
# 입력: ui_events 목록, t_fault, t_end(선택). 출력: 이동 시작 전환 횟수.
def count_new_move_commands(
    ui_events: list[tuple[float, MissionUiState]],
    t_fault: float,
    t_end: float | None = None,
) -> int:
    moving_roles = {MissionUiState.ROLE_SEARCH, MissionUiState.ROLE_GUIDE}
    prev_roles = {'robot1': MissionUiState.ROLE_IDLE, 'robot2': MissionUiState.ROLE_IDLE}
    count = 0
    for ts, msg in ui_events:
        cur_roles = {'robot1': msg.robot1_role, 'robot2': msg.robot2_role}
        if ts >= t_fault and (t_end is None or ts < t_end):
            for r in ROBOTS:
                if cur_roles[r] in moving_roles and prev_roles[r] != cur_roles[r]:
                    count += 1
        prev_roles = cur_roles
    return count


# 기능: 지정한 구간에서 로봇 위치가 마지막으로 바뀐 시각을 찾는다. 움직이지 않았으면 None이다.
def last_move(samples, start: float, end: float) -> float | None:
    found, prev = None, None
    for ts, x, y in samples:
        if prev is not None and start <= ts <= end and dist_2d(prev, (x, y)) >= 0.003:
            found = ts
        prev = (x, y)
    return found


# 기능: 개선 전과 후에 같은 기준으로 감지, 정지, 복구를 판정한다. 모니터 신호는 판정에 쓰지 않는다.
# 입력: 시나리오, (시각, 상태) 목록, 로봇별 위치 목록, 주요 시각 사전. 출력: 지표 사전.
# 주의: 정지는 화면 역할 값이 아니라 가짜 로봇의 위치가 실제로 멈췄는지로 본다.
def judge(scenario: str, ui_events, pose_events, t: dict) -> dict[str, object]:
    command = t['resume'] if t.get('resume') is not None else t['finish']
    t_fault = t['fault']
    if scenario == 'nav_blocked':  # 로봇 1이 길에서 멈춘 시각이 실제 장애 시각이다.
        t_fault = last_move(pose_events['robot1'], t['submit'], t['submit'] + 5.0) or t_fault
    elif scenario == 'not_found':  # 두 로봇이 경로를 다 돈 시각이다.
        ends = [last_move(pose_events[r], t['submit'], command) for r in ROBOTS]
        t_fault = max([e for e in ends if e is not None], default=t_fault)

    wanted = (lambda m: m.mission_result == MissionUiState.RESULT_NOT_FOUND) if scenario == 'not_found' else (
        lambda m: m.fc_stage == 'FC-09' or m.mission_result == MissionUiState.RESULT_ABORTED)
    t_ui = next((ts for ts, m in ui_events if t_fault - 0.5 <= ts < command and wanted(m)), None)
    t_idle = next((ts for ts, m in ui_events
                   if t.get('finish') is not None and ts >= t['finish']
                   and m.fc_stage == 'FC-01' and m.mission_id == ''), None)

    stop_ok: object = 'NA'
    stop_sec = None
    if scenario != 'not_found':
        # 정지 거부 시험은 종료를 다시 눌러 대기로 돌아갈 때까지, 나머지는 사람이 명령하기 전까지 본다.
        stop_end = (t_idle if t_idle is not None else t['end']) if scenario == 'stop_cmd_fail' else command
        # 위치 끊김에서는 로봇 1의 위치를 볼 수 없으므로 신호가 돌아온 뒤 서 있는지만 확인한다.
        seen = ('robot2',) if scenario == 'localization_loss' else ROBOTS
        moves = [last_move(pose_events[r], t_fault - 0.5, stop_end) for r in seen]
        moves = [m for m in moves if m is not None]
        if moves:
            stop_sec = max(0.0, max(moves) - t_fault)
        still = all(m <= stop_end - 1.0 for m in moves) if scenario != 'stop_cmd_fail' else t_idle is not None
        if scenario == 'localization_loss':
            still = still and last_move(pose_events['robot1'], t['recover'] + 0.5, command) is None
        # 장애를 알아차릴 때 움직이던 로봇이 있어야 관제가 멈춘 것이다. 경로를 다 돌고 선 것은 뺀다.
        moving = t_ui is not None and any(
            last_move(pose_events[r], t_ui - 1.0, t_ui + 0.5) is not None for r in ROBOTS)
        stop_ok = bool(t_ui is not None and moving and still)

    recover_sec = None
    if scenario in ('camera_disconnect', 'localization_loss'):
        if t.get('resumed') is not None:
            first = next((ts for r in ROBOTS for ts in [
                next((b[0] for a, b in zip(pose_events[r], pose_events[r][1:])
                      if b[0] >= t['resumed'] and dist_2d(a[1:], b[1:]) >= 0.003), None)] if ts is not None), None)
            if first is not None:
                recover_sec = first - t['recover']
        recovered = bool(stop_ok) and recover_sec is not None
    else:
        if t_idle is not None:
            recover_sec = t_idle - t['finish']
        recovered = (t_ui is not None and stop_ok in (True, 'NA') and t_idle is not None
                     and bool(t.get('finish_ok')) and bool(t.get('next_ok')))
    fmt = lambda v: 'NA' if v is None else round(max(0.0, v), 3)
    return {
        'detect_success': t_ui is not None, 'stop_success': stop_ok, 'recovery_success': recovered,
        'detect_sec': fmt(None if t_ui is None else t_ui - t_fault),
        'stop_sec': fmt(stop_sec) if stop_ok is True else 'NA', 'recover_sec': fmt(recover_sec),
        'new_move_cmds_after_fault': count_new_move_commands(ui_events, t_fault, t_end=command),
    }


# 기능: 단일 시나리오 1회 시도를 실행하고 5개 핵심 지표를 측정한다.
def run_single_trial(
    scenario: str,
    trial_idx: int,
    domain_id: str,
    use_health_monitor: bool,
    raw_dir: Path,
) -> dict[str, object]:
    with tempfile.TemporaryDirectory(prefix=f'trace_eval_{scenario}_{trial_idx}_') as tmp_dir:
        db_path = str(Path(tmp_dir) / 'patrol.sqlite3')
        env = build_isolated_env(domain_id, db_path)

        old_env = {k: os.environ.get(k) for k in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_LOCALHOST_ONLY', 'ROS_DOMAIN_ID')}
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        os.environ['ROS_DOMAIN_ID'] = str(domain_id)

        context = Context()
        rclpy.init(context=context)
        probe = FaultEvalProbe(context)
        procs: list[subprocess.Popen] = []
        ros_log_file = (raw_dir / f'{scenario}_trial{trial_idx}_ros.log').open('w', encoding='utf-8')
        stop_fail_node: StopFailRobot1Node | None = None
        stop_fail_exec: MultiThreadedExecutor | None = None
        stop_fail_thread: threading.Thread | None = None
        timeline: list[dict[str, object]] = []
        t_fault: float | None = None

        try:
            launch_scenario = 'robot1_blocked' if scenario == 'nav_blocked' else 'not_found'
            if scenario == 'stop_cmd_fail':
                # stop_cmd_fail에서는 robot1 가짜 주행 노드만 평가용 StopFailRobot1Node로 띄우고 나머지를 개별 실행한다.
                stop_fail_node = StopFailRobot1Node(context)
                stop_fail_exec = MultiThreadedExecutor(num_threads=4, context=context)
                stop_fail_exec.add_node(stop_fail_node)
                stop_fail_thread = threading.Thread(target=stop_fail_exec.spin, daemon=True)
                stop_fail_thread.start()

                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'trace_fakes', 'fake_navigation_node', '--ros-args', '-r', '__ns:=/robot2'],
                    env=env, stdout=ros_log_file, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                ))
                for robot in ROBOTS:
                    procs.append(subprocess.Popen(
                        ['ros2', 'run', 'trace_fakes', 'fake_perception_node', '--ros-args', '-r', f'__ns:=/{robot}'],
                        env=env, stdout=ros_log_file, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                    ))
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'trace_coordinator', 'coordinator_node', '--ros-args',
                     '-p', f'use_health_monitor:={str(use_health_monitor).lower()}'],
                    env=env, stdout=ros_log_file, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                ))
                if use_health_monitor:
                    procs.append(subprocess.Popen(
                        ['ros2', 'run', 'trace_monitor', 'health_monitor_node'],
                        env=env, stdout=ros_log_file, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                    ))
            else:
                cmd = [
                    'ros2', 'launch', 'trace_bringup', 'central_system.launch.py',
                    'use_coordinator:=true',
                    'use_fake_navigation:=true',
                    'use_fake_perception:=true',
                    f'use_health_monitor:={str(use_health_monitor).lower()}',
                    f'scenario:={launch_scenario}',
                ]
                procs.append(subprocess.Popen(
                    cmd, env=env, stdout=ros_log_file, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                ))

            # 1) 관제 FC-01 READY 대기
            probe.wait_ui(
                lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message,
                timeout_sec=25.0,
                desc='FC-01 READY',
            )
            timeline.append({'event': 'ready', 't': time.monotonic()})

            # 2) 분실물 신고 접수
            req = SubmitLostItem.Request()
            req.report_id = f'REP-EVAL-{scenario}-{trial_idx}'
            req.item_type = '가방'
            req.color = '검정'
            req.features = '평가용'
            req.selected_zones = ['zone_a', 'zone_b', 'zone_c']
            res = probe.call(probe.submit_cli, req)
            if not res.accepted:
                raise RuntimeError(f'신고 접수 실패: {res.message}')
            mission_id = res.mission_id
            t_submit = time.monotonic()
            timeline.append({'event': 'submit_accepted', 't': t_submit, 'mission_id': mission_id})

            probe.wait_ui(
                lambda m: m.mission_id == mission_id and m.robot1_role == MissionUiState.ROLE_SEARCH,
                timeout_sec=10.0,
                desc='SEARCHING 진입',
            )

            # 3) 시나리오별 장애 주입 시점(t_fault) 설정
            if scenario == 'not_found':
                # 두 로봇이 탐색 경로(2개 구역 + 1개 구역, 각 2웨이포인트 x 2초 = 약 8초)를 끝낸 시점을 기준으로 한다.
                probe.spin_for(9.0)
                t_fault = time.monotonic()
            elif scenario == 'nav_blocked':
                # robot1은 첫 웨이포인트 중간(약 1초)에서 block_at=0으로 막힌다.
                probe.spin_for(2.0)
                t_fault = time.monotonic()
            elif scenario == 'stop_cmd_fail':
                # 탐색 중 CMD_ABORT로 정지를 명령했을 때 robot1이 정지 명령을 실패하도록 주입한다.
                probe.spin_for(2.0)
                t_fault = time.monotonic()
                abort_req = ControlMission.Request()
                abort_req.mission_id = mission_id
                abort_req.command = ControlMission.Request.CMD_ABORT
                abort_req.reason = 'stop_cmd_fail 평가'
                probe.call(probe.ctrl_cli, abort_req)
            elif scenario == 'camera_disconnect':
                probe.spin_for(2.0)
                t_fault = time.monotonic()
                probe.set_bool_param('/robot1/fake_perception_node', 'publish_status', False)
            elif scenario == 'localization_loss':
                probe.spin_for(2.0)
                t_fault = time.monotonic()
                probe.set_bool_param('/robot1/fake_navigation_node', 'publish_pose', False)
            else:
                raise ValueError(f'알 수 없는 시나리오: {scenario}')

            timeline.append({'event': 'fault_injected', 't': t_fault})
            probe.spin_for(OBSERVE_WINDOW_SEC)

            t_recover: float | None = None
            t_resume_cmd: float | None = None
            t_finish_cmd: float | None = None
            resume_ok = False
            finish_ok = False
            t_resumed: float | None = None

            # 통신/센서 단절 시나리오는 자동 정지 관찰 후 신호를 되살리고 CMD_RESUME으로 탐색 재개를 확인한다.
            if scenario in ('camera_disconnect', 'localization_loss'):
                t_recover = time.monotonic()
                if scenario == 'camera_disconnect':
                    probe.set_bool_param('/robot1/fake_perception_node', 'publish_status', True)
                else:
                    probe.set_bool_param('/robot1/fake_navigation_node', 'publish_pose', True)
                timeline.append({'event': 'signal_restored', 't': t_recover})
                probe.spin_for(2.0)
                # 관제는 신호가 안정될 때까지 재개를 거절한다. 운영자가 다시 누르는 것처럼 1초마다 최대 15초 요청한다.
                t_resume_cmd = time.monotonic()
                while time.monotonic() - t_resume_cmd < 15.0 and not resume_ok:
                    resume_req = ControlMission.Request()
                    resume_req.mission_id = mission_id
                    resume_req.command = ControlMission.Request.CMD_RESUME
                    resume_req.reason = f'{scenario} 신호 복구 후 탐색 재개'
                    t_resumed_try = time.monotonic()
                    resume_res = probe.call(probe.ctrl_cli, resume_req, timeout_sec=10.0)
                    resume_ok = bool(resume_res.success)
                    timeline.append({'event': 'cmd_resume', 't': t_resumed_try, 'success': resume_ok,
                                     'message': resume_res.message})
                    if resume_ok:
                        t_resumed = t_resumed_try
                    else:
                        probe.spin_for(1.0)
                probe.spin_for(RECOVER_WINDOW_SEC)
            else:
                # 미발견·길 막힘·정지 실패 시나리오는 운영자 CMD_FINISH를 보내 IDLE 복귀 및 재시도 종료를 확인한다.
                t_finish_cmd = time.monotonic()
                finish_req = ControlMission.Request()
                finish_req.mission_id = mission_id
                finish_req.command = ControlMission.Request.CMD_FINISH
                finish_req.reason = f'{scenario} 운영자 종료 확인'
                try:
                    finish_res = probe.call(probe.ctrl_cli, finish_req, timeout_sec=10.0)
                    finish_ok = bool(finish_res.success)
                    timeline.append({'event': 'cmd_finish', 't': t_finish_cmd, 'success': finish_ok, 'message': finish_res.message})
                except TimeoutError as exc:
                    timeline.append({'event': 'cmd_finish_timeout', 't': t_finish_cmd, 'error': str(exc)})
                probe.spin_for(6.0)

            t_end = time.monotonic()

            # 5) 종료형 시나리오(not_found, nav_blocked, stop_cmd_fail)는 CMD_FINISH 후 다음 신고 가능 여부를 확인한다.
            if scenario in ('camera_disconnect', 'localization_loss'):
                next_submit_possible: object = 'NA'
            else:
                next_req = SubmitLostItem.Request()
                next_req.report_id = f'REP-NEXT-{scenario}-{trial_idx}'
                next_req.item_type = '가방'
                next_req.selected_zones = ['zone_a']
                try:
                    next_res = probe.call(probe.submit_cli, next_req, timeout_sec=10.0)
                    next_submit_possible = bool(next_res.accepted)
                    timeline.append({
                        'event': 'next_submit_checked',
                        'accepted': next_submit_possible,
                        'message': next_res.message,
                    })
                except TimeoutError as exc:
                    next_submit_possible = False
                    timeline.append({'event': 'next_submit_timeout', 'error': str(exc)})

            metrics = judge(scenario, probe.ui_events, probe.pose_events, {
                'submit': t_submit, 'fault': t_fault, 'recover': t_recover, 'resume': t_resume_cmd,
                'resumed': t_resumed, 'finish': t_finish_cmd, 'end': t_end,
                'finish_ok': finish_ok, 'next_ok': next_submit_possible,
            })
            return {'scenario': scenario, 'trial': trial_idx, 'error': '',
                    'next_submit_possible': next_submit_possible, **metrics}
        except Exception as exc:  # noqa: BLE001
            timeline.append({'event': 'trial_error', 'error': str(exc)})
            # 시험 자체가 깨진 것은 기능 실패로 세지 않고 오류로 남긴다.
            return {'scenario': scenario, 'trial': trial_idx, 'error': str(exc) or type(exc).__name__}
        finally:
            raw_log_path = raw_dir / f'{scenario}_trial{trial_idx}.json'
            raw_log_path.write_text(
                json.dumps(
                    {
                        'scenario': scenario,
                        'trial': trial_idx,
                        'use_health_monitor': use_health_monitor,
                        't_fault': t_fault,
                        'timeline': timeline,
                        'ui': [[round(ts, 3), m.fc_stage, int(m.mission_result), m.mission_id, m.status_message]
                               for ts, m in probe.ui_events],
                        'pose': {k: [[round(a, 3), round(b, 4), round(c, 4)] for a, b, c in v]
                                 for k, v in probe.pose_events.items()},
                        'ui_state_count': len(probe.ui_events),
                        'health_count': len(probe.health_events),
                    },
                    ensure_ascii=False,
                    indent=2,
                ),
                encoding='utf-8',
            )
            if stop_fail_exec is not None:
                stop_fail_exec.shutdown()
            if stop_fail_node is not None:
                stop_fail_node.destroy_node()
            probe.close()
            context.try_shutdown()
            for proc in procs:
                terminate_process(proc)
            ros_log_file.close()
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v


# 기능: 명령행 인자를 읽어 전체 시나리오 x 반복 횟수를 실행하고 CSV를 저장한다.
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='5대 장애 시나리오 평가 하네스')
    parser.add_argument('--label', default='baseline', help='결과 라벨 (baseline / improved)')
    parser.add_argument('--trials', type=int, default=3, help='시나리오당 반복 횟수 (기본 3)')
    parser.add_argument('--domain-id', default='80', help='격리된 시작 ROS_DOMAIN_ID (기본 80, 시도별 80~94)')
    parser.add_argument('--use-health-monitor', action='store_true', help='trace_health_monitor_node 함께 실행')
    parser.add_argument('--output-dir', required=True, help='CSV와 로그를 저장할 폴더')
    args = parser.parse_args(argv)

    out_dir = Path(args.output_dir)
    raw_dir = out_dir / 'raw'
    raw_dir.mkdir(parents=True, exist_ok=True)

    rows: list[dict[str, object]] = []
    global_idx = 0
    for scenario in SCENARIOS:
        for trial in range(1, args.trials + 1):
            trial_domain = str(int(args.domain_id) + global_idx)
            global_idx += 1
            print(f'[{args.label}] {scenario} trial {trial}/{args.trials} (domain={trial_domain}) 실행 중...')
            row = run_single_trial(scenario, trial, trial_domain, args.use_health_monitor, raw_dir)
            row['label'] = args.label
            rows.append(row)

    csv_path = out_dir / 'metrics.csv'
    fieldnames = ['label', 'scenario', 'trial', 'detect_success', 'stop_success', 'recovery_success', 'detect_sec',
                  'stop_sec', 'recover_sec', 'new_move_cmds_after_fault', 'next_submit_possible', 'error']
    with csv_path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    print(f'완료: {csv_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
