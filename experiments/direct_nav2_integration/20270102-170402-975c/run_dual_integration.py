#!/usr/bin/env python3
"""robot1·robot2 실물 2대 기준 Direct-Nav2 관제 통합 검증(D1~D4) 실행·기록 스크립트.

전제:
- robot1, robot2 브링업(Localization + Nav2), coverage_search_node(2대),
  fake_perception_node(/robot2), 실제 trace_perception_node(/robot1, ERR_CAMERA_LOST 상태),
  trace_coordinator_node(require_ready_before_submit:=true)가 이미 기동 중.
- 후보 발견 로봇은 'robot1'로 주입해 robot1=GUARD, robot2=GUIDE 역할을 검증한다.
"""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from trace_interfaces.msg import DetectionEvent, MissionUiState, PerceptionStatus
from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

RUN_DIR = Path(__file__).resolve().parent
RAW_DIR = RUN_DIR / 'raw'
ROBOTS = ('robot1', 'robot2')

WAIT_DESK_XY = (-0.660, -0.583)  # zones.yaml user_wait_zones[0].pose
ZONE_A_SAFE_XY = (-2.640, 2.930)  # zones.yaml zone_a.safe_arrival_pose
DOCK_XY = {
    'robot1': (-0.714, -0.026),  # zones.yaml dock_approach_poses[robot1]
    'robot2': (-0.605, -1.140),  # zones.yaml dock_approach_poses[robot2]
}
STOP_LIN_EPS = 0.02  # m/s
STOP_ANG_EPS = 0.05  # rad/s
MIN_SEP_CRITERIA_M = 0.60  # NAV-Q03 기준


def _dist(a: tuple[float, float] | None, b: tuple[float, float] | None) -> float | None:
    """두 평면 좌표 간 유클리드 거리(m)를 돌려준다."""
    if a is None or b is None:
        return None
    return math.hypot(a[0] - b[0], a[1] - b[1])


class DualIntegrationRunner(Node):
    """D1~D4 시나리오를 순서대로 실행하고 원본 이벤트·이격·지표를 저장하는 노드."""

    def __init__(self) -> None:
        super().__init__('dual_integration_runner')
        RAW_DIR.mkdir(parents=True, exist_ok=True)
        self._events_fp = open(RAW_DIR / 'events.jsonl', 'w', encoding='utf-8')
        self._t0 = time.monotonic()
        self._phase = 'D1_INIT'

        self.amcl_xy: dict[str, tuple[float, float] | None] = {r: None for r in ROBOTS}
        self.amcl_cov: dict[str, float | None] = {r: None for r in ROBOTS}
        self.odom_v: dict[str, float] = {r: 0.0 for r in ROBOTS}
        self.odom_w: dict[str, float] = {r: 0.0 for r in ROBOTS}
        self.odom_cnt: dict[str, int] = {r: 0 for r in ROBOTS}
        self.perc_err: dict[str, str] = {r: '' for r in ROBOTS}
        self.cov_status: dict[str, Any] = {}
        self.queue_status: dict[str, Any] = {}
        self.ui_state: MissionUiState | None = None
        self.cov_commands: list[tuple[float, str]] = []
        self.return_order_msgs: list[tuple[float, str]] = []
        self.trace: list[tuple[Any, ...]] = []
        self._last_trace_t = 0.0

        img_path = os.path.join(
            get_package_share_directory('trace_fakes'), 'resource', 'test_item.jpg'
        )
        with open(img_path, 'rb') as stream:
            self._jpeg = stream.read()

        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        event_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        for r in ROBOTS:
            self.create_subscription(
                PoseWithCovarianceStamped, f'/{r}/amcl_pose',
                lambda m, rr=r: self._on_amcl(rr, m), latched,
            )
            self.create_subscription(
                Odometry, f'/{r}/odom',
                lambda m, rr=r: self._on_odom(rr, m), odom_qos,
            )
            self.create_subscription(
                PerceptionStatus, f'/{r}/perception/status',
                lambda m, rr=r: self._on_perc_status(rr, m), 5,
            )
        self.create_subscription(String, '/navigation/coverage_status', self._on_cov_status, 10)
        self.create_subscription(String, '/mission/queue_status', self._on_queue_status, latched)
        self.create_subscription(MissionUiState, '/mission/ui_state', self._on_ui_state, latched)
        self.create_subscription(String, '/coverage/command', self._on_cov_cmd, 10)

        self.det_pub = self.create_publisher(DetectionEvent, '/robot1/perception/detections', event_qos)
        self.cov_cmd_pub = self.create_publisher(String, '/coverage/command', 10)

        self.cli_submit = self.create_client(SubmitLostItem, '/ui/submit_request')
        self.cli_cand = self.create_client(ConfirmCandidate, '/ui/confirm_candidate')
        self.cli_dep = self.create_client(ConfirmDeparture, '/ui/confirm_departure')
        self.cli_ctrl = self.create_client(ControlMission, '/ui/control_mission')

    def _elapsed(self) -> float:
        return round(time.monotonic() - self._t0, 3)

    def _log(self, kind: str, data: dict[str, Any]) -> None:
        rec = {'t_s': self._elapsed(), 'wall': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'phase': self._phase, 'kind': kind, **data}
        self._events_fp.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self._events_fp.flush()
        print(f"[{rec['t_s']:7.2f}s][{self._phase}] {kind}: {json.dumps(data, ensure_ascii=False)}", flush=True)

    def _record_trace(self) -> None:
        now = time.monotonic()
        if now - self._last_trace_t < 0.08:  # ~12.5 Hz 샘플링
            return
        self._last_trace_t = now
        p1, p2 = self._robot_xy('robot1'), self._robot_xy('robot2')
        sep = _dist(p1, p2)
        self.trace.append((
            self._elapsed(), self._phase,
            round(p1[0], 4) if p1 else '', round(p1[1], 4) if p1 else '',
            round(self.odom_v['robot1'], 4), round(self.odom_w['robot1'], 4),
            round(p2[0], 4) if p2 else '', round(p2[1], 4) if p2 else '',
            round(self.odom_v['robot2'], 4), round(self.odom_w['robot2'], 4),
            round(sep, 4) if sep is not None else '',
        ))

    def _on_amcl(self, r: str, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.amcl_xy[r] = (float(p.x), float(p.y))
        self.amcl_cov[r] = max(float(msg.pose.covariance[0]), float(msg.pose.covariance[7]))

    def _on_odom(self, r: str, msg: Odometry) -> None:
        self.odom_v[r] = float(msg.twist.twist.linear.x)
        self.odom_w[r] = float(msg.twist.twist.angular.z)
        self.odom_cnt[r] += 1
        self._record_trace()

    def _on_perc_status(self, r: str, msg: PerceptionStatus) -> None:
        self.perc_err[r] = str(msg.error_code or '')

    def _on_cov_status(self, msg: String) -> None:
        try:
            self.cov_status = json.loads(msg.data)
        except ValueError:
            return

    def _on_queue_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        prev = self.queue_status
        self.queue_status = data
        if (
            prev.get('state') != data.get('state')
            or prev.get('fc_stage') != data.get('fc_stage')
            or prev.get('robot_zones') != data.get('robot_zones')
        ):
            self._log('queue_state', {
                'state': data.get('state'),
                'fc_stage': data.get('fc_stage'),
                'active_mission_id': data.get('active_mission_id'),
                'robot_zones': data.get('robot_zones'),
            })

    def _on_ui_state(self, msg: MissionUiState) -> None:
        prev_msg = self.ui_state.status_message if self.ui_state else None
        self.ui_state = msg
        if prev_msg != msg.status_message:
            if '도크 복귀 중' in msg.status_message or '복귀 완료 후' in msg.status_message:
                self.return_order_msgs.append((self._elapsed(), msg.status_message))
            self._log('ui_state', {
                'mission_id': msg.mission_id,
                'fc_stage': msg.fc_stage,
                'r1_role': int(msg.robot1_role),
                'r2_role': int(msg.robot2_role),
                'has_cand': bool(msg.has_pending_candidate),
                'wait_dep': bool(msg.waiting_departure_confirm),
                'result': int(msg.mission_result),
                'status_message': msg.status_message,
            })

    def _on_cov_cmd(self, msg: String) -> None:
        self.cov_commands.append((self._elapsed(), msg.data))
        self._log('coverage_cmd', {'raw': msg.data})

    def _robot_xy(self, r: str) -> tuple[float, float] | None:
        """AMCL 실시간 위치 우선, 없으면 coverage_status TF 위치 사용."""
        if self.amcl_xy[r] is not None:
            return self.amcl_xy[r]
        info = (self.cov_status.get('robots') or {}).get(r) or {}
        pose = info.get('pose')
        if isinstance(pose, list) and len(pose) >= 2:
            return (float(pose[0]), float(pose[1]))
        return None

    def _is_moving(self, r: str) -> bool:
        return abs(self.odom_v[r]) > 0.03 or abs(self.odom_w[r]) > 0.1

    def _is_stopped(self, r: str) -> bool:
        return abs(self.odom_v[r]) <= STOP_LIN_EPS and abs(self.odom_w[r]) <= STOP_ANG_EPS

    def _both_stopped(self) -> bool:
        return all(self._is_stopped(r) for r in ROBOTS)

    def _spin_for(self, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _wait_until(self, predicate, timeout_sec: float, label: str) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        self._log('timeout', {
            'label': label,
            'queue_state': self.queue_status.get('state'),
            'cov_robots': (self.cov_status.get('robots') or {}),
            'amcl_xy': self.amcl_xy,
            'odom_v': self.odom_v,
            'odom_w': self.odom_w,
        })
        return False

    def _call_srv(self, cli, req, timeout_sec: float = 10.0):
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'서비스 미준비: {cli.srv_name}')
        fut = cli.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            raise RuntimeError(f'서비스 응답 시간 초과: {cli.srv_name}')
        return fut.result()

    def _publish_candidate(self, mission_id: str, candidate_id: str, zone_id: str, xy: tuple[float, float]) -> None:
        msg = DetectionEvent()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.robot_id = 'robot1'
        msg.mission_id = mission_id
        msg.candidate_id = candidate_id
        msg.mode = 3  # MODE_ACTIVE_SEARCH
        msg.label = 'black bag'
        msg.confidence = 0.92
        msg.object_pose.x = float(xy[0])
        msg.object_pose.y = float(xy[1])
        msg.object_pose.z = 0.0
        msg.zone_id = zone_id
        msg.snapshot_jpeg.header = msg.header
        msg.snapshot_jpeg.format = 'jpeg'
        msg.snapshot_jpeg.data = self._jpeg
        self.det_pub.publish(msg)
        self._log('inject_candidate', {'mission_id': mission_id, 'candidate_id': candidate_id, 'zone_id': zone_id, 'xy': xy})

    def _emergency_stop(self, reason: str) -> None:
        self._log('emergency_stop', {'reason': reason})
        self.cov_cmd_pub.publish(String(data=json.dumps({'cmd': 'stop'})))
        mid = self.queue_status.get('active_mission_id') or ''
        if mid and self.cli_ctrl.service_is_ready():
            self.cli_ctrl.call_async(ControlMission.Request(mission_id=mid, command=1, reason=reason))
        self._spin_for(0.5)

    def _min_sep_for(self, phase_prefixes: tuple[str, ...]) -> tuple[float | None, float | None, int]:
        samples = [
            (row[0], row[10]) for row in self.trace
            if any(row[1].startswith(p) for p in phase_prefixes) and row[10] != ''
        ]
        if not samples:
            return None, None, 0
        min_t, min_d = min(samples, key=lambda x: x[1])
        return round(min_d, 4), round(min_t, 2), len(samples)

    def _wait_return_dock_with_order(self, timeout_sec: float = 150.0) -> dict[str, Any]:
        """순차 도크 복귀 중 두 로봇의 첫 이동 시각과 최종 오차를 기록한다."""
        t_start = time.monotonic()
        first_move_t: dict[str, float | None] = {r: None for r in ROBOTS}
        deadline = t_start + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                if first_move_t[r] is None and self._is_moving(r):
                    first_move_t[r] = round(time.monotonic() - t_start, 3)
            if self.queue_status.get('state') == 'IDLE':
                break
        ok_idle = self.queue_status.get('state') == 'IDLE'
        total_s = round(time.monotonic() - t_start, 3)
        final_poses = {r: self._robot_xy(r) for r in ROBOTS}
        errs = {r: round(_dist(final_poses[r], DOCK_XY[r]), 4) if final_poses[r] else None for r in ROBOTS}
        return {
            'ok_idle': ok_idle, 'total_s': total_s, 'first_move_s': first_move_t,
            'final_poses': final_poses, 'errors_m': errs,
        }

    def run_all(self) -> tuple[dict[str, Any], list[dict[str, Any]]]:
        summary: dict[str, Any] = {'scenarios': {}, 'passed': False}
        metrics: list[dict[str, Any]] = []

        # ---------------- D1: 2대 동시 FC-01 READY ----------------
        self._phase = 'D1_READY'
        ready = self._wait_until(
            lambda: (
                all(self.amcl_xy[r] is not None and self.odom_cnt[r] >= 5 for r in ROBOTS)
                and bool(self.cov_status.get('grid_ready'))
                and self.queue_status.get('state') == 'IDLE'
                and self.cli_submit.service_is_ready()
            ),
            timeout_sec=12.0,
            label='D1_dual_ready',
        )
        if not ready:
            raise RuntimeError('D1 사전 준비(2대 amcl/odom/coverage/coordinator) 미충족')
        d1 = {
            'name': 'D1_dual_fc01_ready',
            'poses': {r: self._robot_xy(r) for r in ROBOTS},
            'amcl_cov': {r: round(self.amcl_cov[r] or -1.0, 4) for r in ROBOTS},
            'odom_cnt': dict(self.odom_cnt),
            'perc_error_code': dict(self.perc_err),
            'initial_sep_m': round(_dist(self._robot_xy('robot1'), self._robot_xy('robot2')) or -1.0, 4),
            'passed': True,
        }
        summary['scenarios']['D1'] = d1
        self._log('d1_ready_ok', d1)
        for r in ROBOTS:
            metrics.append({'trial': 'D1', 'robot_id': r, 'metric': 'initial_amcl_cov', 'value': d1['amcl_cov'][r], 'unit': 'm^2', 'note': f'perc_err={d1["perc_error_code"][r] or "OK"}'})

        # ---------------- D2: 2대 분할 탐색 + 이격 + 동시 pause + 거절 resume ----------------
        self._phase = 'D2_SEARCH'
        cmd_idx = len(self.cov_commands)
        sub_req = SubmitLostItem.Request(
            report_id='int-dual-d2',
            item_type='bag',
            color='black',
            features='',
            selected_zones=['zone_a', 'zone_b'],
        )
        sub_req.user_wait_pose.header.frame_id = 'map'
        sub_req.user_wait_pose.pose.position.x = WAIT_DESK_XY[0]
        sub_req.user_wait_pose.pose.position.y = WAIT_DESK_XY[1]
        sub_req.user_wait_pose.pose.orientation.w = 1.0
        sub_res = self._call_srv(self.cli_submit, sub_req)
        self._log('srv_submit_d2', {'accepted': sub_res.accepted, 'mission_id': sub_res.mission_id, 'message': sub_res.message})
        if not sub_res.accepted:
            raise RuntimeError(f'D2 신고 거절: {sub_res.message}')
        mid = sub_res.mission_id

        ok_search = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'D2_SEARCHING')
        ok_start = self._wait_until(lambda: any('"start"' in raw for _, raw in self.cov_commands[cmd_idx:]), 5.0, 'D2_start_cmd')
        seen_moving = {r: False for r in ROBOTS}
        deadline_mv = time.monotonic() + 20.0
        while time.monotonic() < deadline_mv and not all(seen_moving.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                info = (self.cov_status.get('robots') or {}).get(r) or {}
                if self._is_moving(r) or info.get('state') == 'MOVING':
                    seen_moving[r] = True
        self._spin_for(5.0)  # 2대 동시 분할 주행 구간 관찰
        zones_locked = {r: ((self.cov_status.get('robots') or {}).get(r) or {}).get('locked_zone', '') for r in ROBOTS}
        goals_during = {r: ((self.cov_status.get('robots') or {}).get(r) or {}).get('goal') for r in ROBOTS}
        self._log('d2_split_snapshot', {'seen_moving': seen_moving, 'zones_locked': zones_locked, 'goals': goals_during})

        # 후보 주입 -> 2대 동시 pause 정지
        self._phase = 'D2_PAUSE'
        p_idx = len(self.cov_commands)
        t_cand = time.monotonic()
        self._publish_candidate(mid, 'cand-d2-001', 'zone_a', (-2.068, 4.066))
        ok_wait = self._wait_until(lambda: self.queue_status.get('state') == 'WAITING_USER_CONFIRM', 5.0, 'D2_WAITING_USER_CONFIRM')
        ok_pause_cmd = self._wait_until(lambda: any('"pause"' in raw for _, raw in self.cov_commands[p_idx:]), 5.0, 'D2_pause_cmd')
        stop_t: dict[str, float | None] = {r: None for r in ROBOTS}
        dl_st = time.monotonic() + 5.0
        while time.monotonic() < dl_st and any(v is None for v in stop_t.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                if stop_t[r] is None and self._is_stopped(r):
                    stop_t[r] = round(time.monotonic() - t_cand, 3)
        ok_both_stop = all(v is not None for v in stop_t.values())

        # 후보 거절 -> 2대 동시 resume 재탐색
        self._phase = 'D2_RESUME'
        r_idx = len(self.cov_commands)
        rej_res = self._call_srv(self.cli_cand, ConfirmCandidate.Request(mission_id=mid, candidate_id='cand-d2-001', accept=False))
        self._log('srv_reject_d2', {'processed': rej_res.processed, 'message': rej_res.message})
        ok_res_state = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'D2_RESUME_SEARCHING')
        ok_res_cmd = self._wait_until(lambda: any('"resume"' in raw for _, raw in self.cov_commands[r_idx:]), 5.0, 'D2_resume_cmd')
        resumed_mv = {r: False for r in ROBOTS}
        dl_rm = time.monotonic() + 20.0
        while time.monotonic() < dl_rm and not all(resumed_mv.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                info = (self.cov_status.get('robots') or {}).get(r) or {}
                if self._is_moving(r) or info.get('state') == 'MOVING':
                    resumed_mv[r] = True
        self._spin_for(3.0)
        d2_min_sep, d2_min_t, d2_n = self._min_sep_for(('D2_',))
        d2 = {
            'name': 'D2_dual_search_pause_resume',
            'mission_id': mid,
            'ok_search': ok_search, 'ok_start': ok_start, 'both_moving': all(seen_moving.values()),
            'seen_moving': seen_moving, 'zones_locked': zones_locked, 'goals': goals_during,
            'ok_wait': ok_wait, 'ok_pause_cmd': ok_pause_cmd, 'ok_both_stop': ok_both_stop,
            'pause_stop_s': stop_t,
            'reject_processed': bool(rej_res.processed), 'ok_res_state': ok_res_state,
            'ok_res_cmd': ok_res_cmd, 'resumed_moving': resumed_mv,
            'min_sep_m': d2_min_sep, 'min_sep_at_s': d2_min_t, 'n_sep_samples': d2_n,
            'sep_ok': (d2_min_sep is not None and d2_min_sep >= MIN_SEP_CRITERIA_M),
            'passed': all([
                ok_search, ok_start, all(seen_moving.values()), ok_wait, ok_pause_cmd,
                ok_both_stop, rej_res.processed, ok_res_state, ok_res_cmd, all(resumed_mv.values()),
            ]),
        }
        summary['scenarios']['D2'] = d2
        metrics.extend([
            {'trial': 'D2', 'robot_id': 'robot1', 'metric': 'pause_stop_time', 'value': stop_t['robot1'], 'unit': 's', 'note': 'cand to stop'},
            {'trial': 'D2', 'robot_id': 'robot2', 'metric': 'pause_stop_time', 'value': stop_t['robot2'], 'unit': 's', 'note': 'cand to stop'},
            {'trial': 'D2', 'robot_id': 'dual', 'metric': 'd2_min_separation', 'value': d2_min_sep, 'unit': 'm', 'note': f'n={d2_n}, limit>=0.60m'},
        ])
        if not d2['passed']:
            raise RuntimeError(f'D2 실패: {d2}')

        # ---------------- D3: 수락 → 역할 전환 → robot2 안내 → 2대 순차 도크 복귀 ----------------
        self._phase = 'D3_ACCEPT_GUIDE'
        self._publish_candidate(mid, 'cand-d3-002', 'zone_a', (-2.21, 2.88))
        ok_d3_wait = self._wait_until(lambda: self.queue_status.get('state') == 'WAITING_USER_CONFIRM', 5.0, 'D3_WAITING_USER_CONFIRM')
        self._wait_until(self._both_stopped, 5.0, 'D3_both_stopped')
        s_idx = len(self.cov_commands)
        t_acc = time.monotonic()
        acc_res = self._call_srv(self.cli_cand, ConfirmCandidate.Request(mission_id=mid, candidate_id='cand-d3-002', accept=True))
        self._log('srv_accept_d3', {'processed': acc_res.processed, 'message': acc_res.message})
        ok_role = self._wait_until(
            lambda: (
                self.queue_status.get('state') == 'ROLE_SWITCHING'
                and self.ui_state is not None
                and self.ui_state.robot1_role == MissionUiState.ROLE_GUARD
                and self.ui_state.robot2_role == MissionUiState.ROLE_GUIDE
            ),
            5.0, 'D3_ROLE_SWITCHING',
        )
        ok_stop_cmd = self._wait_until(lambda: any('"stop"' in raw for _, raw in self.cov_commands[s_idx:]), 5.0, 'D3_cov_stop')
        ok_pickup = self._wait_until(lambda: self.ui_state is not None and bool(self.ui_state.waiting_departure_confirm), 90.0, 'D3_GUIDE_PICKUP')
        pickup_s = round(time.monotonic() - t_acc, 3)
        pickup_pose = self._robot_xy('robot2')
        pickup_err = round(_dist(pickup_pose, WAIT_DESK_XY), 4) if pickup_pose else None
        self._log('d3_pickup_arrived', {'ok': ok_pickup, 'elapsed_s': pickup_s, 'pose': pickup_pose, 'err_m': pickup_err})

        t_dep = time.monotonic()
        dep_res = self._call_srv(self.cli_dep, ConfirmDeparture.Request(mission_id=mid, confirmed=True))
        self._log('srv_depart_d3', {'started': dep_res.started, 'message': dep_res.message})
        ok_escort = self._wait_until(lambda: self.queue_status.get('state') == 'ARRIVED_HANDOFF', 120.0, 'D3_GUIDE_ESCORT')
        escort_s = round(time.monotonic() - t_dep, 3)
        escort_pose = self._robot_xy('robot2')
        escort_err = round(_dist(escort_pose, ZONE_A_SAFE_XY), 4) if escort_pose else None
        handoff_roles = (int(self.ui_state.robot1_role), int(self.ui_state.robot2_role)) if self.ui_state else None
        self._log('d3_escort_arrived', {'ok': ok_escort, 'elapsed_s': escort_s, 'pose': escort_pose, 'err_m': escort_err, 'handoff_roles': handoff_roles})

        # 실물 2대 순차 도크 복귀 (GUIDE robot2 -> GUARD robot1)
        self._phase = 'D3_RETURN_SEQ'
        ret_msg_idx = len(self.return_order_msgs)
        fin_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid, command=2, reason='d3 complete'))
        self._log('srv_finish_d3', {'success': fin_res.success, 'message': fin_res.message})
        ret_d3 = self._wait_return_dock_with_order(timeout_sec=150.0)
        d3_msgs = [m for _, m in self.return_order_msgs[ret_msg_idx:]]
        self._log('d3_return_done', {'ret': ret_d3, 'msgs': d3_msgs})
        d3 = {
            'name': 'D3_accept_escort_dual_seq_return',
            'ok_d3_wait': ok_d3_wait, 'accept_processed': bool(acc_res.processed), 'ok_role': ok_role,
            'ok_stop_cmd': ok_stop_cmd, 'ok_pickup': ok_pickup, 'pickup_s': pickup_s, 'pickup_err_m': pickup_err,
            'dep_started': bool(dep_res.started), 'ok_escort': ok_escort, 'escort_s': escort_s, 'escort_err_m': escort_err,
            'handoff_roles': handoff_roles, 'finish_success': bool(fin_res.success),
            'return_order_msgs': d3_msgs, 'dock_return': ret_d3,
            'passed': all([
                ok_d3_wait, acc_res.processed, ok_role, ok_stop_cmd, ok_pickup,
                dep_res.started, ok_escort, fin_res.success, ret_d3['ok_idle'],
            ]),
        }
        summary['scenarios']['D3'] = d3
        metrics.extend([
            {'trial': 'D3', 'robot_id': 'robot2', 'metric': 'pickup_time', 'value': pickup_s, 'unit': 's', 'note': 'accept to wait_desk'},
            {'trial': 'D3', 'robot_id': 'robot2', 'metric': 'pickup_goal_error', 'value': pickup_err, 'unit': 'm', 'note': 'AMCL/TF vs wait_desk'},
            {'trial': 'D3', 'robot_id': 'robot2', 'metric': 'escort_time', 'value': escort_s, 'unit': 's', 'note': 'depart to zone_a safe'},
            {'trial': 'D3', 'robot_id': 'robot2', 'metric': 'escort_goal_error', 'value': escort_err, 'unit': 'm', 'note': 'AMCL/TF vs zone_a safe'},
            {'trial': 'D3', 'robot_id': 'robot1', 'metric': 'dock_goal_error', 'value': ret_d3['errors_m']['robot1'], 'unit': 'm', 'note': 'seq 2nd (GUARD)'},
            {'trial': 'D3', 'robot_id': 'robot2', 'metric': 'dock_goal_error', 'value': ret_d3['errors_m']['robot2'], 'unit': 'm', 'note': 'seq 1st (GUIDE)'},
        ])
        if not d3['passed']:
            raise RuntimeError(f'D3 실패: {d3}')

        # ---------------- D4: 2대 동시 주행 중 CMD_ABORT → 즉시 정지 + 5s 유지 → 순차 복귀 ----------------
        self._phase = 'D4_ABORT'
        sub4_req = SubmitLostItem.Request(
            report_id='int-dual-d4',
            item_type='wallet',
            color='brown',
            features='',
            selected_zones=['zone_a', 'zone_b'],
        )
        sub4_req.user_wait_pose.header.frame_id = 'map'
        sub4_req.user_wait_pose.pose.position.x = WAIT_DESK_XY[0]
        sub4_req.user_wait_pose.pose.position.y = WAIT_DESK_XY[1]
        sub4_req.user_wait_pose.pose.orientation.w = 1.0
        sub4_res = self._call_srv(self.cli_submit, sub4_req)
        self._log('srv_submit_d4', {'accepted': sub4_res.accepted, 'mission_id': sub4_res.mission_id, 'message': sub4_res.message})
        mid4 = sub4_res.mission_id
        ok_d4_search = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'D4_SEARCHING')
        d4_mv = {r: False for r in ROBOTS}
        dl4 = time.monotonic() + 20.0
        while time.monotonic() < dl4 and not all(d4_mv.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                info = (self.cov_status.get('robots') or {}).get(r) or {}
                if self._is_moving(r) or info.get('state') == 'MOVING':
                    d4_mv[r] = True
        self._spin_for(3.0)
        t_ab = time.monotonic()
        ab_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid4, command=1, reason='d4 dual abort test'))
        self._log('srv_abort_d4', {'success': ab_res.success, 'message': ab_res.message})
        ok_aborted = self._wait_until(lambda: self.queue_status.get('state') == 'ABORTED', 5.0, 'D4_ABORTED')
        ab_stop_t: dict[str, float | None] = {r: None for r in ROBOTS}
        dl_as = time.monotonic() + 5.0
        while time.monotonic() < dl_as and any(v is None for v in ab_stop_t.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                if ab_stop_t[r] is None and self._is_stopped(r):
                    ab_stop_t[r] = round(time.monotonic() - t_ab, 3)
        ok_ab_both = all(v is not None for v in ab_stop_t.values())

        max_post_v = {r: 0.0 for r in ROBOTS}
        max_post_w = {r: 0.0 for r in ROBOTS}
        hold_dl = time.monotonic() + 5.0
        while time.monotonic() < hold_dl:
            rclpy.spin_once(self, timeout_sec=0.05)
            for r in ROBOTS:
                max_post_v[r] = max(max_post_v[r], abs(self.odom_v[r]))
                max_post_w[r] = max(max_post_w[r], abs(self.odom_w[r]))
        no_restart = all(max_post_v[r] <= 0.03 and max_post_w[r] <= 0.08 for r in ROBOTS)

        self._phase = 'D4_RETURN_SEQ'
        ret4_msg_idx = len(self.return_order_msgs)
        fin4_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid4, command=2, reason='d4 cleanup'))
        self._log('srv_finish_d4', {'success': fin4_res.success, 'message': fin4_res.message})
        ret_d4 = self._wait_return_dock_with_order(timeout_sec=150.0)
        d4_msgs = [m for _, m in self.return_order_msgs[ret4_msg_idx:]]
        self._log('d4_return_done', {'ret': ret_d4, 'msgs': d4_msgs})

        overall_min_sep, overall_min_t, overall_n = self._min_sep_for(('D1', 'D2', 'D3', 'D4'))
        d4 = {
            'name': 'D4_dual_abort_stop_hold_seq_return',
            'mission_id': mid4,
            'accepted': bool(sub4_res.accepted), 'ok_d4_search': ok_d4_search, 'd4_moving': d4_mv,
            'abort_success': bool(ab_res.success), 'ok_aborted': ok_aborted,
            'abort_stop_s': ab_stop_t, 'ok_ab_both': ok_ab_both,
            'max_post_v': {r: round(max_post_v[r], 4) for r in ROBOTS},
            'max_post_w': {r: round(max_post_w[r], 4) for r in ROBOTS},
            'no_restart_5s': no_restart, 'finish_success': bool(fin4_res.success),
            'return_order_msgs': d4_msgs, 'dock_return': ret_d4,
            'passed': all([
                sub4_res.accepted, ok_d4_search, ab_res.success, ok_aborted,
                ok_ab_both, no_restart, fin4_res.success, ret_d4['ok_idle'],
            ]),
        }
        summary['scenarios']['D4'] = d4
        summary['overall_min_sep_m'] = overall_min_sep
        summary['overall_min_sep_at_s'] = overall_min_t
        summary['overall_sep_samples'] = overall_n
        metrics.extend([
            {'trial': 'D4', 'robot_id': 'robot1', 'metric': 'abort_stop_time', 'value': ab_stop_t['robot1'], 'unit': 's', 'note': 'CMD_ABORT to stop'},
            {'trial': 'D4', 'robot_id': 'robot2', 'metric': 'abort_stop_time', 'value': ab_stop_t['robot2'], 'unit': 's', 'note': 'CMD_ABORT to stop'},
            {'trial': 'D4', 'robot_id': 'robot1', 'metric': 'dock_goal_error', 'value': ret_d4['errors_m']['robot1'], 'unit': 'm', 'note': 'seq 1st'},
            {'trial': 'D4', 'robot_id': 'robot2', 'metric': 'dock_goal_error', 'value': ret_d4['errors_m']['robot2'], 'unit': 'm', 'note': 'seq 2nd'},
            {'trial': 'ALL', 'robot_id': 'dual', 'metric': 'overall_min_separation', 'value': overall_min_sep, 'unit': 'm', 'note': f't={overall_min_t}s, n={overall_n}'},
        ])
        summary['passed'] = all(s['passed'] for s in summary['scenarios'].values())
        return summary, metrics

    def close(self) -> None:
        self._events_fp.close()


def main() -> int:
    rclpy.init()
    node = DualIntegrationRunner()
    summary: dict[str, Any] = {'passed': False, 'error': None}
    metrics: list[dict[str, Any]] = []
    exit_code = 0
    try:
        summary, metrics = node.run_all()
        if not summary.get('passed'):
            exit_code = 1
    except Exception as exc:  # noqa: BLE001
        summary['error'] = str(exc)
        node._log('error', {'message': str(exc)})
        node._emergency_stop(f'dual runner exception: {exc}')
        exit_code = 1
    finally:
        with open(RAW_DIR / 'summary.json', 'w', encoding='utf-8') as stream:
            json.dump(summary, stream, ensure_ascii=False, indent=2)
        with open(RUN_DIR / 'metrics.csv', 'w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=['trial', 'robot_id', 'metric', 'value', 'unit', 'note'])
            writer.writeheader()
            writer.writerows(metrics)
        with open(RAW_DIR / 'dual_pose_odom_trace.csv', 'w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow([
                't_s', 'phase', 'r1_x_m', 'r1_y_m', 'r1_v_mps', 'r1_w_radps',
                'r2_x_m', 'r2_y_m', 'r2_v_mps', 'r2_w_radps', 'sep_m',
            ])
            writer.writerows(node.trace)
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('=== FINAL DUAL SUMMARY ===')
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
