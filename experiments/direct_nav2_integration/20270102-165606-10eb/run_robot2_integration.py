#!/usr/bin/env python3
"""robot2 실물 1대 기준 Direct-Nav2 관제 통합 검증(T1~T4) 실행·기록 스크립트.

전제:
- robot2 브링업(Localization + Nav2), coverage_search_node(robot_namespaces:=['robot2']),
  fake_perception_node(/robot2, has_item:=false), trace_coordinator_node가 이미 기동 중.
- 후보 발견 로봇은 'robot1'로 주입해 실물 robot2가 GUIDE(픽업·안내·도크 복귀)를 수행한다.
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
from trace_interfaces.msg import DetectionEvent, MissionUiState
from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

RUN_DIR = Path(__file__).resolve().parent
RAW_DIR = RUN_DIR / 'raw'

WAIT_DESK_XY = (-0.660, -0.583)  # zones.yaml user_wait_zones[0].pose
ZONE_A_SAFE_XY = (-2.640, 2.930)  # zones.yaml zone_a.safe_arrival_pose
ROBOT2_DOCK_XY = (-0.605, -1.140)  # zones.yaml dock_approach_poses[robot2]
STOP_LIN_EPS = 0.02  # m/s
STOP_ANG_EPS = 0.05  # rad/s


def _dist(a: tuple[float, float] | None, b: tuple[float, float]) -> float | None:
    """두 평면 좌표 간 유클리드 거리(m)를 돌려준다."""
    if a is None:
        return None
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Robot2IntegrationRunner(Node):
    """T1~T4 시나리오를 순서대로 실행하고 원본 이벤트·지표를 저장하는 노드."""

    def __init__(self) -> None:
        super().__init__('robot2_integration_runner')
        RAW_DIR.mkdir(parents=True, exist_ok=True)
        self._events_path = RAW_DIR / 'events.jsonl'
        self._events_fp = open(self._events_path, 'w', encoding='utf-8')
        self._t0 = time.monotonic()

        # 최신 수신 상태 캐시
        self.amcl_xy: tuple[float, float] | None = None
        self.amcl_cov: float | None = None
        self.odom_v: float = 0.0
        self.odom_w: float = 0.0
        self.odom_count: int = 0
        self.cov_status: dict[str, Any] = {}
        self.queue_status: dict[str, Any] = {}
        self.ui_state: MissionUiState | None = None
        self.cov_commands: list[tuple[float, str]] = []
        self.pose_history: list[tuple[float, float, float, float, float]] = []

        # 시험용 JPEG 읽기(trace_fakes 리소스 재사용)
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

        # 구독자 등록
        self.create_subscription(PoseWithCovarianceStamped, '/robot2/amcl_pose', self._on_amcl, latched)
        self.create_subscription(Odometry, '/robot2/odom', self._on_odom, odom_qos)
        self.create_subscription(String, '/navigation/coverage_status', self._on_cov_status, 10)
        self.create_subscription(String, '/mission/queue_status', self._on_queue_status, latched)
        self.create_subscription(MissionUiState, '/mission/ui_state', self._on_ui_state, latched)
        self.create_subscription(String, '/coverage/command', self._on_cov_cmd, 10)

        # 발행자(가짜 후보 주입 및 비상 정지용)
        self.det_pub = self.create_publisher(DetectionEvent, '/robot1/perception/detections', event_qos)
        self.cov_cmd_pub = self.create_publisher(String, '/coverage/command', 10)

        # UI 서비스 클라이언트 4종
        self.cli_submit = self.create_client(SubmitLostItem, '/ui/submit_request')
        self.cli_cand = self.create_client(ConfirmCandidate, '/ui/confirm_candidate')
        self.cli_dep = self.create_client(ConfirmDeparture, '/ui/confirm_departure')
        self.cli_ctrl = self.create_client(ControlMission, '/ui/control_mission')

    def _elapsed(self) -> float:
        return round(time.monotonic() - self._t0, 3)

    def _log(self, kind: str, data: dict[str, Any]) -> None:
        rec = {'t_s': self._elapsed(), 'wall': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'kind': kind, **data}
        self._events_fp.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self._events_fp.flush()
        print(f"[{rec['t_s']:7.2f}s] {kind}: {json.dumps(data, ensure_ascii=False)}", flush=True)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.amcl_xy = (float(p.x), float(p.y))
        self.amcl_cov = max(float(msg.pose.covariance[0]), float(msg.pose.covariance[7]))

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_v = float(msg.twist.twist.linear.x)
        self.odom_w = float(msg.twist.twist.angular.z)
        self.odom_count += 1
        if self.amcl_xy is not None:
            self.pose_history.append((self._elapsed(), self.amcl_xy[0], self.amcl_xy[1], self.odom_v, self.odom_w))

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
        if prev.get('state') != data.get('state') or prev.get('fc_stage') != data.get('fc_stage'):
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

    def _robot2_pose_xy(self) -> tuple[float, float] | None:
        """coverage_status TF 자세 우선, 없으면 amcl_pose 반환."""
        info = (self.cov_status.get('robots') or {}).get('robot2') or {}
        pose = info.get('pose')
        if isinstance(pose, list) and len(pose) >= 2:
            return (float(pose[0]), float(pose[1]))
        return self.amcl_xy

    def _is_stopped(self) -> bool:
        return abs(self.odom_v) <= STOP_LIN_EPS and abs(self.odom_w) <= STOP_ANG_EPS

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
            'cov_robot2': (self.cov_status.get('robots') or {}).get('robot2'),
            'amcl_xy': self.amcl_xy,
            'odom_vw': [round(self.odom_v, 4), round(self.odom_w, 4)],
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
        msg.robot_id = 'robot1'  # 실물 robot2를 GUIDE로 배정하기 위해 robot1 발견으로 주입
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
            req = ControlMission.Request(mission_id=mid, command=1, reason=reason)
            self.cli_ctrl.call_async(req)
        self._spin_for(0.5)

    def run_all(self) -> tuple[dict[str, Any], list[dict[str, Any]]]:
        summary: dict[str, Any] = {'scenarios': {}, 'passed': False}
        metrics: list[dict[str, Any]] = []

        # 사전 준비 대기
        ready = self._wait_until(
            lambda: (
                self.amcl_xy is not None
                and self.odom_count >= 5
                and bool(self.cov_status.get('grid_ready'))
                and self.queue_status.get('state') == 'IDLE'
                and self.cli_submit.wait_for_service(timeout_sec=0.05)
            ),
            timeout_sec=10.0,
            label='precheck_ready',
        )
        if not ready:
            raise RuntimeError('사전 준비 조건(amcl_pose/odom/coverage/coordinator/ui_services) 미충족')
        start_pose = self._robot2_pose_xy()
        self._log('precheck_ok', {'start_pose': start_pose, 'amcl_cov': self.amcl_cov, 'odom_count': self.odom_count})
        metrics.append({'trial': 'PRE', 'robot_id': 'robot2', 'metric': 'initial_amcl_cov', 'value': round(self.amcl_cov or -1.0, 4), 'unit': 'm^2', 'note': 'start'})

        # ---------------- T1: 신고 접수 → 탐색 시작 → 후보 주입 → 일시 정지 ----------------
        t1: dict[str, Any] = {'name': 'T1_submit_search_pause'}
        t1_cmd_start = len(self.cov_commands)
        sub_req = SubmitLostItem.Request(
            report_id='int-r2-t1',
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
        self._log('srv_submit_t1', {'accepted': sub_res.accepted, 'mission_id': sub_res.mission_id, 'message': sub_res.message})
        if not sub_res.accepted:
            raise RuntimeError(f'T1 신고 거절: {sub_res.message}')
        mid = sub_res.mission_id
        t1['mission_id'] = mid

        ok_search = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'T1_state_SEARCHING')
        ok_start_cmd = self._wait_until(
            lambda: any('"cmd": "start"' in raw or '"cmd":"start"' in raw for _, raw in self.cov_commands[t1_cmd_start:]),
            5.0, 'T1_cov_start_cmd',
        )
        ok_moving = self._wait_until(
            lambda: (
                abs(self.odom_v) > 0.03
                or abs(self.odom_w) > 0.1
                or ((self.cov_status.get('robots') or {}).get('robot2') or {}).get('state') == 'MOVING'
                or ((_dist(self._robot2_pose_xy(), start_pose) or 0.0) > 0.08 if start_pose else False)
            ),
            20.0, 'T1_robot2_moving',
        )
        self._spin_for(3.0)  # 실제 이동 구간 확보
        pose_before_pause = self._robot2_pose_xy()
        t1_pause_cmd_idx = len(self.cov_commands)
        t_cand = time.monotonic()
        self._publish_candidate(mid, 'cand-t1-001', 'zone_a', (-2.068, 4.066))
        ok_wait_confirm = self._wait_until(lambda: self.queue_status.get('state') == 'WAITING_USER_CONFIRM', 5.0, 'T1_WAITING_USER_CONFIRM')
        ok_pause_cmd = self._wait_until(
            lambda: any('"cmd": "pause"' in raw or '"cmd":"pause"' in raw for _, raw in self.cov_commands[t1_pause_cmd_idx:]),
            5.0, 'T1_cov_pause_cmd',
        )
        ok_stopped = self._wait_until(self._is_stopped, 5.0, 'T1_robot2_stopped')
        t1_stop_s = round(time.monotonic() - t_cand, 3)
        t1.update({
            'ok_search': ok_search, 'ok_start_cmd': ok_start_cmd, 'ok_moving': ok_moving,
            'pose_before_pause': pose_before_pause, 'ok_wait_confirm': ok_wait_confirm,
            'ok_pause_cmd': ok_pause_cmd, 'ok_stopped': ok_stopped, 'pause_stop_s': t1_stop_s,
            'passed': all([ok_search, ok_start_cmd, ok_moving, ok_wait_confirm, ok_pause_cmd, ok_stopped]),
        })
        summary['scenarios']['T1'] = t1
        metrics.append({'trial': 'T1', 'robot_id': 'robot2', 'metric': 'pause_stop_time', 'value': t1_stop_s, 'unit': 's', 'note': 'from cand inject to odom stop'})
        if not t1['passed']:
            raise RuntimeError(f'T1 실패: {t1}')

        # ---------------- T2: 후보 거절 → resume 재탐색 ----------------
        t2: dict[str, Any] = {'name': 'T2_reject_resume'}
        t2_cmd_idx = len(self.cov_commands)
        pose_before_resume = self._robot2_pose_xy()
        rej_res = self._call_srv(self.cli_cand, ConfirmCandidate.Request(mission_id=mid, candidate_id='cand-t1-001', accept=False))
        self._log('srv_confirm_t2_reject', {'processed': rej_res.processed, 'message': rej_res.message})
        ok_resume_state = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'T2_SEARCHING')
        ok_resume_cmd = self._wait_until(
            lambda: any('"cmd": "resume"' in raw or '"cmd":"resume"' in raw for _, raw in self.cov_commands[t2_cmd_idx:]),
            5.0, 'T2_cov_resume_cmd',
        )
        ok_resumed_moving = self._wait_until(
            lambda: (
                abs(self.odom_v) > 0.03
                or abs(self.odom_w) > 0.1
                or ((self.cov_status.get('robots') or {}).get('robot2') or {}).get('state') == 'MOVING'
                or ((_dist(self._robot2_pose_xy(), pose_before_resume) or 0.0) > 0.05 if pose_before_resume else False)
            ),
            20.0, 'T2_robot2_resumed',
        )
        self._spin_for(3.0)
        t2.update({
            'processed': bool(rej_res.processed), 'ok_resume_state': ok_resume_state,
            'ok_resume_cmd': ok_resume_cmd, 'ok_resumed_moving': ok_resumed_moving,
            'pose_before_resume': pose_before_resume, 'pose_after_resume': self._robot2_pose_xy(),
            'passed': all([rej_res.processed, ok_resume_state, ok_resume_cmd, ok_resumed_moving]),
        })
        summary['scenarios']['T2'] = t2
        if not t2['passed']:
            raise RuntimeError(f'T2 실패: {t2}')

        # ---------------- T3: 후보 수락 → 픽업 → 출발 확인 → 안내 → 도크 복귀 ----------------
        t3: dict[str, Any] = {'name': 'T3_accept_pickup_escort_return'}
        self._publish_candidate(mid, 'cand-t3-002', 'zone_a', (-2.21, 2.88))
        ok_t3_wait = self._wait_until(lambda: self.queue_status.get('state') == 'WAITING_USER_CONFIRM', 5.0, 'T3_WAITING_USER_CONFIRM')
        self._wait_until(self._is_stopped, 5.0, 'T3_stopped_before_accept')
        t3_cmd_idx = len(self.cov_commands)
        t_accept = time.monotonic()
        acc_res = self._call_srv(self.cli_cand, ConfirmCandidate.Request(mission_id=mid, candidate_id='cand-t3-002', accept=True))
        self._log('srv_confirm_t3_accept', {'processed': acc_res.processed, 'message': acc_res.message})
        ok_role = self._wait_until(
            lambda: (
                self.queue_status.get('state') == 'ROLE_SWITCHING'
                and self.ui_state is not None
                and self.ui_state.robot1_role == MissionUiState.ROLE_GUARD
                and self.ui_state.robot2_role == MissionUiState.ROLE_GUIDE
            ),
            5.0, 'T3_ROLE_SWITCHING',
        )
        ok_cov_stop = self._wait_until(
            lambda: any('"cmd": "stop"' in raw or '"cmd":"stop"' in raw for _, raw in self.cov_commands[t3_cmd_idx:]),
            5.0, 'T3_cov_stop_cmd',
        )
        ok_pickup = self._wait_until(
            lambda: self.ui_state is not None and bool(self.ui_state.waiting_departure_confirm),
            90.0, 'T3_GUIDE_PICKUP_arrival',
        )
        pickup_s = round(time.monotonic() - t_accept, 3)
        pickup_pose = self._robot2_pose_xy()
        pickup_err = _dist(pickup_pose, WAIT_DESK_XY)
        self._log('t3_pickup_arrived', {'ok': ok_pickup, 'elapsed_s': pickup_s, 'pose': pickup_pose, 'err_m': round(pickup_err, 4) if pickup_err is not None else None})

        t_dep = time.monotonic()
        dep_res = self._call_srv(self.cli_dep, ConfirmDeparture.Request(mission_id=mid, confirmed=True))
        self._log('srv_departure_t3', {'started': dep_res.started, 'message': dep_res.message})
        ok_escort = self._wait_until(
            lambda: self.queue_status.get('state') == 'ARRIVED_HANDOFF',
            120.0, 'T3_GUIDE_ESCORT_arrival',
        )
        escort_s = round(time.monotonic() - t_dep, 3)
        escort_pose = self._robot2_pose_xy()
        escort_err = _dist(escort_pose, ZONE_A_SAFE_XY)
        self._log('t3_escort_arrived', {'ok': ok_escort, 'elapsed_s': escort_s, 'pose': escort_pose, 'err_m': round(escort_err, 4) if escort_err is not None else None})

        t_fin = time.monotonic()
        fin_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid, command=2, reason='t3 complete'))
        self._log('srv_finish_t3', {'success': fin_res.success, 'message': fin_res.message})
        ok_dock = self._wait_until(lambda: self.queue_status.get('state') == 'IDLE', 120.0, 'T3_RETURN_DOCK_IDLE')
        dock_s = round(time.monotonic() - t_fin, 3)
        dock_pose = self._robot2_pose_xy()
        dock_err = _dist(dock_pose, ROBOT2_DOCK_XY)
        self._log('t3_dock_returned', {'ok': ok_dock, 'elapsed_s': dock_s, 'pose': dock_pose, 'err_m': round(dock_err, 4) if dock_err is not None else None})

        t3.update({
            'ok_t3_wait': ok_t3_wait, 'processed': bool(acc_res.processed), 'ok_role': ok_role,
            'ok_cov_stop': ok_cov_stop, 'ok_pickup': ok_pickup, 'pickup_s': pickup_s,
            'pickup_pose': pickup_pose, 'pickup_err_m': round(pickup_err, 4) if pickup_err is not None else None,
            'dep_started': bool(dep_res.started), 'ok_escort': ok_escort, 'escort_s': escort_s,
            'escort_pose': escort_pose, 'escort_err_m': round(escort_err, 4) if escort_err is not None else None,
            'finish_success': bool(fin_res.success), 'ok_dock': ok_dock, 'dock_s': dock_s,
            'dock_pose': dock_pose, 'dock_err_m': round(dock_err, 4) if dock_err is not None else None,
            'passed': all([ok_t3_wait, acc_res.processed, ok_role, ok_cov_stop, ok_pickup, dep_res.started, ok_escort, fin_res.success, ok_dock]),
        })
        summary['scenarios']['T3'] = t3
        metrics.extend([
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'pickup_time', 'value': pickup_s, 'unit': 's', 'note': 'accept to wait_desk'},
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'pickup_goal_error', 'value': t3['pickup_err_m'], 'unit': 'm', 'note': 'TF/AMCL vs wait_desk'},
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'escort_time', 'value': escort_s, 'unit': 's', 'note': 'departure to zone_a safe'},
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'escort_goal_error', 'value': t3['escort_err_m'], 'unit': 'm', 'note': 'TF/AMCL vs zone_a safe'},
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'dock_return_time', 'value': dock_s, 'unit': 's', 'note': 'finish to dock_approach'},
            {'trial': 'T3', 'robot_id': 'robot2', 'metric': 'dock_goal_error', 'value': t3['dock_err_m'], 'unit': 'm', 'note': 'TF/AMCL vs dock_approach'},
        ])
        if not t3['passed']:
            raise RuntimeError(f'T3 실패: {t3}')

        # ---------------- T4: 주행 중 비상 중단(CMD_ABORT) → 정지 유지 → 순차 복귀 ----------------
        t4: dict[str, Any] = {'name': 'T4_abort_stop_hold_finish'}
        pose_t4_start = self._robot2_pose_xy()
        sub4_req = SubmitLostItem.Request(
            report_id='int-r2-t4',
            item_type='wallet',
            color='brown',
            features='',
            selected_zones=['zone_b'],
        )
        sub4_req.user_wait_pose.header.frame_id = 'map'
        sub4_req.user_wait_pose.pose.position.x = WAIT_DESK_XY[0]
        sub4_req.user_wait_pose.pose.position.y = WAIT_DESK_XY[1]
        sub4_req.user_wait_pose.pose.orientation.w = 1.0
        sub4_res = self._call_srv(self.cli_submit, sub4_req)
        self._log('srv_submit_t4', {'accepted': sub4_res.accepted, 'mission_id': sub4_res.mission_id, 'message': sub4_res.message})
        mid4 = sub4_res.mission_id
        t4['mission_id'] = mid4
        ok_t4_search = self._wait_until(lambda: self.queue_status.get('state') == 'SEARCHING', 5.0, 'T4_SEARCHING')
        ok_t4_moving = self._wait_until(
            lambda: (
                abs(self.odom_v) > 0.03
                or abs(self.odom_w) > 0.1
                or ((self.cov_status.get('robots') or {}).get('robot2') or {}).get('state') == 'MOVING'
                or ((_dist(self._robot2_pose_xy(), pose_t4_start) or 0.0) > 0.08 if pose_t4_start else False)
            ),
            20.0, 'T4_robot2_moving',
        )
        self._spin_for(3.0)
        t_abort = time.monotonic()
        ab_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid4, command=1, reason='t4 emergency abort test'))
        self._log('srv_abort_t4', {'success': ab_res.success, 'message': ab_res.message})
        ok_aborted = self._wait_until(lambda: self.queue_status.get('state') == 'ABORTED', 5.0, 'T4_ABORTED')
        ok_ab_stop = self._wait_until(self._is_stopped, 5.0, 'T4_robot2_stopped')
        abort_stop_s = round(time.monotonic() - t_abort, 3)

        # 정지 후 5초간 재출발 여부 감시
        max_post_v = 0.0
        max_post_w = 0.0
        hold_deadline = time.monotonic() + 5.0
        while time.monotonic() < hold_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            max_post_v = max(max_post_v, abs(self.odom_v))
            max_post_w = max(max_post_w, abs(self.odom_w))
        no_restart = max_post_v <= 0.03 and max_post_w <= 0.08

        fin4_res = self._call_srv(self.cli_ctrl, ControlMission.Request(mission_id=mid4, command=2, reason='t4 cleanup'))
        self._log('srv_finish_t4', {'success': fin4_res.success, 'message': fin4_res.message})
        ok_t4_dock = self._wait_until(lambda: self.queue_status.get('state') == 'IDLE', 120.0, 'T4_RETURN_DOCK_IDLE')
        t4_dock_pose = self._robot2_pose_xy()
        t4_dock_err = _dist(t4_dock_pose, ROBOT2_DOCK_XY)

        t4.update({
            'accepted': bool(sub4_res.accepted), 'ok_t4_search': ok_t4_search, 'ok_t4_moving': ok_t4_moving,
            'abort_success': bool(ab_res.success), 'ok_aborted': ok_aborted, 'ok_ab_stop': ok_ab_stop,
            'abort_stop_s': abort_stop_s, 'max_post_v': round(max_post_v, 4), 'max_post_w': round(max_post_w, 4),
            'no_restart_5s': no_restart, 'finish_success': bool(fin4_res.success), 'ok_t4_dock': ok_t4_dock,
            'dock_pose': t4_dock_pose, 'dock_err_m': round(t4_dock_err, 4) if t4_dock_err is not None else None,
            'passed': all([sub4_res.accepted, ok_t4_search, ok_t4_moving, ab_res.success, ok_aborted, ok_ab_stop, no_restart, fin4_res.success, ok_t4_dock]),
        })
        summary['scenarios']['T4'] = t4
        metrics.extend([
            {'trial': 'T4', 'robot_id': 'robot2', 'metric': 'abort_stop_time', 'value': abort_stop_s, 'unit': 's', 'note': 'CMD_ABORT to odom stop'},
            {'trial': 'T4', 'robot_id': 'robot2', 'metric': 'post_abort_max_linear_vel', 'value': t4['max_post_v'], 'unit': 'm/s', 'note': '5s hold after stop'},
            {'trial': 'T4', 'robot_id': 'robot2', 'metric': 't4_dock_goal_error', 'value': t4['dock_err_m'], 'unit': 'm', 'note': 'TF/AMCL vs dock_approach'},
        ])

        summary['passed'] = all(s['passed'] for s in summary['scenarios'].values())
        return summary, metrics

    def close(self) -> None:
        self._events_fp.close()


def main() -> int:
    rclpy.init()
    node = Robot2IntegrationRunner()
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
        node._emergency_stop(f'runner exception: {exc}')
        exit_code = 1
    finally:
        with open(RAW_DIR / 'summary.json', 'w', encoding='utf-8') as stream:
            json.dump(summary, stream, ensure_ascii=False, indent=2)
        with open(RUN_DIR / 'metrics.csv', 'w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=['trial', 'robot_id', 'metric', 'value', 'unit', 'note'])
            writer.writeheader()
            writer.writerows(metrics)
        with open(RAW_DIR / 'pose_odom_trace.csv', 'w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t_s', 'amcl_x_m', 'amcl_y_m', 'odom_linear_mps', 'odom_angular_radps'])
            writer.writerows(node.pose_history)
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('=== FINAL SUMMARY ===')
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
