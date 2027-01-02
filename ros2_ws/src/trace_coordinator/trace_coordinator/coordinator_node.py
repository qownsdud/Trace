"""TRACE 중앙 관제 노드(trace_coordinator_node) 구현 모듈이다.

Direct-Nav2(2차 AMR 최적화) 위에서 아래 관제 핵심 기능을 통합 수행한다.
- 위치·생존 분리(`amcl_pose` + `odom`), 탐색(`/coverage/command`), 안내·복귀(`navigate_to_pose` + `seq` 가드)
- 미션 대기열(등록·취소·자동 실행), 정기 순찰(발견 DB 저장·신고 선점), DB 우선 현장 재확인, GUIDE 우선 순차 도크 복귀
- 기존 `/mission/ui_state`, `/ui/*` 서비스 4종 계약 100% 호환 유지
"""

from __future__ import annotations

import json
import os
import sys
import threading
import time
from typing import Any
import uuid

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from trace_interfaces.msg import DetectionEvent, GuardAlert, MissionUiState, PerceptionStatus, SystemHealth
from trace_interfaces.srv import (
    ConfirmCandidate, ConfirmDeparture, ControlMission, SetPerceptionMode, SubmitLostItem,
)
from trace_storage import PatrolStore

from trace_coordinator.mission_helpers import (
    ActiveMission, DEFAULT_STAGE_COMPLETE_RATIO, DEFAULT_TRACK_LONG_LOST_SEC,
    DEFAULT_TRACK_PAUSE_DIST_M, DEFAULT_TRACK_PAUSE_LOST_SEC, DEFAULT_TRACK_RESUME_CONFIRM_SEC,
    DEFAULT_TRACK_RESUME_DIST_M, DockReturnSession, MissionQueue, MissionRequestItem,
    PersonTracker, SearchStageQueue, SpotVerifyTarget, load_zones_config, make_pose_stamped,
    normalize_search_stages, parse_person_track_status, plan_dock_return_order,
    resolve_zones_file, select_spot_verify_target,
)
from trace_coordinator.nav_adapter import DEFAULT_MAX_AMCL_COV, DEFAULT_ODOM_TIMEOUT_SEC, DirectNav2Adapter

ROBOTS: tuple[str, str] = ('robot1', 'robot2')
READY_FRESH_SEC = 3.0
DEFAULT_PATROL_DB_PATH = 'runtime/logs/trace-ui-verification/patrol.sqlite3'
COVERAGE_COMPLETE_GRACE_SEC = 2.0


# 기능: 두 로봇의 순찰·대기열·DB재확인·탐색·후보확인·역할전환·안내·순차복귀를 총괄하는 관제 노드다.
class TraceCoordinatorNode(Node):
    """TRACE 중앙 관제 노드(SSOT)."""

    def __init__(self) -> None:
        super().__init__('trace_coordinator_node')
        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        # --- 1) ROS 2 파라미터 일괄 선언 및 적재 ---
        default_db = os.environ.get('TRACE_PATROL_DB', DEFAULT_PATROL_DB_PATH)
        self.declare_parameters('', [
            ('zones_file', 'zones.yaml'), ('patrol_db_path', default_db),
            ('require_staff_approval', False), ('require_departure_confirm', True),
            ('use_health_monitor', False), ('require_ready_before_submit', True),
            ('ui_state_publish_hz', 4.0), ('max_amcl_cov', DEFAULT_MAX_AMCL_COV),
            ('odom_timeout_sec', DEFAULT_ODOM_TIMEOUT_SEC), ('max_queue_size', 50),
            ('patrol_interval_sec', 3600.0), ('patrol_timeout_sec', 900.0),
            ('spot_verify_enabled', True), ('spot_verify_max_age_sec', 3600.0),
            ('spot_verify_timeout_sec', 90.0), ('spot_verify_observe_sec', 10.0),
            ('enable_auto_dock_return', True), ('return_dock_timeout_sec', 60.0),
            # 사람 추적 안내(TRACE_사람추적_안내_시나리오 · PR #33 PER-F13~15) 파라미터다.
            ('person_tracking_enabled', True), ('person_register_timeout_sec', 15.0),
            ('track_pause_lost_sec', DEFAULT_TRACK_PAUSE_LOST_SEC),
            ('track_resume_confirm_sec', DEFAULT_TRACK_RESUME_CONFIRM_SEC),
            ('track_long_lost_sec', DEFAULT_TRACK_LONG_LOST_SEC),
            ('track_pause_distance_m', DEFAULT_TRACK_PAUSE_DIST_M),
            ('track_resume_distance_m', DEFAULT_TRACK_RESUME_DIST_M),
            ('perception_mode_register', 6), ('perception_mode_track', 7),
            # 4단계 탐색 완료율 기준, 주행 실패 자동 재시도 한도, 정기 순찰 구역 순서다.
            ('stage_zone_complete_ratio', DEFAULT_STAGE_COMPLETE_RATIO),
            ('nav_fail_max_retries', 2),
            ('patrol_zones', ['']),
        ])
        p = lambda name: self.get_parameter(name).value  # noqa: E731

        self.zones_file_path = resolve_zones_file(str(p('zones_file') or ''))
        self.zones_config = load_zones_config(self.zones_file_path)
        self.map_frame: str = self.zones_config['map_frame']
        self.patrol_db_path = str(p('patrol_db_path') or '').strip() or default_db
        self.store = PatrolStore(self.patrol_db_path, read_only=False)

        self.require_departure_confirm = bool(p('require_departure_confirm'))
        self.use_health_monitor = bool(p('use_health_monitor'))
        self.require_ready_before_submit = bool(p('require_ready_before_submit'))
        ui_hz = max(0.5, float(p('ui_state_publish_hz')))
        self.max_amcl_cov = float(p('max_amcl_cov'))
        self.odom_timeout_sec = float(p('odom_timeout_sec'))
        self.patrol_interval_sec = max(0.0, float(p('patrol_interval_sec')))
        self.patrol_timeout_sec = max(1.0, float(p('patrol_timeout_sec')))
        self.spot_verify_enabled = bool(p('spot_verify_enabled'))
        self.spot_verify_max_age_sec = max(0.0, float(p('spot_verify_max_age_sec')))
        self.spot_verify_timeout_sec = max(1.0, float(p('spot_verify_timeout_sec')))
        self.spot_verify_observe_sec = max(0.5, float(p('spot_verify_observe_sec')))
        self.enable_auto_dock_return = bool(p('enable_auto_dock_return'))
        self.return_dock_timeout_sec = max(1.0, float(p('return_dock_timeout_sec')))
        self.person_tracking_enabled = bool(p('person_tracking_enabled'))
        self.person_register_timeout_sec = max(1.0, float(p('person_register_timeout_sec')))
        self.track_pause_lost_sec = max(0.1, float(p('track_pause_lost_sec')))
        self.track_resume_confirm_sec = max(0.1, float(p('track_resume_confirm_sec')))
        self.track_long_lost_sec = max(1.0, float(p('track_long_lost_sec')))
        self.track_pause_distance_m = max(0.5, float(p('track_pause_distance_m')))
        self.track_resume_distance_m = max(0.2, float(p('track_resume_distance_m')))
        self.perception_mode_register = int(p('perception_mode_register'))
        self.perception_mode_track = int(p('perception_mode_track'))
        self.stage_zone_complete_ratio = max(0.1, min(1.0, float(p('stage_zone_complete_ratio'))))
        self.nav_fail_max_retries = max(0, int(p('nav_fail_max_retries')))
        raw_patrol_zones = [str(z).strip() for z in (p('patrol_zones') or []) if str(z).strip()]
        valid_zones = self.zones_config['zones']
        self.patrol_zones = [z for z in raw_patrol_zones if z in valid_zones] or list(self.zones_config['zone_order'])
        # UI가 전달하는 최신 4단계 탐색 Dictionary 캐시(/ui/search_plan 또는 /ui/zone_order)다.
        self._pending_search_dict: dict[str, Any] | None = None

        # --- 2) 관제 SSOT 상태 초기화 (ActiveMission으로 미션 필드 일원화) ---
        self.state = 'BOOT' if self.require_ready_before_submit else 'IDLE'
        self.fc_stage = 'FC-01'
        self.mission = ActiveMission()
        self.mission_queue = MissionQueue(max_size=max(1, int(p('max_queue_size'))))
        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
        self.last_perc_time = {r: 0.0 for r in ROBOTS}
        self.monitor_ready = False
        self.status_message = (
            '로봇 위치(amcl_pose)·생존신호(odom)와 비전 준비 신호를 기다리는 중입니다.'
            if self.state == 'BOOT' else '탐색 요청을 기다립니다.'
        )

        # 정기 순찰·탐색 완료 판정용 공통 타이머 상태다.
        self._next_patrol_at = time.monotonic() + self.patrol_interval_sec if self.patrol_interval_sec > 0.0 else 0.0
        self._coverage_started_at = 0.0
        self._coverage_saw_running = False
        self._latest_coverage_status: dict[str, Any] = {}

        # --- 3) Publishers & Direct-Nav2 어댑터 ---
        ui_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=10,
        )
        self.ui_state_pub = self.create_publisher(MissionUiState, '/mission/ui_state', ui_qos)
        self.queue_status_pub = self.create_publisher(String, '/mission/queue_status', ui_qos)

        self.nav = DirectNav2Adapter(
            node=self, cb_group=self.cb_group, robots=ROBOTS, map_frame=self.map_frame,
            initial_poses={r: self._dock_pose_for(r) for r in ROBOTS},
            max_amcl_cov=self.max_amcl_cov, odom_timeout_sec=self.odom_timeout_sec,
            on_robot_signal=self._on_nav_signal, on_coverage_status=self._on_coverage_status,
            on_nav_result=self._on_nav_pose_result,
        )

        # --- 4) 비전·헬스 구독 및 UI 서비스 4종 ---
        for robot in ROBOTS:
            self.create_subscription(
                DetectionEvent, f'/{robot}/perception/detections',
                lambda m, r=robot: self._on_detection(r, m), 10, callback_group=self.cb_group,
            )
            self.create_subscription(
                GuardAlert, f'/{robot}/perception/guard_alert',
                lambda m, r=robot: self._on_guard_alert(r, m), 10, callback_group=self.cb_group,
            )
            self.create_subscription(
                PerceptionStatus, f'/{robot}/perception/status',
                lambda m, r=robot: self._on_perception_status(r, m), 5, callback_group=self.cb_group,
            )
            self.create_subscription(
                String, f'/{robot}/perception/person_track_status',
                lambda m, r=robot: self._on_person_track_status(r, m), 10, callback_group=self.cb_group,
            )
        self.create_subscription(
            SystemHealth, '/system/health_status', self._on_system_health, ui_qos, callback_group=self.cb_group,
        )
        # UI 4단계 탐색 Dictionary(JSON) 수신 토픽이다(/ui/search_plan 및 기존 임시 /ui/zone_order 모두 지원).
        for topic in ('/ui/search_plan', '/ui/zone_order'):
            self.create_subscription(
                String, topic, self._on_search_plan_dict, 10, callback_group=self.cb_group,
            )

        self.create_service(SubmitLostItem, '/ui/submit_request', self._srv_submit, callback_group=self.cb_group)
        self.create_service(ConfirmCandidate, '/ui/confirm_candidate', self._srv_confirm_candidate, callback_group=self.cb_group)
        self.create_service(ConfirmDeparture, '/ui/confirm_departure', self._srv_confirm_departure, callback_group=self.cb_group)
        self.create_service(ControlMission, '/ui/control_mission', self._srv_control_mission, callback_group=self.cb_group)

        self.perc_mode_cli = {
            r: self.create_client(SetPerceptionMode, f'/{r}/set_perception_mode', callback_group=self.cb_group)
            for r in ROBOTS
        }

        self.create_timer(0.5, self._watchdog_tick, callback_group=self.cb_group)
        self.create_timer(1.0 / ui_hz, self._publish_ui_state_tick, callback_group=self.cb_group)

        with self._lock:
            self._publish_state_locked(with_queue=True)
        self.get_logger().info(
            f'[관제] trace_coordinator_node 시작 (zones={self.zones_file_path}, patrol_db={self.patrol_db_path})'
        )

    # --- 기존 외부·테스트 호환용 읽기 프로퍼티 ---

    @property
    def mission_id(self) -> str:
        return self.mission.mission_id

    @property
    def waiting_departure_confirm(self) -> bool:
        return self.mission.waiting_departure_confirm

    @property
    def mission_result(self) -> int:
        return self.mission.mission_result

    # --- 공통 좌표·상태 발행·DB 안전 헬퍼 ---

    # 기능: 로봇의 도크 앞 좌표(초기 표시 및 순차 복귀 공용)를 PoseStamped로 반환한다.
    def _dock_pose_for(self, robot_id: str) -> PoseStamped:
        dock = self.zones_config['dock_approach_poses'].get(robot_id) or {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        return make_pose_stamped(dock, frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())

    # 기능: /mission/ui_state와 필요 시 /mission/queue_status를 함께 발행한다(Lock 내부 호출).
    def _publish_state_locked(self, with_queue: bool = False) -> None:
        m = self.mission
        msg = MissionUiState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.mission_id, msg.fc_stage = m.mission_id, self.fc_stage
        msg.robot1_role, msg.robot2_role = self.robot_roles['robot1'], self.robot_roles['robot2']
        msg.robot1_pose, msg.robot2_pose = self.nav.get_pose('robot1'), self.nav.get_pose('robot2')
        msg.has_pending_candidate = m.pending_candidate is not None
        if m.pending_candidate is not None:
            msg.pending_candidate = m.pending_candidate
        msg.waiting_departure_confirm = m.waiting_departure_confirm
        msg.guard_missing = m.guard_missing
        msg.mission_result = m.mission_result
        q_len = len(self.mission_queue)
        msg.status_message = f'{self.status_message} (대기열 {q_len}건)' if q_len > 0 else self.status_message
        self.ui_state_pub.publish(msg)

        if with_queue:
            robots_cov = self._latest_coverage_status.get('robots') or {}
            robot_zones = {
                r: str((robots_cov.get(r) or {}).get('locked_zone') or '')
                for r in ROBOTS
            }
            payload = {
                'active_mission_id': m.mission_id, 'state': self.state, 'fc_stage': self.fc_stage,
                'queue_size': q_len, 'queued': self.mission_queue.snapshot(),
                'search_progress': m.search_stages.snapshot() if m.search_stages is not None else None,
                'robot_zones': robot_zones,
            }
            self.queue_status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _publish_ui_state_tick(self) -> None:
        with self._lock:
            self._publish_state_locked(with_queue=False)

    # 기능: 탐지 이벤트 1건을 PatrolStore에 안전하게 저장하고 obs_id를 돌려준다.
    def _record_obs_safe(
        self, robot_id: str, msg: DetectionEvent, event_id: str, label: str, image_uri: str, tag: str,
    ) -> str | None:
        try:
            obs_id, rec_status = self.store.record_observation(
                event_id=event_id, label=label, zone_id=msg.zone_id or 'unknown',
                x=float(msg.object_pose.x), y=float(msg.object_pose.y), z=float(msg.object_pose.z),
                confidence=max(0.0, min(1.0, float(msg.confidence))), robot_id=robot_id, image_uri=image_uri,
            )
            self.get_logger().info(f'[관제] {tag} 관측 저장 (obs_id={obs_id}, status={rec_status}, label={label})')
            return obs_id
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] {tag} 관측 DB 저장 실패: {exc}')
            return None

    # 기능: 현재 활성 미션을 PatrolStore unresolved_requests에 안전하게 기록한다.
    def _record_unresolved_safe(self, reason: str) -> None:
        m = self.mission
        try:
            self.store.add_unresolved(
                mission_id=m.mission_id, item_type=m.item_type or 'lost_item', reason=reason,
                color=m.color, features=m.features, selected_zones=m.selected_zones,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[관제] add_unresolved({reason}) 실패: {exc}')

    # 기능: 두 로봇의 amcl_pose(정합) + odom(생존) + 비전 상태로 BOOT -> IDLE 전환을 판정한다.
    def _check_ready_locked(self) -> None:
        if self.state != 'BOOT':
            return
        now = time.monotonic()
        nav_ready = all(self.nav.is_robot_ready(r, now) for r in ROBOTS)
        perc_ready = all((now - self.last_perc_time[r] <= READY_FRESH_SEC) for r in ROBOTS)
        if nav_ready and perc_ready and (self.monitor_ready if self.use_health_monitor else True):
            self.state, self.fc_stage = 'IDLE', 'FC-01'
            self.status_message = '탐색 요청을 기다립니다.'
            if self.patrol_interval_sec > 0.0:
                self._next_patrol_at = now + self.patrol_interval_sec
            self._publish_state_locked(with_queue=True)
            self.get_logger().info('[관제] FC-01 READY 달성 (amcl_pose 정합 + odom 생존 + 비전 정상) -> IDLE 진입')

    # --- 0.5초 워치독 (READY·정기 순찰·현장 재확인·순차 복귀 타임아웃) ---

    def _watchdog_tick(self) -> None:
        self.nav.flush_pending_after_stop()
        start_patrol = False
        stop_patrol_reason = ''
        fallback_plan: dict[str, Any] | None = None
        dock_step: tuple[str, str, PoseStamped] | None = None
        next_plan: dict[str, Any] | None = None
        pause_guide: tuple[str, str] | None = None
        idle_guide_robot = ''

        now = time.monotonic()
        with self._lock:
            self._check_ready_locked()
            m = self.mission

            if (
                self.state == 'IDLE' and self.mission_queue.is_empty()
                and self.patrol_interval_sec > 0.0 and 0.0 < self._next_patrol_at <= now
            ):
                self._enter_patrolling_locked(now)
                start_patrol = True
            elif self.state == 'PATROLLING' and (now - self._coverage_started_at) >= self.patrol_timeout_sec:
                self._exit_patrolling_to_idle_locked(now, '정기 순찰 시간 만료로 대기 상태로 전환합니다.')
                stop_patrol_reason = '정기 순찰 시간 만료'
            elif self.state == 'SPOT_VERIFY' and m.spot_target is not None:
                timed_out = (now - m.spot_started_at) >= self.spot_verify_timeout_sec
                observe_done = m.spot_arrived_at > 0.0 and (now - m.spot_arrived_at) >= self.spot_verify_observe_sec
                if timed_out or observe_done:
                    fallback_plan = self._fallback_spot_verify_to_search_locked(
                        '현장 재확인 미검출' if observe_done else '현장 재확인 시간 초과'
                    )
            elif self.state == 'REGISTERING_USER' and m.register_started_at > 0.0:
                if (now - m.register_started_at) >= self.person_register_timeout_sec:
                    self.state, self.fc_stage = 'ROLE_SWITCHING', 'FC-07'
                    m.waiting_departure_confirm, m.register_started_at = True, 0.0
                    self.status_message = '이용객 등록 시간이 초과되었습니다. 로봇 후방 카메라 앞에 1명만 서서 다시 시도해 주세요.'
                    self._publish_state_locked(with_queue=True)
                    idle_guide_robot = m.guide_robot
            elif self.state == 'GUIDING_AND_GUARDING' and m.person_tracker is not None:
                action, reason, ui_msg = m.person_tracker.check_tick(now)
                if action == 'PAUSE':
                    m.escort_paused, self.status_message = True, ui_msg
                    self._publish_state_locked(with_queue=False)
                    pause_guide = (m.guide_robot, reason)
                elif action == 'LONG_LOST':
                    m.escort_long_lost_notified, self.fc_stage, self.status_message = True, 'FC-09', ui_msg
                    self._publish_state_locked(with_queue=True)
            elif self.state == 'RETURNING_DOCK' and m.dock_return is not None and m.dock_return.is_timed_out(now):
                timed_out_robot = m.dock_return.active_robot
                self.get_logger().warn(f'[관제] {timed_out_robot} 도크 복귀 시간 초과 -> 다음 단계로 진행')
                dock_step, next_plan = self._advance_dock_return_locked(timed_out_robot, success=False)

        if start_patrol:
            self._dispatch_patrol_start()
        if stop_patrol_reason:
            self._stop_both_robots(stop_patrol_reason)
        if fallback_plan is not None:
            self._dispatch_mission_plan(fallback_plan)
        if idle_guide_robot:
            self._call_set_perception_mode(idle_guide_robot, SetPerceptionMode.Request.MODE_IDLE)
        if pause_guide is not None:
            self.nav.cancel_nav_pose(pause_guide[0], reason=f'사람 추적 PAUSE({pause_guide[1]})', keep_for_resume=True)
        if dock_step is not None:
            self._dispatch_dock_return_step(*dock_step)
        if next_plan is not None:
            self._dispatch_mission_plan(next_plan)

    # --- 미션 시작·전환·정기 순찰·순차 복귀 내부 헬퍼 ---

    # 기능: 신고 1건을 활성 미션으로 적재하고 DB 일치 여부에 따라 SPOT_VERIFY 또는 SEARCHING 계획을 만든다.
    def _activate_mission_locked(self, item: MissionRequestItem) -> dict[str, Any]:
        self.mission = ActiveMission.from_request(item)
        self.mission_queue.mark_status(item.mission_id, 'ACTIVE')
        m = self.mission
        all_valid_zones = list(self.zones_config['zone_order'])

        spot_target: SpotVerifyTarget | None = None
        if self.spot_verify_enabled:
            try:
                spot_target = select_spot_verify_target(
                    self.store, m.item_type, m.color, m.features, max_age_sec=self.spot_verify_max_age_sec,
                )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'[관제] PatrolStore 과거 기록 조회 실패: {exc}')

        if spot_target is not None:
            self.state, self.fc_stage = 'SPOT_VERIFY', 'FC-03'
            m.spot_target, m.spot_started_at = spot_target, time.monotonic()
            m.spot_base_completed = int(self._latest_coverage_status.get('completed_inspects', 0) or 0)
            m.spot_base_failed = int(self._latest_coverage_status.get('failed_inspects', 0) or 0)
            self.robot_roles = {r: MissionUiState.ROLE_SEARCH for r in ROBOTS}
            self.status_message = f'과거 순찰 기록({spot_target.zone_id}, {spot_target.label})을 먼저 현장 재확인합니다.'
            self._publish_state_locked(with_queue=True)
            prio = [spot_target.zone_id] if spot_target.zone_id in self.zones_config['zones'] else list(m.selected_zones)
            return {
                'kind': 'SPOT_VERIFY', 'mission_id': m.mission_id, 'raw_query_ko': m.raw_query_ko,
                'text_prompts': m.text_prompts, 'active_zones': all_valid_zones, 'target': spot_target,
                'priority_zones': prio,
            }

        return self._enter_searching_locked('두 로봇이 동적 탐색(coverage)으로 분실물을 찾고 있습니다.')

    def _enter_searching_locked(self, status_message: str) -> dict[str, Any]:
        m = self.mission
        all_zones = list(self.zones_config['zone_order'])
        # 4단계 탐색 Dictionary(또는 기본 selected_zones + 확대)를 Queue에 적재하고 1단계를 꺼낸다.
        stages = normalize_search_stages(self._pending_search_dict, m.selected_zones, all_zones)
        self._pending_search_dict = None
        m.search_stages = SearchStageQueue(stages, all_zones, complete_ratio=self.stage_zone_complete_ratio)
        first_stage_zones = m.search_stages.pop_next_stage() or list(m.selected_zones)

        self.state, self.fc_stage = 'SEARCHING', 'FC-04'
        m.spot_target, m.spot_started_at, m.spot_arrived_at = None, 0.0, 0.0
        self._coverage_started_at, self._coverage_saw_running = time.monotonic(), False
        self.robot_roles = {r: MissionUiState.ROLE_SEARCH for r in ROBOTS}
        self.status_message = f'{status_message} ({m.search_stages.current_stage}/{m.search_stages.total_stages}단계)'
        self._publish_state_locked(with_queue=True)
        return {
            'kind': 'SEARCHING', 'mission_id': m.mission_id, 'raw_query_ko': m.raw_query_ko,
            'text_prompts': m.text_prompts, 'active_zones': all_zones,
            'rejected_points': list(m.rejected_points), 'priority_zones': first_stage_zones,
        }

    def _fallback_spot_verify_to_search_locked(self, reason: str) -> dict[str, Any]:
        target = self.mission.spot_target
        if target is not None:
            try:
                self.store.mark_gone(target.observation_id)
                self.get_logger().info(f'[관제] 현장 재확인 실패({reason}) -> mark_gone({target.observation_id}) 후 일반 탐색 전환')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'[관제] PatrolStore.mark_gone 실패: {exc}')
        return self._enter_searching_locked(f'과거 기록 위치에 물품이 없어 일반 탐색을 시작합니다({reason}).')

    def _dispatch_mission_plan(self, plan: dict[str, Any]) -> None:
        kind, mission_id = plan['kind'], plan['mission_id']
        if kind == 'SPOT_VERIFY':
            target: SpotVerifyTarget = plan['target']
            target_pt = Point(x=target.x, y=target.y, z=target.z)
            for robot in ROBOTS:
                self._call_set_perception_mode(
                    robot, SetPerceptionMode.Request.MODE_SPOT_VERIFY, mission_id=mission_id,
                    raw_query_ko=plan['raw_query_ko'], text_prompts=plan['text_prompts'],
                    active_zones=plan['active_zones'], target_point=target_pt,
                )
            self.nav.send_coverage_command('start', priority_zones=plan['priority_zones'], reset=True)
            self.nav.send_inspect_point(target_pt)
            self.get_logger().info(f'[관제] 미션({mission_id}) DB 우선 현장 재확인 시작 (obs={target.observation_id})')
        elif kind == 'SEARCHING':
            for robot in ROBOTS:
                self._call_set_perception_mode(
                    robot, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH, mission_id=mission_id,
                    raw_query_ko=plan['raw_query_ko'], text_prompts=plan['text_prompts'],
                    active_zones=plan['active_zones'], rejected_points=plan.get('rejected_points', []),
                )
            self.nav.send_coverage_command('start', priority_zones=plan['priority_zones'], reset=True)
            self.get_logger().info(f'[관제] 미션({mission_id}) 일반 탐색 시작 (priority_zones={plan["priority_zones"]})')

    def _enter_patrolling_locked(self, now: float) -> None:
        self.state, self.fc_stage = 'PATROLLING', 'FC-02'
        self._coverage_started_at, self._coverage_saw_running = now, False
        self.robot_roles = {r: MissionUiState.ROLE_PATROL for r in ROBOTS}
        self.status_message = '정기 순찰을 수행 중입니다.'
        self._publish_state_locked(with_queue=True)

    def _dispatch_patrol_start(self) -> None:
        all_zones = list(self.zones_config['zone_order'])
        for robot in ROBOTS:
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_PATROL, active_zones=all_zones)
        self.nav.send_coverage_command('start', priority_zones=list(self.patrol_zones), reset=True)
        self.get_logger().info(f'[관제] 정기 순찰 시작 (MODE_PATROL, patrol_zones={self.patrol_zones})')

    def _exit_patrolling_to_idle_locked(self, now: float, message: str) -> None:
        self.state, self.fc_stage = 'IDLE', 'FC-01'
        self._coverage_started_at, self._coverage_saw_running = 0.0, False
        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
        self.status_message = message
        if self.patrol_interval_sec > 0.0:
            self._next_patrol_at = now + self.patrol_interval_sec
        self._publish_state_locked(with_queue=True)

    # 기능: coverage_status의 전 구역 완료 여부를 순찰·탐색 공통 로직으로 판정한다.
    def _is_coverage_run_completed_locked(self, status: dict[str, Any], now: float) -> bool:
        paused = bool(status.get('paused', False))
        completed = bool(status.get('completed', False))
        if not completed and not paused:
            self._coverage_saw_running = True
            return False
        elapsed = now - self._coverage_started_at
        return (
            completed and bool(status.get('grid_ready', False)) and not paused
            and (self._coverage_saw_running or elapsed >= COVERAGE_COMPLETE_GRACE_SEC)
        )

    def _start_dock_return_locked(self, mission_id: str) -> tuple[str, str, PoseStamped]:
        m = self.mission
        order = plan_dock_return_order(m.guide_robot, m.guard_robot, ROBOTS)
        session = DockReturnSession(mission_id=mission_id, order=order, timeout_sec=self.return_dock_timeout_sec)
        session.mark_started()
        m.dock_return, m.pending_candidate = session, None
        m.waiting_departure_confirm, m.guard_missing = False, False
        self.state, self.fc_stage = 'RETURNING_DOCK', 'FC-01'
        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
        first_robot = session.active_robot
        self.status_message = f'미션을 종료하고 {first_robot}부터 순차 도크 복귀 중입니다.'
        self._publish_state_locked(with_queue=True)
        return first_robot, mission_id, self._dock_pose_for(first_robot)

    def _advance_dock_return_locked(
        self, robot_id: str, success: bool,
    ) -> tuple[tuple[str, str, PoseStamped] | None, dict[str, Any] | None]:
        session = self.mission.dock_return
        if session is None or session.active_robot != robot_id:
            return None, None
        next_robot = session.advance(robot_id, success=success)
        if next_robot:
            session.mark_started()
            self.status_message = f'{robot_id} 복귀 완료 후 {next_robot} 도크 복귀 중입니다.'
            self._publish_state_locked(with_queue=False)
            return (next_robot, session.mission_id, self._dock_pose_for(next_robot)), None

        self.get_logger().info(f'[관제] 순차 도크 복귀 완료 (성공={session.succeeded}, 실패={session.failed})')
        self._reset_to_idle_locked()
        next_item = self.mission_queue.pop_next()
        if next_item is not None:
            return None, self._activate_mission_locked(next_item)
        self._publish_state_locked(with_queue=True)
        return None, None

    def _dispatch_dock_return_step(
        self, robot_id: str, mission_id: str, dock_pose: PoseStamped, wait_coverage_stop: bool = False,
    ) -> None:
        def _send_now() -> None:
            with self._lock:
                sess = self.mission.dock_return
                if self.state != 'RETURNING_DOCK' or sess is None or sess.active_robot != robot_id:
                    return
            if self.nav.send_nav_pose(robot_id, mission_id, 'RETURN_DOCK', dock_pose) == 0:
                self.get_logger().warn(f'[관제] {robot_id} navigate_to_pose 미준비로 도크 복귀 단계 건너뜀')
                with self._lock:
                    next_step, next_plan = self._advance_dock_return_locked(robot_id, success=False)
                if next_step is not None:
                    self._dispatch_dock_return_step(*next_step)
                if next_plan is not None:
                    self._dispatch_mission_plan(next_plan)

        if wait_coverage_stop:
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
            self.nav.stop_coverage_then(robot_id, _send_now)
        else:
            _send_now()

    # --- 비동기 외부 명령 헬퍼 (Lock 밖에서 호출) ---

    def _call_set_perception_mode(
        self, robot_id: str, mode: int, mission_id: str = '', raw_query_ko: str = '',
        text_prompts: list[str] | None = None, active_zones: list[str] | None = None,
        rejected_points: list[Point] | None = None, target_point: Point | None = None,
    ) -> None:
        cli = self.perc_mode_cli[robot_id]
        if not cli.service_is_ready():
            self.get_logger().warn(f'[관제] /{robot_id}/set_perception_mode 서비스 미준비')
            return
        req = SetPerceptionMode.Request(
            mode=mode, mission_id=mission_id, raw_query_ko=raw_query_ko,
            text_prompts=list(text_prompts or []), active_zones=list(active_zones or []),
            rejected_points=list(rejected_points or []),
        )
        if target_point is not None:
            req.target_point = target_point
        cli.call_async(req)

    def _stop_both_robots(self, reason: str) -> None:
        self.nav.stop_all_navigation(reason=reason)
        for robot in ROBOTS:
            self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)

    def _start_escort_move(self, guide_robot: str, mission_id: str, target_zone_id: str) -> None:
        zones = self.zones_config['zones']
        zone_key = target_zone_id if target_zone_id in zones else self.zones_config['zone_order'][0]
        safe_pose = make_pose_stamped(
            zones[zone_key]['safe_arrival_pose'], frame_id=self.map_frame, stamp=self.get_clock().now().to_msg(),
        )
        self.nav.send_nav_pose(guide_robot, mission_id, 'GUIDE_ESCORT', safe_pose)

    # --- 구독 콜백 ---

    def _on_nav_signal(self, _robot_id: str) -> None:
        with self._lock:
            self._check_ready_locked()

    def _on_coverage_status(self, status: dict[str, Any]) -> None:
        stop_reason = ''
        fallback_plan: dict[str, Any] | None = None
        next_stage_zones: list[str] | None = None
        now = time.monotonic()

        with self._lock:
            self._latest_coverage_status = status
            m = self.mission

            if self.state == 'PATROLLING':
                if self._is_coverage_run_completed_locked(status, now):
                    self._exit_patrolling_to_idle_locked(now, '정기 순찰을 완료했습니다. 탐색 요청을 기다립니다.')
                    stop_reason = '정기 순찰 완료'
            elif self.state == 'SPOT_VERIFY' and m.spot_target is not None:
                comp = int(status.get('completed_inspects', 0) or 0)
                fail = int(status.get('failed_inspects', 0) or 0)
                if fail > m.spot_base_failed:
                    fallback_plan = self._fallback_spot_verify_to_search_locked('재확인 지점 접근 실패')
                elif comp > m.spot_base_completed and m.spot_arrived_at <= 0.0:
                    m.spot_arrived_at = now
                    self.status_message = '과거 기록 위치에 도착해 물품 존재를 재확인 중입니다.'
                    self._publish_state_locked(with_queue=False)
            elif self.state == 'SEARCHING':
                # 1) 현재 단계 완료 여부를 구역별 ratio로 갱신하고, 다음 단계가 남아 있으면 Queue에서 꺼내 전환한다.
                stage_done = m.search_stages.update_from_coverage(status) if m.search_stages is not None else False
                if stage_done and m.search_stages is not None and m.search_stages.has_next_stage():
                    next_stage_zones = m.search_stages.pop_next_stage()
                    self.fc_stage = 'FC-05'
                    self.status_message = (
                        f'이전 단계 미발견, {m.search_stages.current_stage}/{m.search_stages.total_stages}단계 '
                        f'확대 탐색을 시작합니다({", ".join(next_stage_zones)}).'
                    )
                    self._publish_state_locked(with_queue=True)
                # 2) 전 구역 완료(completed=True) 시 남은 단계가 있으면 꺼내고, 큐가 비었으면 최종 NOT_FOUND!
                elif self._is_coverage_run_completed_locked(status, now):
                    if m.search_stages is not None and m.search_stages.has_next_stage():
                        next_stage_zones = m.search_stages.pop_next_stage()
                        self.fc_stage = 'FC-05'
                        self._coverage_started_at, self._coverage_saw_running = now, False
                        self.status_message = (
                            f'{m.search_stages.current_stage}/{m.search_stages.total_stages}단계 확대 탐색을 진행합니다.'
                        )
                        self._publish_state_locked(with_queue=True)
                    else:
                        self._record_unresolved_safe('NOT_FOUND')
                        self.state, self.fc_stage = 'NOT_FOUND', 'FC-08'
                        m.mission_result = MissionUiState.RESULT_NOT_FOUND
                        self.mission_queue.mark_status(m.mission_id, 'NOT_FOUND')
                        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
                        self.status_message = '전 구역 탐색을 완료했으나 분실물을 찾지 못했습니다.'
                        self._publish_state_locked(with_queue=True)
                        stop_reason = '전 구역 탐색 완료(미발견)'

        if next_stage_zones is not None:
            self.nav.send_coverage_command('set_priority', priority_zones=next_stage_zones, preempt=True)
            self.get_logger().info(f'[관제] 다음 탐색 단계 전환 -> set_priority(zones={next_stage_zones})')
        if stop_reason:
            # 탐색·순찰 완료 시에는 coverage와 비전만 정지한다(직후 CMD_FINISH의 RETURN_DOCK과 경합 방지).
            self.nav.send_coverage_command('stop')
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        if fallback_plan is not None:
            self._dispatch_mission_plan(fallback_plan)

    # 기능: UI가 발행하는 4단계 탐색 Dictionary JSON을 보관해 다음/현재 신고의 단계 큐에 반영한다.
    def _on_search_plan_dict(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        with self._lock:
            self._pending_search_dict = data
        self.get_logger().info(f'[관제] 4단계 탐색 Dictionary 수신: {list(data.keys())}')

    def _on_perception_status(self, robot_id: str, _msg: PerceptionStatus) -> None:
        with self._lock:
            self.last_perc_time[robot_id] = time.monotonic()
            self._check_ready_locked()

    def _on_system_health(self, msg: SystemHealth) -> None:
        with self._lock:
            if msg.robot_id == '':
                self.monitor_ready = bool(msg.is_ready)
                self._check_ready_locked()

    def _on_detection(self, robot_id: str, msg: DetectionEvent) -> None:
        should_pause = False
        with self._lock:
            m = self.mission
            if self.state == 'PATROLLING':
                label = (msg.label or '').strip() or 'unknown'
                event_id = (msg.candidate_id or '').strip() or f'PAT-{uuid.uuid4().hex[:8].upper()}'
                self._record_obs_safe(robot_id, msg, event_id, label, f'/snapshots/patrol/{event_id}.jpg', '순찰')
                return

            if self.state not in ('SEARCHING', 'SPOT_VERIFY') or m.pending_candidate is not None:
                return
            if msg.mission_id != m.mission_id:
                return

            label = (msg.label or '').strip() or m.item_type or 'unknown'
            m.current_observation_id = self._record_obs_safe(
                robot_id, msg, msg.candidate_id, label, f'/snapshots/{m.mission_id}/{msg.candidate_id}.jpg', '탐색',
            )
            m.candidate_from_spot_verify = self.state == 'SPOT_VERIFY'
            m.spot_target, m.pending_candidate = None, msg
            self.state, self.fc_stage = 'WAITING_USER_CONFIRM', 'FC-06'
            self.status_message = f'{robot_id}가 후보({label})를 발견했습니다. 사진을 확인해 주세요.'
            self._publish_state_locked(with_queue=True)
            should_pause = True

        if should_pause:
            self.nav.send_coverage_command('pause')
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
            self.get_logger().info(f'[관제] 후보 수신({msg.candidate_id}, {robot_id}) -> coverage pause 및 UI 팝업 발행')

    def _on_guard_alert(self, robot_id: str, msg: GuardAlert) -> None:
        with self._lock:
            if self.state not in ('ROLE_SWITCHING', 'REGISTERING_USER', 'GUIDING_AND_GUARDING'):
                return
            if msg.mission_id and msg.mission_id != self.mission.mission_id:
                return
            self.mission.guard_missing = bool(msg.is_missing)
            self.status_message = (
                f'지킴이 로봇({robot_id})에서 물품이 보이지 않습니다. 안내는 계속 진행합니다.'
                if msg.is_missing else f'지킴이 로봇({robot_id})이 물품을 다시 확인했습니다.'
            )
            self._publish_state_locked(with_queue=False)

    # 기능: Vision의 PersonTrackStatus를 받아 STEP 2(타겟 등록 확정/재시도)와 STEP 3(PAUSE/RESUME/장기이탈)를 제어한다.
    def _on_person_track_status(self, robot_id: str, msg: String) -> None:
        sample = parse_person_track_status(msg.data)
        if sample is None:
            return

        start_escort_args: tuple[str, str, str] | None = None
        set_track_mode: tuple[str, str] | None = None
        idle_guide_robot = ''
        pause_guide: tuple[str, str] | None = None
        resume_guide: tuple[str, str] | None = None

        with self._lock:
            m = self.mission
            if robot_id != m.guide_robot:
                return
            if sample.mission_id and sample.mission_id != m.mission_id:
                return

            # STEP 2: 이용객 타겟 등록 판정 (PER-F15: 정확히 1명일 때만 성공)
            if self.state == 'REGISTERING_USER':
                outcome, ui_msg = PersonTracker.evaluate_registration(sample)
                if outcome == 'SUCCESS':
                    m.user_registered, m.register_started_at = True, 0.0
                    m.escort_paused, m.escort_long_lost_notified = False, False
                    m.person_tracker = PersonTracker(
                        pause_lost_sec=self.track_pause_lost_sec,
                        resume_confirm_sec=self.track_resume_confirm_sec,
                        long_lost_sec=self.track_long_lost_sec,
                        pause_distance_m=self.track_pause_distance_m,
                        resume_distance_m=self.track_resume_distance_m,
                    )
                    self.state, self.fc_stage = 'GUIDING_AND_GUARDING', 'FC-07'
                    self.status_message = ui_msg
                    self._publish_state_locked(with_queue=True)
                    set_track_mode = (m.guide_robot, m.mission_id)
                    start_escort_args = (m.guide_robot, m.mission_id, m.accepted_zone_id)
                    self.get_logger().info(f'[관제] 이용객 등록 성공({m.mission_id}) -> 추적 전환 및 안내 시작')
                elif outcome == 'FAILED':
                    # 등록 실패(0명/2명 이상/카메라 오류) 시 안내를 시작하지 않고 재등록 대기로 복귀한다.
                    self.state, self.fc_stage = 'ROLE_SWITCHING', 'FC-07'
                    m.waiting_departure_confirm, m.register_started_at = True, 0.0
                    self.status_message = ui_msg
                    self._publish_state_locked(with_queue=True)
                    idle_guide_robot = m.guide_robot
                    self.get_logger().warn(f'[관제] 이용객 등록 실패({m.mission_id}): {ui_msg}')

            # STEP 3: 안내 중 후방 사람 추적 제어 (PER-F13/14/Q03)
            elif self.state == 'GUIDING_AND_GUARDING' and m.person_tracker is not None:
                action, reason, ui_msg = m.person_tracker.evaluate_tracking(sample)
                if action == 'PAUSE':
                    m.escort_paused, self.status_message = True, ui_msg
                    self._publish_state_locked(with_queue=False)
                    pause_guide = (m.guide_robot, reason)
                    self.get_logger().warn(f'[관제] GUIDE 추적 PAUSE({reason}): {ui_msg}')
                elif action == 'RESUME':
                    m.escort_paused, m.escort_long_lost_notified = False, False
                    self.fc_stage, self.status_message = 'FC-07', ui_msg
                    self._publish_state_locked(with_queue=True)
                    resume_guide = (m.guide_robot, m.mission_id)
                    self.get_logger().info(f'[관제] GUIDE 추적 RESUME({m.mission_id})')
                elif action == 'LONG_LOST':
                    m.escort_long_lost_notified, self.fc_stage, self.status_message = True, 'FC-09', ui_msg
                    self._publish_state_locked(with_queue=True)
                    self.get_logger().warn(f'[관제] GUIDE 30초 장기 이탈 알림({m.mission_id})')

        if idle_guide_robot:
            self._call_set_perception_mode(idle_guide_robot, SetPerceptionMode.Request.MODE_IDLE)
        if set_track_mode is not None:
            self._call_set_perception_mode(
                set_track_mode[0], self.perception_mode_track, mission_id=set_track_mode[1],
            )
        if start_escort_args is not None:
            self._start_escort_move(*start_escort_args)
        if pause_guide is not None:
            self.nav.cancel_nav_pose(pause_guide[0], reason=f'사람 추적 PAUSE({pause_guide[1]})', keep_for_resume=True)
        if resume_guide is not None:
            self.nav.resume_nav_pose(resume_guide[0], resume_guide[1], 'GUIDE_ESCORT')

    # --- NavigateToPose 액션 결과 콜백 ---

    def _on_nav_pose_result(self, robot_id: str, goal_mission_id: str, task_name: str, status_code: int) -> None:
        start_escort_args: tuple[str, str, str] | None = None
        retry_nav_args: tuple[str, str, str, PoseStamped] | None = None
        stop_for_nav_fail = False
        set_both_idle = False
        next_dock_step: tuple[str, str, PoseStamped] | None = None
        next_plan: dict[str, Any] | None = None

        with self._lock:
            if status_code == GoalStatus.STATUS_CANCELED:
                return
            m = self.mission

            if task_name == 'RETURN_DOCK' and self.state == 'RETURNING_DOCK':
                if m.dock_return is None or goal_mission_id != m.dock_return.mission_id:
                    return
                next_dock_step, next_plan = self._advance_dock_return_locked(
                    robot_id, success=(status_code == GoalStatus.STATUS_SUCCEEDED)
                )
            elif goal_mission_id == m.mission_id:
                if (
                    task_name == 'GUIDE_PICKUP' and status_code == GoalStatus.STATUS_SUCCEEDED
                    and self.state == 'ROLE_SWITCHING' and robot_id == m.guide_robot
                ):
                    m.nav_retry_count = 0
                    if self.require_departure_confirm:
                        m.waiting_departure_confirm, self.fc_stage = True, 'FC-07'
                        self.status_message = '안내 로봇이 도착했습니다. 출발을 확인해 주세요.'
                        self._publish_state_locked(with_queue=False)
                        self.get_logger().info(f'[관제] {robot_id} 픽업 도착 -> 이용객 출발 확인 대기')
                    else:
                        m.waiting_departure_confirm = False
                        self.state, self.fc_stage = 'GUIDING_AND_GUARDING', 'FC-07'
                        self.status_message = '안내 로봇이 물품 위치로 안내 중입니다.'
                        self._publish_state_locked(with_queue=False)
                        start_escort_args = (m.guide_robot, m.mission_id, m.accepted_zone_id)
                elif (
                    task_name == 'GUIDE_ESCORT' and status_code == GoalStatus.STATUS_SUCCEEDED
                    and self.state == 'GUIDING_AND_GUARDING' and robot_id == m.guide_robot
                ):
                    m.nav_retry_count = 0
                    self.state, self.fc_stage = 'ARRIVED_HANDOFF', 'FC-07'
                    m.mission_result, m.guard_missing = MissionUiState.RESULT_COMPLETED, False
                    m.person_tracker, m.escort_paused = None, False
                    self.mission_queue.mark_status(m.mission_id, 'COMPLETED')
                    self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
                    self.status_message = '안내를 완료했습니다. 물품 확인 후 종료를 눌러 주세요.'
                    self._publish_state_locked(with_queue=True)
                    set_both_idle = True
                    self.get_logger().info('[관제] 안내 완료 · 추적 종료(MODE_IDLE) -> mission_result=1 발행 및 FINISH 대기')
                elif status_code != GoalStatus.STATUS_SUCCEEDED and robot_id == m.guide_robot and task_name in ('GUIDE_PICKUP', 'GUIDE_ESCORT'):
                    # 항목 7 보완: 지정 횟수까지 자동 재시도 후, 최종 실패 시 ABORTED 상태로 전환해 FINISH 가능하게 한다.
                    if m.nav_retry_count < self.nav_fail_max_retries:
                        m.nav_retry_count += 1
                        self.status_message = f'안내 로봇({robot_id}) 주행 재시도 중({m.nav_retry_count}/{self.nav_fail_max_retries})...'
                        self._publish_state_locked(with_queue=False)
                        if task_name == 'GUIDE_PICKUP' and m.pickup_pose is not None:
                            retry_nav_args = (m.guide_robot, m.mission_id, 'GUIDE_PICKUP', m.pickup_pose)
                        else:
                            start_escort_args = (m.guide_robot, m.mission_id, m.accepted_zone_id)
                        self.get_logger().warn(f'[관제] {robot_id} {task_name} 실패(status={status_code}) -> 재시도 {m.nav_retry_count}')
                    else:
                        # trace_storage 스키마 계약상 unresolved_requests.reason은 'NOT_FOUND' 또는 'ABORTED'만 허용한다.
                        self._record_unresolved_safe('ABORTED')
                        self.state, self.fc_stage = 'ABORTED', 'FC-09'
                        m.mission_result = MissionUiState.RESULT_ABORTED
                        m.person_tracker, m.escort_paused = None, False
                        m.waiting_departure_confirm, m.guard_missing = False, False
                        self.mission_queue.mark_status(m.mission_id, 'ABORTED')
                        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
                        self.status_message = f'안내 로봇({robot_id}) 주행({task_name})에 최종 실패했습니다. 종료를 진행해 주세요.'
                        self._publish_state_locked(with_queue=True)
                        stop_for_nav_fail = True
                        self.get_logger().error(f'[관제] {robot_id} {task_name} 최종 실패 -> ABORTED 전환')

        if retry_nav_args is not None:
            self.nav.send_nav_pose(*retry_nav_args)
        if start_escort_args is not None:
            self._start_escort_move(*start_escort_args)
        if stop_for_nav_fail:
            self._stop_both_robots('안내 주행 최종 실패(NAV_FAILED)')
        if set_both_idle:
            for robot in ROBOTS:
                self._call_set_perception_mode(robot, SetPerceptionMode.Request.MODE_IDLE)
        if next_dock_step is not None:
            self._dispatch_dock_return_step(*next_dock_step)
        if next_plan is not None:
            self._dispatch_mission_plan(next_plan)

    # --- UI 서비스 서버 4종 ---

    def _srv_submit(self, req: SubmitLostItem.Request, res: SubmitLostItem.Response) -> SubmitLostItem.Response:
        launch_plan: dict[str, Any] | None = None
        preempted_patrol = False

        with self._lock:
            if self.state == 'BOOT':
                res.accepted, res.mission_id = False, ''
                res.message = '로봇 위치(amcl_pose)·생존신호(odom)와 비전 상태가 아직 준비되지 않았습니다.'
                return res

            valid_zones = self.zones_config['zones']
            priority_zones = list(dict.fromkeys(
                z for z in (list(req.selected_zones) or self.zones_config['zone_order']) if z in valid_zones
            ))
            if not priority_zones:
                res.accepted, res.mission_id, res.message = False, '', '유효한 탐색 구역이 없습니다.'
                return res

            mission_id = f'MIS-{uuid.uuid4().hex[:8].upper()}'
            item_type = (req.item_type or '').strip() or 'lost_item'
            color, features = (req.color or '').strip(), (req.features or '').strip()
            raw_query_ko = ' '.join(x for x in (color, item_type, features) if x)

            if req.user_wait_pose.header.frame_id:
                wait_pose = req.user_wait_pose
            else:
                wait_key = self.zones_config['wait_zone_order'][0] if self.zones_config['wait_zone_order'] else ''
                wait_dict = self.zones_config['user_wait_zones'].get(wait_key, {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
                wait_pose = make_pose_stamped(wait_dict, frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())

            item = MissionRequestItem(
                mission_id=mission_id, report_id=(req.report_id or '').strip() or f'REP-{uuid.uuid4().hex[:8].upper()}',
                item_type=item_type, color=color, features=features, raw_query_ko=raw_query_ko,
                selected_zones=priority_zones, user_wait_pose=wait_pose,
            )

            if self.state in ('IDLE', 'PATROLLING'):
                preempted_patrol = self.state == 'PATROLLING'
                launch_plan = self._activate_mission_locked(item)
                res.accepted, res.mission_id = True, mission_id
                res.message = '정기 순찰을 중단하고 분실물 탐색을 시작했습니다.' if preempted_patrol else '분실물 탐색을 시작했습니다.'
            else:
                try:
                    pos = self.mission_queue.enqueue(item)
                except ValueError as exc:
                    res.accepted, res.mission_id, res.message = False, '', str(exc)
                    return res
                self._publish_state_locked(with_queue=True)
                res.accepted, res.mission_id = True, mission_id
                res.message = f'현재 미션 진행 중이어서 대기열 {pos}번으로 등록했습니다.'
                self.get_logger().info(f'[관제] 신규 신고 대기열 등록 (mission={mission_id}, pos={pos})')
                return res

        if preempted_patrol:
            self.nav.stop_all_navigation(reason='신규 신고 접수로 정기 순찰 중단')
        if launch_plan is not None:
            self._dispatch_mission_plan(launch_plan)
        return res

    def _srv_confirm_candidate(
        self, req: ConfirmCandidate.Request, res: ConfirmCandidate.Response,
    ) -> ConfirmCandidate.Response:
        resume_plan: dict[str, Any] | None = None
        accept_action: tuple[str, str, Point, PoseStamped, str, str, list[str]] | None = None

        with self._lock:
            m = self.mission
            if self.state != 'WAITING_USER_CONFIRM' or m.pending_candidate is None:
                res.processed, res.message = False, '확인 대기 중인 후보가 없습니다.'
                return res
            if req.mission_id != m.mission_id or req.candidate_id != m.pending_candidate.candidate_id:
                res.processed, res.message = False, '만료되었거나 일치하지 않는 후보입니다.'
                return res

            cand = m.pending_candidate
            m.pending_candidate = None
            all_zones = list(self.zones_config['zone_order'])

            if not req.accept:
                m.rejected_points.append(cand.object_pose)
                m.current_observation_id = None
                from_spot, m.candidate_from_spot_verify = m.candidate_from_spot_verify, False
                if from_spot:
                    resume_plan = self._enter_searching_locked('재확인 후보가 거절되어 일반 탐색을 시작합니다.')
                else:
                    self.state, self.fc_stage = 'SEARCHING', 'FC-04'
                    self._coverage_started_at, self._coverage_saw_running = time.monotonic(), False
                    self.status_message = '후보를 제외하고 남은 구역 탐색을 재개합니다.'
                    self._publish_state_locked(with_queue=True)
                    resume_plan = {
                        'kind': 'RESUME', 'mission_id': m.mission_id, 'raw_query_ko': m.raw_query_ko,
                        'text_prompts': m.text_prompts, 'active_zones': all_zones,
                        'rejected_points': list(m.rejected_points),
                    }
            else:
                guard_robot = cand.robot_id
                guide_robot = 'robot2' if guard_robot == 'robot1' else 'robot1'
                m.guard_robot, m.guide_robot, m.accepted_zone_id = guard_robot, guide_robot, cand.zone_id
                m.candidate_from_spot_verify = False
                m.waiting_departure_confirm, m.guard_missing = False, False
                self.state, self.fc_stage = 'ROLE_SWITCHING', 'FC-07'
                self.robot_roles[guard_robot] = MissionUiState.ROLE_GUARD
                self.robot_roles[guide_robot] = MissionUiState.ROLE_GUIDE
                self.status_message = '안내 로봇이 대기 지점으로 이동 중입니다.'
                self._publish_state_locked(with_queue=True)

                pickup_pose = PoseStamped()
                pickup_pose.header.frame_id = m.user_wait_pose.header.frame_id or self.map_frame
                pickup_pose.header.stamp = self.get_clock().now().to_msg()
                pickup_pose.pose = m.user_wait_pose.pose
                m.pickup_pose, m.nav_retry_count = pickup_pose, 0
                accept_action = (
                    guard_robot, guide_robot, cand.object_pose, pickup_pose,
                    m.mission_id, m.raw_query_ko, m.text_prompts,
                )

        if resume_plan is not None:
            if resume_plan['kind'] == 'SEARCHING':
                self._dispatch_mission_plan(resume_plan)
            else:
                for robot in ROBOTS:
                    self._call_set_perception_mode(
                        robot, SetPerceptionMode.Request.MODE_ACTIVE_SEARCH,
                        mission_id=resume_plan['mission_id'], raw_query_ko=resume_plan['raw_query_ko'],
                        text_prompts=resume_plan['text_prompts'], active_zones=resume_plan['active_zones'],
                        rejected_points=resume_plan['rejected_points'],
                    )
                self.nav.send_coverage_command('resume')
                self.get_logger().info(f'[관제] 후보 거절({req.candidate_id}) -> /coverage/command resume')
            res.processed, res.message = True, '후보를 거절하고 탐색을 재개했습니다.'
            return res

        assert accept_action is not None
        guard_robot, guide_robot, target_pt, pickup_pose, mission_id, raw_query_ko, text_prompts = accept_action
        self._call_set_perception_mode(
            guard_robot, SetPerceptionMode.Request.MODE_GUARD, mission_id=mission_id,
            raw_query_ko=raw_query_ko, text_prompts=text_prompts, target_point=target_pt,
        )
        self._call_set_perception_mode(guide_robot, SetPerceptionMode.Request.MODE_IDLE)

        def _send_pickup_after_stop() -> None:
            with self._lock:
                if self.mission.mission_id != mission_id or self.state != 'ROLE_SWITCHING':
                    return
            self.nav.send_nav_pose(guide_robot, mission_id, 'GUIDE_PICKUP', pickup_pose)

        self.nav.stop_coverage_then(guide_robot, _send_pickup_after_stop)
        self.get_logger().info(f'[관제] 후보 수락({req.candidate_id}) -> {guard_robot}=GUARD, {guide_robot}=GUIDE')
        res.processed, res.message = True, '후보를 수락하고 안내 로봇을 호출했습니다.'
        return res

    def _srv_confirm_departure(
        self, req: ConfirmDeparture.Request, res: ConfirmDeparture.Response,
    ) -> ConfirmDeparture.Response:
        escort_args: tuple[str, str, str] | None = None
        register_args: tuple[str, str] | None = None

        with self._lock:
            m = self.mission
            if (
                not req.confirmed or req.mission_id != m.mission_id
                or self.state != 'ROLE_SWITCHING' or not m.waiting_departure_confirm
            ):
                res.started, res.message = False, '출발 확인을 기다리는 미션이 아닙니다.'
                return res
            m.waiting_departure_confirm = False

            if self.person_tracking_enabled:
                # STEP 2: 키오스크 PIN 인증 완료 -> Vision에 1명 타겟 등록 요청 후 성공 시 안내 시작
                self.state, self.fc_stage = 'REGISTERING_USER', 'FC-07'
                m.user_registered, m.register_started_at = False, time.monotonic()
                self.status_message = '인증이 완료되었습니다. 로봇 후방 카메라를 2초간 바라봐 주세요(이용객 등록 중).'
                self._publish_state_locked(with_queue=True)
                register_args = (m.guide_robot, m.mission_id)
                res.started, res.message = True, '인증이 확인되어 이용객 등록을 시작했습니다.'
            else:
                self.state, self.fc_stage = 'GUIDING_AND_GUARDING', 'FC-07'
                self.status_message = '안내 중입니다.'
                self._publish_state_locked(with_queue=True)
                escort_args = (m.guide_robot, m.mission_id, m.accepted_zone_id)
                res.started, res.message = True, '안내를 시작합니다.'

        if register_args is not None:
            self._call_set_perception_mode(
                register_args[0], self.perception_mode_register, mission_id=register_args[1],
            )
            self.get_logger().info(f'[관제] 출발 인증({req.mission_id}) -> {register_args[0]} 이용객 등록 요청')
        if escort_args is not None:
            self._start_escort_move(*escort_args)
            self.get_logger().info(f'[관제] 출발 확인({req.mission_id}) -> {escort_args[0]} 안전 도착 지점 안내 시작')
        return res

    def _srv_control_mission(
        self, req: ControlMission.Request, res: ControlMission.Response,
    ) -> ControlMission.Response:
        need_stop_both = False
        stop_reason = (req.reason or '').strip()
        dock_first: tuple[str, str, PoseStamped] | None = None
        next_plan: dict[str, Any] | None = None

        with self._lock:
            m = self.mission
            if (
                req.command == ControlMission.Request.CMD_ABORT
                and req.mission_id and req.mission_id != m.mission_id
                and self.mission_queue.cancel(req.mission_id)
            ):
                self._publish_state_locked(with_queue=True)
                res.success, res.message = True, f'대기 중인 신고({req.mission_id})를 취소했습니다.'
                return res

            if not m.mission_id or req.mission_id != m.mission_id:
                res.success, res.message = False, '활성 미션이 없거나 mission_id가 다릅니다.'
                return res

            if req.command == ControlMission.Request.CMD_ABORT:
                if self.state in ('BOOT', 'IDLE', 'PATROLLING', 'ABORTED'):
                    res.success, res.message = False, '현재 상태에서는 중단할 수 없습니다.'
                    return res
                self._record_unresolved_safe('ABORTED')
                m.dock_return, m.spot_target, m.pending_candidate = None, None, None
                m.person_tracker, m.escort_paused, m.register_started_at = None, False, 0.0
                m.waiting_departure_confirm, m.guard_missing = False, False
                m.mission_result = MissionUiState.RESULT_ABORTED
                self.mission_queue.mark_status(m.mission_id, 'ABORTED')
                self.state, self.fc_stage = 'ABORTED', 'FC-09'
                self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
                self.status_message = '미션을 중단했습니다. 종료 확인을 기다립니다.'
                self._publish_state_locked(with_queue=True)
                need_stop_both, stop_reason = True, stop_reason or '미션 중단(CMD_ABORT)'
                res.success, res.message = True, '미션을 중단하고 두 로봇을 정지했습니다.'

            elif req.command == ControlMission.Request.CMD_FINISH:
                if self.state not in ('ARRIVED_HANDOFF', 'ABORTED', 'NOT_FOUND'):
                    res.success, res.message = False, '종료할 수 있는 상태가 아닙니다.'
                    return res
                if self.state == 'ARRIVED_HANDOFF' and m.current_observation_id:
                    try:
                        removed = self.store.remove_observation(m.current_observation_id)
                        self.get_logger().info(f'[관제] 관측 삭제 완료 (obs_id={m.current_observation_id}, removed={removed})')
                    except Exception as exc:  # noqa: BLE001
                        self.get_logger().error(f'[관제] remove_observation 실패: {exc}')

                finished_id = m.mission_id
                if self.enable_auto_dock_return:
                    dock_first = self._start_dock_return_locked(finished_id)
                    res.success, res.message = True, f'미션을 종료하고 {dock_first[0]}부터 순차 도크 복귀를 시작했습니다.'
                else:
                    self._reset_to_idle_locked()
                    next_item = self.mission_queue.pop_next()
                    if next_item is not None:
                        next_plan = self._activate_mission_locked(next_item)
                    else:
                        self._publish_state_locked(with_queue=True)
                    need_stop_both, stop_reason = True, stop_reason or f'미션 종료({finished_id})'
                    res.success, res.message = True, '미션을 종료하고 대기 상태로 복귀했습니다.'
            else:
                res.success, res.message = False, '현재 상태에서 사용할 수 없는 제어 명령입니다.'
                return res

        if need_stop_both:
            self._stop_both_robots(stop_reason)
        if dock_first is not None:
            self._dispatch_dock_return_step(*dock_first, wait_coverage_stop=True)
        if next_plan is not None:
            self._dispatch_mission_plan(next_plan)
        return res

    # 기능: 활성 미션 객체와 공통 상태를 한 번에 초기화해 IDLE로 복귀한다(Lock 내부 호출).
    def _reset_to_idle_locked(self) -> None:
        self.state, self.fc_stage = 'IDLE', 'FC-01'
        self.mission = ActiveMission()
        self._coverage_started_at, self._coverage_saw_running = 0.0, False
        self.robot_roles = {r: MissionUiState.ROLE_IDLE for r in ROBOTS}
        self.status_message = '탐색 요청을 기다립니다.'
        if self.patrol_interval_sec > 0.0:
            self._next_patrol_at = time.monotonic() + self.patrol_interval_sec


def main(args=None) -> int:
    rclpy.init(args=args)
    node = TraceCoordinatorNode()
    executor = MultiThreadedExecutor(num_threads=8)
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
