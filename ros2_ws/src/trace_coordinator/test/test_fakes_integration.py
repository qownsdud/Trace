"""Direct-Nav2 + 2단계 관제 내부 기능(대기열·정기순찰·DB재확인·순차도크복귀) 통합 검증 시험이다.

실물 로봇과 분리된 로컬 격리 환경(LOCALHOST + 전용 ROS_DOMAIN_ID=189)에서
실제 `trace_coordinator_node`와 Direct-Nav2 모의 하네스를 띄워 아래 전 과정을 검증한다.
1) `amcl_pose`(1회 래치) + `odom`(상시 Heartbeat) 분리 기반 `FC-01 READY -> IDLE`
2) 정상 흐름 + GUIDE 우선 순차 도크 복귀 (`robot2(GUIDE)` 완료 후 `robot1(GUARD)` 복귀)
3) 미션 대기열(Queue): 수행 중 2건 추가 등록 -> 중간 1건 취소 -> 복귀 후 남은 대기 미션 자동 실행
4) 정기 순찰(PATROLLING) + 순찰 중 발견 DB 저장(정지 없음) + 신규 신고 접수 시 순찰 선점
5) DB 기반 우선 현장 재확인(`SPOT_VERIFY`): 실패 시 `mark_gone` 후 일반 탐색 전환 / 성공 시 후보 팝업
6) 후보 거절(`resume` + `rejected_points`) -> `ABORT` -> `FINISH`, `coverage completed=true` -> `NOT_FOUND`
7) 공유기 지연 수락 차단용 세대 번호(`seq`) 취소 가드 동작 확인
"""

from __future__ import annotations

import json  # /coverage/command, /navigation/coverage_status, /mission/queue_status JSON 처리용이다.
import os  # 격리된 ROS 환경변수를 확인한다.
import threading  # 지연 수락 테스트 동기화에 쓴다.
import time  # 상태 전이 대기 제한 시간을 잰다.

from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from trace_interfaces.msg import DetectionEvent, MissionUiState, PerceptionStatus
from trace_interfaces.srv import (
    ConfirmCandidate,
    ConfirmDeparture,
    ControlMission,
    SetPerceptionMode,
    SubmitLostItem,
)
from trace_storage import PatrolStore

from trace_coordinator.coordinator_node import TraceCoordinatorNode

# 수동 확인용 187 도메인과 겹치지 않도록 자동 시험 전용 도메인 189를 쓴다.
TEST_DOMAIN_ID = os.environ.get('TRACE_TEST_DOMAIN_ID', '189')
ROBOTS = ('robot1', 'robot2')


# 기능: Direct-Nav2(amcl_pose, odom, coverage, navigate_to_pose) + 비전 + UI 클라이언트를 모의한다.
class DirectNav2TestHarness(Node):
    """관제 노드의 Direct-Nav2 및 2단계 관제 내부 기능 전체를 검증하는 모의 하네스."""

    def __init__(self, context: Context) -> None:
        super().__init__('direct_nav2_test_harness', context=context)
        self.cb_group = ReentrantCallbackGroup()
        self.ui_states: list[MissionUiState] = []
        self.queue_statuses: list[dict] = []
        self.coverage_commands: list[dict] = []
        self.inspect_points: list[PointStamped] = []
        self.perception_modes: dict[str, list[SetPerceptionMode.Request]] = {r: [] for r in ROBOTS}
        # 순차 도크 복귀 순서 검증을 위해 전체 로봇의 Goal 이벤트(시작·완료)를 시간순으로 기록한다.
        self.nav_events: list[tuple[str, str, float, float]] = []
        self.nav_goals: dict[str, list[PoseStamped]] = {r: [] for r in ROBOTS}
        self.canceled_goals: dict[str, int] = {r: 0 for r in ROBOTS}

        self.cov_paused = True
        self.cov_completed = False
        self.cov_completed_inspects = 0
        self.cov_failed_inspects = 0
        self.cov_zones: dict[str, dict] = {}
        self.cov_robot_state = {r: 'IDLE' for r in ROBOTS}
        self.delay_accept_event: dict[str, threading.Event | None] = {r: None for r in ROBOTS}
        self.fail_nav_pose: dict[str, bool] = {r: False for r in ROBOTS}

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        ui_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            MissionUiState, '/mission/ui_state', self._on_ui_state, ui_qos, callback_group=self.cb_group
        )
        self.create_subscription(
            String, '/mission/queue_status', self._on_queue_status, ui_qos, callback_group=self.cb_group
        )
        self.submit_cli = self.create_client(SubmitLostItem, '/ui/submit_request', callback_group=self.cb_group)
        self.confirm_cli = self.create_client(ConfirmCandidate, '/ui/confirm_candidate', callback_group=self.cb_group)
        self.dep_cli = self.create_client(ConfirmDeparture, '/ui/confirm_departure', callback_group=self.cb_group)
        self.ctrl_cli = self.create_client(ControlMission, '/ui/control_mission', callback_group=self.cb_group)

        self.create_subscription(
            String, '/coverage/command', self._on_coverage_cmd, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PointStamped, '/coverage/inspect_point', self._on_inspect_point, 10, callback_group=self.cb_group
        )
        self.cov_status_pub = self.create_publisher(String, '/navigation/coverage_status', 10)
        self.search_plan_pub = self.create_publisher(String, '/ui/search_plan', 10)

        self.amcl_pubs = {}
        self.odom_pubs = {}
        self.perc_status_pubs = {}
        self.det_pubs = {}
        self.person_track_pubs = {}
        self.nav_servers = {}
        self.hold_nav_event: dict[str, threading.Event | None] = {r: None for r in ROBOTS}
        for robot in ROBOTS:
            self.amcl_pubs[robot] = self.create_publisher(
                PoseWithCovarianceStamped, f'/{robot}/amcl_pose', amcl_qos
            )
            self.odom_pubs[robot] = self.create_publisher(Odometry, f'/{robot}/odom', odom_qos)
            self.perc_status_pubs[robot] = self.create_publisher(
                PerceptionStatus, f'/{robot}/perception/status', 5
            )
            self.det_pubs[robot] = self.create_publisher(
                DetectionEvent, f'/{robot}/perception/detections', 10
            )
            self.person_track_pubs[robot] = self.create_publisher(
                String, f'/{robot}/perception/person_track_status', 10
            )
            self.create_service(
                SetPerceptionMode,
                f'/{robot}/set_perception_mode',
                lambda req, res, r=robot: self._srv_set_mode(r, req, res),
                callback_group=self.cb_group,
            )
            self.nav_servers[robot] = ActionServer(
                self,
                NavigateToPose,
                f'/{robot}/navigate_to_pose',
                execute_callback=lambda gh, r=robot: self._execute_nav_pose(r, gh),
                goal_callback=lambda goal_req, r=robot: self._on_nav_goal(r, goal_req),
                cancel_callback=lambda _gh: CancelResponse.ACCEPT,
                callback_group=self.cb_group,
            )

        self.create_timer(0.1, self._publish_heartbeats, callback_group=self.cb_group)
        self.create_timer(0.2, self._publish_coverage_status, callback_group=self.cb_group)

    def _on_ui_state(self, msg: MissionUiState) -> None:
        self.ui_states.append(msg)

    def _on_queue_status(self, msg: String) -> None:
        self.queue_statuses.append(json.loads(msg.data))

    def _on_inspect_point(self, msg: PointStamped) -> None:
        self.inspect_points.append(msg)

    def publish_amcl_once(self, robot: str, x: float, y: float, cov: float = 0.05) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = cov
        msg.pose.covariance[7] = cov
        self.amcl_pubs[robot].publish(msg)

    def _publish_heartbeats(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        for robot in ROBOTS:
            odom = Odometry()
            odom.header.stamp = now_msg
            odom.header.frame_id = 'odom'
            self.odom_pubs[robot].publish(odom)

            ps = PerceptionStatus()
            ps.header.stamp = now_msg
            ps.robot_id = robot
            self.perc_status_pubs[robot].publish(ps)

    def _on_coverage_cmd(self, msg: String) -> None:
        data = json.loads(msg.data)
        self.coverage_commands.append(data)
        cmd = data.get('cmd')
        if cmd == 'start':
            self.cov_paused = False
            self.cov_completed = False
            self.cov_robot_state = {r: 'MOVING' for r in ROBOTS}
        elif cmd in ('pause', 'stop'):
            self.cov_paused = True
            self.cov_robot_state = {r: 'IDLE' for r in ROBOTS}
        elif cmd == 'resume':
            self.cov_paused = False
            self.cov_robot_state = {r: 'MOVING' for r in ROBOTS}
        self._publish_coverage_status()

    def _publish_coverage_status(self) -> None:
        payload = {
            'paused': self.cov_paused,
            'grid_ready': True,
            'completed': self.cov_completed,
            'completed_inspects': self.cov_completed_inspects,
            'failed_inspects': self.cov_failed_inspects,
            'overall_ratio': 1.0 if self.cov_completed else 0.4,
            'zones': self.cov_zones,
            'robots': {r: {'state': self.cov_robot_state[r], 'localized': True} for r in ROBOTS},
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.cov_status_pub.publish(msg)

    def _srv_set_mode(self, robot: str, req: SetPerceptionMode.Request, res: SetPerceptionMode.Response):
        self.perception_modes[robot].append(req)
        res.success = True
        res.message = 'ok'
        return res

    def publish_detection(
        self,
        robot: str,
        mission_id: str,
        cand_id: str,
        zone_id: str,
        x: float,
        y: float,
        label: str = 'black bag',
    ) -> None:
        msg = DetectionEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.robot_id = robot
        msg.mission_id = mission_id
        msg.candidate_id = cand_id
        msg.mode = SetPerceptionMode.Request.MODE_ACTIVE_SEARCH
        msg.label = label
        msg.confidence = 0.92
        msg.object_pose = Point(x=x, y=y, z=0.0)
        msg.zone_id = zone_id
        self.det_pubs[robot].publish(msg)

    def publish_person_track(self, robot: str, payload: dict) -> None:
        self.person_track_pubs[robot].publish(String(data=json.dumps(payload)))

    def _on_nav_goal(self, robot: str, _goal_req):
        ev = self.delay_accept_event[robot]
        if ev is not None:
            ev.wait(timeout=3.0)
        return GoalResponse.ACCEPT

    def _execute_nav_pose(self, robot: str, goal_handle):
        pose = goal_handle.request.pose
        self.nav_goals[robot].append(pose)
        self.nav_events.append((robot, 'start', pose.pose.position.x, pose.pose.position.y))
        hold = self.hold_nav_event[robot]
        deadline = time.monotonic() + (5.0 if hold is not None else 0.18)
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.canceled_goals[robot] += 1
                self.nav_events.append((robot, 'canceled', pose.pose.position.x, pose.pose.position.y))
                return NavigateToPose.Result()
            if hold is not None and hold.is_set():
                break
            time.sleep(0.02)
        if self.fail_nav_pose[robot]:
            goal_handle.abort()
            self.nav_events.append((robot, 'aborted', pose.pose.position.x, pose.pose.position.y))
            return NavigateToPose.Result()
        goal_handle.succeed()
        self.nav_events.append((robot, 'done', pose.pose.position.x, pose.pose.position.y))
        return NavigateToPose.Result()


def _wait_until(predicate, timeout_sec: float, desc: str) -> None:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.04)
    raise AssertionError(f'시간 초과: {desc}')


def _call_service(client, req, timeout_sec: float = 5.0):
    _wait_until(client.service_is_ready, timeout_sec, f'서비스 준비({client.srv_name})')
    fut = client.call_async(req)
    _wait_until(fut.done, timeout_sec, f'서비스 응답({client.srv_name})')
    return fut.result()


# 기능: Direct-Nav2 + 2단계 관제 내부 기능(순차 복귀·대기열·정기순찰·DB재확인·미발견·seq가드)을 일괄 검증한다.
def test_direct_nav2_coordinator_integration(tmp_path, monkeypatch):
    db_path = tmp_path / 'patrol.sqlite3'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', TEST_DOMAIN_ID)
    monkeypatch.setenv('TRACE_PATROL_DB', str(db_path))

    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=8)
    coord = TraceCoordinatorNode()
    # 시험 속도를 위해 정기 순찰은 초기엔 꺼 두고(0.0), 추적 재개 확인 시간은 짧게(0.2s) 둔다.
    coord.set_parameters([Parameter('patrol_interval_sec', Parameter.Type.DOUBLE, 0.0)])
    coord.patrol_interval_sec = 0.0
    coord._next_patrol_at = 0.0
    coord.track_resume_confirm_sec = 0.2

    harness = DirectNav2TestHarness(context=rclpy.get_default_context())
    executor.add_node(coord)
    executor.add_node(harness)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    reader = PatrolStore(db_path, read_only=True)

    try:
        # 0) amcl_pose 1회 발행 + 상시 odom Heartbeat -> FC-01 READY
        harness.publish_amcl_once('robot1', -0.71, -0.03, cov=0.04)
        harness.publish_amcl_once('robot2', -0.60, -1.14, cov=0.05)

        _wait_until(
            lambda: coord.state == 'IDLE'
            and any(m.fc_stage == 'FC-01' and '기다립니다' in m.status_message for m in harness.ui_states),
            timeout_sec=8.0,
            desc='amcl_pose + odom Heartbeat 기반 FC-01 READY 달성',
        )

        # -------------------------------------------------------------
        # 시나리오 1: 정상 흐름 + GUIDE(robot2) 우선 -> GUARD(robot1) 순차 도크 복귀
        # -------------------------------------------------------------
        harness.coverage_commands.clear()
        submit_req = SubmitLostItem.Request()
        submit_req.report_id = 'REP-01'
        submit_req.item_type = 'bag'
        submit_req.color = 'black'
        submit_req.selected_zones = ['zone_a', 'zone_b', 'zone_c']
        submit_res = _call_service(harness.submit_cli, submit_req)
        assert submit_res.accepted is True
        mission1 = submit_res.mission_id

        _wait_until(
            lambda: any(c.get('cmd') == 'start' and c.get('reset') is True for c in harness.coverage_commands),
            timeout_sec=5.0,
            desc='coverage start 발행',
        )

        harness.publish_detection('robot1', mission1, 'CAND-01', 'zone_a', -2.1, 2.8)
        _wait_until(
            lambda: coord.state == 'WAITING_USER_CONFIRM'
            and any(c.get('cmd') == 'pause' for c in harness.coverage_commands),
            timeout_sec=5.0,
            desc='후보 발견 pause 및 팝업',
        )
        assert len(reader.find_observations()) == 1

        conf_req = ConfirmCandidate.Request()
        conf_req.mission_id = mission1
        conf_req.candidate_id = 'CAND-01'
        conf_req.accept = True
        assert _call_service(harness.confirm_cli, conf_req).processed is True
        _wait_until(lambda: coord.waiting_departure_confirm, timeout_sec=6.0, desc='GUIDE 픽업 도착')

        # STEP 2: PIN 인증 완료(ConfirmDeparture) -> 이용객 등록 실패(2명) -> 재등록 대기 -> 1명 성공 -> 안내 개시!
        harness.perception_modes['robot2'].clear()
        dep_req = ConfirmDeparture.Request()
        dep_req.mission_id = mission1
        dep_req.confirmed = True
        assert _call_service(harness.dep_cli, dep_req).started is True
        _wait_until(
            lambda: coord.state == 'REGISTERING_USER'
            and any(r.mode == coord.perception_mode_register for r in harness.perception_modes['robot2']),
            timeout_sec=5.0,
            desc='PIN 인증 후 REGISTERING_USER 진입 및 비전 등록 요청',
        )

        # 등록 실패(2명 감지) -> 안내 시작 금지 & 재등록 대기(waiting_departure_confirm=True) 복귀 확인
        harness.publish_person_track('robot2', {
            'mission_id': mission1, 'target_locked': False, 'person_count': 2, 'camera_ok': True,
        })
        _wait_until(
            lambda: coord.state == 'ROLE_SWITCHING' and coord.waiting_departure_confirm,
            timeout_sec=5.0,
            desc='2명 감지 등록 실패 시 재등록 대기 복귀',
        )

        # 재시도 -> 정확히 1명 등록 성공(target_locked=True) -> 비전 추적 모드 전환 + GUIDE_ESCORT 출발!
        escort_hold = threading.Event()
        harness.hold_nav_event['robot2'] = escort_hold
        assert _call_service(harness.dep_cli, dep_req).started is True
        _wait_until(lambda: coord.state == 'REGISTERING_USER', timeout_sec=5.0, desc='재등록 진입')
        harness.publish_person_track('robot2', {
            'mission_id': mission1, 'target_locked': True, 'person_count': 1,
            'detected': True, 'same_person': True, 'distance_m': 1.5, 'camera_ok': True,
        })
        _wait_until(
            lambda: coord.state == 'GUIDING_AND_GUARDING'
            and any(r.mode == coord.perception_mode_track for r in harness.perception_modes['robot2']),
            timeout_sec=5.0,
            desc='1명 등록 성공 -> 추적 모드(TRACK) 및 GUIDE_ESCORT 개시',
        )

        # STEP 3: 안내 중 거리 초과(3.8m > 3.5m) -> GUIDE PAUSE -> 1.5m 복귀(>=0.2s) -> RESUME -> 도착!
        before_cancel = harness.canceled_goals['robot2']
        harness.publish_person_track('robot2', {
            'mission_id': mission1, 'target_locked': True, 'person_count': 1,
            'detected': True, 'same_person': True, 'distance_m': 3.8, 'camera_ok': True,
        })
        _wait_until(
            lambda: coord.mission.escort_paused and harness.canceled_goals['robot2'] > before_cancel,
            timeout_sec=5.0,
            desc='거리 3.5m 초과 시 GUIDE PAUSE 및 navigate_to_pose 취소',
        )

        # 재합류(1.5m) 시 도착할 수 있도록 hold 해제 후 0.25초 간격으로 동일인 재확인 신호 발행
        harness.hold_nav_event['robot2'] = None
        harness.publish_person_track('robot2', {
            'mission_id': mission1, 'target_locked': True, 'person_count': 1,
            'detected': True, 'same_person': True, 'distance_m': 1.5, 'camera_ok': True,
        })
        time.sleep(0.25)
        harness.publish_person_track('robot2', {
            'mission_id': mission1, 'target_locked': True, 'person_count': 1,
            'detected': True, 'same_person': True, 'distance_m': 1.5, 'camera_ok': True,
        })

        # STEP 4: RESUME 후 목적지 도착 -> ARRIVED_HANDOFF(RESULT=1) + 양쪽 비전 MODE_IDLE(추적 종료)
        _wait_until(
            lambda: coord.state == 'ARRIVED_HANDOFF'
            and coord.mission_result == MissionUiState.RESULT_COMPLETED
            and harness.perception_modes['robot2'][-1].mode == SetPerceptionMode.Request.MODE_IDLE,
            timeout_sec=6.0,
            desc='RESUME 후 안내 완료(mission_result=1) 및 비전 추적 종료(MODE_IDLE)',
        )

        # FINISH -> GUIDE(robot2) 먼저 복귀 완료 후 GUARD(robot1) 순차 복귀 검증!
        harness.nav_events.clear()
        fin_req = ControlMission.Request()
        fin_req.mission_id = mission1
        fin_req.command = ControlMission.Request.CMD_FINISH
        fin_req.reason = '수령 완료'
        assert _call_service(harness.ctrl_cli, fin_req).success is True

        _wait_until(lambda: coord.state == 'IDLE', timeout_sec=8.0, desc='순차 도크 복귀 완료 후 IDLE')
        assert reader.find_observations() == []
        # nav_events 순서: robot2 start -> robot2 done -> robot1 start -> robot1 done
        event_seq = [(r, ev) for r, ev, _, _ in harness.nav_events]
        assert event_seq == [('robot2', 'start'), ('robot2', 'done'), ('robot1', 'start'), ('robot1', 'done')]

        # -------------------------------------------------------------
        # 시나리오 2: 미션 대기열(Queue) + 대기 취소 + 복귀 후 다음 대기 미션 자동 실행
        # -------------------------------------------------------------
        m_active = _call_service(harness.submit_cli, submit_req).mission_id
        assert coord.state == 'SEARCHING'

        q_req1 = SubmitLostItem.Request()
        q_req1.report_id = 'REP-Q1'
        q_req1.item_type = 'wallet'
        q_req1.selected_zones = ['zone_b']
        q_res1 = _call_service(harness.submit_cli, q_req1)
        assert q_res1.accepted is True
        assert '대기열 1번' in q_res1.message

        q_req2 = SubmitLostItem.Request()
        q_req2.report_id = 'REP-Q2'
        q_req2.item_type = 'laptop'
        q_req2.selected_zones = ['zone_c']
        q_res2 = _call_service(harness.submit_cli, q_req2)
        assert q_res2.accepted is True
        assert '대기열 2번' in q_res2.message
        assert len(coord.mission_queue) == 2

        # 대기열 1번(q_res1) 취소 -> 활성 미션은 유지되고 대기열에는 q_res2만 남아야 한다.
        cancel_q = ControlMission.Request()
        cancel_q.mission_id = q_res1.mission_id
        cancel_q.command = ControlMission.Request.CMD_ABORT
        cancel_q.reason = '이용객 대기 취소'
        assert _call_service(harness.ctrl_cli, cancel_q).success is True
        assert coord.mission_id == m_active
        assert coord.mission_queue.queued_ids() == [q_res2.mission_id]

        # 활성 미션 중단 -> 종료(도크 복귀) -> 복귀 완료 직후 q_res2가 자동 실행돼야 한다!
        abort_m = ControlMission.Request()
        abort_m.mission_id = m_active
        abort_m.command = ControlMission.Request.CMD_ABORT
        abort_m.reason = '테스트 중단'
        assert _call_service(harness.ctrl_cli, abort_m).success is True
        fin_m = ControlMission.Request()
        fin_m.mission_id = m_active
        fin_m.command = ControlMission.Request.CMD_FINISH
        fin_m.reason = '중단 종료'
        assert _call_service(harness.ctrl_cli, fin_m).success is True

        _wait_until(
            lambda: coord.mission_id == q_res2.mission_id and coord.state == 'SEARCHING',
            timeout_sec=8.0,
            desc='순차 복귀 후 다음 대기 미션(q_res2) 자동 실행',
        )

        # q_res2는 selected_zones=['zone_c']라 1단계=['zone_c'], 2단계 확대=['zone_a','zone_b']가 큐에 들어간다.
        # 1단계 zone_c 완료(ratio=0.95) -> 자동으로 2단계 set_priority(zones=['zone_a','zone_b']) 전환 확인!
        harness.coverage_commands.clear()
        _wait_until(lambda: not harness.cov_paused, timeout_sec=3.0, desc='q_res2 coverage 시작')
        harness.cov_zones = {'zone_c': {'ratio': 0.95}}
        harness._publish_coverage_status()
        _wait_until(
            lambda: coord.fc_stage == 'FC-05'
            and any(
                c.get('cmd') == 'set_priority' and c.get('zones') == ['zone_a', 'zone_b']
                for c in harness.coverage_commands
            ),
            timeout_sec=5.0,
            desc='1단계 완료 시 2단계 확대 탐색 자동 set_priority 전환',
        )

        # 2단계까지 완료(completed=True) -> 최종 미발견(NOT_FOUND) 전환 확인!
        harness.cov_zones = {'zone_a': {'ratio': 1.0}, 'zone_b': {'ratio': 1.0}, 'zone_c': {'ratio': 1.0}}
        time.sleep(0.25)
        harness.cov_completed = True
        harness._publish_coverage_status()
        _wait_until(
            lambda: coord.state == 'NOT_FOUND'
            and coord.mission_result == MissionUiState.RESULT_NOT_FOUND,
            timeout_sec=5.0,
            desc='q_res2 전 구역 완료 미발견(NOT_FOUND)',
        )
        harness.cov_zones = {}
        fin_q2 = ControlMission.Request()
        fin_q2.mission_id = q_res2.mission_id
        fin_q2.command = ControlMission.Request.CMD_FINISH
        fin_q2.reason = '미발견 종료'
        assert _call_service(harness.ctrl_cli, fin_q2).success is True
        _wait_until(lambda: coord.state == 'IDLE', timeout_sec=8.0, desc='q_res2 종료 후 IDLE')

        # -------------------------------------------------------------
        # 시나리오 3: 정기 순찰 + 순찰 발견 DB 저장 + 신규 신고 선점 + DB 우선 현장 재확인(실패->일반탐색)
        # -------------------------------------------------------------
        harness.inspect_points.clear()
        with coord._lock:
            coord.patrol_interval_sec = 0.3
            coord._next_patrol_at = time.monotonic() + 0.1

        _wait_until(lambda: coord.state == 'PATROLLING', timeout_sec=5.0, desc='정기 순찰 자동 진입')

        # 순찰 중 발견 -> 로봇을 멈추지 않고 PATROLLING 유지 + DB 저장
        harness.publish_detection('robot2', '', 'PAT-EV-01', 'zone_b', 1.2, 2.3, label='red umbrella')
        _wait_until(
            lambda: any(o['label'] == 'red umbrella' for o in reader.find_observations()),
            timeout_sec=5.0,
            desc='순찰 중 발견 물품 DB 저장',
        )
        assert coord.state == 'PATROLLING'

        # 순찰 중 'umbrella' 신고 접수 -> 순찰 즉시 선점 + DB 우선 현장 재확인(SPOT_VERIFY, FC-03) 진입!
        umb_req = SubmitLostItem.Request()
        umb_req.report_id = 'REP-UMB-1'
        umb_req.item_type = 'umbrella'
        umb_req.color = 'red'
        umb_req.selected_zones = ['zone_a', 'zone_b']
        umb_res = _call_service(harness.submit_cli, umb_req)
        assert umb_res.accepted is True
        assert '정기 순찰을 중단' in umb_res.message

        _wait_until(
            lambda: coord.state == 'SPOT_VERIFY'
            and coord.fc_stage == 'FC-03'
            and len(harness.inspect_points) >= 1,
            timeout_sec=5.0,
            desc='순찰 선점 및 DB 우선 현장 재확인(SPOT_VERIFY + /coverage/inspect_point)',
        )

        # 현장 재확인 접근 실패(failed_inspects 증가) -> mark_gone 후 일반 탐색(SEARCHING) 자동 전환!
        harness.cov_failed_inspects += 1
        harness._publish_coverage_status()
        _wait_until(
            lambda: coord.state == 'SEARCHING' and coord.fc_stage == 'FC-04',
            timeout_sec=5.0,
            desc='재확인 실패 시 mark_gone 후 일반 탐색 자동 전환',
        )
        assert reader.find_observations(include_gone=False) == []

        # 거절(resume) -> ABORT -> FINISH
        harness.coverage_commands.clear()
        harness.publish_detection('robot1', umb_res.mission_id, 'CAND-U1', 'zone_a', -2.0, 2.5, label='red umbrella')
        _wait_until(lambda: coord.state == 'WAITING_USER_CONFIRM', timeout_sec=5.0, desc='일반 탐색 후보 발견')
        rej_req = ConfirmCandidate.Request()
        rej_req.mission_id = umb_res.mission_id
        rej_req.candidate_id = 'CAND-U1'
        rej_req.accept = False
        assert _call_service(harness.confirm_cli, rej_req).processed is True
        _wait_until(
            lambda: coord.state == 'SEARCHING'
            and any(c.get('cmd') == 'resume' for c in harness.coverage_commands),
            timeout_sec=5.0,
            desc='후보 거절 후 coverage resume',
        )

        # 순찰 타이머를 끄고 마무리한다.
        with coord._lock:
            coord.patrol_interval_sec = 0.0
            coord._next_patrol_at = 0.0

        abort_u = ControlMission.Request()
        abort_u.mission_id = umb_res.mission_id
        abort_u.command = ControlMission.Request.CMD_ABORT
        abort_u.reason = '종료 정리'
        assert _call_service(harness.ctrl_cli, abort_u).success is True
        fin_u = ControlMission.Request()
        fin_u.mission_id = umb_res.mission_id
        fin_u.command = ControlMission.Request.CMD_FINISH
        fin_u.reason = '종료 정리'
        assert _call_service(harness.ctrl_cli, fin_u).success is True
        _wait_until(lambda: coord.state == 'IDLE', timeout_sec=8.0, desc='우산 미션 종료 후 IDLE')

        # -------------------------------------------------------------
        # 시나리오 4: DB 우선 현장 재확인 성공 -> 즉시 후보 확인(WAITING_USER_CONFIRM) 전환
        # -------------------------------------------------------------
        coord.store.record_observation(
            event_id='PAT-EV-02', label='blue pouch', zone_id='zone_c',
            x=0.5, y=-0.4, confidence=0.91, robot_id='robot1',
        )
        pouch_req = SubmitLostItem.Request()
        pouch_req.report_id = 'REP-POUCH'
        pouch_req.item_type = 'pouch'
        pouch_req.color = 'blue'
        pouch_req.selected_zones = ['zone_a']
        pouch_res = _call_service(harness.submit_cli, pouch_req)
        assert pouch_res.accepted is True
        _wait_until(lambda: coord.state == 'SPOT_VERIFY', timeout_sec=5.0, desc='파우치 SPOT_VERIFY 진입')

        harness.publish_detection('robot1', pouch_res.mission_id, 'CAND-P1', 'zone_c', 0.5, -0.4, label='blue pouch')
        _wait_until(
            lambda: coord.state == 'WAITING_USER_CONFIRM' and coord.fc_stage == 'FC-06',
            timeout_sec=5.0,
            desc='현장 재확인 성공 -> 즉시 후보 확인(FC-06) 전환',
        )

        # -------------------------------------------------------------
        # 시나리오 4-2: 안내 주행 연속 실패(STATUS_ABORTED) -> 자동 재시도 후 ABORTED 전환 (항목 7 보완)
        # -------------------------------------------------------------
        coord.nav_fail_max_retries = 1
        harness.fail_nav_pose['robot2'] = True
        acc_p = ConfirmCandidate.Request()
        acc_p.mission_id = pouch_res.mission_id
        acc_p.candidate_id = 'CAND-P1'
        acc_p.accept = True
        assert _call_service(harness.confirm_cli, acc_p).processed is True
        _wait_until(
            lambda: coord.state == 'ABORTED'
            and coord.mission_result == MissionUiState.RESULT_ABORTED
            and '최종 실패' in coord.status_message
            and any(u['mission_id'] == pouch_res.mission_id and u['reason'] == 'ABORTED' for u in reader.find_unresolved()),
            timeout_sec=6.0,
            desc='GUIDE 주행 최종 실패 시 재시도 후 ABORTED 전환 및 DB 미해결 기록',
        )
        harness.fail_nav_pose['robot2'] = False

        # -------------------------------------------------------------
        # 시나리오 5: 공유기 지연 수락 시 세대 번호(seq) 취소 가드 검증
        # -------------------------------------------------------------
        gate = threading.Event()
        harness.delay_accept_event['robot1'] = gate
        before_cancels = harness.canceled_goals['robot1']
        dummy_pose = PoseStamped()
        dummy_pose.header.frame_id = 'map'
        dummy_pose.pose.orientation.w = 1.0

        seq = coord.nav.send_nav_pose('robot1', 'MIS-SEQ', 'GUIDE_PICKUP', dummy_pose)
        assert seq > 0
        coord.nav.cancel_nav_pose('robot1', reason='지연 수락 취소 가드 테스트')
        gate.set()
        harness.delay_accept_event['robot1'] = None

        _wait_until(
            lambda: harness.canceled_goals['robot1'] >= before_cancels + 1,
            timeout_sec=5.0,
            desc='지연 수락된 구 세대 Goal 자동 취소(seq 가드)',
        )
    finally:
        executor.shutdown()
        harness.destroy_node()
        coord.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=3.0)
