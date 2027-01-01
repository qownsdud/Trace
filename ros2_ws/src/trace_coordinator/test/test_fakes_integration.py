"""central_system.launch.py + trace_fakes와 trace_coordinator의 통합 검증 시험이다.

실물 로봇과 분리된 로컬 격리 환경(LOCALHOST + 별도 ROS_DOMAIN_ID)에서
실제 launch 명령으로 관제 노드와 가짜 주행·비전 노드를 함께 띄워 아래 흐름을 검증한다.
1) 정상 흐름: 신고 -> 후보 발견(record_observation) -> 수락(GUARD/GUIDE) -> 픽업 -> 출발 확인
   -> 안내 완료(mission_result=1) -> FINISH(remove_observation) -> 대기
2) 거절·중단 흐름: 후보 거절(CMD_RESUME + 60cm 제외) -> ABORT(두 로봇 정지 + add_unresolved)
   -> FINISH -> 대기
3) 안내 완료 후 "물건이 없어요": mission_result=1 상태에서 ABORT -> FINISH -> 대기(관측 유지 + 미해결 기록)
"""

from __future__ import annotations

import os  # 격리된 ROS 환경변수를 구성한다.
import signal  # 시험 종료 시 launch 프로세스 그룹을 깔끔하게 종료한다.
import subprocess  # 실제 ros2 launch 명령을 자식 프로세스로 실행한다.
import time  # 상태 전이 대기 제한 시간을 잰다.

import pytest  # 시험 프레임워크다.
import rclpy  # ROS 2 검증 클라이언트 노드를 만든다.
from rclpy.context import Context  # 시험마다 독립 ROS 컨텍스트를 쓴다.
from rclpy.executors import SingleThreadedExecutor  # 검증 클라이언트 콜백을 돌린다.
from rclpy.node import Node  # 토픽 구독과 서비스 호출을 담당한다.
from rclpy.parameter import Parameter  # 시험에서만 가짜 노드의 이동 시간을 설정한다.
from rclpy.qos import (  # /mission/ui_state 구독 QoS를 계약과 맞춘다.
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rcl_interfaces.srv import SetParameters  # 가짜 노드의 기존 파라미터를 설정한다.
from trace_interfaces.msg import MissionUiState  # 관제가 발행하는 상태 메시지다.
from trace_interfaces.srv import (  # 관제가 제공하는 UI 서비스 4종이다.
    ConfirmCandidate,
    ConfirmDeparture,
    ControlMission,
    SubmitLostItem,
)
from trace_storage import PatrolStore  # 관제가 기록한 SQLite DB를 읽기 전용으로 검증한다.

# 실제 로봇과 분리된 시험 전용 도메인 번호다.
TEST_DOMAIN_ID = '187'


# 기능: 관제의 /mission/ui_state를 구독하고 /ui/* 서비스 4종을 호출하는 검증 클라이언트다.
class CoordinatorProbe:
    """통합 시험용 ROS 2 UI 검증 클라이언트."""

    # 기능: 독립 컨텍스트에서 구독자와 서비스 클라이언트 4종을 준비한다.
    def __init__(self) -> None:
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = Node('trace_coordinator_integration_probe', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.states: list[MissionUiState] = []

        ui_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.node.create_subscription(MissionUiState, '/mission/ui_state', self._on_state, ui_qos)
        self.submit_cli = self.node.create_client(SubmitLostItem, '/ui/submit_request')
        self.confirm_cli = self.node.create_client(ConfirmCandidate, '/ui/confirm_candidate')
        self.dep_cli = self.node.create_client(ConfirmDeparture, '/ui/confirm_departure')
        self.ctrl_cli = self.node.create_client(ControlMission, '/ui/control_mission')

    # 기능: 수신한 MissionUiState 메시지를 순서대로 기록한다.
    def _on_state(self, msg: MissionUiState) -> None:
        self.states.append(msg)

    # 기능: 조건을 만족하는 MissionUiState가 올 때까지 스핀하며 기다린다.
    def wait_state(self, predicate, timeout_sec: float, desc: str) -> MissionUiState:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
            for msg in reversed(self.states):
                if predicate(msg):
                    return msg
        last = self.states[-1] if self.states else None
        raise AssertionError(f'시간 초과({desc}). 마지막 상태: {last}')

    # 기능: 지정한 ROS 서비스를 동기적으로 호출하고 응답을 돌려준다.
    def call(self, client, req, timeout_sec: float = 10.0):
        deadline = time.monotonic() + timeout_sec
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                raise AssertionError(f'서비스 준비 시간 초과: {client.srv_name}')
            self.executor.spin_once(timeout_sec=0.1)
        fut = client.call_async(req)
        while not fut.done():
            if time.monotonic() >= deadline:
                raise AssertionError(f'서비스 응답 시간 초과: {client.srv_name}')
            self.executor.spin_once(timeout_sec=0.1)
        return fut.result()

    # 기능: 노드와 컨텍스트를 정리한다.
    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()


# 기능: 시험 도메인에 이전 실행의 관제가 남아 있으면 launch를 켜기 전에 실패한다.
# 입력: 발견을 기다릴 시간(초). 출력: 없음. 남은 관제가 있으면 AssertionError를 낸다.
# 주의: 남은 관제의 상태를 새 관제의 상태로 잘못 읽지 않게 한다. 프로세스를 대신 종료하지는 않는다.
def assert_no_leftover_coordinator(wait_sec: float = 3.0) -> None:
    keys = ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID')
    old_env = {key: os.environ.get(key) for key in keys}  # 검사 뒤에 되돌릴 값이다.
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = TEST_DOMAIN_ID
    probe = None
    try:
        probe = CoordinatorProbe()
        deadline = time.monotonic() + wait_sec
        while time.monotonic() < deadline:
            probe.executor.spin_once(timeout_sec=0.1)
            if probe.node.count_publishers('/mission/ui_state'):
                raise AssertionError(
                    f'ROS_DOMAIN_ID={TEST_DOMAIN_ID}에 이전 관제가 남아 있습니다. '
                    "pgrep -af 'central_system|coordinator_node|fake_'로 확인해 종료한 뒤 다시 실행하세요."
                )
    finally:
        if probe is not None:
            probe.close()
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


# 기능: central_system.launch.py를 격리 환경으로 띄워 3대 흐름과 PatrolStore DB를 검증한다.
def test_central_system_launch_with_fakes(tmp_path):
    db_path = tmp_path / 'patrol.sqlite3'
    env = os.environ.copy()
    # trace_fakes README의 안전 격리 설정을 적용한다.
    for key in (
        'ROS_DISCOVERY_SERVER',
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        'FASTDDS_DEFAULT_PROFILES_FILE',
    ):
        env.pop(key, None)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['ROS_DOMAIN_ID'] = TEST_DOMAIN_ID
    env['TRACE_PATROL_DB'] = str(db_path)

    # 요청서에 적힌 실제 launch 명령으로 관제 + 가짜 주행 + 가짜 비전을 띄운다.
    cmd = [
        'ros2',
        'launch',
        'trace_bringup',
        'central_system.launch.py',
        'use_coordinator:=true',
        'use_fake_navigation:=true',
        'use_fake_perception:=true',
        'scenario:=robot1_finds',
    ]
    assert_no_leftover_coordinator()
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )

    # 이 프로세스 안의 검증 클라이언트도 동일한 격리 환경변수를 쓰도록 맞춘다.
    old_env = {k: os.environ.get(k) for k in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID')}
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = TEST_DOMAIN_ID
    probe = CoordinatorProbe()
    reader = PatrolStore(db_path, read_only=True)

    try:
        # 0) 가짜 노드 6초 중복 검사 이후 관제가 READY -> IDLE로 전환될 때까지 기다린다.
        ready = probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message and m.robot1_pose.header.frame_id == 'map',
            timeout_sec=20.0,
            desc='관제 READY(IDLE) 진입',
        )
        assert ready.mission_result == MissionUiState.RESULT_NONE

        # 구역 A의 두 지점은 기본 2초씩이면 5초 후보가 오기 전에 끝난다.
        # 후보를 수락하거나 거절하는 시험에서는 로봇 1의 경로를 8초로 늘린다.
        nav_params = probe.node.create_client(SetParameters, '/robot1/fake_navigation_node/set_parameters')
        travel = Parameter('travel_sec', value=4.0).to_parameter_msg()
        response = probe.call(nav_params, SetParameters.Request(parameters=[travel]))
        assert response.results[0].successful, response.results[0].reason

        # -------------------------------------------------------------
        # 시나리오 1: 신고 -> 후보 발견 -> 수락 -> 픽업 -> 출발 -> 안내 완료(result=1) -> FINISH
        # -------------------------------------------------------------
        probe.states.clear()
        submit_req = SubmitLostItem.Request()
        submit_req.report_id = 'REP-INT-01'
        submit_req.item_type = '가방'
        submit_req.color = '검정'
        submit_req.features = '지퍼'
        submit_req.selected_zones = ['zone_a', 'zone_b', 'zone_c']
        submit_res = probe.call(probe.submit_cli, submit_req)
        assert submit_res.accepted is True
        mission1 = submit_res.mission_id

        # 두 로봇이 탐색 역할을 맡아 움직이는지 확인한다.
        probe.wait_state(
            lambda m: m.mission_id == mission1
            and m.robot1_role == MissionUiState.ROLE_SEARCH
            and m.robot2_role == MissionUiState.ROLE_SEARCH,
            timeout_sec=5.0,
            desc='탐색 시작(R1/R2 ROLE_SEARCH)',
        )

        # 가짜 비전(robot1, 5초 뒤)이 후보를 보내면 FC-06 팝업이 뜨고 DB에 기록돼야 한다.
        cand_state = probe.wait_state(
            lambda m: m.mission_id == mission1 and m.has_pending_candidate,
            timeout_sec=12.0,
            desc='robot1 후보 발견(FC-06)',
        )
        assert cand_state.pending_candidate.robot_id == 'robot1'
        assert cand_state.pending_candidate.zone_id == 'zone_a'
        obs_after_detect = reader.find_observations()
        assert len(obs_after_detect) == 1
        assert obs_after_detect[0]['zone_id'] == 'zone_a'

        # 후보 수락 -> robot1=GUARD(3), robot2=GUIDE(4) 역할 전환 후 픽업 도착 대기.
        probe.states.clear()
        conf_req = ConfirmCandidate.Request()
        conf_req.mission_id = mission1
        conf_req.candidate_id = cand_state.pending_candidate.candidate_id
        conf_req.accept = True
        conf_res = probe.call(probe.confirm_cli, conf_req)
        assert conf_res.processed is True

        dep_state = probe.wait_state(
            lambda m: m.mission_id == mission1
            and m.waiting_departure_confirm
            and m.robot1_role == MissionUiState.ROLE_GUARD
            and m.robot2_role == MissionUiState.ROLE_GUIDE,
            timeout_sec=10.0,
            desc='GUIDE 픽업 도착 및 출발 확인 대기',
        )
        assert dep_state.fc_stage == 'FC-07'

        # 출발 확인 -> 안전 도착 지점 안내 완료 -> mission_result=1 발행 확인.
        probe.states.clear()
        dep_req = ConfirmDeparture.Request()
        dep_req.mission_id = mission1
        dep_req.confirmed = True
        dep_res = probe.call(probe.dep_cli, dep_req)
        assert dep_res.started is True

        done_state = probe.wait_state(
            lambda m: m.mission_id == mission1 and m.mission_result == MissionUiState.RESULT_COMPLETED,
            timeout_sec=10.0,
            desc='안내 완료(mission_result=1)',
        )
        assert done_state.robot1_role == MissionUiState.ROLE_IDLE
        assert done_state.robot2_role == MissionUiState.ROLE_IDLE

        # FINISH -> DB 관측 삭제(remove_observation) 및 IDLE 복귀 확인.
        probe.states.clear()
        fin_req = ControlMission.Request()
        fin_req.mission_id = mission1
        fin_req.command = ControlMission.Request.CMD_FINISH
        fin_req.reason = '정상 인계 완료'
        fin_res = probe.call(probe.ctrl_cli, fin_req)
        assert fin_res.success is True

        probe.wait_state(
            lambda m: m.mission_id == '' and m.fc_stage == 'FC-01' and m.mission_result == MissionUiState.RESULT_NONE,
            timeout_sec=5.0,
            desc='FINISH 후 IDLE 복귀',
        )
        assert reader.find_observations() == []

        # -------------------------------------------------------------
        # 시나리오 2: 후보 거절(RESUME) -> ABORT(두 로봇 정지 + add_unresolved) -> FINISH
        # -------------------------------------------------------------
        probe.states.clear()
        submit_req2 = SubmitLostItem.Request()
        submit_req2.report_id = 'REP-INT-02'
        submit_req2.item_type = '지갑'
        submit_req2.color = '갈색'
        submit_req2.selected_zones = ['zone_a', 'zone_b']
        submit_res2 = probe.call(probe.submit_cli, submit_req2)
        assert submit_res2.accepted is True
        mission2 = submit_res2.mission_id

        cand_state2 = probe.wait_state(
            lambda m: m.mission_id == mission2 and m.has_pending_candidate,
            timeout_sec=12.0,
            desc='2차 미션 후보 발견',
        )
        assert len(reader.find_observations()) == 1

        # 거절 -> 탐색 재개(has_pending_candidate=False, FC-04) 확인.
        probe.states.clear()
        rej_req = ConfirmCandidate.Request()
        rej_req.mission_id = mission2
        rej_req.candidate_id = cand_state2.pending_candidate.candidate_id
        rej_req.accept = False
        rej_res = probe.call(probe.confirm_cli, rej_req)
        assert rej_res.processed is True

        probe.wait_state(
            lambda m: m.mission_id == mission2 and not m.has_pending_candidate and m.fc_stage == 'FC-04',
            timeout_sec=5.0,
            desc='거절 후 탐색 재개',
        )

        # ABORT -> mission_result=3 발행 및 unresolved_requests 저장 확인.
        probe.states.clear()
        abort_req = ControlMission.Request()
        abort_req.mission_id = mission2
        abort_req.command = ControlMission.Request.CMD_ABORT
        abort_req.reason = '관리자 중단'
        abort_res = probe.call(probe.ctrl_cli, abort_req)
        assert abort_res.success is True

        probe.wait_state(
            lambda m: m.mission_id == mission2 and m.mission_result == MissionUiState.RESULT_ABORTED,
            timeout_sec=5.0,
            desc='ABORT 후 mission_result=3 발행',
        )
        unresolved = reader.find_unresolved()
        assert len(unresolved) == 1
        assert unresolved[0]['mission_id'] == mission2
        assert unresolved[0]['reason'] == 'ABORTED'

        # 이어서 FINISH(UI의 ABORT -> FINISH 패턴) 수락 및 IDLE 복귀 확인.
        probe.states.clear()
        fin_req2 = ControlMission.Request()
        fin_req2.mission_id = mission2
        fin_req2.command = ControlMission.Request.CMD_FINISH
        fin_req2.reason = '중단 후 종료'
        fin_res2 = probe.call(probe.ctrl_cli, fin_req2)
        assert fin_res2.success is True

        probe.wait_state(
            lambda m: m.mission_id == '' and m.fc_stage == 'FC-01',
            timeout_sec=5.0,
            desc='ABORT -> FINISH 후 IDLE 복귀',
        )
        # 중단된 미션이므로 거절된 관측 기록은 지워지지 않고 DB에 유지돼야 한다.
        assert len(reader.find_observations()) == 1

        # -------------------------------------------------------------
        # 시나리오 3: 안내 도착(mission_result=1) 후 UI "물건이 없어요"(ABORT -> FINISH)
        # -------------------------------------------------------------
        probe.states.clear()
        submit_req3 = SubmitLostItem.Request()
        submit_req3.report_id = 'REP-INT-03'
        submit_req3.item_type = '노트북'
        submit_req3.selected_zones = ['zone_a', 'zone_b']
        submit_res3 = probe.call(probe.submit_cli, submit_req3)
        assert submit_res3.accepted is True
        mission3 = submit_res3.mission_id

        cand_state3 = probe.wait_state(
            lambda m: m.mission_id == mission3 and m.has_pending_candidate,
            timeout_sec=12.0,
            desc='3차 미션 후보 발견',
        )
        probe.states.clear()
        conf_req3 = ConfirmCandidate.Request()
        conf_req3.mission_id = mission3
        conf_req3.candidate_id = cand_state3.pending_candidate.candidate_id
        conf_req3.accept = True
        assert probe.call(probe.confirm_cli, conf_req3).processed is True

        probe.wait_state(
            lambda m: m.mission_id == mission3 and m.waiting_departure_confirm,
            timeout_sec=10.0,
            desc='3차 미션 픽업 도착',
        )
        probe.states.clear()
        dep_req3 = ConfirmDeparture.Request()
        dep_req3.mission_id = mission3
        dep_req3.confirmed = True
        assert probe.call(probe.dep_cli, dep_req3).started is True

        probe.wait_state(
            lambda m: m.mission_id == mission3 and m.mission_result == MissionUiState.RESULT_COMPLETED,
            timeout_sec=10.0,
            desc='3차 미션 안내 완료(mission_result=1)',
        )
        # 도착했는데 물건이 없어 UI가 ABORT -> FINISH를 연속으로 보낸다.
        probe.states.clear()
        ab3 = ControlMission.Request()
        ab3.mission_id = mission3
        ab3.command = ControlMission.Request.CMD_ABORT
        ab3.reason = '도착 현장에 물건이 없음'
        assert probe.call(probe.ctrl_cli, ab3).success is True
        probe.wait_state(
            lambda m: m.mission_id == mission3 and m.mission_result == MissionUiState.RESULT_ABORTED,
            timeout_sec=5.0,
            desc='안내 완료 후 ABORT(mission_result=3)',
        )

        fin3 = ControlMission.Request()
        fin3.mission_id = mission3
        fin3.command = ControlMission.Request.CMD_FINISH
        fin3.reason = '물건 없음 종료'
        assert probe.call(probe.ctrl_cli, fin3).success is True
        probe.wait_state(
            lambda m: m.mission_id == '' and m.fc_stage == 'FC-01',
            timeout_sec=5.0,
            desc='3차 미션 ABORT -> FINISH 후 IDLE 복귀',
        )
        # 미해결 요청 2건(mission2, mission3)이 남아 있고 관측 기록은 삭제되지 않았어야 한다.
        assert {row['mission_id'] for row in reader.find_unresolved()} == {mission2, mission3}
        assert len(reader.find_observations()) == 1
    finally:
        probe.close()
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
        # launch 프로세스 그룹 전체를 정리한다.
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
