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

from contextlib import contextmanager
import fcntl  # 동일 사용자 시험 간 도메인을 하나씩 빌린다.
from pathlib import Path
import sys

import os  # 격리된 ROS 환경변수를 구성한다.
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

# 야간 기본 번호 187과 기존 장애 측정 80~94를 피하는 LOCALHOST 시험용 범위다.
TEST_DOMAINS = range(95, 102)
DISCOVERY_OVERRIDES = (
    'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_SUPER_CLIENT', 'ROS_LOCALHOST_ONLY',
    'CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
)


# 기능: 관제의 /mission/ui_state를 구독하고 /ui/* 서비스 4종을 호출하는 검증 클라이언트다.
class CoordinatorProbe:
    """통합 시험용 ROS 2 UI 검증 클라이언트."""

    # 기능: 독립 컨텍스트에서 구독자와 서비스 클라이언트 4종을 준비한다.
    def __init__(self, domain: int) -> None:
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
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


# 비어 있는 시험 도메인을 고른다. 기존 DDS 참가자가 있으면 신호를 보내지 않고 건너뛴다.
@contextmanager
def isolated_domain(monkeypatch):
    directory = Path(f'/tmp/trace-coordinator-domains-{os.getuid()}')
    directory.mkdir(mode=0o700, exist_ok=True)
    for key in DISCOVERY_OVERRIDES:
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for domain in TEST_DOMAINS:
        with (directory / str(domain)).open('a') as lease:
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
            probe = CoordinatorProbe(domain)
            try:
                deadline = time.monotonic() + 3.0  # 이전 사전 검사의 DDS 발견 대기와 같게 둔다.
                while time.monotonic() < deadline:
                    probe.executor.spin_once(timeout_sec=0.1)
                    peers = set(probe.node.get_node_names_and_namespaces())
                    if peers - {(probe.node.get_name(), probe.node.get_namespace())}:
                        break
                else:
                    yield probe, lease.fileno()
                    return
            finally:
                probe.close()
    pytest.fail(f'빈 LOCALHOST 시험 도메인 없음: {list(TEST_DOMAINS)}')


# 공통 fixture 진입점이다. 시험마다 DB, ROS 로그, 검증 컨텍스트와 프로세스가 분리된다.
# 준비가 실패하거나 pytest가 강제 종료되어도 전용 보호 프로세스가 자식 launch를 정리한다.
@contextmanager
# 입력: 기존 시나리오와 선택적 ROS 파라미터 파일. 생략하면 기존 launch 기본 파일을 쓴다.
def launch_central(tmp_path, scenario, *, params_file=None):
    with pytest.MonkeyPatch.context() as patch:
        db_path = tmp_path / 'patrol.sqlite3'
        patch.setenv('TRACE_PATROL_DB', str(db_path))
        patch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros-logs'))
        with isolated_domain(patch) as (probe, lease_fd), (tmp_path / 'launch.log').open(
            'w', encoding='utf-8',
        ) as log:
            guard = Path(__file__).with_name('launch_guard.py')
            command = [
                sys.executable, str(guard), 'ros2', 'launch', 'trace_bringup', 'central_system.launch.py',
                'use_coordinator:=true', 'use_fake_navigation:=true', 'use_fake_perception:=true',
                f'scenario:={scenario}',
            ]
            if params_file is not None:
                command.append(f'params_file:={params_file}')  # 새 통합 시험에만 설정을 주입한다.
            proc = subprocess.Popen(
                command, stdin=subprocess.PIPE, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(lease_fd,),
            )
            try:
                yield probe, PatrolStore(db_path, read_only=True)
            finally:
                proc.stdin.close()  # EOF 뒤 보호 프로세스 자신까지 회수한다.
                code = proc.wait(timeout=20)
                assert code == 0, f'ROS launch 또는 자식 정리 실패({code}): {log.name}'


# 실제 launch를 격리해 기존 정상·거절·중단 흐름과 DB 기록을 그대로 검증한다.
def test_central_system_launch_with_fakes(tmp_path):
    with launch_central(tmp_path, 'robot1_finds') as (probe, reader):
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
