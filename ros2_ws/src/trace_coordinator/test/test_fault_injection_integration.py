"""가짜 노드에 장애를 주입해 정지와 CMD_RESUME 복구를 확인하는 ROS 통합 시험이다.

`test_fakes_integration.py`와 같은 격리 환경(LOCALHOST + 별도 ROS_DOMAIN_ID)에서
관제와 가짜 주행·비전 노드를 함께 띄운다. 실제 로봇의 정지를 검증하는 시험은 아니다.
"""

import os  # 격리된 ROS 환경변수를 구성한다.
import signal  # 시험 종료 시 launch 프로세스 그룹을 종료한다.
import subprocess  # 실제 ros2 launch 명령을 실행한다.
import time  # 재개가 허용될 때까지 기다리는 시간을 잰다.

from rcl_interfaces.srv import SetParameters  # 가짜 노드의 장애 주입 값을 바꾼다.
from rclpy.parameter import Parameter  # 바꿀 파라미터를 만든다.
from trace_interfaces.msg import MissionUiState  # 관제가 발행하는 상태 메시지다.
from trace_interfaces.srv import ControlMission, SubmitLostItem  # 신고와 미션 제어 서비스다.

from test_fakes_integration import (  # 검증 클라이언트와 사전 검사를 재사용한다.
    assert_no_leftover_coordinator, CoordinatorProbe, TEST_DOMAIN_ID,
)


# 기능: 가짜 노드의 파라미터를 바꾼다.
# 입력: 검증 클라이언트, 노드 이름, 바꿀 값. 출력: 없음(실패하면 시험 실패).
def set_params(probe: CoordinatorProbe, node_name: str, **values) -> None:
    client = probe.node.create_client(SetParameters, f'{node_name}/set_parameters')
    request = SetParameters.Request(
        parameters=[Parameter(name, value=value).to_parameter_msg() for name, value in values.items()],
    )
    assert all(result.successful for result in probe.call(client, request).results)


# 기능: 미션 제어 명령을 보낸다.
# 입력: 검증 클라이언트, 미션 ID, 명령. 출력: 서비스 응답.
def control(probe: CoordinatorProbe, mission_id: str, command: int):
    request = ControlMission.Request(mission_id=mission_id, command=command, reason='장애 주입 시험')
    return probe.call(probe.ctrl_cli, request)


# 기능: 신호 안정화와 정지 확인이 끝나 재개가 받아들여질 때까지 다시 요청한다.
# 입력: 검증 클라이언트, 미션 ID, 제한 시간(초). 출력: 없음.
def resume_until_accepted(probe: CoordinatorProbe, mission_id: str, timeout_sec: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_sec
    while True:
        probe.states.clear()
        response = control(probe, mission_id, ControlMission.Request.CMD_RESUME)
        if response.success:
            break
        assert time.monotonic() < deadline, response.message
        probe.executor.spin_once(timeout_sec=0.5)
    probe.wait_state(
        lambda m: m.mission_id == mission_id and m.fc_stage == 'FC-04', 5.0, '재개 후 탐색',
    )


# 기능: 종료를 요청하고 미션이 비워질 때까지 기다린다.
# 입력: 검증 클라이언트, 미션 ID, 제한 시간(초). 출력: 없음.
# 주의: 재개 직후에는 다시 보낸 Goal의 수락이 정지 확인과 겹칠 수 있다. 이때 관제는 종료를
#       보류하므로 그 사유일 때만 CMD_FINISH를 다시 보낸다. 다른 정지 실패는 시험 실패다.
def finish_until_idle(probe: CoordinatorProbe, mission_id: str, timeout_sec: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_sec
    assert control(probe, mission_id, ControlMission.Request.CMD_FINISH).success
    while True:
        state = probe.wait_state(
            lambda m: m.mission_id == '' or '정지 확인 실패' in m.status_message, 10.0, '종료',
        )
        if state.mission_id == '':
            return
        assert '이전 경로의 수락 응답' in state.status_message, state.status_message
        assert time.monotonic() < deadline, state.status_message
        probe.states.clear()
        control(probe, mission_id, ControlMission.Request.CMD_FINISH)  # 이미 끝났으면 거절된다.
        probe.executor.spin_once(timeout_sec=0.5)


# 기능: 위치 끊김, 카메라 오류, 정지 실패를 차례로 주입하고 복구한다.
def test_fault_injection_and_resume(tmp_path):
    env = os.environ.copy()
    for key in (
        'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
    ):
        env.pop(key, None)
    env.update(
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        ROS_DOMAIN_ID=TEST_DOMAIN_ID,
        TRACE_PATROL_DB=str(tmp_path / 'patrol.sqlite3'),
    )
    assert_no_leftover_coordinator()
    old_env = {k: os.environ.get(k) for k in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID')}
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID=TEST_DOMAIN_ID)
    log_path = tmp_path / 'launch.log'
    with open(log_path, 'w', encoding='utf-8') as log:
        proc = subprocess.Popen(
            [
                'ros2', 'launch', 'trace_bringup', 'central_system.launch.py',
                'use_coordinator:=true', 'use_fake_navigation:=true', 'use_fake_perception:=true',
                'scenario:=not_found',
            ],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
    probe = CoordinatorProbe()
    try:
        probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message, 20.0, '관제 READY',
        )
        for robot in ('robot1', 'robot2'):  # 시험 중에 탐색이 끝나지 않게 한다.
            set_params(probe, f'/{robot}/fake_navigation_node', travel_sec=60.0)
        submitted = probe.call(
            probe.submit_cli,
            SubmitLostItem.Request(item_type='가방', selected_zones=['zone_a', 'zone_b']),
        )
        assert submitted.accepted, submitted.message
        mission = submitted.mission_id
        probe.wait_state(
            lambda m: m.mission_id == mission and m.robot1_role == MissionUiState.ROLE_SEARCH,
            5.0, '탐색 시작',
        )

        # 위치 신호 끊김과 카메라 오류: 정지 확인 후 신호를 되살려 재개한다.
        for node_name, broken, restored in (
            ('/robot2/fake_navigation_node', {'publish_pose': False}, {'publish_pose': True}),
            (
                '/robot1/fake_perception_node',
                {'error_code': 'ERR_CAMERA_LOST'}, {'error_code': ''},
            ),
        ):
            probe.states.clear()
            set_params(probe, node_name, **broken)
            probe.wait_state(
                lambda m: m.mission_id == mission and m.fc_stage == 'FC-09'
                and '정지를 확인했습니다' in m.status_message,
                10.0, f'장애 정지({broken})',
            )
            assert not control(probe, mission, ControlMission.Request.CMD_RESUME).success
            set_params(probe, node_name, **restored)
            resume_until_accepted(probe, mission)

        # 정지 확인 실패: 재개를 거절하고, 정지가 확인된 뒤에만 재개한다.
        set_params(probe, '/robot1/fake_navigation_node', reject_stop=True)
        probe.states.clear()
        set_params(probe, '/robot1/fake_navigation_node', is_localized=False)
        probe.wait_state(
            lambda m: m.mission_id == mission and '정지 확인 실패' in m.status_message,
            10.0, '정지 확인 실패',
        )
        set_params(probe, '/robot1/fake_navigation_node', is_localized=True)
        assert not control(probe, mission, ControlMission.Request.CMD_RESUME).success
        set_params(probe, '/robot1/fake_navigation_node', reject_stop=False)
        resume_until_accepted(probe, mission)

        probe.states.clear()
        assert control(probe, mission, ControlMission.Request.CMD_ABORT).success
        finish_until_idle(probe, mission)

        records = log_path.read_text(encoding='utf-8')
        for event in ('DETECTED', 'STOPPED', 'STOP_FAILED', 'STABLE', 'RESUMED'):
            assert f'event={event} ' in records, event
    finally:
        probe.close()
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
