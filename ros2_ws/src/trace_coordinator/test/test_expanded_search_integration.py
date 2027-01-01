"""가짜 주행·비전 노드로 확대 탐색 중 발견, 미발견, 주행 실패를 확인한다.

test_fakes_integration.py와 같이 실물 로봇과 분리한 로컬 설정으로 launch를 켠다.
"""

from __future__ import annotations

import pytest  # 시험 프레임워크다.
from rcl_interfaces.srv import SetParameters  # 가짜 노드의 기존 파라미터를 설정한다.
from rclpy.parameter import Parameter  # 파라미터 메시지를 만든다.
from test_fakes_integration import launch_central  # 공통 launch와 정리를 사용한다.
from trace_interfaces.msg import MissionUiState  # 관제 상태 메시지다.
from trace_interfaces.srv import ConfirmCandidate, ControlMission, SubmitLostItem  # UI 서비스다.


# 기능: 격리한 launch와 검증 클라이언트를 켜고 시험 뒤에 정리한다.
# 출력: (검증 클라이언트, 읽기 전용 저장소).
@pytest.fixture
def central(tmp_path):
    with launch_central(tmp_path, 'not_found') as (probe, reader):
        probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message,
            timeout_sec=20.0, desc='관제 READY',
        )
        yield probe, reader


# 기능: 실행 중인 가짜 노드의 파라미터를 바꾼다.
def set_fake(probe, node_name, **values):
    client = probe.node.create_client(SetParameters, f'{node_name}/set_parameters')
    parameters = [Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]
    response = probe.call(client, SetParameters.Request(parameters=parameters))
    assert all(result.successful for result in response.results), response.results


# 기능: 구역 A만 지정해 신고하고 남은 B·C로 확대할 때까지 기다린다.
# 출력: 미션 ID.
def submit_and_expand(probe):
    request = SubmitLostItem.Request()
    request.report_id = 'REP-EXPAND'
    request.item_type = '가방'
    request.selected_zones = ['zone_a']
    response = probe.call(probe.submit_cli, request)
    assert response.accepted, response.message
    probe.wait_state(
        lambda m: m.mission_id == response.mission_id and m.fc_stage == 'FC-05',
        timeout_sec=15.0, desc='확대 탐색 시작',
    )
    return response.mission_id


# 기능: 종료를 요청하고 대기로 돌아오는지 확인한다.
def finish(probe, mission_id):
    request = ControlMission.Request()
    request.mission_id = mission_id
    request.command = ControlMission.Request.CMD_FINISH
    assert probe.call(probe.ctrl_cli, request).success
    probe.wait_state(
        lambda m: m.mission_id == '' and m.fc_stage == 'FC-01',
        timeout_sec=20.0, desc='FINISH 후 IDLE',
    )


# 기능: 확대 탐색 중 구역 C의 물품을 로봇 2가 발견하면 후보 확인과 역할 전환이 이어진다.
def test_found_during_expansion(central):
    probe, _reader = central
    set_fake(
        probe, '/robot2/fake_perception_node',
        has_item=True, item_zone='zone_c', detect_after_sec=1.0,
    )
    mission_id = submit_and_expand(probe)
    state = probe.wait_state(
        lambda m: m.mission_id == mission_id and m.has_pending_candidate,
        timeout_sec=10.0, desc='확대 탐색 중 후보',
    )
    assert state.pending_candidate.robot_id == 'robot2'
    assert state.pending_candidate.zone_id == 'zone_c'
    request = ConfirmCandidate.Request()
    request.mission_id = mission_id
    request.candidate_id = state.pending_candidate.candidate_id
    request.accept = True
    assert probe.call(probe.confirm_cli, request).processed
    probe.wait_state(
        lambda m: m.mission_id == mission_id and m.waiting_departure_confirm
        and m.robot2_role == MissionUiState.ROLE_GUARD,
        timeout_sec=20.0, desc='픽업 도착',
    )


# 기능: 남은 구역까지 모두 확인하면 미발견으로 한 번 저장한다.
def test_not_found_after_expansion(central):
    probe, reader = central
    mission_id = submit_and_expand(probe)
    probe.wait_state(
        lambda m: m.mission_id == mission_id
        and m.mission_result == MissionUiState.RESULT_NOT_FOUND,
        timeout_sec=20.0, desc='확대 탐색 뒤 미발견',
    )
    row, = reader.find_unresolved()
    assert row['reason'] == 'NOT_FOUND'
    finish(probe, mission_id)


# 기능: 확대 탐색 중 주행이 실패하면 미발견으로 저장하지 않고 미확인 구역을 알린다.
def test_drive_failure_during_expansion(central):
    probe, reader = central
    # 로봇 2는 지정 구역이 없으므로 확대 탐색의 첫 지점에서 처음 실패한다.
    set_fake(probe, '/robot2/fake_navigation_node', fail_at=0)
    mission_id = submit_and_expand(probe)
    state = probe.wait_state(
        lambda m: m.mission_id == mission_id
        and m.mission_result == MissionUiState.RESULT_ABORTED,
        timeout_sec=15.0, desc='확대 탐색 중 주행 실패',
    )
    assert 'zone_c' in state.status_message
    assert reader.find_unresolved() == []
    finish(probe, mission_id)
