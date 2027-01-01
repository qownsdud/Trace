"""LOCALHOST 전용 가짜 주행·비전으로 FC-02 순찰과 신고 인계를 확인한다."""

import json  # 시험 전용 ROS 파라미터 파일을 YAML 호환 형식으로 만든다.

import pytest  # 정상 정지와 정지 실패를 각각 실행한다.
from test_fakes_integration import launch_central  # 도메인·프로세스·DB 격리를 그대로 쓴다.
from trace_interfaces.msg import MissionUiState  # 순찰 역할과 신고 결과를 조회한다.
from trace_interfaces.srv import SubmitLostItem  # 실제 UI 접수 서비스다.


# 기능: 순찰 주기와 합성 물품을 설정한다. 입력: 실패 주입용 로봇 1 주행 옵션.
# 출력: 격리 launch에 넘길 설정 파일 경로.
def patrol_params(tmp_path, **navigation_options):
    path = tmp_path / 'params.yaml'
    path.write_text(json.dumps({
        '/trace_coordinator_node': {'ros__parameters': {'patrol_interval_sec': 2.0}},
        '/robot1/fake_navigation_node': {'ros__parameters': navigation_options or {'travel_sec': 2.0}},
        '/robot1/fake_perception_node': {'ros__parameters': {
            'emit_patrol_detection': True,
            'has_item': True,
            'item_label': 'black bag',
            'item_zone': 'zone_a',
            'detect_after_sec': 1.5,
        }},
    }, indent=2), encoding='utf-8')
    return path


# 기능: 순찰 중 합성 물품 관측이 DB에 올라올 때까지 기다린다. 출력: 관제 상태와 DB 행.
def wait_observation(probe, reader):
    state = probe.wait_state(
        lambda m: m.fc_stage == 'FC-02' and m.robot1_role == MissionUiState.ROLE_PATROL
        and bool(reader.find_observations()),
        timeout_sec=25.0, desc='순찰 관측 기록',
    )
    row, = reader.find_observations()
    assert state.mission_id == '' and not state.has_pending_candidate
    assert (row['label'], row['zone_id'], row['robot_id']) == ('black bag', 'zone_a', 'robot1')
    assert row['seen_count'] == 1
    return state, row


# 기능: 정상 순찰이 완료되고 다음 주기의 순찰이 시작되는지 확인한다.
def test_periodic_patrol_records_observation_and_repeats(tmp_path):
    with launch_central(tmp_path, 'not_found', params_file=patrol_params(tmp_path)) as (probe, reader):
        wait_observation(probe, reader)
        done = probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '정기 순찰 완료' in m.status_message,
            timeout_sec=20.0, desc='두 로봇 순찰 완료',
        )
        assert done.robot1_role == done.robot2_role == MissionUiState.ROLE_IDLE
        probe.wait_state(
            lambda m: m.fc_stage == 'FC-02' and (
                m.header.stamp.sec, m.header.stamp.nanosec,
            ) > (done.header.stamp.sec, done.header.stamp.nanosec),
            timeout_sec=8.0, desc='다음 순찰 주기',
        )


# 기능: 같은 순찰 기록을 신고하면 정지 성공 시에만 현장 재확인으로 이어지는지 확인한다.
@pytest.mark.parametrize('reject_stop', [False, True])
def test_report_takes_priority_over_patrol_only_after_stop(tmp_path, reject_stop):
    params = patrol_params(tmp_path, reject_stop=reject_stop)
    with launch_central(tmp_path, 'not_found', params_file=params) as (probe, reader):
        wait_observation(probe, reader)
        req = SubmitLostItem.Request(report_id='REP-PATROL', item_type='bag', selected_zones=['zone_a'])
        res = probe.call(probe.submit_cli, req)
        assert res.accepted, res.message
        if reject_stop:
            failed = probe.wait_state(
                lambda m: m.mission_id == res.mission_id and '정지 확인 실패' in m.status_message,
                timeout_sec=15.0, desc='순찰 정지 실패',
            )
            assert failed.mission_result == MissionUiState.RESULT_ABORTED
            assert not any(
                m.mission_id == res.mission_id and m.fc_stage in ('FC-03', 'FC-04')
                for m in probe.states
            )  # 재확인과 일반 탐색 모두 출발하지 않는다.
        else:
            probe.wait_state(
                lambda m: m.mission_id == res.mission_id and m.fc_stage == 'FC-03',
                timeout_sec=15.0, desc='정지 확인 뒤 과거 기록 현장 재확인',
            )
        assert not probe.call(probe.submit_cli, req).accepted  # 같은 신고가 새 Goal을 만들지 않는다.


# 기능: 순찰 중 주행 실패가 신고 미션이나 도크 복귀를 만들지 않고 대기로 돌아오는지 확인한다.
def test_patrol_route_failure_stops_and_returns_to_idle(tmp_path):
    params = patrol_params(tmp_path, fail_at=1)
    with launch_central(tmp_path, 'not_found', params_file=params) as (probe, _reader):
        probe.wait_state(lambda m: m.fc_stage == 'FC-02', timeout_sec=25.0, desc='순찰 시작')
        probe.wait_state(
            lambda m: '순찰 경로 실패' in m.status_message,
            timeout_sec=15.0, desc='가짜 주행 실패와 안전 정지 요청',
        )
        idle = probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '순찰을 정지했습니다' in m.status_message,
            timeout_sec=15.0, desc='정지 확인 후 대기',
        )
        assert idle.mission_id == '' and idle.mission_result == MissionUiState.RESULT_NONE
        assert idle.robot1_role == idle.robot2_role == MissionUiState.ROLE_IDLE
