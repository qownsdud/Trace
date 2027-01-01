"""가짜 주행·비전 노드로 과거 기록 기반 현장 재확인의 성공과 실패를 확인한다.

test_fakes_integration.py와 같이 실물 로봇과 분리한 로컬 설정으로 launch를 켠다.
"""

from __future__ import annotations

import os  # 격리된 ROS 환경변수를 구성한다.
import signal  # 시험이 끝나면 launch 프로세스 그룹을 종료한다.
import subprocess  # ros2 launch를 자식 프로세스로 실행한다.

import pytest  # 시험 프레임워크다.
from test_expanded_search_integration import finish, set_fake  # 파라미터 설정과 종료를 함께 쓴다.
from test_fakes_integration import CoordinatorProbe, TEST_DOMAIN_ID  # 검증 클라이언트를 함께 쓴다.
from trace_interfaces.srv import ConfirmCandidate, SubmitLostItem  # UI 서비스다.
from trace_storage import PatrolStore  # 과거 관측을 미리 심고 결과를 확인한다.


# 기능: 과거 관측 한 건을 심은 DB로 격리한 launch를 켜고 시험 뒤에 정리한다.
# 출력: (검증 클라이언트, 저장소).
@pytest.fixture
def central(tmp_path, monkeypatch):
    for key in (
        'ROS_DISCOVERY_SERVER',
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        'FASTDDS_DEFAULT_PROFILES_FILE',
    ):
        monkeypatch.delenv(key, raising=False)
    db_path = tmp_path / 'patrol.sqlite3'
    store = PatrolStore(db_path)
    # zones.yaml의 구역 A 방 안 지점을 물품 위치로 쓴 합성 기록이다.
    store.record_observation('seed', 'black bag', 'zone_a', -2.068, 4.066, 0.9, 'robot2')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', TEST_DOMAIN_ID)
    monkeypatch.setenv('TRACE_PATROL_DB', str(db_path))
    log = (tmp_path / 'launch.log').open('w', encoding='utf-8')  # 파이프가 차지 않게 파일에 쓴다.
    proc = subprocess.Popen(
        [
            'ros2', 'launch', 'trace_bringup', 'central_system.launch.py',
            'use_coordinator:=true', 'use_fake_navigation:=true',
            'use_fake_perception:=true', 'scenario:=not_found',
        ],
        env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
    )
    probe = None
    try:
        probe = CoordinatorProbe()
        probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message,
            timeout_sec=20.0, desc='관제 READY',
        )
        yield probe, store
    finally:
        if probe is not None:
            probe.close()
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        log.close()


# 기능: 기록과 맞는 물품을 신고하고 현장 재확인이 시작될 때까지 기다린다. 출력: 미션 ID.
def submit_and_verify(probe):
    request = SubmitLostItem.Request()
    request.report_id = 'REP-SPOT'
    request.item_type = 'bag'  # 번역하지 않으므로 기록의 영문 물품명과 맞춘다.
    request.selected_zones = ['zone_a']
    response = probe.call(probe.submit_cli, request)
    assert response.accepted, response.message
    probe.wait_state(
        lambda m: m.mission_id == response.mission_id and m.fc_stage == 'FC-03',
        timeout_sec=5.0, desc='현장 재확인 시작',
    )
    return response.mission_id


# 기능: 재검출하면 후보 확인을 거쳐 역할 전환까지 이어진다.
def test_spot_verify_success(central):
    probe, _store = central
    set_fake(
        probe, '/robot1/fake_perception_node',
        has_item=True, item_zone='zone_a', detect_after_sec=1.0,
    )
    mission_id = submit_and_verify(probe)
    state = probe.wait_state(
        lambda m: m.mission_id == mission_id and m.has_pending_candidate,
        timeout_sec=10.0, desc='재검출 후보',
    )
    assert state.pending_candidate.robot_id == 'robot1'
    assert state.pending_candidate.zone_id == 'zone_a'
    request = ConfirmCandidate.Request()
    request.mission_id = mission_id
    request.candidate_id = state.pending_candidate.candidate_id
    request.accept = True
    assert probe.call(probe.confirm_cli, request).processed
    probe.wait_state(
        lambda m: m.mission_id == mission_id and m.waiting_departure_confirm,
        timeout_sec=20.0, desc='픽업 도착',
    )


# 기능: 재검출하지 못하면 일반 탐색으로 넘어가며 과거 기록은 그대로 둔다.
def test_spot_verify_failure_falls_back_to_search(central):
    probe, store = central
    mission_id = submit_and_verify(probe)
    state = probe.wait_state(
        lambda m: m.mission_id == mission_id and m.fc_stage == 'FC-04',
        timeout_sec=30.0, desc='일반 탐색 전환',  # 가짜 주행 약 4초와 관찰 10초에 여유를 둔다.
    )
    assert not state.has_pending_candidate
    row, = store.find_observations()
    assert row['status'] == 'PRESENT'
    probe.wait_state(
        lambda m: m.mission_id == mission_id and m.fc_stage == 'FC-09',
        timeout_sec=30.0, desc='일반 탐색 뒤 미발견',
    )
    finish(probe, mission_id)
