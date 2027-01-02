"""관제 보조 헬퍼(mission_helpers.py: zones.yaml·대기열·DB재확인·순차복귀) 단위 시험이다."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import math

from geometry_msgs.msg import PoseStamped
import pytest
from trace_storage import PatrolStore

from trace_coordinator.mission_helpers import (
    ActiveMission,
    DockReturnSession,
    MissionQueue,
    MissionRequestItem,
    PersonTrackSample,
    PersonTracker,
    SearchStageQueue,
    load_zones_config,
    make_pose_stamped,
    normalize_search_stages,
    parse_person_track_status,
    plan_dock_return_order,
    resolve_zones_file,
    select_spot_verify_target,
)


def _make_item(mid: str, item_type: str = 'bag') -> MissionRequestItem:
    return MissionRequestItem(
        mission_id=mid,
        report_id=f'REP-{mid}',
        item_type=item_type,
        color='black',
        features='',
        raw_query_ko=f'black {item_type}',
        selected_zones=['zone_a'],
        user_wait_pose=PoseStamped(),
    )


# 기능: trace_bringup의 실제 zones.yaml이 오류 없이 로드되는지 확인한다.
def test_load_bringup_zones_yaml():
    path = resolve_zones_file('zones.yaml')
    config = load_zones_config(path)
    assert config['map_frame'] == 'map'
    assert config['zone_order'] == ['zone_a', 'zone_b', 'zone_c']
    assert 'wait_desk' in config['user_wait_zones']
    assert 'robot1' in config['dock_approach_poses']
    assert 'robot2' in config['dock_approach_poses']
    for zone_id in config['zone_order']:
        assert 'x' in config['zones'][zone_id]['safe_arrival_pose']


# 기능: ActiveMission.from_request로 활성 미션이 깔끔히 생성·초기화되는지 확인한다.
def test_active_mission_from_request():
    item = _make_item('M-ACT', item_type='wallet')
    active = ActiveMission.from_request(item)
    assert active.mission_id == 'M-ACT'
    assert active.text_prompts == ['black wallet']
    assert active.rejected_points == []
    assert ActiveMission().mission_id == ''


# 기능: yaw 값이 map 프레임의 PoseStamped 쿼터니언으로 정확히 변환되는지 확인한다.
def test_make_pose_stamped_yaw():
    yaw = math.pi / 2.0
    pose = make_pose_stamped({'x': -2.21, 'y': 2.88, 'yaw': yaw}, frame_id='map')
    assert pose.header.frame_id == 'map'
    assert math.isclose(pose.pose.position.x, -2.21)
    assert math.isclose(pose.pose.position.y, 2.88)
    assert math.isclose(pose.pose.orientation.z, math.sin(yaw / 2.0))
    assert math.isclose(pose.pose.orientation.w, math.cos(yaw / 2.0))


# 기능: MissionQueue의 등록·대기순번·중간취소·FIFO추출·최대용량 제한을 검증한다.
def test_mission_queue_lifecycle():
    q = MissionQueue(max_size=2)
    assert q.is_empty() is True
    assert q.enqueue(_make_item('M1')) == 1
    assert q.enqueue(_make_item('M2')) == 2
    assert q.position_of('M1') == 1
    assert q.position_of('M2') == 2

    with pytest.raises(ValueError):
        q.enqueue(_make_item('M3'))

    assert q.cancel('M1') is True
    assert q.status_of('M1') == 'CANCELED'
    assert q.cancel('M1') is False
    assert q.position_of('M2') == 1

    popped = q.pop_next()
    assert popped is not None and popped.mission_id == 'M2'
    assert q.status_of('M2') == 'ACTIVE'
    assert q.pop_next() is None


# 기능: PatrolStore에서 유효 시간·PRESENT·키워드 일치 순찰 관측을 정확히 선별하는지 확인한다.
def test_spot_verify_selects_recent_matching_observation(tmp_path):
    store = PatrolStore(tmp_path / 'patrol.sqlite3', read_only=False)
    now = datetime.now(timezone.utc)
    recent_dt = now - timedelta(minutes=5)
    old_dt = now - timedelta(hours=3)

    store.record_observation(
        event_id='EV-OLD', label='black bag', zone_id='zone_c',
        x=0.1, y=0.2, confidence=0.95, robot_id='robot1', seen_at=old_dt,
    )
    obs_gone, _ = store.record_observation(
        event_id='EV-GONE', label='black bag', zone_id='zone_b',
        x=1.0, y=1.0, confidence=0.99, robot_id='robot1', seen_at=recent_dt,
    )
    store.mark_gone(obs_gone)
    obs_good, _ = store.record_observation(
        event_id='EV-GOOD', label='black bag', zone_id='zone_a',
        x=-2.1, y=2.8, confidence=0.88, robot_id='robot2', seen_at=recent_dt,
    )

    target = select_spot_verify_target(
        store, item_type='bag', color='black', max_age_sec=3600.0, now_utc=now.timestamp()
    )
    assert target is not None
    assert target.observation_id == obs_good
    assert target.zone_id == 'zone_a'
    assert target.x == pytest.approx(-2.1)

    assert select_spot_verify_target(
        store, item_type='umbrella', color='yellow', max_age_sec=3600.0, now_utc=now.timestamp()
    ) is None


# 기능: GUIDE 우선 순차 도크 복귀 순서와 세션 진행·타임아웃 판정을 검증한다.
def test_return_dock_order_and_session():
    assert plan_dock_return_order('robot2', 'robot1', ('robot1', 'robot2')) == ['robot2', 'robot1']
    assert plan_dock_return_order('robot1', 'robot2', ('robot1', 'robot2')) == ['robot1', 'robot2']
    assert plan_dock_return_order('', '', ('robot1', 'robot2')) == ['robot1', 'robot2']

    session = DockReturnSession(mission_id='M1', order=['robot2', 'robot1'], timeout_sec=10.0)
    session.mark_started(now_sec=100.0)
    assert session.active_robot == 'robot2'
    assert session.is_timed_out(now_sec=105.0) is False
    assert session.is_timed_out(now_sec=111.0) is True

    assert session.advance('robot1', success=True) == 'robot2'
    assert session.advance('robot2', success=True) == 'robot1'
    assert session.is_done is False
    assert session.advance('robot1', success=True) == ''
    assert session.is_done is True
    assert session.succeeded == ['robot2', 'robot1']


# 기능: PER-F15(1명 타겟 등록), PER-F13(3초 PAUSE / 1초 RESUME / 30초 장기 이탈), PER-Q03(3.5m/2m), PER-F14(카메라 오류)를 검증한다.
def test_person_tracker_pr33_rules():
    # 1) JSON 및 GuideTrackingStatus 별칭 파싱 호환 확인
    s_json = parse_person_track_status(
        '{"mission_id":"M1","target_locked":true,"person_count":1,"detected":true,"same_person":true,"distance_m":1.5,"camera_ok":true}',
        now_sec=10.0,
    )
    assert s_json is not None and s_json.target_locked is True and s_json.distance_m == 1.5
    assert PersonTracker.evaluate_registration(s_json)[0] == 'SUCCESS'

    # 0명 · 2명 이상 · 카메라 오류는 등록 실패(FAILED)
    assert PersonTracker.evaluate_registration(PersonTrackSample(person_count=0, target_locked=False))[0] == 'FAILED'
    assert PersonTracker.evaluate_registration(PersonTrackSample(person_count=2, target_locked=False))[0] == 'FAILED'
    assert PersonTracker.evaluate_registration(PersonTrackSample(person_count=1, target_locked=True, camera_ok=False))[0] == 'FAILED'

    # 2) 3초 미만 미탐지는 상태 유지, 3초 초과 미탐지 시 PAUSE, 30초 초과 시 LONG_LOST
    tracker = PersonTracker(pause_lost_sec=3.0, resume_confirm_sec=1.0, long_lost_sec=30.0)
    assert tracker.evaluate_tracking(PersonTrackSample(detected=False, same_person=False), now_sec=100.0)[0] == 'NONE'
    assert tracker.evaluate_tracking(PersonTrackSample(detected=False, same_person=False), now_sec=102.5)[0] == 'NONE'
    act, reason, msg = tracker.evaluate_tracking(PersonTrackSample(detected=False, same_person=False), now_sec=103.1)
    assert act == 'PAUSE' and reason == 'PERSON_LOST' and '2m' in msg

    act, reason, _ = tracker.evaluate_tracking(PersonTrackSample(detected=False, same_person=False), now_sec=130.5)
    assert act == 'LONG_LOST' and reason == 'LONG_LOST'

    # 3) 동일인 복귀해도 2m 초과면 RESUME 불가, 2m 이내 1초 유지 시 RESUME
    assert tracker.evaluate_tracking(PersonTrackSample(detected=True, same_person=True, distance_m=2.5), now_sec=132.0)[0] == 'NONE'
    assert tracker.evaluate_tracking(PersonTrackSample(detected=True, same_person=True, distance_m=1.8), now_sec=133.0)[0] == 'NONE'
    assert tracker.evaluate_tracking(PersonTrackSample(detected=True, same_person=True, distance_m=1.8), now_sec=133.6)[0] == 'NONE'
    act, reason, _ = tracker.evaluate_tracking(PersonTrackSample(detected=True, same_person=True, distance_m=1.8), now_sec=134.1)
    assert act == 'RESUME' and reason == 'REACQUIRED'

    # 4) 3.5m 초과 멀어짐 시 즉시 PAUSE
    act, reason, _ = tracker.evaluate_tracking(PersonTrackSample(detected=True, same_person=True, distance_m=3.7), now_sec=140.0)
    assert act == 'PAUSE' and reason == 'DISTANCE_EXCEEDED'

    # 5) 카메라 끊김(PER-F14)은 사람 없음과 구분해 CAMERA_FAULT로 즉시 PAUSE
    tracker2 = PersonTracker()
    act, reason, msg = tracker2.evaluate_tracking(PersonTrackSample(camera_ok=False, fault_reason='USB_LOST'), now_sec=200.0)
    assert act == 'PAUSE' and reason == 'CAMERA_FAULT' and '카메라' in msg


# 기능: Queue 기반 4단계 탐색 Dictionary 파싱, 단계별 popleft, 완료/미완료 구역 구분을 검증한다.
def test_search_stage_queue_and_dictionary_formats():
    all_zones = ['zone_a', 'zone_b', 'zone_c']
    # 형식 1: 4단계 Dictionary (단계 번호 -> 구역 리스트)
    stages_1 = normalize_search_stages(
        '{"1": ["zone_b"], "2": ["zone_a"], "3": ["zone_c"], "4": ["lobby"]}', [], all_zones,
    )
    assert stages_1 == [['zone_b'], ['zone_a'], ['zone_c']]

    # 형식 2: /ui/zone_order 우선순위 사전 (구역 -> 순위 숫자)
    stages_2 = normalize_search_stages({'zone_c': 1, 'zone_a': 2, 'zone_b': 3}, [], all_zones)
    assert stages_2 == [['zone_c'], ['zone_a'], ['zone_b']]

    # 형식 3: Dictionary 미수신 시 selected_zones(초기) + 나머지(확대)
    stages_3 = normalize_search_stages(None, ['zone_a'], all_zones)
    assert stages_3 == [['zone_a'], ['zone_b', 'zone_c']]

    # SearchStageQueue 단계 진행 및 완료/미완료 구역 추적 확인
    q = SearchStageQueue(stages_3, all_zones, complete_ratio=0.85)
    assert q.total_stages == 2
    assert q.pop_next_stage() == ['zone_a']
    assert q.current_stage == 1
    assert q.unverified_zones == ['zone_a', 'zone_b', 'zone_c']

    # zone_a 탐색률 0.5 -> 미완료, 0.9 -> 1단계 완료!
    assert q.update_from_coverage({'zones': {'zone_a': {'ratio': 0.5}}}) is False
    assert q.update_from_coverage({'zones': {'zone_a': {'ratio': 0.9}}}) is True
    assert q.verified_zones == ['zone_a']
    assert q.unverified_zones == ['zone_b', 'zone_c']
    assert q.has_next_stage() is True

    # 2단계 확대 탐색 popleft
    assert q.pop_next_stage() == ['zone_b', 'zone_c']
    assert q.current_stage == 2
    assert q.has_next_stage() is False
