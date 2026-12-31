"""탐지 좌표에서 순찰 DB와 안내 Goal까지 구역이 이어지는지 확인한다."""

from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
import pytest
from geometry_msgs.msg import Point

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import DetectionEvent, ExecuteRoute
from trace_coordinator.detection_zone import load_detection_areas, resolve_detection_zone
from trace_coordinator.zone_loader import load_zones_config, make_pose_stamped


# 기능: 합성 지도 좌표를 탐지 이벤트로 보내고 관측과 안내 목표를 검사한다.
# 입력: 물품 좌표(m)와 기대 구역. 실제 ROS 통신과 주행은 수행하지 않는다.
@pytest.mark.parametrize(('x', 'y', 'expected_zone'), [
    (-2.068, 4.066, 'zone_a'),
    (-0.621, 4.513, 'zone_b'),
    (-2.147, -1.169, 'zone_c'),
])
def test_empty_detection_zone_guides_to_safe_arrival(x, y, expected_zone):
    node = CoordinatorHarness('SEARCHING')  # 응답 완료 시점을 시험에서 제어한다.
    config = Path(__file__).resolve().parents[2] / 'trace_bringup' / 'config' / 'zones.yaml'
    node.zones_config = load_zones_config(str(config))  # 기준 안전 도착 좌표를 읽는다.
    node.pending_candidate = None  # 첫 후보가 들어오기 전이다.
    node.require_departure_confirm = False  # 픽업 완료 뒤 자동으로 출발한다.
    node.store.record_observation.return_value = ('observation', 'created')
    stops = node.prepare_stops()
    guide = node.route_cli['robot2']
    guide.send_goal_async.side_effect = lambda *args, **kwargs: Future()

    event = DetectionEvent(robot_id='robot1', mission_id='current', candidate_id='item')
    event.header.frame_id = 'map'  # 실제 비전 계약과 같은 지도 기준이다.
    event.object_pose = Point(x=x, y=y)
    node._on_detection('robot1', event)
    assert node._srv_confirm_candidate(
        SimpleNamespace(accept=True, mission_id='current', candidate_id='item'),
        SimpleNamespace(),
    ).processed
    for stop in stops:
        stop.set_result(SimpleNamespace(success=True))  # 두 로봇의 정지를 확인한다.

    pickup = Future()  # 안내 로봇이 데스크에 도착했다고 전달한다.
    pickup.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,  # 실제 액션 응답의 종료 상태를 포함한다.
        result=ExecuteRoute.Result(status=ExecuteRoute.Result.STATUS_COMPLETED),
    ))
    node._on_route_result(
        'robot2', 'current', ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
        node._route_tokens['robot2'], pickup,
    )
    goal = guide.send_goal_async.call_args.args[0]  # 최종 안내 Goal을 확인한다.
    assert goal.task_type == ExecuteRoute.Goal.TASK_GUIDE_ESCORT
    assert list(goal.zone_ids) == [expected_zone]
    expected_pose = node.zones_config['zones'][expected_zone]['safe_arrival_pose']
    assert goal.waypoints == [make_pose_stamped(expected_pose)]
    assert node.store.record_observation.call_args.kwargs['zone_id'] == expected_zone


# 기능: 발견 로봇의 현재 탐색 피드백만 좌표 판정 실패의 대안으로 쓰는지 확인한다.
# 입력: 지도 경계 밖 좌표와 탐색 피드백. 출력: 없음(DB와 후보 구역 검증).
@pytest.mark.parametrize(('feedback_zone', 'expected_zone'), [
    ('zone_c', 'zone_c'),
    ('zone_d', ''),
    ('', ''),
])
def test_unmatched_coordinates_use_only_current_finder_feedback(feedback_zone, expected_zone):
    node = CoordinatorHarness('SEARCHING')
    node.zones_config = {'zones': dict.fromkeys(('zone_a', 'zone_b', 'zone_c'))}
    node.pending_candidate = None
    node.store.record_observation.return_value = ('observation', 'created')
    node.prepare_stops()  # 후보 일시 정지에 필요한 가짜 서비스 응답을 준비한다.

    callbacks = {}
    for robot in ('robot1', 'robot2'):
        client = node.route_cli[robot]
        client.send_goal_async.return_value = Future()
        node._send_route_goal(robot, 'current', ExecuteRoute.Goal.TASK_SEARCH, [], [])
        callbacks[robot] = client.send_goal_async.call_args.kwargs['feedback_callback']

    # 다른 로봇이나 이전 경로의 피드백이 발견 로봇의 구역을 덮어쓰면 안 된다.
    callbacks['robot2'](SimpleNamespace(feedback=ExecuteRoute.Feedback(current_zone_id='zone_b')))
    callbacks['robot1'](SimpleNamespace(feedback=ExecuteRoute.Feedback(current_zone_id=feedback_zone)))
    node._on_search_feedback('robot1', 'previous', node._route_tokens['robot1'], 'zone_a')
    node._on_search_feedback('robot1', 'current', object(), 'zone_a')

    event = DetectionEvent(
        robot_id='robot1', mission_id='current', candidate_id='item',
        zone_id='unknown', object_pose=Point(x=0.0, y=0.0),
    )
    event.header.frame_id = 'map'  # (0, 0)은 등록된 A~C의 임시 범위 밖이다.
    node._on_detection('robot1', event)
    assert node.pending_candidate.zone_id == expected_zone
    assert node.store.record_observation.call_args.kwargs['zone_id'] == (expected_zone or 'unknown')

    if not expected_zone:
        response = node._srv_confirm_candidate(
            SimpleNamespace(accept=True, mission_id='current', candidate_id='item'),
            SimpleNamespace(),
        )
        assert not response.processed
        assert '물품 구역을 확인할 수 없어' in response.message
        assert node.status_message == response.message
        for client in node.route_cli.values():
            client.send_goal_async.assert_called_once()  # 앞서 시작한 탐색 Goal만 있다.


# 기능: 등록된 ID가 좌표보다 우선하고 좌표가 피드백보다 우선하는지 확인한다.
# 입력: 신뢰 순서가 서로 다른 구역을 가리키는 탐지 정보. 출력: 없음(판정값 검증).
@pytest.mark.parametrize(('reported_zone', 'expected_zone'), [
    ('zone_b', 'zone_b'),
    ('unregistered', 'zone_a'),
])
def test_detection_zone_priority(reported_zone, expected_zone):
    # 물품 좌표는 A, 현재 탐색 피드백은 C를 가리킨다.
    zones = {'zone_a', 'zone_b', 'zone_c'}
    assert resolve_detection_zone(
        reported_zone, (-2.068, 4.066), 'zone_c', zones, load_detection_areas(),
    ) == expected_zone
