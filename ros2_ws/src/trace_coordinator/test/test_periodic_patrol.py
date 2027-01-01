"""ROS 실행기 없이 순찰 명령과 관측의 중복, 신고 인계 순서를 확인한다."""

from concurrent.futures import Future  # 비전·주행 응답 순서를 직접 제어한다.
from types import SimpleNamespace  # 클라이언트 응답을 구성한다.
from unittest.mock import Mock  # 준비 신호와 시계를 제어한다.

from test_return_dock import accept, goals, make_node  # 기존 Goal/정지 응답 하네스다.
from trace_coordinator.coordinator_node import (
    DetectionEvent, ExecuteRoute, ROBOTS, SetPerceptionMode, SubmitLostItem,
)
from trace_storage import PatrolStore  # 실제 DB의 중복 동작을 검증한다.


# 기능: 기한이 된 순찰을 준비한다. 출력: 비전 모드 응답이 완료된 관제 하네스.
def prepare_patrol():
    node = make_node('IDLE')
    node.mission_id = ''
    node.patrol_interval_sec = 2.0
    node.patrol_timeout_sec = 30.0
    node._next_patrol_at = 0.0
    node.get_clock.return_value.now.return_value.nanoseconds = 1
    node._ready_signal_issues_locked = Mock(return_value=[])
    mode_reply = Future()
    mode_reply.set_result(SimpleNamespace(success=True))
    node._call_set_perception_mode.return_value = mode_reply
    return node


# 기능: 장애와 도크 복귀가 순찰을 막고 반복 타이머가 Goal을 중복 전송하지 않는지 확인한다.
def test_only_ready_idle_starts_one_patrol():
    node = prepare_patrol()
    node._ready_signal_issues_locked.return_value = ['위치 신호 없음']
    node._patrol_tick_locked()
    assert node.state == 'IDLE'
    node._call_set_perception_mode.assert_not_called()
    node._ready_signal_issues_locked.return_value = []
    node._return_job = object()
    node._patrol_tick_locked()
    assert node.state == 'IDLE'
    node._return_job = None
    node._patrol_tick_locked()
    node._patrol_tick_locked()()  # 비전 모드를 확인한 뒤 Goal 응답 콜백을 연결한다.
    node._patrol_tick_locked()
    goal, = goals(node, 'robot1')
    assert goal.task_type == ExecuteRoute.Goal.TASK_PATROL and goal.mission_id == ''
    assert list(goal.zone_ids) == ['zone_a'] and goal.waypoints[0].pose.position.x == 1.0
    assert not goals(node, 'robot2')  # 배정 구역이 없는 로봇은 대기한다.


# 기능: 중복·이전 순찰 관측을 걸러내고 양쪽 STOP 확인 뒤에만 신고 Goal을 보내는지 확인한다.
def test_patrol_deduplicates_observations_and_waits_for_both_stops(tmp_path):
    node = prepare_patrol()
    node._patrol_tick_locked()
    node._patrol_tick_locked()()
    accept(node, 'robot1')
    node.store = PatrolStore(tmp_path / 'patrol.sqlite3')
    msg = DetectionEvent(
        robot_id='robot1', candidate_id='same-event', label='black bag', confidence=0.9,
        zone_id='zone_a', mode=SetPerceptionMode.Request.MODE_PATROL,
    )
    msg.header.frame_id = 'map'
    node._on_detection('robot1', msg)
    assert node.store.find_observations() == []  # 순찰 시작 전 시각의 이벤트다.
    msg.header.stamp.nanosec = 1
    node._on_detection('robot1', msg)
    node._on_detection('robot1', msg)
    record, = node.store.find_observations()
    assert record['seen_count'] == 1

    request = SubmitLostItem.Request(item_type='umbrella', selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    assert not node._srv_submit(request, SubmitLostItem.Response()).accepted
    assert all(node.nav_ctrl_cli[robot].call_async.call_count == 1 for robot in ROBOTS)
    first, second = (node._stop_batch.futures[robot] for robot in ROBOTS)
    first.set_result(SimpleNamespace(success=True))
    assert len(goals(node, 'robot1')) == 1
    second.set_result(SimpleNamespace(success=True))
    assert [goal.task_type for goal in goals(node, 'robot1')] == [
        ExecuteRoute.Goal.TASK_PATROL, ExecuteRoute.Goal.TASK_SEARCH,
    ]


# 기능: STOP 뒤 늦게 수락한 순찰 Goal을 취소하고 두 번째 STOP 확인을 요구하는지 확인한다.
def test_late_patrol_acceptance_requires_fresh_stop():
    node = prepare_patrol()
    node._patrol_tick_locked()
    node._patrol_tick_locked()()
    request = SubmitLostItem.Request(selected_zones=['zone_a'])
    assert node._srv_submit(request, SubmitLostItem.Response()).accepted
    first_batch = node._stop_batch
    for future in first_batch.futures.values():
        future.set_result(SimpleNamespace(success=True))
    assert node._stop_batch is first_batch  # 수락 응답이 아직 없다.
    handle = Mock(accepted=True)
    node.replies['robot1'][0].set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    node._check_patrol_stop_locked()()
    assert node._stop_batch is not first_batch
    assert len(goals(node, 'robot1')) == 1
    for future in node._stop_batch.futures.values():
        future.set_result(SimpleNamespace(success=True))
    assert goals(node, 'robot1')[-1].task_type == ExecuteRoute.Goal.TASK_SEARCH
