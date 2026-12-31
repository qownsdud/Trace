"""실행기와 통신 없이 관제의 준비 확인과 신고 접수를 재현한다."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from test_stop_confirmation import CoordinatorHarness
from trace_coordinator.coordinator_node import (
    ControlMission, MissionUiState, PerceptionStatus, ROBOTS, RobotPose,
    SetPerceptionMode, SubmitLostItem,
)


# 기능: 단조 시각을 고정하고 두 로봇의 정상 신호와 가짜 클라이언트를 준비한다.
# 출력: READY 검사와 신고 접수를 직접 호출할 관제 객체.
@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr('trace_coordinator.coordinator_node.time.monotonic', lambda: 100.0)
    coordinator = CoordinatorHarness('BOOT')
    coordinator.require_ready_before_submit = True
    coordinator.use_health_monitor = False
    coordinator.last_pose_time = dict.fromkeys(ROBOTS, 0.0)
    coordinator.last_perc_time = dict.fromkeys(ROBOTS, 0.0)
    coordinator.robot_poses = {}  # 위치 콜백이 로봇별 지도 좌표를 채운다.
    coordinator.robot_localized = dict.fromkeys(ROBOTS, False)
    coordinator.perception_error_code = dict.fromkeys(ROBOTS, '')
    coordinator.perc_mode_cli = {robot: Mock() for robot in ROBOTS}
    coordinator.zones_config = {
        'zone_order': ['zone_a'],
        'wait_zone_order': [],
        'zones': {'zone_a': {'search_waypoints': []}},
    }
    for robot in ROBOTS:
        coordinator._on_robot_pose(robot, RobotPose(is_localized=True))
    coordinator._on_perception_status('robot1', PerceptionStatus())
    return coordinator


# 기능: 카메라 오류가 실린 최신 상태는 READY를 막고, 빈 오류 코드가 오면 복구되는지 확인한다.
def test_camera_error_blocks_ready_until_cleared(node):
    node._on_perception_status('robot2', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    assert node.state == 'BOOT'
    response = node._srv_submit(SubmitLostItem.Request(), SubmitLostItem.Response())
    assert not response.accepted
    assert 'robot2' in response.message
    assert 'ERR_CAMERA_LOST' in response.message
    node._on_perception_status('robot2', PerceptionStatus())
    assert node.state == 'IDLE'


# 기능: READY 이후 바뀐 위치·비전 신호와 서버 상태를 신고에서 다시 검사하는지 확인한다.
# 입력: 신고에서 차단해야 할 장애와 응답에 포함될 원인.
@pytest.mark.parametrize(('fault', 'reason'), [
    ('pose', '위치 신호'),
    ('perception', '비전 상태'),
    ('localization', 'is_localized'),
    ('camera', 'ERR_CAMERA_LOST'),
    ('navigation_service', '/robot2/nav_control'),
    ('perception_service', '/robot2/set_perception_mode'),
    ('route_action', '/robot2/execute_route'),
])
def test_submit_rechecks_readiness_after_idle(node, fault, reason):
    node._on_perception_status('robot2', PerceptionStatus())
    assert node.state == 'IDLE'
    # 구역을 배정받지 않는 로봇의 장애도 접수를 막아야 한다.
    if fault == 'pose':
        node.last_pose_time['robot2'] = 96.0
    elif fault == 'perception':
        node.last_perc_time['robot2'] = 96.0
    elif fault == 'localization':
        node._on_robot_pose('robot2', RobotPose(is_localized=False))
    elif fault == 'camera':
        node._on_perception_status('robot2', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    elif fault == 'navigation_service':
        node.nav_ctrl_cli['robot2'].service_is_ready.return_value = False
    elif fault == 'perception_service':
        node.perc_mode_cli['robot2'].service_is_ready.return_value = False
    elif fault == 'route_action':
        node.route_cli['robot2'].server_is_ready.return_value = False

    response = node._srv_submit(SubmitLostItem.Request(), SubmitLostItem.Response())
    assert not response.accepted
    assert response.mission_id == ''
    assert 'robot2' in response.message
    assert reason in response.message
    assert node.state == 'IDLE'
    node.route_cli['robot1'].send_goal_async.assert_not_called()
    node._call_set_perception_mode.assert_not_called()


# 기능: 준비 검사를 꺼도 신고는 접수하고, 주행 서버 미준비 사유를 표시한 뒤 종료할 수 있다.
def test_submit_can_bypass_readiness(node):
    node.state = 'IDLE'
    node.require_ready_before_submit = False
    stops = node.prepare_stops()  # 양쪽 정지 확인 시점을 직접 제어한다.
    for robot in ROBOTS:
        node.route_cli[robot].server_is_ready.return_value = False

    response = node._srv_submit(SubmitLostItem.Request(), SubmitLostItem.Response())
    assert response.accepted
    assert response.mission_id == node.mission_id
    assert '액션 서버 미준비' in response.message
    assert node.mission_result == MissionUiState.RESULT_ABORTED
    for robot in ROBOTS:
        node.route_cli[robot].send_goal_async.assert_not_called()
        node._call_set_perception_mode.assert_any_call(robot, SetPerceptionMode.Request.MODE_IDLE)
    assert node.control(ControlMission.Request.CMD_FINISH).success
    for future in stops:
        future.set_result(SimpleNamespace(success=True))
    assert node.state == 'IDLE'


# 기능: 비전 오류 때문에 거절된 신고를 비전 복구 후 다시 접수할 수 있는지 확인한다.
def test_submit_accepts_after_camera_recovery(node):
    node._on_perception_status('robot2', PerceptionStatus())
    node._on_perception_status('robot2', PerceptionStatus(error_code='ERR_CAMERA_LOST'))
    request = SubmitLostItem.Request()
    assert not node._srv_submit(request, SubmitLostItem.Response()).accepted

    node._on_perception_status('robot2', PerceptionStatus())
    response = node._srv_submit(request, SubmitLostItem.Response())
    assert response.accepted
    assert response.mission_id
    assert node.state == 'SEARCHING'


# 기능: 쉬기 모드에서 탐지 오류가 반복되면 접수를 막고, 비전이 빈 코드를 보내면 접수한다.
# 주의: 비전 노드의 오류 생성·해제는 실행하지 않고 관제에 들어오는 상태 메시지만 재현한다.
def test_submit_rejects_detector_error_in_idle_until_cleared(node):
    node._on_perception_status('robot2', PerceptionStatus())  # 먼저 관제가 IDLE에 진입한다.
    request = SubmitLostItem.Request()  # 정상 신고를 같은 내용으로 재시도한다.
    failed_status = PerceptionStatus(
        mode=SetPerceptionMode.Request.MODE_IDLE,  # 비전이 쉬는 중이어도 오류가 남을 수 있다.
        error_code='ERR_DETECTOR_FAILURE',
    )
    for _ in range(2):  # 같은 오류가 다시 수신되어도 접수 조건은 같아야 한다.
        node._on_perception_status('robot2', failed_status)
        response = node._srv_submit(request, SubmitLostItem.Response())
        assert not response.accepted
        assert not response.mission_id
        assert 'robot2: 비전 오류(ERR_DETECTOR_FAILURE)' in response.message
        assert node.state == 'IDLE'
    node._call_set_perception_mode.assert_not_called()  # 거절된 신고는 비전 모드를 바꾸지 않는다.
    node.route_cli['robot1'].send_goal_async.assert_not_called()  # 주행도 시작하지 않는다.

    node._on_perception_status('robot2', PerceptionStatus(mode=failed_status.mode))
    response = node._srv_submit(request, SubmitLostItem.Response())
    assert response.accepted  # 다시 받은 빈 코드로 준비 상태를 회복한다.
    assert node.state == 'SEARCHING'
