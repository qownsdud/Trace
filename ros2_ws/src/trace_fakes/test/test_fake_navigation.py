"""가짜 주행 노드의 핵심 동작을 시험한다. 실제 주행 노드의 통과를 뜻하지 않는다."""
import time  # 멈춘 상태를 잠시 관찰한다.

from action_msgs.msg import GoalStatus  # 액션 종료 상태다.
from geometry_msgs.msg import Point, PoseStamped  # 웨이포인트를 만든다.
import pytest  # 여러 값을 되풀이해 시험한다.
from rclpy.action import ActionClient, ActionServer  # 목표를 보내고, 겹치는 서버를 만든다.
from rclpy.node import Node  # 다른 이름의 노드를 만든다.
from rclpy.parameter import Parameter  # 실행 중에 값을 바꾼다.
from rclpy.qos import qos_profile_sensor_data  # 위치를 받는 통신 방식이다.
from trace_interfaces.action import ExecuteRoute  # 경로 실행 액션이다.
from trace_interfaces.msg import RobotPose  # 위치 메시지다.
from trace_interfaces.srv import NavControl, ValidatePath  # 주행 제어와 경로 확인이다.

from conftest import wait_until  # 조건을 기다리는 도구다.
from trace_fakes.common import check_server_count, FakeStartError  # 서버 확인과 그 오류다.
from trace_fakes.fake_navigation_node import FakeNavigationNode  # 시험할 노드다.

# 액션 정의를 짧게 쓴다.
Goal = ExecuteRoute.Goal
Result = ExecuteRoute.Result
Command = NavControl.Request


# 기능: 시험용 경로를 만든다.
# 입력: 구역 목록, 작업 종류, 기준 좌표계. 출력: ExecuteRoute 목표.
def make_goal(zones, task=Goal.TASK_SEARCH, frame='map'):
    goal = Goal(task_type=task, zone_ids=zones)
    for index in range(len(zones)):
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.pose.position.x = float(index + 1)  # 1m씩 떨어진 지점
        pose.pose.orientation.w = 1.0
        goal.waypoints.append(pose)
    return goal


# 기능: 목표를 보내고 수락 여부를 받는다.
# 입력: Runner, 목표, 피드백 목록. 출력: 목표 핸들.
def send(runner, goal, feedback=None):
    client = ActionClient(runner.client, ExecuteRoute, '/robot1/execute_route')
    assert client.wait_for_server(5.0)
    callback = None if feedback is None else lambda message: feedback.append(message.feedback)
    return runner.wait(client.send_goal_async(goal, feedback_callback=callback))


# 기능: 경로가 끝날 때까지 기다린다.
# 입력: Runner, 목표 핸들. 출력: (액션 상태, 결과).
def finish(runner, handle):
    response = runner.wait(handle.get_result_async())
    return response.status, response.result


# 기능: 주행 제어 명령을 보낸다.
# 입력: Runner, 명령. 출력: 응답.
def control(runner, command):
    return runner.call(NavControl, '/robot1/nav_control', Command(command=command))


# 끝까지 가면 순서대로 피드백을 보내고 모든 구역을 확인한 것으로 보고한다.
def test_complete_route(runner):
    runner.fake(FakeNavigationNode, travel_sec=0.2)
    feedback = []
    status, result = finish(runner, send(runner, make_goal(['a', 'a', 'b']), feedback))
    assert (status, result.status) == (GoalStatus.STATUS_SUCCEEDED, Result.STATUS_COMPLETED)
    assert (result.verified_zones, result.unverified_zones) == (['a', 'b'], [])
    assert [item.current_waypoint_index for item in feedback] == [0, 1, 2]


# 길 막힘과 실패는 해당 순번에서 끝나고, 일부만 방문한 구역은 미확인으로 남는다.
@pytest.mark.parametrize('name, expected', [
    ('block_at', Result.STATUS_BLOCKED),
    ('fail_at', Result.STATUS_FAILED),
])
def test_stop_at_index(runner, name, expected):
    node = runner.fake(FakeNavigationNode, travel_sec=0.1, **{name: 2})
    _, result = finish(runner, send(runner, make_goal(['a', 'b', 'b', 'c'])))
    assert result.status == expected
    assert (result.verified_zones, result.unverified_zones) == (['a'], ['b', 'c'])
    # 두 번째 지점(x=2)과 세 번째 지점(x=3)의 중간에서 멈춘다.
    assert node._mover.get_pose()[0] == pytest.approx(2.5)


# 일시 정지하면 그 자리에 멈추고, 재개하면 지나온 지점을 다시 가지 않는다.
def test_pause_and_resume(runner):
    node = runner.fake(FakeNavigationNode, travel_sec=0.5)
    feedback = []
    handle = send(runner, make_goal(['a', 'b', 'c']), feedback)
    assert wait_until(lambda: feedback and feedback[-1].current_waypoint_index == 1)
    time.sleep(0.1)  # 두 번째 지점으로 가는 중에 멈춘다.
    assert control(runner, Command.CMD_PAUSE).success
    before = node._mover.get_pose()
    time.sleep(0.7)  # 웨이포인트 하나를 이동하는 시간보다 오래 기다린다.
    assert node._mover.get_pose() == before
    assert control(runner, Command.CMD_RESUME).success
    _, result = finish(runner, handle)
    assert result.status == Result.STATUS_COMPLETED
    assert [item.current_waypoint_index for item in feedback] == [0, 1, 1, 2]


# 주행 중이거나 일시 정지 중일 때 정지하면 취소로 끝난다.
@pytest.mark.parametrize('pause_first', [False, True])
def test_stop(runner, pause_first):
    runner.fake(FakeNavigationNode, travel_sec=1.0)
    feedback = []
    handle = send(runner, make_goal(['a', 'b']), feedback)
    assert wait_until(lambda: feedback)
    if pause_first:
        assert control(runner, Command.CMD_PAUSE).success
    assert control(runner, Command.CMD_STOP).success
    _, result = finish(runner, handle)
    assert result.status == Result.STATUS_CANCELED
    assert result.unverified_zones == ['a', 'b']


# 액션 취소도 취소로 끝난다.
def test_cancel_action(runner):
    runner.fake(FakeNavigationNode, travel_sec=1.0)
    handle = send(runner, make_goal(['a']))
    runner.wait(handle.cancel_goal_async())
    status, result = finish(runner, handle)
    assert (status, result.status) == (GoalStatus.STATUS_CANCELED, Result.STATUS_CANCELED)


# 경로가 없을 때 일시 정지는 실패, 정지는 성공, 재개는 실패다.
def test_control_without_route(runner):
    runner.fake(FakeNavigationNode)
    assert not control(runner, Command.CMD_PAUSE).success
    assert control(runner, Command.CMD_STOP).success
    assert not control(runner, Command.CMD_RESUME).success


# 잘못된 경로와 이미 실행 중일 때의 새 경로는 거부한다. 도크 복귀도 같은 조건을 쓴다.
def test_reject_goal(runner):
    runner.fake(FakeNavigationNode, travel_sec=1.0)
    mismatch = make_goal(['a', 'b'])
    mismatch.zone_ids = ['a']
    for task in (Goal.TASK_SEARCH, Goal.TASK_RETURN_DOCK):
        mismatch.task_type = task
        for goal in (make_goal([], task), mismatch, make_goal(['a'], task, 'odom')):
            assert not send(runner, goal).accepted
    assert send(runner, make_goal(['a'])).accepted
    assert not send(runner, make_goal(['b'])).accepted


# 도크 복귀는 block_at의 영향을 받지 않고 block_return_dock으로만 막힌다.
@pytest.mark.parametrize('blocked, expected', [
    (False, Result.STATUS_COMPLETED),
    (True, Result.STATUS_BLOCKED),
])
def test_return_dock(runner, blocked, expected):
    runner.fake(FakeNavigationNode, travel_sec=0.1, block_at=0, block_return_dock=blocked)
    _, result = finish(runner, send(runner, make_goal(['dock'], Goal.TASK_RETURN_DOCK)))
    assert result.status == expected


# 정지 중에도 도킹 전 위치를 보내고, publish_pose를 끄면 멈춘다.
def test_pose_topic(runner):
    node = runner.fake(FakeNavigationNode)
    poses = []
    runner.client.create_subscription(RobotPose, '/robot1/robot_pose', poses.append, qos_profile_sensor_data)
    assert wait_until(lambda: len(poses) >= 5)
    assert (poses[0].robot_id, poses[0].header.frame_id, poses[0].is_localized) == ('robot1', 'map', True)
    assert (poses[0].map_pose.pose.position.x, poses[0].map_pose.pose.position.y) == node._mover.get_pose()[:2]
    node.set_parameters([Parameter('publish_pose', value=False)])
    time.sleep(0.3)  # 이미 보낸 메시지가 도착할 시간을 준다.
    count = len(poses)
    time.sleep(0.5)  # 켜져 있다면 5번 정도 왔을 시간이다.
    assert len(poses) == count


# 경로 확인은 받은 좌표를 그대로 돌려준다.
def test_validate_path(runner):
    runner.fake(FakeNavigationNode, enable_path_validator=True)
    request = ValidatePath.Request(raw_points=[Point(x=1.0, y=2.0)])
    response = runner.call(ValidatePath, '/navigation/validate_path', request)
    assert response.valid
    assert response.valid_waypoints[0].header.frame_id == 'map'
    assert response.valid_waypoints[0].pose.position == request.raw_points[0]


# 장애 주입: 위치 추정 해제를 알리고, 정지 실패를 주입하면 STOP이 실패한다.
def test_fault_injection(runner):
    node = runner.fake(FakeNavigationNode)
    poses = []
    runner.client.create_subscription(RobotPose, '/robot1/robot_pose', poses.append, qos_profile_sensor_data)
    assert wait_until(lambda: poses)
    node.set_parameters([Parameter('is_localized', value=False), Parameter('reject_stop', value=True)])
    assert wait_until(lambda: not poses[-1].is_localized)
    assert not control(runner, Command.CMD_STOP).success
    node.set_parameters([Parameter('reject_stop', value=False)])
    assert control(runner, Command.CMD_STOP).success


# 이름이 다른 노드가 같은 액션을 이미 제공하면 켜지지 않는다.
def test_refuse_existing_server(runner):
    other = runner.add(Node('renamed_robot'))
    server = ActionServer(other, ExecuteRoute, '/robot1/execute_route', lambda handle: Result())
    with pytest.raises(FakeStartError, match='/robot1/execute_route'):
        FakeNavigationNode(check_sec=3.0, namespace='/robot1')
    server.destroy()


# 가짜 노드를 켠 뒤에 다른 서버가 나타나도 찾아낸다.
def test_detect_late_server(runner):
    node = FakeNavigationNode(check_sec=0.0, namespace='/robot1')
    check_server_count(node, ['execute_route'], ['nav_control'], allowed=1)  # 자기 서버만 있으면 통과한다.
    server = ActionServer(runner.client, ExecuteRoute, '/robot1/execute_route', lambda handle: Result())
    time.sleep(0.5)  # 새 서버가 보일 시간을 준다.
    with pytest.raises(FakeStartError, match='/robot1/execute_route'):
        check_server_count(node, ['execute_route'], ['nav_control'], allowed=1)
    server.destroy()
    node.destroy_node()


# 관제처럼 클라이언트만 먼저 켜져 있으면 정상으로 켜진다.
def test_allow_existing_client(runner):
    ActionClient(runner.client, ExecuteRoute, '/robot1/execute_route')
    runner.client.create_client(NavControl, '/robot1/nav_control')
    time.sleep(0.5)  # 클라이언트가 보일 시간을 준다.
    runner.add(FakeNavigationNode(check_sec=1.0, namespace='/robot1'))
