"""순찰의 거르기가 노드 안에서 순찰에만 쓰이는지 가짜 로봇으로 본다. 로봇과 GPU는 필요 없다.

가짜 로봇은 test_node_with_fake_camera.py의 것을 그대로 쓴다. 로봇과 섞이지 않게 막는 설정도 거기서 한다.
"""
# 이 줄이 가장 먼저 와야 한다. 불러올 때 로봇용 통신 설정을 지운다.
from test_node_with_fake_camera import system, wait  # noqa: F401  system은 pytest가 이름으로 찾아 쓴다

from geometry_msgs.msg import Point
import pytest
from rclpy.qos import QoSProfile, ReliabilityPolicy
from trace_interfaces.msg import RobotPose
from trace_perception.item.mode_logic import Item

CENTER = (302, 302, 402, 402)  # 가짜 물품의 상자. 지도 (3.0, 3.5)에 있다


def scene(detector, *things):
    """탐지기가 늘 같은 물품들을 답하게 한다. things: (이름, 상자)."""
    def detect(image, names):
        detector.calls += 1
        return [Item(label, 0.9, box) for label, box in things]
    detector.calls, detector.detect = 0, detect


def sent_names(robot):
    """관제가 받은 물품 이름들."""
    return [event.label for event in robot.got['detections']]


def test_patrol_sends_output_name(system):  # noqa: F811
    """찾는 말(smartphone)이 아니라 정한 이름(phone)으로 보내고, 사람과 독은 보내지 않는다."""
    robot, detector, _ = system
    scene(detector, ('smartphone', CENTER), ('person', (0, 0, 100, 600)), ('robot charging dock', (550, 300, 700, 400)))
    assert robot.set_mode(1).success
    assert wait(lambda: detector.calls >= 7, 6)
    assert sent_names(robot) == ['phone']


@pytest.mark.parametrize('blocker', ['robot docking station', 'person'])
def test_patrol_drops_item_on_dock_or_person(system, blocker):  # noqa: F811
    """독 상자 안의 물품과 사람과 같은 거리의 물품은 순찰에서 보내지 않는다."""
    robot, detector, _ = system
    scene(detector, ('backpack', CENTER), (blocker, (290, 290, 410, 410)))
    assert robot.set_mode(1).success
    assert wait(lambda: detector.calls >= 7, 6)
    assert robot.got['detections'] == []


@pytest.mark.parametrize('mode', [3, 4])
def test_search_does_not_use_patrol_filters(system, mode):  # noqa: F811
    """탐색과 재확인은 거르지 않고, 이름도 바꾸지 않는다."""
    robot, detector, _ = system
    scene(detector, ('smartphone', CENTER), ('robot docking station', (290, 290, 410, 410)),
          ('person', (290, 290, 410, 410)))
    assert robot.set_mode(mode, text_prompts=['smartphone'], target_point=Point(x=3.0, y=3.5)).success
    assert wait(lambda: robot.got['detections'], 5)
    assert sent_names(robot) == ['smartphone']


def test_guard_does_not_use_patrol_filters(system):  # noqa: F811
    """지키기는 물품이 독이나 사람과 겹쳐 있어도 보이는 것으로 본다."""
    robot, detector, _ = system
    scene(detector, ('bag', CENTER), ('person', (290, 290, 410, 410)), ('robot docking station', (290, 290, 410, 410)))
    assert robot.set_mode(5, text_prompts=['bag'], target_point=Point(x=3.0, y=3.5)).success
    assert wait(lambda: detector.calls >= 8, 6)  # 안 보이는 것으로 세면 1초 뒤에 알림이 온다
    assert robot.got['guard_alert'] == []


@pytest.mark.parametrize('place, expected', [((3.0, 3.5), []), ((3.0, 4.5), ['backpack'])])
def test_patrol_uses_other_robot_pose(system, place, expected):  # noqa: F811
    """상대 로봇이 물품 자리에 있으면 보내지 않고, 1m 떨어져 있으면 보낸다."""
    robot, detector, vision = system
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = robot.create_publisher(RobotPose, '/robot2/robot_pose', qos)

    def send_pose():
        """robot2의 위치를 로봇처럼 계속 보낸다."""
        message = RobotPose(robot_id='robot2', is_localized=True, position_covariance=0.005)
        message.header.stamp = robot.get_clock().now().to_msg()
        message.map_pose.header.frame_id = 'map'
        message.map_pose.pose.position.x, message.map_pose.pose.position.y = place
        publisher.publish(message)
    robot.create_timer(0.07, send_pose)
    assert wait(lambda: vision.other_robots.poses, 5)
    scene(detector, ('backpack', CENTER))
    assert robot.set_mode(1).success
    assert wait(lambda: detector.calls >= 7, 6)
    assert sent_names(robot) == expected
