"""가짜 카메라, 가짜 TF, 가짜 탐지기로 노드 전체를 켜 본다. ROS는 필요하고 로봇과 GPU는 필요 없다.

로봇은 지도 (3, 2)에서 위쪽(+y)을 보고, 물품은 카메라 1.5m 앞 한가운데 있다. 정답은 (3.0, 3.5)이다.
"""
import os
from pathlib import Path
import threading
import time

# 진짜 로봇과 절대 섞이지 않게 막는다. ROS를 불러오기 전에 정해야 한다.
# 이 노트북 안에서만 통신하고, 로봇용 discovery server 설정은 이 시험에서만 지운다.
for name in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY',
             'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
    os.environ.pop(name, None)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '87'
ROBOT = 'testbot'  # robot1, robot2와 다른 이름

import cv2
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage
from tf2_msgs.msg import TFMessage
from trace_interfaces.msg import DetectionEvent, GuardAlert, PerceptionStatus
from trace_interfaces.srv import SetPerceptionMode
from trace_perception.item.mode_logic import Item
from trace_perception.item.perception_node import PerceptionNode

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'perception.yaml'
Mode = SetPerceptionMode.Request


class FakeDetector:
    """영상 가운데에 요청한 첫 번째 물품이 있다고 답한다."""

    def __init__(self):
        self.visible, self.fail, self.calls = True, False, 0

    def detect(self, image, names):
        self.calls += 1
        if self.fail:
            raise RuntimeError('일부러 낸 오류')
        return [Item(names[0], 0.9, (302, 302, 402, 402))] if self.visible else []


class FakeRobot(Node):
    """로봇이 보내는 영상과 TF를 흉내 내고, 비전이 보낸 것을 모은다."""

    def __init__(self):
        super().__init__('fake_robot', namespace=ROBOT)
        self.camera_on, self.tf_on = True, True
        self.color = self.create_publisher(CompressedImage, 'oakd/rgb/image_raw/compressed', 5)
        self.depth = self.create_publisher(CompressedImage, 'oakd/stereo/image_raw/compressedDepth', 5)
        self.infos = [self.create_publisher(CameraInfo, f'oakd/{name}/camera_info', 5) for name in ('rgb', 'stereo')]
        self.tf = self.create_publisher(TFMessage, 'tf', 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = self.create_publisher(TFMessage, 'tf_static', latched)
        self.map = self.create_publisher(OccupancyGrid, 'map', latched)
        self.got = {'detections': [], 'guard_alert': [], 'status': []}
        for name, kind in (('detections', DetectionEvent), ('guard_alert', GuardAlert), ('status', PerceptionStatus)):
            self.create_subscription(kind, 'perception/' + name, self.got[name].append, 10)
        self.client = self.create_client(SetPerceptionMode, 'set_perception_mode')
        image = np.full((704, 704, 3), 120, np.uint8)
        self.color_bytes = cv2.imencode('.jpg', image)[1].tobytes()
        self.depth_bytes = bytes(12) + cv2.imencode('.png', np.full((704, 704), 1500, np.uint16))[1].tobytes()
        # 광학 기준(오른쪽, 아래, 앞)을 로봇 기준(앞, 왼쪽, 위)으로 돌린다.
        self.tf_static.publish(TFMessage(transforms=[
            self.transform('base_link', 'camera', (0.0, 0.0, 0.2), (-0.5, 0.5, -0.5, 0.5))]))
        self.create_timer(0.1, self.send_images)
        self.create_timer(0.05, self.send_tf)

    def transform(self, parent, child, xyz, quaternion):
        """좌표 기준 두 개 사이의 위치와 회전을 메시지로 만든다."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = quaternion
        return t

    def send_map(self, width, height):
        """(0, 0)에서 시작하는 빈 바닥 지도를 보낸다. 한 칸은 0.1m다."""
        message = OccupancyGrid(data=[0] * (width * height))
        message.info.width, message.info.height, message.info.resolution = width, height, 0.1
        message.info.origin.orientation.w = 1.0
        self.map.publish(message)

    def send_tf(self):
        """로봇이 지도 (3, 2)에서 위쪽을 본다고 알린다."""
        if self.tf_on:
            s = 0.5 ** 0.5
            self.tf.publish(TFMessage(transforms=[
                self.transform('map', 'odom', (3.0, 2.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
                self.transform('odom', 'base_link', (0.0, 0.0, 0.0), (0.0, 0.0, s, s))]))

    def send_images(self):
        """카메라 정보와 영상 한 쌍을 같은 시각으로 보낸다."""
        if not self.camera_on:
            return
        stamp = self.get_clock().now().to_msg()
        for publisher in self.infos:
            info = CameraInfo(width=704, height=704, distortion_model='plumb_bob', d=[0.0] * 5,
                              k=[564.6, 0.0, 352.0, 0.0, 564.6, 352.0, 0.0, 0.0, 1.0])
            info.header.frame_id, info.header.stamp = 'camera', stamp
            publisher.publish(info)
        for publisher, form, data in ((self.color, 'jpeg', self.color_bytes),
                                      (self.depth, '16UC1; compressedDepth png', self.depth_bytes)):
            message = CompressedImage(format=form, data=data)
            message.header.frame_id, message.header.stamp = 'camera', stamp
            publisher.publish(message)

    def set_mode(self, mode, **fields):
        """관제처럼 모드 명령을 보내고 답을 받는다."""
        assert self.client.wait_for_service(5)
        future = self.client.call_async(Mode(mode=mode, mission_id='m1', **fields))
        assert wait(future.done, 3)
        return future.result()


def wait(condition, seconds):
    """조건이 맞을 때까지 기다린다. 시간 안에 맞으면 True."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def system(tmp_path):
    """가짜 로봇과 비전 노드를 함께 켜고, 시험이 끝나면 끈다."""
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG), '-p', 'guard_missing_sec:=1.0',
                     '-p', 'camera_timeout_sec:=1.5', '-p', f'log_csv:={tmp_path}/{{robot}}.csv'])
    global LOG
    LOG = tmp_path / f'{ROBOT}.csv'
    detector, robot = FakeDetector(), FakeRobot()
    vision = PerceptionNode(detector=detector, namespace=ROBOT)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(vision)
    executor.add_node(robot)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert wait(lambda: vision.last_pair_time is not None, 8)
    time.sleep(0.5)
    yield robot, detector, vision
    executor.shutdown()
    thread.join(3)
    vision.destroy_node()
    robot.destroy_node()
    rclpy.try_shutdown()


def test_idle_reports_status_without_running_model(system):
    """쉬는 중에는 모델을 돌리지 않고 상태만 보낸다."""
    robot, detector, _ = system
    assert wait(lambda: any(s.error_code == '' for s in robot.got['status']), 4)
    assert robot.got['status'][-1].mode == 0 and detector.calls == 0


def test_search_sends_position_and_photo_then_idles(system):
    """탐색은 맞는 위치와 사진을 한 번 보내고 쉰다."""
    robot, detector, _ = system
    assert robot.set_mode(3, text_prompts=['black bag']).success
    assert wait(lambda: robot.got['detections'], 4)
    event = robot.got['detections'][0]
    assert (event.label, event.mission_id, event.mode, event.robot_id) == ('black bag', 'm1', 3, ROBOT)
    assert abs(event.object_pose.x - 3.0) < 0.02 and abs(event.object_pose.y - 3.5) < 0.02
    photo = cv2.imdecode(np.frombuffer(event.snapshot_jpeg.data, np.uint8), cv2.IMREAD_COLOR)
    assert photo.shape[:2] == (140, 140)  # 100픽셀 상자 + 사방 20%
    sent = [line.split(',') for line in LOG.read_text(encoding='utf-8-sig').splitlines()][-1]
    assert sent[4] == 'black bag' and sent[10] == '1'
    assert [float(value) for value in sent[7:10]] == pytest.approx([1.5, 3.0, 3.5], abs=0.02)  # 깊이, 지도 x, y
    calls = detector.calls
    time.sleep(1)
    assert len(robot.got['detections']) == 1 and detector.calls <= calls + 1  # 하나 보내고 쉰다


def test_item_seen_in_two_frames_is_not_sent(system):
    """두 장에만 보인 물품은 보내지 않는다."""
    robot, detector, _ = system
    detector.visible = False
    assert robot.set_mode(3, text_prompts=['bag']).success
    detector.calls = 0
    real = detector.detect

    def two_frames_only(image, names):
        detector.visible = detector.calls < 2
        return real(image, names)
    detector.detect = two_frames_only
    assert wait(lambda: detector.calls >= 7, 5)
    assert robot.got['detections'] == []


def test_rejected_place_is_not_sent_again(system):
    """'아니요'를 받은 위치의 물품은 보내지 않는다."""
    robot, detector, _ = system
    assert robot.set_mode(3, text_prompts=['bag'], rejected_points=[Point(x=3.2, y=3.5)]).success
    assert wait(lambda: detector.calls >= 4, 4)
    assert robot.got['detections'] == []


def test_item_outside_map_is_not_sent(system):
    """지도 밖의 물품은 안 보내고, 지도 안이면 보낸다. 물품은 (3.0, 3.5)에 있다."""
    robot, detector, vision = system
    robot.send_map(50, 30)  # 세로 3m까지인 지도라 물품은 50cm 밖이다
    assert wait(lambda: vision.map_area.inside is not None, 3)
    assert robot.set_mode(3, text_prompts=['bag']).success
    assert wait(lambda: detector.calls >= 6, 5)
    assert robot.got['detections'] == []
    robot.send_map(50, 50)  # 물품까지 들어가는 지도
    assert wait(lambda: robot.got['detections'], 5)


def test_patrol_keeps_running_but_sends_once(system):
    """순찰은 보낸 뒤에도 계속 찾지만 같은 것을 또 보내지 않는다."""
    robot, detector, _ = system
    assert robot.set_mode(1).success
    assert wait(lambda: robot.got['detections'], 5)
    calls = detector.calls
    assert wait(lambda: detector.calls >= calls + 6, 5)  # 보낸 뒤에도 계속 찾는다
    assert len(robot.got['detections']) == 1


def test_guard_alerts_when_item_disappears(system):
    """사라짐, 다시 보임, 또 사라짐을 차례로 알린다."""
    robot, detector, _ = system
    assert robot.set_mode(5, text_prompts=['bag'], target_point=Point(x=3.0, y=3.5)).success
    time.sleep(2)
    assert robot.got['guard_alert'] == []
    detector.visible = False
    assert wait(lambda: robot.got['guard_alert'], 4)
    assert robot.got['guard_alert'][0].is_missing and robot.got['guard_alert'][0].missing_duration_sec > 1.0
    time.sleep(1.5)
    assert len(robot.got['guard_alert']) == 1
    detector.visible = True
    assert wait(lambda: len(robot.got['guard_alert']) == 2, 3)
    assert not robot.got['guard_alert'][1].is_missing
    detector.visible = False
    assert wait(lambda: len(robot.got['guard_alert']) == 3, 4)
    assert robot.got['guard_alert'][2].is_missing


def test_bad_commands_are_refused_and_mode_stays(system):
    """잘못된 명령은 거부하고 이전 모드를 그대로 둔다."""
    robot, _, vision = system
    assert robot.set_mode(1).success
    assert not robot.set_mode(3).success  # 이름이 없음
    assert not robot.set_mode(2).success  # 쓰지 않는 모드
    assert not robot.set_mode(99).success
    assert vision.request.mode == 1


def test_camera_loss_and_model_failure_are_reported(system):
    """모델 오류와 영상 끊김을 상태로 알린다."""
    robot, detector, _ = system
    detector.fail = True
    robot.set_mode(1)
    assert wait(lambda: any(s.error_code == 'ERR_DETECTOR_FAILURE' for s in robot.got['status']), 4)
    robot.camera_on = False
    assert wait(lambda: robot.got['status'][-1].error_code == 'ERR_CAMERA_LOST', 5)


def test_without_tf_nothing_wrong_is_sent(system):
    """로봇 위치를 모르면 틀린 좌표를 보내지 않는다."""
    robot, detector, vision = system
    robot.tf_on = False
    vision.transforms.buffer.clear()
    robot.set_mode(3, text_prompts=['bag'])
    assert wait(lambda: detector.calls >= 3, 4)
    assert robot.got['detections'] == []
