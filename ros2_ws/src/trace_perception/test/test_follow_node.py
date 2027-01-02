"""가짜 웹캠 영상과 가짜 사람 찾기로 이용객 확인 노드 전체를 켜 본다. ROS는 필요하고 로봇과 모델은 필요 없다."""
import os
from pathlib import Path
import threading
import time

# 진짜 로봇과 섞이지 않게 막는다. ROS를 불러오기 전에 정해야 한다.
for name in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY',
             'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
    os.environ.pop(name, None)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '87'
ROBOT = 'testbot'

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trace_perception.follow.follow_logic import Person
from trace_perception.follow.follow_node import FollowNode

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'follow.yaml'
GUEST, OTHER = np.array([1.0, 0.0]), np.array([0.0, 1.0])


class FakeFinder:
    """정해 준 사람들이 보인다고 답한다. 상자의 왼쪽 끝으로 누구인지 구분한다."""

    def __init__(self):
        self.people = ['guest']

    def find(self, image):
        return [Person((10 if who == 'guest' else 200, 10, 300, 400), 0.9) for who in self.people]

    def feature(self, image, bbox):
        return GUEST if bbox[0] == 10 else OTHER


class FakeWebcam(Node):
    """웹캠 영상을 보내고 상태를 모은다."""

    def __init__(self):
        super().__init__('fake_webcam', namespace=ROBOT)
        self.on, self.states = True, []
        self.image = self.create_publisher(CompressedImage, 'webcam/image_raw/compressed', 5)
        self.create_subscription(String, 'follow/state', lambda m: self.states.append(m.data), 10)
        self.register = self.create_client(Trigger, 'follow/register')
        self.clear = self.create_client(Trigger, 'follow/clear')
        self.data = cv2.imencode('.jpg', np.full((480, 640, 3), 120, np.uint8))[1].tobytes()
        self.create_timer(0.1, self.send)

    def send(self):
        """영상 한 장을 보낸다."""
        if self.on:
            self.image.publish(CompressedImage(format='jpeg', data=self.data))

    def call(self, client):
        """관제처럼 서비스를 부르고 답을 받는다."""
        assert client.wait_for_service(5)
        future = client.call_async(Trigger.Request())
        assert wait(future.done, 12)
        return future.result()

    def sees(self, state, seconds):
        """정해진 시간 안에 그 상태가 오는지 본다."""
        return wait(lambda: self.states and self.states[-1] == state, seconds)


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
    """가짜 웹캠과 이용객 확인 노드를 함께 켜고, 시험이 끝나면 끈다."""
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG), '-p', 'lost_sec:=1.0', '-p', 'alert_sec:=3.0',
                     '-p', 'register_timeout_sec:=2.5', '-p', 'camera_start_sec:=1.5', '-p', f'log_csv:={tmp_path}/log.csv'])
    finder, webcam = FakeFinder(), FakeWebcam()
    node = FollowNode(finder=finder, namespace=ROBOT)
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    executor.add_node(webcam)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert webcam.register.wait_for_service(8)
    yield webcam, finder, node, tmp_path / 'log.csv'
    executor.shutdown()
    thread.join(3)
    node.destroy_node()
    webcam.destroy_node()
    rclpy.try_shutdown()


def test_waits_until_registered(system):
    """등록 전에는 IDLE이다."""
    webcam, _, _, _ = system
    assert webcam.sees('IDLE', 3)


def test_guest_leaves_and_returns(system):
    """이용객이 사라지면 STOP, ALERT가 되고 돌아오면 GO가 된다."""
    webcam, finder, _, log = system
    answer = webcam.call(webcam.register)
    assert answer.success, answer.message
    assert webcam.sees('GO', 3)
    finder.people = []
    assert webcam.sees('STOP', 3) and webcam.sees('ALERT', 4)
    finder.people = ['guest']
    assert webcam.sees('GO', 3)
    assert len(log.read_text(encoding='utf-8-sig').splitlines()) > 10


def test_other_person_is_not_the_guest(system):
    """다른 사람만 보이면 이용객이 없는 것으로 본다."""
    webcam, finder, _, _ = system
    assert webcam.call(webcam.register).success
    finder.people = ['other']
    assert webcam.sees('STOP', 3)
    finder.people = ['other', 'guest']
    assert webcam.sees('GO', 3)


def test_registration_fails_with_two_or_no_people(system):
    """두 명이거나 아무도 없으면 등록에 실패한다."""
    webcam, finder, node, _ = system
    finder.people = ['guest', 'other']
    assert not webcam.call(webcam.register).success
    finder.people = []
    assert not webcam.call(webcam.register).success
    assert node.guest is None


def test_camera_loss_is_not_reported_as_missing_person(system):
    """영상 끊김을 이용객이 사라진 것으로 착각하지 않는다."""
    webcam, _, _, _ = system
    assert webcam.call(webcam.register).success
    assert webcam.sees('GO', 3)
    webcam.on = False
    assert webcam.sees('CAMERA_LOST', 4)
    assert 'STOP' not in webcam.states
    assert not webcam.call(webcam.register).success
    webcam.on = True
    assert webcam.sees('GO', 4)


def test_clear_forgets_the_guest(system):
    """안내가 끝나면 이용객 정보를 지운다."""
    webcam, _, node, _ = system
    assert webcam.call(webcam.register).success
    assert webcam.call(webcam.clear).success
    assert node.guest is None and webcam.sees('IDLE', 3)


def test_camera_is_used_only_while_guiding(system):
    """쉬는 동안에는 웹캠 영상을 받지 않고, 등록할 때 받기 시작해 안내가 끝나면 멈춘다."""
    webcam, finder, node, _ = system

    def receivers():
        """웹캠 영상을 받는 곳의 수. 로봇의 webcam_pub.py도 이 수를 보고 보낼지 정한다."""
        return webcam.image.get_subscription_count()
    time.sleep(0.5)
    assert receivers() == 0 and node.last_image_time is None
    assert webcam.call(webcam.register).success and receivers() == 1
    assert webcam.call(webcam.clear).success
    assert wait(lambda: receivers() == 0, 3)
    assert webcam.sees('IDLE', 3) and 'CAMERA_LOST' not in webcam.states  # 안 받는 것을 고장으로 알리지 않는다
    finder.people = []
    assert not webcam.call(webcam.register).success  # 등록에 실패해도 그만 받는다
    assert wait(lambda: receivers() == 0, 3)


def test_late_first_image_is_waited_for(system):
    """등록을 시작한 뒤 첫 영상이 늦게 와도 기다리고, 끝내 안 오면 카메라 문제로 실패한다."""
    webcam, _, _, _ = system
    webcam.on = False
    threading.Timer(1.0, lambda: setattr(webcam, 'on', True)).start()
    assert webcam.call(webcam.register).success
    assert webcam.call(webcam.clear).success
    webcam.on = False
    answer = webcam.call(webcam.register)
    assert not answer.success and '웹캠' in answer.message
