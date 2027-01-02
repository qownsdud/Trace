"""관제의 이용객 명령(등록 6, 추적 7, 쉬기 0)을 받았을 때 관제로 나가는 상태를 본다. 로봇과 모델은 필요 없다.

가짜 웹캠은 test_follow_node.py의 것을 그대로 쓴다. 로봇과 섞이지 않게 막는 설정도 거기서 한다.
"""
# 이 줄이 가장 먼저 와야 한다. 불러올 때 로봇용 통신 설정을 지운다.
from test_follow_node import system, wait  # noqa: F401  system은 pytest가 이름으로 찾아 쓴다

import json
import time

import pytest
from std_msgs.msg import String
from trace_interfaces.srv import SetPerceptionMode
from trace_perception.follow import guide_reporter

REGISTER, TRACK, IDLE = 6, 7, 0


@pytest.fixture
def coordinator(system):  # noqa: F811
    """관제처럼 명령을 보내고 상태를 모은다."""
    webcam, finder, node, _ = system
    client = webcam.create_client(SetPerceptionMode, 'follow/set_mode')
    got = []
    webcam.create_subscription(String, 'perception/person_track_status', lambda m: got.append(json.loads(m.data)), 10)
    assert client.wait_for_service(5)

    def order(mode):
        """모드를 보내고 답을 기다린다. 그 전에 온 상태는 지운다."""
        got.clear()
        future = client.call_async(SetPerceptionMode.Request(mode=mode, mission_id='m1'))
        assert wait(future.done, 3)
    return order, got, webcam, finder, node


def test_nothing_is_sent_before_order(coordinator):
    """관제가 시키기 전에는 아무것도 보내지 않는다."""
    _, got, *_ = coordinator
    time.sleep(1.0)
    assert got == []


def test_register_then_track(coordinator):
    """한 명을 등록하고, 이용객이 없을 때와 다른 사람일 때를 구분해 보낸다."""
    order, got, _, finder, _ = coordinator
    finder.people = []  # 처음 잠깐 안 보여도 실패로 보내지 않는다
    order(REGISTER)
    time.sleep(0.6)
    assert got == []
    finder.people = ['guest']
    assert wait(lambda: got, 4)
    first = got[0]
    assert first['mission_id'] == 'm1' and first['target_locked'] and first['person_count'] == 1
    assert first['camera_ok'] and first['distance_m'] is None and 'registering' not in first
    order(TRACK)
    assert wait(lambda: got and got[-1]['detected'] and got[-1]['same_person'], 2)
    finder.people = ['other']
    assert wait(lambda: got[-1]['detected'] and not got[-1]['same_person'], 2)
    finder.people = []
    assert wait(lambda: not got[-1]['detected'] and got[-1]['camera_ok'], 2)


@pytest.mark.parametrize('people, count', [(['guest', 'other'], 2), ([], 0)])
def test_registration_failure_is_sent_once_and_can_retry(coordinator, people, count):
    """두 명이거나 아무도 없으면 실패를 한 번만 알리고, 다시 시키면 새로 등록한다."""
    order, got, _, finder, node = coordinator
    finder.people = people
    order(REGISTER)
    assert wait(lambda: got, 5)
    time.sleep(0.6)
    assert len(got) == 1 and not got[0]['target_locked'] and got[0]['person_count'] == count
    assert got[0]['fault_reason'] and node.guest is None
    finder.people = ['guest']
    order(REGISTER)
    assert wait(lambda: got, 4) and got[0]['target_locked']


def test_camera_loss_is_not_an_empty_scene(coordinator):
    """영상이 끊기면 카메라 오류로 보내고, 이어지면 다시 본다."""
    order, got, webcam, *_ = coordinator
    order(REGISTER)
    assert wait(lambda: got, 4)
    order(TRACK)
    webcam.on = False
    assert wait(lambda: got and not got[-1]['camera_ok'] and got[-1]['fault_reason'], 4)
    webcam.on = True
    assert wait(lambda: got[-1]['camera_ok'] and got[-1]['same_person'], 3)


def test_dead_camera_is_reported_at_registration(coordinator):
    """등록을 시켰는데 웹캠 영상이 아예 안 오면 카메라 오류로 한 번 알린다."""
    order, got, webcam, _, node = coordinator
    webcam.on = False
    order(REGISTER)
    assert wait(lambda: got, 4)
    time.sleep(0.6)
    assert len(got) == 1 and not got[0]['camera_ok'] and not got[0]['target_locked']
    assert node.image_sub is None


def test_guest_is_forgotten_at_end_or_silence(coordinator, monkeypatch):
    """쉬기를 받거나 관제가 조용해지면 이용객 정보를 지우고 보내기를 멈춘다."""
    order, got, _, _, node = coordinator
    order(REGISTER)
    assert wait(lambda: got, 4)
    order(IDLE)
    got.clear()
    time.sleep(0.6)
    assert got == [] and node.guest is None
    order(REGISTER)
    assert wait(lambda: got, 4)
    monkeypatch.setattr(guide_reporter, 'SILENT_SEC', 0.5)
    node.reporter.heard = time.monotonic()  # 관제의 소식을 한 번 들은 뒤 끊긴 것과 같다
    assert wait(lambda: node.guest is None, 3)
