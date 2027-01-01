"""가짜 비전 노드의 핵심 동작을 시험한다. 실제 비전 노드의 통과를 뜻하지 않는다."""
import os  # 구역 파일의 경로를 만든다.
import time  # 메시지가 오지 않는지 잠시 관찰한다.

from ament_index_python.packages import get_package_share_directory  # 설치된 구역 파일을 찾는다.
from geometry_msgs.msg import Point  # 거절 위치를 만든다.
import pytest  # 여러 값을 되풀이해 시험한다.
from rclpy.parameter import Parameter  # 실행 중에 값을 바꾼다.
from trace_interfaces.msg import DetectionEvent, GuardAlert, PerceptionStatus  # 비전 메시지다.
from trace_interfaces.srv import SetPerceptionMode  # 모드 변경 서비스다.
import yaml  # zones.yaml을 읽는다.

from conftest import wait_until  # 조건을 기다리는 도구다.
from trace_fakes.fake_perception_node import FakePerceptionNode  # 시험할 노드다.

# 서비스 요청 정의를 짧게 쓴다.
Mode = SetPerceptionMode.Request
# 물품이 있고 바로 발견하는 시험값이다. 위치는 지도 원점이다.
ITEM = {'has_item': True, 'detect_after_sec': 0.1, 'item_position': [0.0, 0.0]}


# 기능: 비전 모드를 바꾼다.
# 입력: Runner, 모드, 요청에 넣을 값. 출력: 성공 여부.
def set_mode(runner, mode, **values):
    request = Mode(mode=mode, mission_id='m1', **values)
    return runner.call(SetPerceptionMode, '/robot1/set_perception_mode', request).success


# 기능: 토픽을 받아 목록에 쌓는다.
# 입력: Runner, 메시지 종류, 토픽 이름. 출력: 받은 메시지 목록.
def listen(runner, kind, topic):
    messages = []
    runner.client.create_subscription(kind, f'/robot1/perception/{topic}', messages.append, 10)
    # 연결되기 전에 보낸 메시지를 놓치지 않게 기다린다.
    assert wait_until(lambda: runner.client.count_publishers(f'/robot1/perception/{topic}') > 0)
    time.sleep(0.3)
    return messages


# 탐색과 현장 재확인에서만 후보를 한 번 보낸다.
@pytest.mark.parametrize('mode, count', [
    (Mode.MODE_IDLE, 0),
    (Mode.MODE_PATROL, 0),
    (Mode.MODE_PATROL_PLUS_RESEARCH, 0),
    (Mode.MODE_ACTIVE_SEARCH, 1),
    (Mode.MODE_SPOT_VERIFY, 1),
    (Mode.MODE_GUARD, 0),
])
def test_detection_by_mode(runner, mode, count):
    runner.fake(FakePerceptionNode, **ITEM)
    events = listen(runner, DetectionEvent, 'detections')
    assert set_mode(runner, mode)
    time.sleep(0.8)  # 발견 시간 0.1초보다 충분히 길다.
    assert len(events) == count
    if count:
        event = events[0]
        assert (event.robot_id, event.mission_id, event.mode, event.zone_id) == ('robot1', 'm1', mode, 'zone_a')
        assert event.candidate_id and event.header.frame_id == 'map'
        assert bytes(event.snapshot_jpeg.data[:2]) == b'\xff\xd8'  # JPEG 파일의 시작 표시


# 모드를 다시 설정하면 새로운 ID로 후보를 다시 보낸다.
def test_restart_detection(runner):
    runner.fake(FakePerceptionNode, **ITEM)
    events = listen(runner, DetectionEvent, 'detections')
    for count in (1, 2):
        assert set_mode(runner, Mode.MODE_ACTIVE_SEARCH)
        assert wait_until(lambda: len(events) == count)
    assert events[0].candidate_id != events[1].candidate_id


# 거절 위치 60cm 안과 탐색 구역 밖의 물품은 보내지 않는다.
@pytest.mark.parametrize('values, count', [
    ({'rejected_points': [Point(x=0.59)]}, 0),
    ({'rejected_points': [Point(x=0.61)]}, 1),
    ({'active_zones': ['zone_b']}, 0),
    ({'active_zones': ['zone_b', 'zone_a']}, 1),
])
def test_detection_conditions(runner, values, count):
    runner.fake(FakePerceptionNode, **ITEM)
    events = listen(runner, DetectionEvent, 'detections')
    assert set_mode(runner, Mode.MODE_ACTIVE_SEARCH, **values)
    time.sleep(0.6)
    assert len(events) == count


# 위치를 정하지 않으면 물품은 방 안 지점에 놓인다. 방 밖인 안전 도착 지점이면 안 된다.
@pytest.mark.parametrize('zone_id', ['zone_a', 'zone_b'])
def test_default_position_is_inside_room(runner, zone_id):
    path = os.path.join(get_package_share_directory('trace_bringup'), 'config', 'zones.yaml')
    with open(path, encoding='utf-8') as stream:
        zone = next(zone for zone in yaml.safe_load(stream)['zones'] if zone['zone_id'] == zone_id)
    inside, outside = zone['search_waypoints'][-1], zone['safe_arrival_pose']
    runner.fake(FakePerceptionNode, has_item=True, detect_after_sec=0.1, item_zone=zone_id)
    events = listen(runner, DetectionEvent, 'detections')
    assert set_mode(runner, Mode.MODE_ACTIVE_SEARCH)
    assert wait_until(lambda: events)
    position = (events[0].object_pose.x, events[0].object_pose.y)
    assert position == pytest.approx((inside['x'], inside['y']))
    assert position != pytest.approx((outside['x'], outside['y']))


# 기본값에서는 물품을 찾지 않는다.
def test_no_item_by_default(runner):
    runner.fake(FakePerceptionNode, detect_after_sec=0.1)
    events = listen(runner, DetectionEvent, 'detections')
    assert set_mode(runner, Mode.MODE_ACTIVE_SEARCH)
    time.sleep(0.6)
    assert events == []


# 지키기에서 미확인과 다시 확인을 한 번씩 알린다.
def test_guard_alert(runner):
    runner.fake(FakePerceptionNode, guard_missing_after_sec=0.2, guard_recover_after_sec=0.3)
    alerts = listen(runner, GuardAlert, 'guard_alert')
    assert set_mode(runner, Mode.MODE_GUARD)
    assert wait_until(lambda: len(alerts) == 2)
    time.sleep(0.5)  # 같은 알림을 되풀이하지 않는지 본다.
    assert [alert.is_missing for alert in alerts] == [True, False]
    assert alerts[0].reason == 'OCCLUDED_OR_NOT_DETECTED'
    assert alerts[1].missing_duration_sec > alerts[0].missing_duration_sec


# 장애 주입: 오류 코드를 넣으면 상태에 싣고, 비우면 정상으로 돌아온다.
def test_error_code_injection(runner):
    node = runner.fake(FakePerceptionNode)
    statuses = listen(runner, PerceptionStatus, 'status')
    for code in ('ERR_CAMERA_LOST', ''):
        node.set_parameters([Parameter('error_code', value=code)])
        statuses.clear()
        assert wait_until(lambda: statuses and statuses[-1].error_code == code)


# 상태에 바뀐 모드가 보이고, 알 수 없는 모드는 이전 모드를 바꾸지 않는다.
def test_status_and_unknown_mode(runner):
    node = runner.fake(FakePerceptionNode)
    statuses = listen(runner, PerceptionStatus, 'status')
    assert set_mode(runner, Mode.MODE_GUARD)
    assert not set_mode(runner, 99)
    statuses.clear()
    assert wait_until(lambda: statuses)
    assert (statuses[0].mode, statuses[0].error_code) == (Mode.MODE_GUARD, '')
    # publish_status를 끄면 1Hz 발행이 멈춘다.
    node.set_parameters([Parameter('publish_status', value=False)])
    time.sleep(0.2)
    count = len(statuses)
    time.sleep(1.5)
    assert len(statuses) == count
