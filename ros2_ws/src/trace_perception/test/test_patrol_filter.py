"""순찰에서만 쓰는 거르기를 시험한다. 가짜 Depth로 바닥과 물건을 만들며 로봇과 GPU는 필요 없다.

거르기마다 '빼야 할 때'와 '남겨야 할 때'를 함께 본다.
"""
from math import radians
from pathlib import Path
from types import SimpleNamespace as Fake

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.time import Time
from trace_interfaces.msg import RobotPose
from trace_perception.item.depth_localization.localization import RobotTransforms
from trace_perception.item.detector import Detector, head_word
from trace_perception.item.frame_builder import Frame
from trace_perception.item.mode_logic import Item
from trace_perception.item.patrol_filter import camera_to_base, covered, OtherRobots, PatrolFilter, read_names
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'perception.yaml'
SIZE, FOCAL, CAMERA_HEIGHT = 704, 1026.5, 0.24  # 영상 크기, 초점거리(픽셀), 카메라 높이(m)
STAMP = 5_000_000_000  # 시험 영상을 찍은 시각(ns)


def config(**changes):
    """perception.yaml의 실제 값을 쓴다. 시험에만 다른 값이 필요하면 changes로 바꾼다."""
    values = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))['/**']['ros__parameters']
    return Fake(**{**values, **changes})


def camera_pose():
    """바닥에서 24cm 위에 달려 앞을 똑바로 보는 카메라의 위치."""
    pose = TransformStamped()
    pose.transform.translation.z = CAMERA_HEIGHT
    r = pose.transform.rotation
    r.x, r.y, r.z, r.w = -0.5, 0.5, -0.5, 0.5
    return pose


def transforms(pose='기본', pitch=0.0):
    """정해 둔 카메라 위치를 답하는 가짜 TF. pose가 None이면 위치를 모르는 때다."""
    pose = camera_pose() if pose == '기본' else pose
    return Fake(at_capture=lambda frame, stamp: (pose, None, ''), optical_rotation_rad=radians(-pitch))


def frame(*things, floor=True, unknown=()):
    """바닥만 있는 Depth 위에 물건을 놓는다. things: (상자, 거리 m), unknown: 거리를 모르는 상자들."""
    rows = np.arange(SIZE, dtype=float)[:, None] - SIZE / 2  # 영상 한가운데에서 아래로 몇 픽셀인지
    with np.errstate(divide='ignore'):
        depth = np.where(rows > 0, CAMERA_HEIGHT * FOCAL / rows, 0.0)  # 아래로 볼수록 바닥이 가깝다
    depth = np.repeat(depth, SIZE, axis=1) if floor else np.zeros((SIZE, SIZE))
    depth[depth > 9] = 0  # 너무 먼 곳은 거리를 모른다
    for (x1, y1, x2, y2), distance in things:
        depth[y1:y2, x1:x2] = distance
    for x1, y1, x2, y2 in unknown:
        depth[y1:y2, x1:x2] = 0
    depth = np.round(depth * 1000).astype(np.uint16)  # 로봇처럼 mm 정수로 바꾼다
    columns, lines = np.meshgrid(np.arange(SIZE, dtype=np.float32), np.arange(SIZE, dtype=np.float32))
    matrix = np.array([[FOCAL, 0, SIZE / 2], [0, FOCAL, SIZE / 2], [0, 0, 1]])
    return Frame(depth, depth >= 200, matrix, (SIZE, SIZE), (columns, lines), STAMP, STAMP, {'frame': 'camera'})


def box_at(distance, bottom, height=0.2, width=0.3, side=0.0):
    """distance(m) 앞, 바닥에서 bottom(m) 위에 놓인 물건이 영상에서 차지하는 상자."""
    down = (CAMERA_HEIGHT - bottom) * FOCAL / distance + SIZE / 2  # 물건 아래쪽의 픽셀 줄
    left = (side - width / 2) * FOCAL / distance + SIZE / 2
    return (int(left), int(down - height * FOCAL / distance), int(left + width * FOCAL / distance), int(down))


def thing(label, box, with_mask=True):
    """시험용 물품. with_mask가 False면 지갑·여권 모델처럼 상자만 있다."""
    mask = None
    if with_mask:
        mask = np.zeros((SIZE, SIZE), bool)
        mask[box[1]:box[3], box[0]:box[2]] = True
    return Item(label, 0.9, box, mask=mask)


def kept(items, persons=(), scene=None, tf=None):
    """사람과 높이 거르기를 지나고 남은 물품의 이름."""
    result = PatrolFilter(config()).drop_unlikely(list(items), list(persons), scene, tf or transforms())
    return [item.label for item in result]


# ---------------------------------------------------------------- 이름
def test_names_are_read_and_old_names_stay():
    """찾는 말을 보낼 이름으로 바꾸고, 전부터 쓰던 여섯 이름은 그대로 둔다."""
    assert read_names(['bag', 'smartphone=phone', ' tote bag = shopping_bag ']) == {
        'bag': 'bag', 'smartphone': 'phone', 'tote bag': 'shopping_bag'}
    names = read_names(config().patrol_names)
    for old in ('backpack', 'handbag', 'suitcase', 'laptop', 'wallet', 'passport'):
        assert names[old] == old


def test_only_wallet_and_passport_go_to_learned_model():
    """학습한 모델은 지갑과 여권만 맡고, YOLOE에는 지갑과 여권이 들어가지 않는다."""
    asked = {}
    detector = Detector.__new__(Detector)  # 모델 파일을 읽지 않고 나누는 부분만 시험한다
    detector.learned = {'wallet', 'passport'}
    detector._run_yoloe = lambda image, names: asked.update(yoloe=names) or []
    detector._run_finetuned = lambda image, names: asked.update(learned=names) or []
    detector.detect(None, list(read_names(config().patrol_names)))
    assert asked['learned'] == ['wallet', 'passport']
    assert 'smartphone' in asked['yoloe'] and 'person' in asked['yoloe']
    assert not {'wallet', 'passport', 'purse'} & {head_word(name) for name in asked['yoloe']}


def test_sort_separates_person_and_dock():
    """사람과 충전 독은 물품에서 빠지고, 나머지는 보낼 이름으로 바뀐다."""
    words = ('smartphone', 'person', 'robot charging dock', 'wallet')
    found = [thing(name, (at * 20, 0, at * 20 + 10, 10)) for at, name in enumerate(words)]  # 서로 떨어진 상자
    items, persons, docks = PatrolFilter(config()).sort(found)
    assert [item.label for item in items] == ['phone', 'wallet']
    assert len(persons) == 1 and len(docks) == 1


def test_wallet_called_dock_or_power_bank_is_sent_once():
    """YOLOE가 지갑을 독이나 보조 배터리라고도 부르면 지갑 하나만 남긴다. 12월 31일 녹화에서 실제로 나온 경우다."""
    patrol, box, almost = PatrolFilter(config()), (300, 400, 380, 430), (302, 402, 384, 431)
    found = [thing('robot docking station', almost), thing('power bank', almost), thing('wallet', box, False)]
    items, _, docks = patrol.sort(found)
    assert [item.label for item in patrol.drop_docks(items, docks)] == ['wallet']


def test_other_items_near_wallet_or_on_dock_keep_normal_rules():
    """지갑 옆이나 지갑보다 훨씬 큰 물품은 남기고, 진짜 독 안의 지갑은 뺀다."""
    patrol, wallet = PatrolFilter(config()), (300, 400, 380, 430)
    found = [thing('smartphone', (390, 400, 470, 430)), thing('backpack', (250, 250, 450, 450)), thing('wallet', wallet, False)]
    assert [item.label for item in patrol.sort(found)[0]] == ['phone', 'backpack', 'wallet']
    items, _, docks = patrol.sort([thing('robot charging dock', (250, 300, 450, 450)), thing('wallet', wallet, False)])
    assert patrol.drop_docks(items, docks) == []


# ---------------------------------------------------------------- 충전 독
def test_item_inside_dock_box_is_dropped():
    """독 상자 안에 80% 이상 들어간 상자는 빼고 이유를 알린다."""
    told = []
    dock = thing('__dock__', (100, 100, 200, 200))
    assert covered((90, 100, 140, 200), dock.bbox) == 0.8  # 기준과 똑같은 값도 뺀다
    items = [thing('suitcase', (110, 110, 190, 190)), thing('bag', (90, 100, 140, 200))]
    assert PatrolFilter(config(), told.append).drop_docks(items, [dock]) == []
    assert len(told) == 2 and '충전 독' in told[0]


def test_item_beside_dock_stays():
    """독 옆에 있거나 조금만 겹친 물품, 독보다 큰 물품은 남긴다."""
    dock = thing('__dock__', (100, 100, 200, 200))
    items = [thing('bag', (88, 100, 138, 200)), thing('bag', (300, 100, 350, 200)), thing('bag', (50, 50, 300, 300))]
    assert PatrolFilter(config()).drop_docks(items, [dock]) == items
    assert PatrolFilter(config()).drop_docks(items, []) == items  # 독이 안 보일 때


# ---------------------------------------------------------------- 사람이 든 물품
@pytest.mark.parametrize('with_mask', [True, False])
def test_held_item_is_dropped(with_mask):
    """사람과 겹치고 거리도 비슷하면 뺀다. 지갑처럼 상자만 있어도 같다."""
    person, bag = (250, 50, 450, 500), (430, 410, 520, 505)  # 가방은 사람 상자 옆으로 나와 있고 바닥에 가깝다
    scene = frame((person, 1.6), (bag, 1.5))
    assert kept([thing('wallet', bag, with_mask)], scene=scene) == ['wallet']  # 사람이 없으면 높이로는 안 빠진다
    assert kept([thing('wallet', bag, with_mask)], [thing('__person__', person)], scene) == []


def test_item_away_from_person_stays():
    """사람과 떨어져 있거나, 겹쳐 보여도 거리가 25cm 넘게 차이 나면 남긴다."""
    person, far_side = (50, 50, 200, 420), box_at(1.5, 0.0, side=0.25)
    scene = frame((person, 1.5), (far_side, 1.5))
    assert kept([thing('bag', far_side)], [thing('__person__', person)], scene) == ['bag']
    front = box_at(1.2, 0.0)  # 2m 뒤에 선 사람 앞의 바닥에 놓인 가방
    behind = thing('__person__', (250, 50, 450, 470))
    behind.mask[front[1]:front[3], front[0]:front[2]] = False  # 가방에 가려진 부분은 사람의 모양이 아니다
    scene = frame((behind.bbox, 2.0), (front, 1.2))
    assert kept([thing('bag', front)], [behind], scene) == ['bag']


def test_item_near_person_stays_when_depth_is_unknown():
    """사람과 겹쳐도 어느 한쪽의 거리를 모르면 남긴다."""
    person, bag = (250, 50, 430, 500), (430, 410, 520, 505)  # 맞닿아 있지만 픽셀은 겹치지 않는다
    items, people = [thing('bag', bag)], [thing('__person__', person)]
    assert kept(items, people, frame((person, 1.6), (bag, 1.5))) == []  # 둘 다 알면 뺀다
    for hidden in (person, bag):
        assert kept(items, people, frame((person, 1.6), (bag, 1.5), unknown=[hidden])) == ['bag']


# ---------------------------------------------------------------- 바닥에서 떨어진 물품
@pytest.mark.parametrize('with_mask', [True, False])
@pytest.mark.parametrize('distance', [1.0, 1.5, 2.0])
def test_height_above_floor(distance, with_mask):
    """바닥에 놓인 것과 5cm 떠 있는 것은 남기고, 15cm와 45cm 위에 있는 것은 뺀다."""
    for bottom, stays in ((0.0, True), (0.05, True), (0.15, False), (0.45, False)):
        box = box_at(distance, bottom)
        box = box[0], max(0, box[1]), box[2], box[3]  # 높이 있는 물건은 영상 위로 나갈 수 있다
        found = kept([thing('laptop', box, with_mask)], scene=frame((box, distance)))
        assert found == (['laptop'] if stays else []), (distance, bottom)


def test_flat_item_on_floor_stays():
    """거의 두께가 없어 바닥과 거리가 같은 지갑·여권은 남긴다."""
    for top, bottom in ((470, 500), (520, 570)):  # 약 2m와 1.3m 앞의 바닥
        assert kept([thing('passport', (320, top, 390, bottom), with_mask=False)], scene=frame()) == ['passport']


def test_height_is_not_used_when_it_cannot_be_measured():
    """높이 있어도, 거리나 바닥이나 카메라 위치를 모르면 남긴다."""
    box = box_at(1.5, 0.45)
    box = box[0], max(0, box[1]), box[2], box[3]
    bag = [thing('bag', box)]
    assert kept(bag, scene=frame((box, 1.5))) == []  # 모두 알면 뺀다
    assert kept(bag, scene=frame((box, 1.5), unknown=[box])) == ['bag']  # 물품의 거리를 모름
    assert kept(bag, scene=frame((box, 1.5), floor=False)) == ['bag']  # 바닥이 안 보임
    assert kept(bag, scene=frame((box, 1.5)), tf=transforms(pose=None)) == ['bag']  # 카메라 위치를 모름


def test_small_camera_tilt_does_not_change_height():
    """카메라가 3도 더 기울어 있어도 보이는 바닥을 기준으로 재므로 바닥의 물품을 빼지 않는다."""
    floor_box, high_box = box_at(1.5, 0.0), box_at(1.5, 0.3, side=0.4)
    items = [thing('bag', floor_box), thing('laptop', high_box)]
    scene = frame((floor_box, 1.5), (high_box, 1.5))
    for pitch in (-3.0, 3.0):
        assert kept(items, scene=scene, tf=transforms(pitch=pitch)) == ['bag']


@pytest.mark.parametrize('robot, pitch', [('robot1', 4.0), ('robot2', 0.0)])
def test_camera_pitch_is_used_once_like_localization(robot, pitch):
    """거르기의 좌표가 기존 좌표 계산과 같다. 기울기를 두 번 쓰거나 로봇 2에 쓰면 달라진다."""
    rclpy.init()
    node = rclpy.create_node('pitch_test', namespace=robot)
    try:
        real = RobotTransforms(node, robot, Fake(
            base_frame='base_link', map_frame='map', tf_max_age=5.0, timeout=2.0, tf_topic='/test_tf',
            tf_static_topic='/test_tf_static', robot1_camera_pitch_deg=config().robot1_camera_pitch_deg))
        assert real.optical_rotation_rad == pytest.approx(radians(-pitch))
        pose, point = camera_pose(), (0.3, 0.1, 1.5)
        rotation, translation = camera_to_base(pose, real.optical_rotation_rad)
        expected = real.locate(point, 'camera', STAMP, capture_tf=(pose, None, ''))['base_xyz_m']
        assert list(rotation @ point + translation) == pytest.approx(expected, abs=1e-6)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


# ---------------------------------------------------------------- 상대 로봇
def robots(x=2.0, y=1.0, stamp=5.0, localized=True, covariance=0.005, frame_id='map'):
    """상대 로봇의 위치를 하나 받은 OtherRobots."""
    c = config()
    others = OtherRobots(c.robot_radius_m, c.robot_pose_max_age_sec, c.robot_pose_max_covariance)
    message = RobotPose(robot_id='robot2', is_localized=localized, position_covariance=covariance)
    message.header.stamp = Time(nanoseconds=int(stamp * 1e9)).to_msg()
    message.map_pose.header.frame_id = frame_id
    message.map_pose.pose.position.x, message.map_pose.pose.position.y = x, y
    others.update(message)
    return others


def located(x, y):
    """지도 좌표를 구한 물품."""
    return Item('suitcase', 0.9, (0, 0, 10, 10), (x, y, 0.1), 1.5)


def test_item_at_other_robot_is_dropped():
    """상대 로봇 중심에서 22cm 안의 물품은 뺀다."""
    patrol = PatrolFilter(config())
    assert patrol.drop_robots([located(2.0, 1.0), located(2.2, 1.0)], robots(), 5.1) == []


def test_item_stays_when_robot_is_away_or_unknown():
    """22cm보다 멀거나 상대 위치를 모르면 남긴다."""
    patrol, near, far = PatrolFilter(config()), [located(2.0, 1.0)], [located(2.25, 1.0)]
    assert patrol.drop_robots(far, robots(), 5.0) == far
    c = config()
    nothing = OtherRobots(c.robot_radius_m, c.robot_pose_max_age_sec, c.robot_pose_max_covariance)
    unknown = [nothing, robots(stamp=4.0), robots(localized=False), robots(covariance=0.02),
               robots(covariance=-1.0), robots(frame_id='odom')]
    for others in unknown:  # 받은 적 없음, 1초 전 위치, 위치를 잃음, 오차가 큼, 오차를 모름, 지도 기준이 아님
        assert patrol.drop_robots(near, others, 5.0) == near
    no_position = [Item('bag', 0.9, (0, 0, 10, 10))]
    assert patrol.drop_robots(no_position, robots(), 5.0) == no_position


def test_robot_place_at_photo_time_is_used():
    """로봇이 지나간 뒤 그 자리에 보인 물품은 남긴다. 사진을 찍은 때의 위치로 비교한다."""
    others = robots(x=2.0, stamp=5.0)
    message = RobotPose(robot_id='robot2', is_localized=True, position_covariance=0.005)
    message.header.stamp = Time(nanoseconds=int(5.4e9)).to_msg()
    message.map_pose.header.frame_id = 'map'
    message.map_pose.pose.position.x, message.map_pose.pose.position.y = 3.0, 1.0
    others.update(message)
    assert others.is_at((2.0, 1.0, 0.0), 5.0)
    assert not others.is_at((2.0, 1.0, 0.0), 5.4)
