"""trace_coordinator의 zones.yaml 로딩과 구역 순서 분배 단위 시험이다."""

import math  # 쿼터니언 계산 결과를 검증한다.

from trace_coordinator.zone_loader import (
    load_zones_config,
    make_pose_stamped,
    resolve_zones_file,
    split_zones_in_order,
)


# 기능: trace_bringup의 실제 zones.yaml이 오류 없이 로드되는지 확인한다.
def test_load_bringup_zones_yaml():
    path = resolve_zones_file('zones.yaml')
    config = load_zones_config(path)
    assert config['map_frame'] == 'map'
    assert config['zone_order'] == ['zone_a', 'zone_b', 'zone_c']
    assert 'wait_desk' in config['user_wait_zones']
    assert 'robot1' in config['dock_approach_poses']
    assert 'robot2' in config['dock_approach_poses']
    for zone_id in config['zone_order']:
        assert len(config['zones'][zone_id]['search_waypoints']) >= 1
        assert 'x' in config['zones'][zone_id]['safe_arrival_pose']


# 기능: selected_zones의 수신 순서를 유지한 채 두 로봇에 겹치지 않게 분배하는지 확인한다.
def test_split_zones_preserves_received_order():
    valid = ['zone_a', 'zone_b', 'zone_c']
    # C -> A -> B 순서로 들어오면 robot1이 C·B, robot2가 A를 맡아야 한다.
    assigned = split_zones_in_order(['zone_c', 'zone_a', 'zone_b'], valid)
    assert assigned == {'robot1': ['zone_c', 'zone_b'], 'robot2': ['zone_a']}

    # 중복과 미등록 구역은 걸러 내고 순서는 유지한다.
    deduped = split_zones_in_order(['zone_b', 'unknown', 'zone_b', 'zone_a'], valid)
    assert deduped == {'robot1': ['zone_b'], 'robot2': ['zone_a']}

    # 구역 1개만 요청하면 robot1만 배정되고 robot2는 비어 있어야 한다.
    single = split_zones_in_order(['zone_b'], valid)
    assert single == {'robot1': ['zone_b'], 'robot2': []}

    # 요청이 비어 있으면 zones.yaml 기본 순서 전체를 나눠 갖는다.
    fallback = split_zones_in_order([], valid)
    assert fallback == {'robot1': ['zone_a', 'zone_c'], 'robot2': ['zone_b']}


# 기능: yaw 값이 map 프레임의 PoseStamped 쿼터니언으로 정확히 변환되는지 확인한다.
def test_make_pose_stamped_yaw():
    yaw = math.pi / 2.0
    pose = make_pose_stamped({'x': -2.21, 'y': 2.88, 'yaw': yaw}, frame_id='map')
    assert pose.header.frame_id == 'map'
    assert math.isclose(pose.pose.position.x, -2.21)
    assert math.isclose(pose.pose.position.y, 2.88)
    assert math.isclose(pose.pose.orientation.z, math.sin(yaw / 2.0))
    assert math.isclose(pose.pose.orientation.w, math.cos(yaw / 2.0))
