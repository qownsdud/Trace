"""Direct-Nav2 어댑터(nav_adapter.py)의 순수 로직 단위 시험이다."""

from __future__ import annotations

import json  # 생성된 /coverage/command JSON 구조를 검증한다.
import math  # yaw 각도와 NaN/Inf 공분산 테스트에 쓴다.

from geometry_msgs.msg import PoseWithCovarianceStamped  # amcl_pose 모의 메시지다.

from trace_coordinator.nav_adapter import (
    build_coverage_command,
    is_odom_alive,
    is_odom_stopped,
    parse_amcl_pose,
    parse_coverage_status,
    quaternion_to_yaw,
)


# 기능: 쿼터니언이 평면 회전각 yaw로 정확히 변환되는지 확인한다.
def test_quaternion_to_yaw():
    yaw_in = math.pi / 2.0
    yaw_out = quaternion_to_yaw(0.0, 0.0, math.sin(yaw_in / 2.0), math.cos(yaw_in / 2.0))
    assert math.isclose(yaw_out, yaw_in, abs_tol=1e-6)


# 기능: amcl_pose 공분산 기준(0.0 <= max(cov[0], cov[7]) <= 0.5)과 NaN 방어를 검증한다.
def test_parse_amcl_pose_covariance_and_nan():
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = -1.25
    msg.pose.pose.position.y = 2.40
    msg.pose.pose.orientation.w = 1.0
    msg.pose.covariance[0] = 0.04
    msg.pose.covariance[7] = 0.12

    parsed = parse_amcl_pose(msg, max_cov=0.5)
    assert parsed is not None
    pose_stamped, yaw, cov, localized = parsed
    assert pose_stamped.header.frame_id == 'map'
    assert math.isclose(pose_stamped.pose.position.x, -1.25)
    assert math.isclose(pose_stamped.pose.position.y, 2.40)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)
    assert math.isclose(cov, 0.12)
    assert localized is True

    # 공분산이 0.5를 넘으면 정합 실패(localized=False)로 판정해야 한다.
    msg.pose.covariance[7] = 0.65
    parsed_high = parse_amcl_pose(msg, max_cov=0.5)
    assert parsed_high is not None
    assert parsed_high[3] is False

    # 비유한(NaN/Inf) 공분산은 안전하게 무시(None)해야 한다.
    msg.pose.covariance[0] = float('nan')
    assert parse_amcl_pose(msg, max_cov=0.5) is None


# 기능: odom 생존 감지(Heartbeat) 타임아웃과 정지 속도 판정을 검증한다.
def test_odom_alive_and_stopped():
    assert is_odom_alive(0.0, 10.0, timeout_sec=3.0) is False
    assert is_odom_alive(8.0, 10.5, timeout_sec=3.0) is True
    assert is_odom_alive(6.0, 10.0, timeout_sec=3.0) is False

    assert is_odom_stopped(0.0, 0.0) is True
    assert is_odom_stopped(0.01, -0.02) is True
    assert is_odom_stopped(0.15, 0.0) is False
    assert is_odom_stopped(0.0, 0.2) is False


# 기능: /coverage/command JSON 생성과 /navigation/coverage_status 파싱을 검증한다.
def test_coverage_command_and_status_json():
    start_raw = build_coverage_command('start', priority_zones=['zone_a', 'zone_b'], reset=True)
    assert json.loads(start_raw) == {
        'cmd': 'start',
        'priority_zones': ['zone_a', 'zone_b'],
        'reset': True,
    }

    prio_raw = build_coverage_command('set_priority', priority_zones=['zone_c'], preempt=True)
    assert json.loads(prio_raw) == {
        'cmd': 'set_priority',
        'zones': ['zone_c'],
        'preempt': True,
    }

    assert json.loads(build_coverage_command('pause')) == {'cmd': 'pause'}
    assert json.loads(build_coverage_command('stop')) == {'cmd': 'stop'}
    assert json.loads(build_coverage_command('resume')) == {'cmd': 'resume'}

    parsed = parse_coverage_status('{"paused": false, "grid_ready": true, "completed": true}')
    assert parsed == {'paused': False, 'grid_ready': True, 'completed': True}
    assert parse_coverage_status('not-json') is None
    assert parse_coverage_status('[1, 2, 3]') is None
