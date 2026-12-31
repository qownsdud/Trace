# 실장비 없이 TF 버퍼에 알려진 회전·이동을 넣어 좌표계 변환과 실패 처리를 검증한다.
from math import dist, sqrt
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from localization import MapImage, RobotTransforms


# 지정한 로봇과 보정각으로 테스트용 TF 수신기를 만든다.
def robot_transforms(namespace="robot1", pitch_deg=0.0):
    node = Mock()
    options = SimpleNamespace(
        base_frame="base_link", map_frame="map", tf_max_age=5, timeout=2,
        tf_topic="/{namespace}/tf", tf_static_topic="/{namespace}/tf_static",
        robot1_camera_pitch_deg=pitch_deg,
    )
    return RobotTransforms(node, namespace, options)


def transform(parent, child, sec, translation, rotation=(0., 0., 0., 1.)):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp.sec = sec
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = translation
    msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = rotation
    return TFMessage(transforms=[msg])


def add_camera(transforms, translation=(0.2, 0.1, 0.5)):
    # Optical right/down/forward → Base negative Y/negative Z/positive X.
    transforms.on_static_tf(transform("base_link", "optical", 0, translation, (-.5, .5, -.5, .5)))


def test_fixed_map_point_when_robot_translates_and_rotates():
    # 카메라와 로봇 좌표가 움직여도 고정 물체의 지도 좌표가 같은지 확인한다.
    robot = robot_transforms()
    add_camera(robot)
    robot.on_tf(transform("map", "base_link", 2, (2., 3., 0.)))
    robot.on_tf(transform("map", "base_link", 4, (4., 2., 0.), (0., 0., sqrt(.5), sqrt(.5))))

    first = robot.locate([-.9, -.2, 2.8], "optical", 2_000_000_000)
    turned = robot.locate([1.1, -.2, 1.8], "optical", 4_000_000_000)
    assert first["base_xyz_m"] == pytest.approx([3., 1., .7])
    assert turned["base_xyz_m"] == pytest.approx([2., -1., .7])
    assert first["horizontal_m"] == pytest.approx(sqrt(10))
    assert turned["horizontal_m"] == pytest.approx(sqrt(5))
    assert first["map_xyz_m"] == pytest.approx([5., 4., .7])
    assert turned["map_xyz_m"] == pytest.approx([5., 4., .7])


def test_robot_buffers_isolate_identically_named_frames():
    # 로봇 두 대가 같은 프레임 이름을 써도 각자의 TF와 토픽을 사용하는지 확인한다.
    first, second = robot_transforms(), robot_transforms("robot2")
    for robot in (first, second):
        add_camera(robot)
    first.on_tf(transform("map", "base_link", 2, (1., 0., 0.)))
    second.on_tf(transform("map", "base_link", 2, (9., 0., 0.)))

    for robot, namespace, map_x in ((first, "robot1", 2.2), (second, "robot2", 10.2)):
        calls = robot.node.create_subscription.call_args_list
        assert [call.args[1] for call in calls] == [f"/{namespace}/tf", f"/{namespace}/tf_static"]
        assert robot.locate([0., 0., 1.], "optical", 2_000_000_000)["map_xyz_m"] == pytest.approx(
            [map_x, .1, .5]
        )


@pytest.mark.parametrize("pitch_deg", [0.0, 4.0])
@pytest.mark.parametrize("failure", ["no_camera", "no_map", "outside_history", "zero_stamp",
                                    "invalid_camera", "invalid_map"])
def test_failed_transform_only_returns_available_coordinates(failure, pitch_deg):
    # 시각 누락·기록 범위 밖·비정상 TF 등에서 확보한 좌표까지만 반환하는지 확인한다.
    robot = robot_transforms(pitch_deg=pitch_deg)
    if failure != "no_camera":
        add_camera(robot, (float("inf"), 0., 0.) if failure == "invalid_camera" else (.2, .1, .5))
    if failure != "no_map":
        map_x = float("inf") if failure == "invalid_map" else 2.
        robot.on_tf(transform("map", "base_link", 2, (map_x, 0., 0.)))
    stamp = {"zero_stamp": 0, "outside_history": 3_000_000_000}.get(failure, 2_000_000_000)
    result = robot.locate([0., 0., 1.], "optical", stamp)

    assert result["map_xyz_m"] is None
    if failure in ("no_map", "outside_history", "invalid_map"):
        expected = [1.1975640503, .1, .4302435263] if pitch_deg else [1.2, .1, .5]
        assert result["base_xyz_m"] == pytest.approx(expected)  # Map 실패 시 보정된 Base 유지
    else:
        assert result["base_xyz_m"] is None
        assert result["horizontal_m"] is None


# 4도와 0도, robot2의 좌표를 비교하고 같은 촬영 TF를 재사용해도 회전이 누적되지 않는지 검증한다.
@pytest.mark.parametrize("namespace, pitch_deg, applied_deg", [
    ("robot1", 4.0, 4.0), ("robot1", 0.0, 0.0), ("robot2", 4.0, 0.0),
])
def test_pitch_rotates_only_robot1_points_once(namespace, pitch_deg, applied_deg):
    robot = robot_transforms(namespace, pitch_deg)
    add_camera(robot, translation=(0., 0., 0.))  # 회전 전후 노름을 비교할 수 있도록 원점을 맞춘다.
    rotation = (0., 0., sqrt(.5), sqrt(.5))  # 지도에서 Base가 +90도 회전한 상황
    robot.on_tf(transform("map", "base_link", 2, (3., 4., 1.), rotation))
    robot.node.get_clock.return_value.now.return_value = Time(seconds=2)
    xyz = [0.3, 0.4, 2.0]  # 세 축을 모두 사용해 광학 X축 고정과 Y·Z 회전을 검사한다.
    stamp = 2_000_000_000
    capture = robot.at_capture("optical", stamp)
    expected = [1.967225511, -.3, -.538538568] if applied_deg else [2., -.3, -.4]

    for result in (robot.locate(xyz, "optical", stamp, capture_tf=capture),
                   robot.locate(xyz, "optical", stamp, capture_tf=capture),
                   robot.locate(xyz, "optical", stamp)):
        assert result["base_xyz_m"] == pytest.approx(expected)
        assert result["map_xyz_m"] == pytest.approx([3.3, 4. + expected[0], 1. + expected[2]])
        assert result["horizontal_m"] == pytest.approx(dist(expected[:2], (0., 0.)))
        assert dist(result["base_xyz_m"], (0., 0., 0.)) == pytest.approx(dist(xyz, (0., 0., 0.)))
    assert xyz == [0.3, 0.4, 2.0]
    assert capture == robot.at_capture("optical", stamp)  # TF 저장소에 보정이 다시 기록되지 않는다.
    assert robot.current_pose()[0] == pytest.approx(dict(x=3., y=4., yaw=1.5707963268))
    robot.node.get_logger.return_value.info.assert_called_once_with(
        f"{namespace} 카메라 피치 보정: {applied_deg:g}°"
    )


def test_invalid_robot_pose_is_not_returned_for_map_display():
    # 무한대 위치를 담은 TF가 로봇 지도 마커로 전달되지 않는지 확인한다.
    robot = robot_transforms()
    robot.node.get_clock.return_value.now.return_value = Time(seconds=2)
    robot.on_tf(transform("map", "base_link", 2, (float("inf"), 0., 0.)))
    assert robot.current_pose()[0] is None


def test_map_metadata_preserves_origin_resolution_and_yaw(tmp_path):
    # 임시 YAML과 지도 이미지를 읽어 원점·해상도·회전각과 픽셀 크기가 유지되는지 확인한다.
    (tmp_path / "map.pgm").write_bytes(b"P5\n3 2\n255\n" + bytes(6))
    config = tmp_path / "map.yaml"
    config.write_text("image: map.pgm\nresolution: 0.25\norigin: [2.0, -1.0, 1.5707963267948966]\n")
    metadata = MapImage(config).metadata()
    assert metadata == dict(width=3, height=2, resolution=.25, origin=[2., -1., 1.5707963267948966])
