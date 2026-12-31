# 합성 깊이와 TF로 한 프레임의 여러 BBox를 올바른 순서와 좌표로 처리하는지 확인한다.
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from batch_localization import localize_batch
from geometry import valid_depth
from stabilization import MeasurementStabilizer


def make_frame(stamp=2_000_000_000):
    depth = np.zeros((6, 15), dtype=np.uint16)
    depth[:, :5] = 1000
    depth[:, 5:10] = 2000
    return SimpleNamespace(
        depth=depth, valid=valid_depth(depth, 200, 10000), rgb_shape=depth.shape,
        rgb_maps=None, rgb_stamp=stamp + 1000, depth_stamp=stamp,
        metadata={"frame": "optical"}, ray=lambda u, v: (0., 0.),
    )


@pytest.fixture
def transforms():
    pytest.importorskip("rclpy")
    from test_localization import add_camera, robot_transforms, transform

    robot = robot_transforms()
    add_camera(robot)
    robot.on_tf(transform("map", "base_link", 2, (2., 0., 0.)))
    robot.on_tf(transform("map", "base_link", 3, (2., 0., 0.)))
    robot.at_capture = Mock(wraps=robot.at_capture)
    return robot


def test_single_bbox_returns_center_and_raw_coordinates(transforms):
    # 한 상자로 중심 픽셀, 거리, Camera·Base·Map 좌표를 구해 기준값과 비교한다.
    (result,) = localize_batch(make_frame(), [{"bbox": (0, 0, 5, 6)}], transforms, robot_id="robot1")
    assert result["status"] == "success"
    assert result["index"] == 0
    assert result["center_rgb"] == (2.5, 3.)
    assert result["pixel"] == [2, 3]
    assert result["distance_m"] == 1.
    assert result["xyz_m"] == [0., 0., 1.]
    assert result["base_xyz_m"] == pytest.approx([1.2, .1, .5])
    assert result["map_xyz_m"] == pytest.approx([3.2, .1, .5])
    assert result["reason"] is None


def test_overlapping_boxes_are_measured_in_order_with_one_tf_lookup(transforms):
    # 겹치는 상자도 독립 측정하고, 배치 안에서 두 촬영 시각과 TF 조회를 공유하는지 확인한다.
    frame = make_frame()
    detections = [{"bbox": [4, 0, 10, 6]}, {"bbox": [0, 0, 6, 6]}]
    first, second = localize_batch(frame, detections, transforms, robot_id="robot1")
    assert [first["index"], second["index"]] == [0, 1]
    assert [first["center_rgb"], second["center_rgb"]] == [(7., 3.), (3., 3.)]
    assert [first["distance_m"], second["distance_m"]] == [2., 1.]
    assert first["depth_stamp_ns"] == second["depth_stamp_ns"] == str(frame.depth_stamp)
    assert first["rgb_stamp_ns"] == second["rgb_stamp_ns"] == str(frame.rgb_stamp)
    transforms.at_capture.assert_called_once_with("optical", frame.depth_stamp)


def test_bad_items_and_missing_depth_do_not_stop_other_items(transforms):
    # 형식 오류, 잘못된 BBox 및 Depth 실패가 있어도 뒤쪽 정상 물품이 처리되는지 확인한다.
    detections = [
        None, {"bbox": [5, 0, 5, 6]}, {"bbox": [10, 0, 15, 6], "object_id": "missing"},
        {"bbox": [0, 0, 5, 6], "object_id": ""}, {"bbox": [5, 0, 10, 6], "object_id": "valid"},
    ]
    results = localize_batch(make_frame(), detections, transforms, robot_id="robot1")
    assert [item["index"] for item in results] == list(range(5))
    assert [item["reason"] for item in results] == [
        "invalid_detection", "invalid_bbox", "insufficient_samples", "invalid_object_id", None,
    ]
    assert [item["status"] for item in results] == ["failed"] * 4 + ["success"]
    assert results[2]["object_id"] == "missing"
    assert results[2]["center_rgb"] == (12.5, 3.)
    assert results[2]["distance_m"] is None
    assert results[4]["object_id"] == "valid"
    assert results[4]["distance_m"] == 2.
    transforms.at_capture.assert_called_once()


@pytest.mark.parametrize("invalid_tf", [False, True])
def test_map_tf_failure_preserves_depth_and_base_without_stabilizing(transforms, invalid_tf):
    # Map TF가 없거나 값이 잘못되어도 유효한 Depth·Base는 유지하고 안정화 이력은 쌓지 않는지 확인한다.
    from test_localization import transform

    frame = make_frame(stamp=4_000_000_000)
    if invalid_tf:
        transforms.on_tf(transform("map", "base_link", 4, (float("inf"), 0., 0.)))
    detections = [{"bbox": [0, 0, 5, 6], "object_id": "a"}, {"bbox": [5, 0, 10, 6]}]
    stabilizer = MeasurementStabilizer()
    first, second = localize_batch(frame, detections, transforms, robot_id="robot1", stabilizer=stabilizer)
    assert [first["status"], second["status"]] == ["partial", "partial"]
    reason = "Base → Map 좌표 변환 실패" if invalid_tf else "촬영 시점 Base → Map TF 없음"
    assert first["reason"] == second["reason"] == reason
    assert first["xyz_m"] == [0., 0., 1.]
    assert first["base_xyz_m"] == pytest.approx([1.2, .1, .5])
    assert first["map_xyz_m"] is None
    assert second["map_xyz_m"] is None
    assert first["stabilization"]["status"] == "invalid_measurement"
    assert first["stabilization"]["valid_samples"] == 0
    transforms.at_capture.assert_called_once_with("optical", frame.depth_stamp)


def test_empty_and_depth_only_failure_do_not_query_tf():
    # 빈 탐지 또는 측정 가능한 깊이가 없는 경우 불필요한 TF 조회를 하지 않는지 확인한다.
    transforms = Mock()
    frame = make_frame()
    assert localize_batch(frame, [], transforms, robot_id="robot1") == []
    (failed,) = localize_batch(frame, [{"bbox": [10, 0, 15, 6]}], transforms, robot_id="robot1")
    assert failed["status"] == "failed"
    transforms.at_capture.assert_not_called()


def test_stabilization_tracks_external_ids_across_reordered_batches(transforms):
    # 다음 프레임에서 입력 순서를 바꿔도 외부 ID를 기준으로 이전 물품 이력을 찾는지 확인한다.
    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: 0.)
    detections = [
        {"bbox": [0, 0, 5, 6], "object_id": "a"},
        {"bbox": [5, 0, 10, 6], "object_id": "b"},
        {"bbox": [0, 0, 5, 6]},
    ]
    raw = localize_batch(make_frame(), detections, transforms, robot_id="robot1")
    assert all("stabilization" not in result for result in raw)
    first = localize_batch(make_frame(), detections, transforms, robot_id="robot1", stabilizer=stabilizer)
    assert [result["stabilization"]["status"] for result in first[:2]] == ["warming_up"] * 2
    assert "stabilization" not in first[2]
    second = localize_batch(make_frame(3_000_000_000), reversed(detections),
                            transforms, robot_id="robot1", stabilizer=stabilizer)
    assert "stabilization" not in second[0]
    for result, object_id, distance in zip(second[1:], ("b", "a"), (2., 1.)):
        assert result["object_id"] == object_id
        assert result["stabilization"]["status"] == "stable"
        assert result["stabilization"]["valid_samples"] == 2
        assert result["stabilization"]["stable_distance_m"] == distance
        assert result["stabilization"]["stable_map_xyz_m"] == pytest.approx(result["map_xyz_m"])


# 같은 TF를 쓰는 두 BBox와 다음 프레임의 안정화 결과에 보정이 한 번씩 적용되는지 확인한다.
def test_pitch_corrects_batch_and_stabilized_map_positions():
    pytest.importorskip("rclpy")
    from test_localization import add_camera, robot_transforms, transform

    robot = robot_transforms(pitch_deg=4.0)
    add_camera(robot)
    robot.on_tf(transform("map", "base_link", 2, (2., 0., 0.)))
    robot.on_tf(transform("map", "base_link", 3, (2., 0., 0.)))
    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: 0.)
    detections = [
        {"bbox": [0, 0, 5, 6], "object_id": "near"},
        {"bbox": [5, 0, 10, 6], "object_id": "far"},
    ]
    # 동일 위치를 두 번 관측해 최소 표본 수를 채운다.
    for stamp in (2_000_000_000, 3_000_000_000):
        results = localize_batch(
            make_frame(stamp), detections, robot, robot_id="robot1", stabilizer=stabilizer,
        )
    for result, distance in zip(results, (1., 2.)):
        expected_map = [2.2 + .9975640503 * distance, .1, .5 - .0697564737 * distance]
        assert result["xyz_m"] == [0., 0., distance]
        assert result["distance_m"] == distance
        assert result["map_xyz_m"] == pytest.approx(expected_map)
        stable = result["stabilization"]
        assert stable["status"] == "stable"
        assert stable["stable_distance_m"] == distance
        assert stable["stable_map_xyz_m"] == pytest.approx(expected_map)
