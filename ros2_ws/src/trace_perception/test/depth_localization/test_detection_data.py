# 배치 측정과 모델 메타데이터의 결합, 크롭과 JSON 형식, 실패 표시를 검증한다.
import base64
import json

import cv2
import numpy as np
import pytest

from batch_localization import localize_batch
from detection_data import build_detection_records, serialize_detection_records
from stabilization import MeasurementStabilizer
from test_batch_localization import make_frame, transforms


def assemble(detections, transforms, *, stamp=2_000_000_000, stabilizer=None, reverse=False):
    frame = make_frame(stamp)
    image = np.arange(6 * 15 * 3, dtype=np.uint8).reshape(6, 15, 3)
    locations = localize_batch(frame, detections, transforms, robot_id="robot1", stabilizer=stabilizer)
    if reverse:
        locations.reverse()
    records = build_detection_records(image, detections, locations, robot_ns="robot1",
                                      rgb_stamp_ns=frame.rgb_stamp)
    return image, records


def test_single_record_contract_fields_serialization_and_crop(transforms):
    # 공통 필드와 모델 점수를 보존하고 크롭 PNG를 다시 읽어 원본의 해당 픽셀과 비교한다.
    detection = {"item_name": "가방", "score": np.float32(.83), "bbox": [1, 1, 5, 5]}
    image, (record,) = assemble([detection], transforms)
    decoded = json.loads(serialize_detection_records([record]))[0]
    assert decoded["candidate_fields"] == {
        "stamp": {"sec": 2, "nanosec": 1000},
        "robot_ns": "robot1", "bbox": [1, 1, 5, 5], "score": detection["score"].item(),
    }
    internal = decoded["internal"]
    assert internal["item_name"] == "가방"
    assert internal["object_id"] is None
    assert internal["depth_stamp_ns"] == "2000000000"
    crop = internal["crop"]
    assert crop["media_type"] == "image/png"
    assert crop["bbox"] == detection["bbox"]
    png = np.frombuffer(base64.b64decode(crop["data_base64"]), dtype=np.uint8)
    assert np.array_equal(cv2.imdecode(png, cv2.IMREAD_COLOR), image[1:5, 1:5])
    measurement = internal["measurement"]
    assert measurement["status"] == "success"
    assert measurement["map_position_ready"]
    assert measurement["stabilization"] is None
    assert measurement["raw"]["xyz_m"] == [0., 0., 1.]
    assert measurement["raw"]["base_xyz_m"] == pytest.approx([1.2, .1, .5])
    assert measurement["raw"]["map_xyz_m"] == pytest.approx([3.2, .1, .5])


def test_multiple_records_match_by_index_and_keep_stabilization_separate(transforms):
    # 위치 결과 순서를 뒤집어도 인덱스대로 맞추고 원본과 안정화값을 구별하는지 확인한다.
    detections = [
        {"item_name": "bag", "score": .8, "bbox": [0, 0, 5, 6], "object_id": "a"},
        {"item_name": "box", "score": .7, "bbox": [5, 0, 10, 6], "object_id": "b"},
    ]
    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: 0.)
    assemble(detections, transforms, stabilizer=stabilizer)
    _, records = assemble(detections, transforms, stamp=3_000_000_000,
                          stabilizer=stabilizer, reverse=True)
    assert [record["internal"]["index"] for record in records] == [0, 1]
    assert [record["internal"]["item_name"] for record in records] == ["bag", "box"]
    for record, object_id, distance in zip(records, ("a", "b"), (1., 2.)):
        assert record["internal"]["object_id"] == object_id
        measurement = record["internal"]["measurement"]
        assert measurement["raw"]["distance_m"] == distance
        assert measurement["stabilization"]["stable_distance_m"] == distance
        assert measurement["stabilization"]["status"] == "stable"


def test_partly_outside_crop_is_clipped_and_fully_outside_crop_is_null(transforms):
    # 상자 원래 좌표는 보존하고 사진은 내부만 자르거나 없음을 나타내는지 확인한다.
    image, records = assemble([
        {"item_name": "bag", "score": .8, "bbox": [-2, 1, 3, 8]},
        {"item_name": "box", "score": .7, "bbox": [16, 0, 20, 6]},
    ], transforms)
    cropped, outside = records
    assert cropped["candidate_fields"]["bbox"] == [-2, 1, 3, 8]
    crop = cropped["internal"]["crop"]
    assert crop["bbox"] == [0, 1, 3, 6]
    png = np.frombuffer(base64.b64decode(crop["data_base64"]), dtype=np.uint8)
    assert np.array_equal(cv2.imdecode(png, cv2.IMREAD_COLOR), image[1:6, :3])
    assert cropped["internal"]["measurement"]["reason"] == "invalid_bbox"
    assert outside["internal"]["crop"] is None


def test_depth_and_map_failures_keep_individual_status_and_null_position(transforms):
    # Depth 실패와 Map만 실패한 물품의 상태를 구분하고 Map 전송에 쓸 위치가 비는지 확인한다.
    _, records = assemble([
        {"item_name": "bag", "score": .8, "bbox": [0, 0, 5, 6]},
        {"item_name": "box", "score": .7, "bbox": [10, 0, 15, 6]},
    ], transforms, stamp=4_000_000_000)
    partial, failed = [record["internal"]["measurement"] for record in records]
    assert partial["status"] == "partial"
    assert partial["reason"] == "촬영 시점 Base → Map TF 없음"
    assert partial["raw"]["distance_m"] == 1.
    assert partial["raw"]["base_xyz_m"] == pytest.approx([1.2, .1, .5])
    assert failed["status"] == "failed"
    assert failed["reason"] == "insufficient_samples"
    assert all(value is None for value in failed["raw"].values())
    for measurement in (partial, failed):
        assert measurement["raw"]["map_xyz_m"] is None
        assert not measurement["map_position_ready"]


@pytest.mark.parametrize(("field", "wrong"), [
    ("index", 1), ("rgb_stamp_ns", "1"), ("robot_ns", "robot2"), ("bbox", (5, 0, 10, 6)),
    ("object_id", "other"),
])
def test_location_provenance_mismatch_is_rejected(transforms, field, wrong):
    # 인덱스, 로봇, 시각, BBox, 객체 ID가 다른 결과를 결합하지 않는지 확인한다.
    frame = make_frame()
    detections = [{"item_name": "bag", "score": .8, "bbox": [0, 0, 5, 6], "object_id": "a"}]
    locations = localize_batch(frame, detections, transforms, robot_id="robot1")
    locations[0][field] = wrong
    image = np.zeros((*frame.rgb_shape, 3), dtype=np.uint8)
    with pytest.raises(ValueError):
        build_detection_records(image, detections, locations, robot_ns="robot1",
                                rgb_stamp_ns=frame.rgb_stamp)


def test_empty_records_serialize_as_empty_array(transforms):
    # 탐지 없는 프레임은 빈 JSON 배열로 표현되는지 확인한다.
    _, records = assemble([], transforms)
    assert serialize_detection_records(records) == "[]"
