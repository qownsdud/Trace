# 모델의 이름·점수·BBox와 배치 측정 결과를 관제 및 웹 UI에서 사용할 레코드로 조합한다.
# 설계 문서의 CandidateEvent 공통 필드와 내부 자료를 분리한다.
# ROS 메시지 생성, 스냅샷 저장 및 실제 관제 전송은 여기서 하지 않으며 팀 통합 대상이다.
"""Assemble per-object ROS contract fields and internal detection data."""

import base64
import json
from math import isfinite
from numbers import Real

import cv2
import numpy as np


# 원본 BGR 영상에서 경계 안쪽의 BBox만 잘라 PNG로 보존하고, 이미지 바이트를 JSON용 문자열로 변환한다.
# 화면 밖이거나 비어 있는 상자는 사진 없이 반환한다.
def _encode_crop(rgb_image, bbox):
    height, width = rgb_image.shape[:2]
    x1, y1, x2, y2 = bbox
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(width, x2), min(height, y2)
    if x1 >= x2 or y1 >= y2:
        return None
    ok, encoded = cv2.imencode(".png", rgb_image[y1:y2, x1:x2])
    if not ok:
        return None
    return {
        "bbox": [x1, y1, x2, y2],
        "media_type": "image/png",
        "data_base64": base64.b64encode(encoded).decode("ascii"),
    }


def build_detection_records(rgb_image, detections, locations, *, robot_ns, rgb_stamp_ns):
    """Join model results with localize_batch output from the original RGB frame.

    rgb_image is the original, unwarped uint8 BGR image decoded by OpenCV.
    Each detection supplies item_name, score, its original integer bbox, and
    optionally object_id. Locations are joined by their input index. Provenance
    mismatches raise ValueError so coordinates cannot be attributed to another
    robot, frame or detection. One invocation accepts one RGB/Depth frame pair.

    candidate_fields contains the subset of CandidateEvent fields available
    here. The caller provides mission/candidate IDs, zone, image URI and pose
    heading during integration. map_position_ready only describes availability
    of the measured map position, which has no heading.
    """
    if (not isinstance(rgb_image, np.ndarray) or rgb_image.dtype != np.uint8
            or rgb_image.ndim != 3 or rgb_image.shape[2] != 3 or not rgb_image.size):
        raise ValueError("rgb_image must be a nonempty uint8 BGR image")
    if not isinstance(robot_ns, str) or not robot_ns.strip():
        raise ValueError("robot_ns must be a nonempty string")
    if type(rgb_stamp_ns) is not int or rgb_stamp_ns <= 0:
        raise ValueError("rgb_stamp_ns must be a positive integer")
    # 원본 RGB 촬영 시각(ns)을 문서의 ROS Time 형식인 초와 남은 나노초로 나눈다.
    seconds, nanoseconds = divmod(rgb_stamp_ns, 1_000_000_000)
    if seconds >= 2**31:
        raise ValueError("RGB timestamp seconds exceed the ROS Time field")
    detections = list(detections)
    # 입력 인덱스로 연결하되 로봇과 RGB·Depth 시각도 확인해 다른 영상의 좌표가 붙는 실수를 막는다.
    by_index = {}
    depth_stamp = None
    for location in locations:
        index = location["index"]
        if type(index) is not int or not 0 <= index < len(detections) or index in by_index:
            raise ValueError("location index is invalid or duplicated")
        if location["robot_ns"] != robot_ns or location["rgb_stamp_ns"] != str(rgb_stamp_ns):
            raise ValueError("location belongs to another robot or RGB frame")
        if depth_stamp is not None and location["depth_stamp_ns"] != depth_stamp:
            raise ValueError("locations must use the same Depth frame")
        depth_stamp = location["depth_stamp_ns"]
        by_index[index] = location
    if len(by_index) != len(detections):
        raise ValueError("each detection must have one location result")

    records = []
    for index, detection in enumerate(detections):
        location = by_index[index]
        bbox = list(detection["bbox"])
        if len(bbox) != 4 or any(type(edge) is not int or not -2**31 <= edge < 2**31 for edge in bbox):
            raise ValueError("bbox must contain four int32 edges")
        object_id = detection.get("object_id")
        # 인덱스가 같아도 상자 또는 객체 ID가 다르면 다른 물품의 결과일 수 있어 결합하지 않는다.
        if list(location.get("bbox", ())) != bbox or location.get("object_id") != object_id:
            raise ValueError("location belongs to another detection")
        score = detection["score"]
        if isinstance(score, bool) or not isinstance(score, Real) or not isfinite(score):
            raise ValueError("score must be a finite model output")
        # 모델 점수는 다시 계산하지 않는다. NumPy 값이면 JSON이 읽을 수 있는 Python 값으로만 바꾼다.
        if isinstance(score, np.generic):
            score = score.item()

        raw = {key: location.get(key) for key in ("distance_m", "xyz_m", "base_xyz_m", "map_xyz_m")}
        map_xyz = raw["map_xyz_m"]
        map_position_ready = (map_xyz is not None and len(map_xyz) == 3
                              and all(map(isfinite, map_xyz)) and location["status"] == "success")
        # Map 좌표가 없거나 잘못됐으면 None(JSON null)을 사용한다. 위치 확보 여부만 나타내며,
        # 임무 ID·후보 ID·지도 방향·사진 URI 등 실제 전송에 필요한 나머지 값은 통합 쪽이 채운다.
        if not map_position_ready:
            raw["map_xyz_m"] = None

        records.append({
            "candidate_fields": {
                "stamp": {"sec": seconds, "nanosec": nanoseconds},
                "robot_ns": robot_ns,
                "bbox": bbox,
                "score": score,
            },
            "internal": {
                "index": index,
                "item_name": detection["item_name"],
                "object_id": object_id,
                "crop": _encode_crop(rgb_image, bbox),
                "depth_stamp_ns": depth_stamp,
                "frames": {
                    "camera": location["camera_frame"],
                    "base": location.get("base_frame"),
                    "map": location.get("map_frame"),
                },
                "measurement": {
                    "status": location["status"],
                    "reason": location["reason"],
                    "detail": location.get("detail"),
                    "raw": raw,
                    "stabilization": location.get("stabilization"),
                    "map_position_ready": map_position_ready,
                },
            },
        })
    return records


# 레코드 목록을 한글이 보이는 JSON 문자열로 변환한다. JSON 표준 밖의 NaN·Inf는 허용하지 않는다.
def serialize_detection_records(records):
    """Encode records as strict JSON, with crop bytes represented as base64."""
    return json.dumps(records, ensure_ascii=False, allow_nan=False)
