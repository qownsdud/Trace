# 모델이 준 여러 BBox를 동기화된 RGB·Depth 한 쌍에서 처리한다.
# detections.py의 Depth 측정, localization.py의 TF, 선택적인 stabilization.py를 조합해
# detection_data.py에서 사용할 물품별 위치와 상태를 반환한다.
"""Localize externally supplied detections against one synchronized frame."""

from collections.abc import Mapping
from contextlib import nullcontext
from dataclasses import asdict

import cv2

from .detections import measure_detection
from .geometry import bbox_center


# 같은 촬영 쌍에 속한 BBox들을 계산한다. 시계가 초기화된 프레임의 좌표와 이력은 폐기한다.
def localize_batch(frame, detections, transforms, *, robot_id, radius=2, stabilizer=None):
    """Return one result per detection, in input order.

    Each item supplies a half-open integer BBox in original RGB pixel units and
    may supply an external object_id. The caller selects one fresh, synchronized
    frame and the matching robot's TF buffer before calling. All Depth samples
    and transforms refer to that frame pair. center_rgb is the geometric RGB
    center, while pixel is the aligned pixel used to project the raw depth.

    status is success when all coordinates are available, partial when Depth
    succeeds but a TF stage fails, or failed when the item cannot be measured.
    Stabilization, when enabled, lives alongside the raw measurement fields.
    """
    if type(radius) is not int or radius < 0:
        raise ValueError("radius must be a nonnegative integer")
    if not isinstance(robot_id, str) or not robot_id.strip():
        raise ValueError("robot_id must be a nonempty string")

    # 이 호출에 들어온 프레임 하나를 끝까지 사용해 여러 물품에 서로 다른 시간의 깊이가 섞이지 않게 한다.
    # radius는 픽셀 단위다. 2라면 중심 양쪽으로 2픽셀씩 총 5×5를 사용한다.
    height, width = frame.rgb_shape
    optical_frame = frame.metadata["frame"]
    depth_stamp = frame.depth_stamp
    capture_tf = None
    epoch = getattr(frame, "capture_epoch", None)  # 외부에서 만든 기존 프레임도 지원한다.
    capture_guard = transforms.capture_lock if epoch is not None else nullcontext()
    results = []

    for index, detection in enumerate(detections):
        result = dict(index=index, center_rgb=None, pixel=None, distance_m=None,
                      xyz_m=None, base_xyz_m=None, map_xyz_m=None, status="failed",
                      robot_ns=robot_id, camera_frame=optical_frame, rgb_stamp_ns=str(frame.rgb_stamp),
                      depth_stamp_ns=str(depth_stamp))
        # 우선 입력 인덱스에 맞는 결과 한 칸을 만들고 실패해도 유지한다. 빈 입력이면 빈 목록이 된다.
        results.append(result)
        if not isinstance(detection, Mapping):
            result["reason"] = "invalid_detection"
            continue
        object_id = detection.get("object_id")
        if object_id is not None and (not isinstance(object_id, str) or not object_id.strip()):
            result["reason"] = "invalid_object_id"
            continue
        if object_id is not None:
            result["object_id"] = object_id

        bbox = detection.get("bbox")
        try:
            if not isinstance(bbox, (list, tuple)) or len(bbox) != 4 or any(type(edge) is not int for edge in bbox):
                raise ValueError("bbox must contain four integer edges")
            result["bbox"] = tuple(bbox)
            result["center_rgb"] = bbox_center(bbox, width=width, height=height)
        except ValueError as exc:
            result.update(reason="invalid_bbox", detail=str(exc))
            continue

        try:
            measurement = measure_detection(
                frame.depth, frame.valid, frame.rgb_shape, frame.rgb_maps,
                {"bbox": list(bbox)}, frame.ray, center_radius=radius,
            )
        # 정렬 영역이 사라지거나 영상 계산이 실패하면 해당 물품에 원인을 남긴 뒤 다음 물품을 처리한다.
        except (ValueError, OverflowError, cv2.error) as exc:
            result.update(reason="depth_measurement_error", detail=str(exc))
            continue

        # 프레임 시각 구간을 확인하고 TF와 안정화 이력을 함께 사용한다. 초기화된 구간에 이력을 쓰지 않는다.
        with capture_guard:
            if epoch is not None and epoch != transforms.capture_epoch:
                result["reason"] = "capture_epoch_expired"
                continue
            result.update(measurement)
            if measurement["xyz_m"] is None:
                result["reason"] = measurement["depth_status"]
            else:
                # 배치의 첫 유효 Depth에서만 촬영 시점 TF를 조회한다.
                if capture_tf is None:
                    capture_tf = transforms.at_capture(optical_frame, depth_stamp)
                result.update(transforms.locate(
                    measurement["xyz_m"], optical_frame, depth_stamp, capture_tf=capture_tf,
                ))
                if result["map_xyz_m"] is None:
                    result.update(status="partial", reason=result["tf_status"])
                else:
                    result.update(status="success", reason=None)

            # 이 로봇의 다음 시계 초기화에서 사용 중인 안정화 모듈의 로봇별 이력을 비운다.
            if stabilizer is not None and object_id is not None:
                if epoch is not None:
                    transforms.stabilizers.add(stabilizer)
                stable = stabilizer.update(
                    robot_id, object_id, capture_stamp_ns=depth_stamp,
                    distance_m=result["distance_m"], map_xyz_m=result["map_xyz_m"],
                )
                result["stabilization"] = dict(asdict(stable), has_min_samples=stable.has_min_samples)

    return results
