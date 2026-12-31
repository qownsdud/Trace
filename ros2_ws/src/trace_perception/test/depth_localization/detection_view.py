# 서버가 7단계 물품 레코드를 정확히 같은 촬영 프레임에 맞춰 브라우저로 전달하도록 돕는다.
# 원본 RGB 기준의 BBox와 중심을 실제 표시 영상의 픽셀 좌표로 바꾼다.
"""Prepare Stage 7 records for a specific buffered viewer frame."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
# 한 로봇의 RGB·Depth 촬영 시각(ns)과 물품 데이터 묶음이다. 추후 모델 쪽에서 제공한다.
class DetectionBatch:
    rgb_stamp_ns: int
    depth_stamp_ns: int
    records: list[dict]
    capture_epoch: int = 0  # 같은 촬영 시각이 재사용돼도 시계 초기화 전 결과는 표시하지 않는다.


def overlay_geometry(bbox, rgb_shape, rgb_maps):
    """Project integer RGB BBox edges and its center to the display grid."""
    height, width = rgb_shape
    x1, y1, x2, y2 = bbox
    left, top = max(0, x1), max(0, y1)
    right, bottom = min(width, x2), min(height, y2)
    if left >= right or top >= bottom:
        return None

    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    center_visible = 0 <= cx < width and 0 <= cy < height
    # 원본 모드에서는 경계만 영상 안쪽으로 자른다. 중심은 원래 상자의 중심이며 바깥이면 표시하지 않는다.
    if rgb_maps is None:
        return {"bbox": [left, top, right, bottom], "center": [cx, cy] if center_visible else None}

    # 보정 모드에서는 상자 영역을 영상과 같은 표로 옮긴 뒤, 출력 픽셀을 감싸는 가로·세로 상자를 구한다.
    mask = np.zeros(rgb_shape, dtype=np.uint8)
    mask[top:bottom, left:right] = 1
    rows, cols = np.nonzero(cv2.remap(mask, *rgb_maps, cv2.INTER_NEAREST))
    if not rows.size:
        return None
    center = None
    if center_visible:
        map_x, map_y = rgb_maps
        # OpenCV는 정수를 픽셀 중심으로 사용한다. 화면 경계 기준 좌표에서 0.5를 빼서 비교하고
        # 그리기 좌표로 반환할 때는 0.5를 다시 더해 선택된 픽셀의 가운데에 점을 놓는다.
        index = np.argmin((map_x[rows, cols] - (cx - .5))**2
                          + (map_y[rows, cols] - (cy - .5))**2)
        center = [float(cols[index]) + .5, float(rows[index]) + .5]
    return {
        "bbox": [int(cols.min()), int(rows.min()), int(cols.max()) + 1, int(rows.max()) + 1],
        "center": center,
    }


def view_items(records, frame, robot_ns):
    """Keep records for this robot and exact RGB/Depth capture pair."""
    # 같은 로봇의 RGB·Depth 촬영 시각이 둘 다 일치할 때만 레코드와 그리기 정보를 묶어 반환한다.
    items = []
    for record in records:
        candidate = record["candidate_fields"]
        stamp = candidate["stamp"]
        internal = record["internal"]
        if (candidate["robot_ns"] != robot_ns
                or stamp["sec"] * 1_000_000_000 + stamp["nanosec"] != frame.rgb_stamp
                or internal["depth_stamp_ns"] != str(frame.depth_stamp)):
            continue
        overlay = overlay_geometry(candidate["bbox"], frame.rgb_shape, frame.rgb_maps)
        items.append({"record": record, "overlay": overlay})
    return items
