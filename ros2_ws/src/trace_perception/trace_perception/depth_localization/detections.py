# 탐지 모델이 원본 RGB에 지정한 사각형을 실제 Depth 측정 위치로 연결한다.
# 위치 추정 API와 다중 물품 처리에서 공통으로 사용하는 측정 단계다.
"""Convert model regions from the source RGB grid to the displayed depth grid."""

from math import floor

import cv2
import numpy as np

from .geometry import bbox_center, depth_inliers, measure


# 정렬된 깊이와 원본 RGB의 BBox 또는 0/1 영역을 받는다. 측정 픽셀과 거리·카메라 좌표를 반환한다.
# 기본 경로는 영역 전체를 사용하고, 중심 반경을 지정하면 BBox 중심 주변의 강건한 추정을 사용한다.
def measure_detection(depth, valid, rgb_shape, rgb_maps, region, ray_at, *, center_radius=None):
    height, width = rgb_shape
    if ("bbox" in region) == ("mask" in region):
        raise ValueError("bbox 또는 mask 하나를 지정해야 합니다")
    if "bbox" in region:
        bbox = region["bbox"]
        if not isinstance(bbox, list) or len(bbox) != 4 or any(type(x) is not int for x in bbox):
            raise ValueError("bbox는 정수 [x_min, y_min, x_max, y_max]가 필요합니다")
        x0, y0, x1, y1 = bbox
        if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
            raise ValueError("bbox가 RGB 영상 범위를 벗어났습니다")
        mask = np.zeros(rgb_shape, dtype=np.uint8)
        mask[y0:y1, x0:x1] = 1
    else:
        if center_radius is not None:
            raise ValueError("중심 Depth 추정에는 BBox가 필요합니다")
        mask = np.asarray(region["mask"])
        if mask.shape != rgb_shape or mask.dtype.kind not in "bui" or np.any((mask != 0) & (mask != 1)):
            raise ValueError("mask는 원본 RGB 해상도의 0/1 배열이어야 합니다")
        mask = mask.astype(np.uint8)
    # 영역 표시도 RGB와 같은 보정표로 옮긴다. 가장 가까운 픽셀의 값을 가져와 0/1을 유지한다.
    if rgb_maps is not None:
        mask = cv2.remap(mask, *rgb_maps, cv2.INTER_NEAREST)
    if not mask.any():
        raise ValueError("정렬된 영상에 포함되는 영역 픽셀이 없습니다")

    rows, cols = np.nonzero(mask)
    if center_radius is not None:
        center = bbox_center(bbox, width=width, height=height)
        if rgb_maps is None:
            u, v = map(floor, center)
        else:
            # remap stores source coordinates in OpenCV's pixel-center convention.
            # 상자 경계 기준 좌표에서 0.5를 빼면 OpenCV의 픽셀 중심 기준과 맞는다.
            # 보정된 영역에서 원본 참조 위치가 그 중심에 가장 가까운 픽셀을 찾는다.
            map_x, map_y = rgb_maps
            cx, cy = center
            index = np.argmin((map_x[rows, cols] - (cx - 0.5))**2
                              + (map_y[rows, cols] - (cy - 0.5))**2)
            u, v = int(cols[index]), int(rows[index])
        return measure_center_depth(depth, valid, mask, u, v, center_radius, ray_at)

    selected = valid[rows, cols]
    # Use the valid region pixel closest to its centroid for the projection ray.
    if selected.any():
        index = np.argmin((rows[selected] - rows.mean())**2 + (cols[selected] - cols.mean())**2)
        u, v = int(cols[selected][index]), int(rows[selected][index])
    else:
        u, v = int(cols[0]), int(rows[0])
    result = measure(depth, valid, u, v, 0, ray_at(u, v), region=mask)
    return dict(result, pixel=[u, v])


# 중심 주변에서 유효 표본만 모아 MAD로 거른 뒤 거리·좌표와 깊이 상태를 반환한다.
# 기본 반경 2는 (2×2+1)픽셀씩의 5×5 창이다. 한 픽셀에만 의존하는 위험을 줄이고
# 영역 전체보다 중심 근처에 집중한다. 창을 키우면 표본과 배경 혼입이 함께 늘 수 있다.
# 작은 상자나 경계에서는 창이 줄고, 배경이 표본 대부분을 차지하면 배경을 잴 수 있다.
def measure_center_depth(depth, valid, mask, u, v, radius, ray_at):
    window = np.s_[max(0, v-radius):v+radius+1, max(0, u-radius):u+radius+1]
    local_depth = depth[window]
    selected = (mask[window] != 0) & valid[window]
    samples = local_depth[selected]
    inliers, status = depth_inliers(samples)
    # 부족하거나 깊이 분포가 모호하면 거리를 추정하지 않아 후속 TF 단계에 잘못된 점이 전달되지 않는다.
    if inliers is None:
        return dict(pixel=None, pixel_mm=None, median_mm=None, samples=0,
                    xyz_m=None, distance_m=None, depth_status=status,
                    valid_samples=int(samples.size))

    rows, cols = np.nonzero(selected)
    rows, cols = rows[inliers], cols[inliers]
    # Project through an inlier nearest the sampling center.
    # 창 내부 인덱스에 창의 시작 좌표를 더해 전체 영상 픽셀로 되돌린다.
    # 역투영에는 대표 깊이를 만든 표본 중 중심에 가까운 픽셀의 광선을 사용한다.
    y0, x0 = window[0].start, window[1].start
    index = np.argmin((cols + x0 - u)**2 + (rows + y0 - v)**2)
    x, y = int(cols[index]), int(rows[index])
    region = np.zeros_like(selected)
    region[rows, cols] = True
    result = measure(local_depth, selected, x, y, 0, ray_at(x + x0, y + y0), region=region)
    return dict(result, pixel=[x + x0, y + y0], depth_status=status,
                valid_samples=int(samples.size))
