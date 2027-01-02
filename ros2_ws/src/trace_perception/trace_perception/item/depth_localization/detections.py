"""모델이 찾은 상자의 한가운데에서 Depth를 재어 카메라 기준 위치를 구한다."""
import math

import cv2
import numpy as np

from .geometry import bbox_center, depth_inliers

# 상자 중심에서 양쪽으로 2픽셀씩, 5x5칸을 본다. 한 픽셀만 쓰면 튀는 값에 속고, 넓히면 배경이 섞인다.
RADIUS = 2


def measure_detection(frame, box):
    """(카메라 기준 좌표, 직선거리, 못 구한 이유)를 돌려준다. 단위는 m이고, 못 구하면 앞의 두 값이 None이다."""
    height, width = frame.rgb_shape
    cx, cy = bbox_center(box, width=width, height=height)
    x1, y1, x2, y2 = box
    mask = np.zeros(frame.rgb_shape, dtype=np.uint8)
    mask[y1:y2, x1:x2] = 1
    # Depth는 렌즈 왜곡을 편 컬러 영상에 맞춰져 있다. 상자도 같은 표로 옮겨야 같은 곳을 가리킨다.
    map_x, map_y = frame.rgb_maps
    mask = cv2.remap(mask, map_x, map_y, cv2.INTER_NEAREST)
    rows, columns = np.nonzero(mask)
    if not len(rows):  # 영상 가장자리라 펴는 동안 사라진 상자
        raise ValueError('펴진 영상에 상자가 남지 않았습니다')
    # 편 영상에서 원래 상자의 중심이 옮겨 간 픽셀을 찾는다. 0.5는 상자 경계와 픽셀 중심의 기준 차이다.
    nearest = np.argmin((map_x[rows, columns] - (cx - 0.5))**2 + (map_y[rows, columns] - (cy - 0.5))**2)
    u, v = int(columns[nearest]), int(rows[nearest])

    # 중심 둘레 5x5칸에서 상자 안이고 거리를 아는 픽셀만 모은다.
    left, top = max(0, u - RADIUS), max(0, v - RADIUS)
    window = np.s_[top:v + RADIUS + 1, left:u + RADIUS + 1]
    selected = (mask[window] != 0) & frame.valid[window]
    samples = frame.depth[window][selected]
    inliers, reason = depth_inliers(samples)  # 비슷한 거리끼리 모인 픽셀만 남긴다
    if inliers is None:
        return None, None, reason

    # 거리에 쓴 픽셀 가운데 중심에 가장 가까운 픽셀의 방향으로 좌표를 구한다.
    rows, columns = np.nonzero(selected)
    rows, columns = rows[inliers] + top, columns[inliers] + left
    nearest = np.argmin((columns - u)**2 + (rows - v)**2)
    z = float(np.median(samples[inliers])) / 1000  # 카메라 정면 방향의 거리. mm를 m로 바꾼다
    x, y = (float(part) * z for part in frame.ray(int(columns[nearest]), int(rows[nearest])))
    return [x, y, z], math.hypot(x, y, z), ''
