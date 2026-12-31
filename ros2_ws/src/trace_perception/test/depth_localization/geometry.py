# 영상의 픽셀과 깊이값을 실제 카메라 공간의 좌표로 바꾸는 계산 모듈이다.
# app.py의 클릭 측정과 detections.py의 물품 측정이 같은 거리 계산을 사용한다.
"""Alignment and measurement in the shared camera optical frame."""

import math
from numbers import Integral, Real

import cv2
import numpy as np


def bbox_center(bbox, *, width, height):
    """Return the continuous (x, y) center in the original RGB image.

    BBox edges are in pixel units with origin at the top-left image corner.
    Bounds are half-open: [x1, x2) × [y1, y2), with positive width and height.
    Finite fractional edges are allowed. The box must fit inside the image.

    The RGB pixel containing the center has indices (floor(x), floor(y)).
    A center on a pixel boundary selects the pixel to the right or below.
    This geometric point does not select or validate a Depth sample.
    """
    if any(isinstance(size, bool) or not isinstance(size, Integral) or size <= 0
           for size in (width, height)):
        raise ValueError("영상 너비와 높이는 양의 정수여야 합니다")
    try:
        x1, y1, x2, y2 = bbox
    except (TypeError, ValueError) as exc:
        raise ValueError("BBox는 (x1, y1, x2, y2) 네 좌표가 필요합니다") from exc
    if any(isinstance(edge, bool) or not isinstance(edge, Real)
           for edge in (x1, y1, x2, y2)):
        raise ValueError("BBox 좌표는 실수여야 합니다")
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        raise ValueError("BBox는 영상 범위 안에 있고 너비와 높이가 양수여야 합니다")
    # 왼쪽·오른쪽, 위쪽·아래쪽 경계의 평균이 상자의 기하학적 중심이다.
    # 예를 들어 x 범위가 [2, 5)이면 중심은 3.5, 이를 포함하는 픽셀 열은 내림한 3이다.
    return (float(x1) + float(x2)) / 2, (float(y1) + float(y2)) / 2


# CameraInfo의 렌즈 특성과 영상 크기를 보관한다. fx·fy는 가로·세로 초점 거리(픽셀),
# cx·cy는 카메라의 정면 축이 영상과 만나는 위치(픽셀), d는 렌즈 왜곡 보정 계수다.
class Calibration:
    def __init__(self, info, rectified=False):
        self.size = (info.width, info.height)
        self.frame = info.header.frame_id
        self.k = np.asarray(info.k, dtype=float).reshape(3, 3)
        self.d = np.asarray(info.d, dtype=float)
        self.model = info.distortion_model
        # 영상 일부만 쓰거나 픽셀을 묶으면 기존 픽셀 기준이 달라질 수 있어 이 경우는 중단한다.
        if info.binning_x > 1 or info.binning_y > 1 or any(
            (info.roi.x_offset, info.roi.y_offset, info.roi.width, info.roi.height)
        ):
            raise ValueError("CameraInfo ROI·binning 미지원")
        if rectified:
            p = np.asarray(info.p, dtype=float).reshape(3, 4)
            rotation = np.asarray(info.r).reshape(3, 3)
            if not np.allclose(p[:, 3], 0) or not np.allclose(rotation, np.eye(3)):
                raise ValueError("Depth P/R에 별도 카메라 좌표 변환이 포함되어 있습니다")
            self.k = p[:, :3]
            self.d = np.zeros(5)
            self.model = "plumb_bob"
        if not np.isfinite(self.k).all() or min(self.k[0, 0], self.k[1, 1]) <= 0:
            raise ValueError("CameraInfo 내부 파라미터가 유효하지 않습니다")
        if not np.isfinite(self.d).all():
            raise ValueError("CameraInfo 왜곡 계수가 유효하지 않습니다")
        if not self.d.size:
            self.d = np.zeros(5)

    # 목표 내부 파라미터와 (너비, 높이)를 받아, 출력 픽셀마다 읽어 올 원본 위치를 반환한다.
    def maps(self, target, size):
        if self.model == "equidistant":
            return cv2.fisheye.initUndistortRectifyMap(
                self.k, self.d, np.eye(3), target, size, cv2.CV_32FC1
            )
        if self.model not in ("plumb_bob", "rational_polynomial", ""):
            raise ValueError(f"지원하지 않는 왜곡 모델: {self.model}")
        return cv2.initUndistortRectifyMap(
            self.k, self.d, None, target, size, cv2.CV_32FC1
        )

    # 원본 픽셀 (u, v)에서 렌즈 왜곡을 제거한 뒤, 깊이 1일 때의 (X, Y) 방향을 구한다.
    def ray(self, u, v):
        pixel = np.array([[[u, v]]], dtype=float)
        if self.model == "equidistant":
            return cv2.fisheye.undistortPoints(pixel, self.k, self.d)[0, 0]
        if self.model not in ("plumb_bob", "rational_polynomial", ""):
            raise ValueError(f"지원하지 않는 왜곡 모델: {self.model}")
        return cv2.undistortPoints(pixel, self.k, self.d)[0, 0]


# 깊이 영상과 허용 범위(mm)를 받아 계산에 쓸 픽셀만 True로 표시한다.
# 범위 밖, 0, 65535와 NaN·Inf는 비교 조건을 통과하지 못한다.
def valid_depth(depth, minimum, maximum):
    return (depth > 0) & (depth >= minimum) & (depth <= maximum) & (depth < 65535)


def depth_inliers(samples):
    """Return a dominant group from already validated depth samples in mm."""
    if samples.size < 3:
        return None, "insufficient_samples"
    # 중앙값은 정렬했을 때 가운데 값이므로 소수의 극단값이 평균보다 영향을 덜 준다.
    # MAD는 각 값과 이 중앙값 사이 거리의 중앙값으로, 표본이 보통 얼마나 흩어지는지 나타낸다.
    median = np.median(samples)
    deviations = np.abs(samples - median)
    mad = np.median(deviations)
    # The floor accommodates quantization. The cap prevents mixed surfaces
    # from inflating MAD enough to accept both depth groups.
    # MAD에 1.4826을 곱해 정규분포에서의 표준편차 눈금으로 환산하고 그 3배를 기준으로 삼는다.
    # 최소 15 mm, 최대 max(30 mm, 중앙값의 2%)로 제한한다. 실장비 최적값은 검증하지 않았다.
    tolerance = min(max(15, 3 * 1.4826 * mad), max(30, 0.02 * median))
    inliers = deviations <= tolerance
    count = np.count_nonzero(inliers)
    # 최소 3개이면서 전체 유효 표본의 2/3 이상이 한 깊이 근처에 있어야 결과를 채택한다.
    if count < 3 or 3 * count < 2 * samples.size:
        return None, "ambiguous_depth"
    return inliers, "ok"


# 깊이(mm), 유효 여부, 픽셀과 광선 방향을 받아 주변 창 또는 지정 영역의 중앙값으로 측정한다.
# 반환값은 픽셀 깊이·대표 깊이(mm), 표본 수, 카메라 좌표와 직선거리(m)다.
def measure(depth, valid, u, v, radius, ray, *, region=None):
    height, width = depth.shape
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError("이미지 범위를 벗어난 좌표입니다")
    area = np.s_[max(0, v-radius):v+radius+1, max(0, u-radius):u+radius+1]
    samples = depth[valid & (region != 0)] if region is not None else depth[area][valid[area]]
    result = {
        "pixel_mm": int(depth[v, u]) if valid[v, u] else None,
        "median_mm": None,
        "samples": int(samples.size),
        "xyz_m": None,
        "distance_m": None,
    }
    if samples.size:
        result["median_mm"] = float(np.median(samples))
        # 깊이는 렌즈 정면 축 방향의 Z다. mm를 m로 바꾼 뒤 광선의 X/Z, Y/Z 비율을
        # 곱하면 (X, Y, Z)가 된다. 카메라에서 점까지의 직선거리는 이 세 성분의 길이다.
        z = result["median_mm"] / 1000
        x, y = (float(component) * z for component in ray)
        distance = math.hypot(x, y, z)
        if not all(map(math.isfinite, (x, y, z, distance))):
            raise ValueError("카메라 좌표 또는 직선거리가 유한하지 않습니다")
        result.update(xyz_m=[x, y, z], distance_m=distance)
    return result
