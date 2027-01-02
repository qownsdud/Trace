"""영상의 픽셀과 깊이값을 다루는 계산. 상자의 중심, 렌즈 왜곡 펴기, 믿을 거리 고르기가 있다."""
import cv2
import numpy as np


def bbox_center(bbox, *, width, height):
    """상자의 한가운데 (x, y)를 돌려준다. 상자가 비었거나 영상 밖으로 나가면 ValueError."""
    x1, y1, x2, y2 = bbox
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        raise ValueError('상자가 비었거나 영상 밖으로 나갔습니다')
    return (x1 + x2) / 2, (y1 + y2) / 2


# CameraInfo의 렌즈 특성과 영상 크기를 보관한다. fx·fy는 가로·세로 초점 거리(픽셀),
# cx·cy는 카메라의 정면 축이 영상과 만나는 위치(픽셀), d는 렌즈 왜곡 보정 계수다.
class Calibration:
    def __init__(self, info):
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
