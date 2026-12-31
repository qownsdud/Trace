"""컬러·Depth 메시지 한 쌍을 풀어, 하상엽 님의 localize_batch()가 받는 Frame으로 만든다.

압축 풀기와 정렬 방식은 depth_localization/app.py의 'both' 모드와 같다. 화면용 코드는 뺐다.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .depth_localization.geometry import Calibration, valid_depth

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


def stamp_ns(message):
    """메시지의 촬영 시각을 정수 나노초로 바꾼다."""
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def decode_color(message):
    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError('컬러 영상을 풀 수 없습니다')
    return image


def decode_depth(message):
    """compressedDepth를 mm 단위 배열로 푼다. PNG 앞에 12바이트 머리말이 붙어 있을 수 있다."""
    if message.format.partition(';')[0].strip() != '16UC1':
        raise ValueError(f'Depth 형식이 16UC1이 아닙니다: {message.format}')
    data = bytes(message.data)
    offset = next((at for at in (0, 12) if data[at:at + 8] == PNG_SIGNATURE), None)
    if offset is None:
        raise ValueError('Depth에서 PNG를 찾지 못했습니다')
    depth = cv2.imdecode(np.frombuffer(data, np.uint8)[offset:], cv2.IMREAD_UNCHANGED)
    if depth is None or depth.ndim != 2 or depth.dtype != np.uint16:
        raise ValueError('Depth 영상을 풀 수 없습니다')
    return depth


@dataclass
class Frame:
    """같은 순간의 컬러와 Depth. 이름은 localize_batch()가 쓰는 이름에 맞췄다."""

    color: np.ndarray  # 원본 컬러 영상. 탐지와 사진 자르기에 쓴다
    depth: np.ndarray  # 컬러 기준으로 맞춘 Depth(mm)
    valid: np.ndarray  # 쓸 수 있는 Depth인지
    camera_matrix: np.ndarray  # 초점거리를 고친 뒤의 카메라 값
    rgb_shape: tuple
    rgb_maps: tuple
    rgb_stamp: int
    depth_stamp: int
    metadata: dict

    def ray(self, u, v):
        """픽셀 (u, v)가 카메라에서 어느 방향인지 구한다."""
        k = self.camera_matrix
        return (u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1]


class FrameBuilder:
    """카메라 정보를 기억해 두고, 영상 한 쌍마다 Frame을 만든다."""

    def __init__(self, focal_scale, depth_min_mm, depth_max_mm):
        self.focal_scale = focal_scale
        self.depth_range = depth_min_mm, depth_max_mm
        self.color_info = None
        self.depth_info = None
        self.prepared = None  # 카메라 정보로 한 번만 계산하는 값

    def set_info(self, kind, message):
        """카메라 정보는 처음 한 번만 저장한다."""
        if getattr(self, kind) is None:
            setattr(self, kind, message)

    def _prepare(self):
        color, depth = Calibration(self.color_info), Calibration(self.depth_info)
        # 렌즈 왜곡을 펴고 Depth를 컬러와 같은 픽셀 위치로 옮기는 표다.
        color_maps = color.maps(color.k, color.size)
        depth_maps = depth.maps(color.k, color.size)
        matrix = color.k.copy()
        matrix[0, 0] *= self.focal_scale
        matrix[1, 1] *= self.focal_scale
        self.prepared = color, depth, color_maps, depth_maps, matrix

    def build(self, color_message, depth_message):
        if self.color_info is None or self.depth_info is None:
            raise ValueError('camera_info를 아직 못 받았습니다')
        if self.prepared is None:
            self._prepare()
        color_cal, depth_cal, color_maps, depth_maps, matrix = self.prepared
        frame_id = color_message.header.frame_id
        if not frame_id == depth_message.header.frame_id == color_cal.frame == depth_cal.frame:
            raise ValueError('컬러와 Depth의 카메라 기준(frame_id)이 다릅니다')
        color, depth = decode_color(color_message), decode_depth(depth_message)
        if color.shape[1::-1] != color_cal.size or depth.shape[::-1] != depth_cal.size:
            raise ValueError('영상 크기가 camera_info와 다릅니다')
        depth = cv2.remap(depth, *depth_maps, cv2.INTER_NEAREST)  # 앞뒤 거리가 섞이지 않게 가까운 값 하나를 쓴다
        return Frame(color, depth, valid_depth(depth, *self.depth_range), matrix, color.shape[:2], color_maps,
                     stamp_ns(color_message), stamp_ns(depth_message), {'frame': frame_id})


def crop_jpeg(image, bbox, margin):
    """물품 상자 사방에 여백을 두고 잘라 JPEG로 만든다."""
    height, width = image.shape[:2]
    x1, y1, x2, y2 = bbox
    dx, dy = int((x2 - x1) * margin), int((y2 - y1) * margin)
    crop = image[max(0, y1 - dy):min(height, y2 + dy), max(0, x1 - dx):min(width, x2 + dx)]
    ok, jpeg = cv2.imencode('.jpg', crop)
    if not ok:
        raise ValueError('사진을 JPEG로 만들 수 없습니다')
    return jpeg.tobytes()
