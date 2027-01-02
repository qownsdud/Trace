"""압축된 컬러와 Depth를 풀고, 같은 픽셀이 같은 곳을 가리키게 맞춘다.

결과인 Frame을 하상엽 님의 localize_batch()에 넣으면 물품의 지도 좌표가 나온다.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .depth_localization.geometry import Calibration, valid_depth

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'  # 모든 PNG 파일이 시작하는 8바이트


def stamp_ns(message):
    """메시지의 촬영 시각을 정수 나노초 하나로 바꾼다."""
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def decode_color(message):
    """JPEG으로 압축된 컬러 영상을 푼다."""
    # IGNORE_ORIENTATION: 사진에 적힌 회전 정보로 영상이 돌아가면 Depth와 어긋나므로 무시한다.
    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError('컬러 영상을 풀 수 없습니다')
    return image


def decode_depth(message):
    """PNG로 압축된 Depth를 mm 단위의 숫자 배열로 푼다."""
    # 16UC1은 픽셀마다 거리를 mm 정수로 적는 형식이다. 다른 형식이면 단위가 달라 거리가 틀린다.
    if message.format.partition(';')[0].strip() != '16UC1':
        raise ValueError(f'Depth 형식이 16UC1이 아닙니다: {message.format}')
    data = bytes(message.data)
    # ROS가 PNG 앞에 12바이트 머리말을 붙일 때가 있어, PNG가 시작하는 곳을 0번째와 12번째에서 찾는다.
    offset = next((at for at in (0, 12) if data[at:at + 8] == PNG_SIGNATURE), None)
    if offset is None:
        raise ValueError('Depth에서 PNG를 찾지 못했습니다')
    # IMREAD_UNCHANGED: 거리 값을 0~255의 밝기로 바꾸지 않고 그대로 읽는다.
    depth = cv2.imdecode(np.frombuffer(data, np.uint8)[offset:], cv2.IMREAD_UNCHANGED)
    if depth is None or depth.ndim != 2 or depth.dtype != np.uint16:
        raise ValueError('Depth 영상을 풀 수 없습니다')
    return depth


@dataclass
class Frame:
    """좌표 계산에 필요한 것을 모은 묶음. 이름은 localize_batch()가 꺼내 쓰는 이름과 같아야 한다."""

    depth: np.ndarray  # 컬러와 같은 픽셀 위치로 맞춘 Depth(mm)
    valid: np.ndarray  # 픽셀마다 쓸 수 있는 거리인지(True/False)
    camera_matrix: np.ndarray  # 카메라의 초점거리와 중심. 초점거리를 고친 뒤의 값이다
    rgb_shape: tuple  # 컬러 영상의 (높이, 너비)
    rgb_maps: tuple  # 컬러의 렌즈 왜곡을 펴는 표
    rgb_stamp: int  # 컬러를 찍은 시각(ns)
    depth_stamp: int  # Depth를 찍은 시각(ns). 이 시각의 로봇 위치로 지도 좌표를 구한다
    metadata: dict  # 카메라 기준 이름(frame). TF에서 카메라를 찾을 때 쓴다

    def ray(self, u, v):
        """픽셀 (u, v)가 카메라에서 어느 방향인지 구한다. 1m 앞에서 오른쪽, 아래로 몇 m인지를 뜻한다."""
        k = self.camera_matrix
        # (픽셀 - 영상 중심) ÷ 초점거리. 여기에 거리를 곱하면 실제 위치가 된다.
        return (u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1]


class FrameBuilder:
    """카메라 정보를 기억해 두고, 물품을 찾은 영상마다 Frame을 만든다."""

    def __init__(self, focal_scale, depth_min_mm, depth_max_mm):
        """focal_scale: 초점거리에 곱할 값, depth_min_mm과 depth_max_mm: 믿을 거리 범위(mm)."""
        self.focal_scale = focal_scale
        self.depth_range = depth_min_mm, depth_max_mm
        self.color_info = None  # 컬러 카메라 정보. 아직 못 받았으면 None
        self.depth_info = None  # Depth 카메라 정보
        self.prepared = None  # 카메라 정보로 만든 표. 처음 한 번만 계산한다

    def set_info(self, kind, message):
        """카메라 정보를 저장한다. 바뀌지 않는 값이라 처음 온 것만 쓴다."""
        if getattr(self, kind) is None:
            setattr(self, kind, message)

    def _prepare(self):
        """영상마다 다시 계산하지 않도록 맞춤 표를 미리 만든다."""
        color, depth = Calibration(self.color_info), Calibration(self.depth_info)
        # 표에는 '새 영상의 이 픽셀은 원본의 어느 픽셀에서 가져올지'가 적혀 있다.
        # 둘 다 컬러 카메라 기준(color.k)으로 만들어 같은 픽셀이 같은 방향을 보게 한다.
        color_maps = color.maps(color.k, color.size)
        depth_maps = depth.maps(color.k, color.size)
        # 로봇이 알려 주는 초점거리가 실제보다 작아서 실측한 비율을 곱한다(이유는 perception.yaml).
        matrix = color.k.copy()
        matrix[0, 0] *= self.focal_scale
        matrix[1, 1] *= self.focal_scale
        self.prepared = color, depth, color_maps, depth_maps, matrix

    def build(self, image, color_message, depth_message):
        """풀어 둔 컬러 영상과 원래 메시지 한 쌍으로 Frame을 만든다."""
        if self.color_info is None or self.depth_info is None:
            raise ValueError('camera_info를 아직 못 받았습니다')
        if self.prepared is None:
            self._prepare()
        color, depth, color_maps, depth_maps, matrix = self.prepared
        # 네 메시지가 모두 같은 카메라 기준이어야 한다. 다르면 엉뚱한 좌표가 나온다.
        frame_id = color_message.header.frame_id
        if not frame_id == depth_message.header.frame_id == color.frame == depth.frame:
            raise ValueError('컬러와 Depth의 카메라 기준(frame_id)이 다릅니다')
        depth_mm = decode_depth(depth_message)
        # 배열은 (높이, 너비), 카메라 정보는 (너비, 높이) 순서라 뒤집어 비교한다.
        if image.shape[1::-1] != color.size or depth_mm.shape[::-1] != depth.size:
            raise ValueError('영상 크기가 camera_info와 다릅니다')
        # 표대로 Depth를 옮긴다. 물품과 배경의 거리를 섞어 평균 내지 않도록 가장 가까운 픽셀 하나만 쓴다.
        depth_mm = cv2.remap(depth_mm, *depth_maps, cv2.INTER_NEAREST)
        return Frame(depth=depth_mm, valid=valid_depth(depth_mm, *self.depth_range), camera_matrix=matrix,
                     rgb_shape=image.shape[:2], rgb_maps=color_maps, rgb_stamp=stamp_ns(color_message),
                     depth_stamp=stamp_ns(depth_message), metadata={'frame': frame_id})


def crop_jpeg(image, bbox, margin):
    """이용객에게 보여 줄 물품 사진을 만든다. margin은 상자 크기에 대한 여백 비율이다."""
    height, width = image.shape[:2]
    x1, y1, x2, y2 = bbox
    dx, dy = int((x2 - x1) * margin), int((y2 - y1) * margin)  # 가로와 세로 여백(픽셀)
    # 여백을 더한 뒤 영상 밖으로 나가지 않게 자른다.
    crop = image[max(0, y1 - dy):min(height, y2 + dy), max(0, x1 - dx):min(width, x2 + dx)]
    ok, jpeg = cv2.imencode('.jpg', crop)
    if not ok:
        raise ValueError('사진을 JPEG로 만들 수 없습니다')
    return jpeg.tobytes()
