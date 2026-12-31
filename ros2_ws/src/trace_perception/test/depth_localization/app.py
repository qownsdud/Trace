# 로봇의 센서 데이터를 받아 같은 시간·픽셀 기준으로 맞춘 뒤 Flask로 검증 화면에 제공한다.
# RGB는 물체의 색을 담고, Depth는 각 픽셀의 깊이를 담는다. 색 영상만으로는 여기서 거리를 계산하지 않는다.
# 이 앱은 저장소의 단위 테스트로 확인했으며, 실제 터틀봇의 정렬·동기화·거리 오차 검증은 별도 절차다.
# 최종 모델과 관제 전송은 연결되지 않았다. UI는 외부 탐지 제공자를 연결할 수 있는 경로만 갖는다.
"""Standalone ROS 2 / Flask viewer for OAK-D depth measurements."""

import argparse
import base64
from collections import deque
from dataclasses import dataclass
from io import BytesIO
from math import isfinite
import os
from pathlib import Path
from threading import Lock, Thread
from time import monotonic

import cv2
from cv_bridge import CvBridge
from flask import Flask, jsonify, request, send_file
from message_filters import ApproximateTimeSynchronizer, SimpleFilter
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from detections import measure_detection
from detection_view import view_items
from geometry import Calibration, measure, valid_depth
from localization import MapImage, RobotTransforms

MODES = ("raw", "both", "rgb")
# CLI와 웹에서 같은 안내를 표시해 비단위 배율로 원본 픽셀 모드에 들어가지 않게 한다.
FOCAL_RAW_ERROR = "원본 픽셀 비교 모드는 --focal-scale 1.0에서만 사용할 수 있습니다"
DEPTH_TRANSPORTS = ("raw", "compressedDepth")
# compressed_depth_image_transport의 설정 헤더는 12바이트이며, 일부 발행기는 PNG만 보낸다.
DEPTH_HEADER_SIZE = 12
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
STREAMS = ("RGB", "Depth")
# RGB와 Depth는 따로 도착하므로 잠깐 대기할 공간을 둔다. 한쪽 스트림당 최대 6개이며,
# 짝을 못 찾은 프레임은 최대 0.35초 대기를 기준으로 정리한다. 통계는 최근 5초의 수신 메시지를 본다.
SYNC_QUEUE_SIZE = 6
SYNC_MAX_WAIT = 0.35
SYNC_STATS_WINDOW = 5.0
ROS_ENV = ("ROS_DISCOVERY_SERVER", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_SUPER_CLIENT")


# ROS 메시지 헤더에 있는 촬영 시각의 초·나노초를 합쳐 동기화와 TF에서 사용할 정수 ns로 만든다.
def stamp(message):
    time = message.header.stamp
    return time.sec * 1_000_000_000 + time.nanosec


# 로봇의 압축 RGB를 OpenCV 영상 배열(BGR 채널 순서)로 푼다. 읽을 수 없으면 측정을 진행하지 않는다.
def decode_rgb(message):
    data = np.frombuffer(message.data, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError(f"압축 RGB 디코딩 실패 ({message.format})")
    return image


# CompressedImage의 PNG를 단일 채널 uint16 mm 배열로 푼다. 포맷이나 데이터가 틀리면 ValueError를 낸다.
def decode_compressed_depth(message):
    encoding, _, transport = message.format.partition(";")  # 원본 인코딩과 압축 방식 분리
    if encoding.strip() != "16UC1":
        raise ValueError(f"Depth 인코딩 {encoding.strip()!r}: 16UC1 필요")
    # 코덱명이 없는 기존 compressedDepth 표기도 아래 PNG 시그니처로 실제 코덱을 확인한다.
    if transport.split() not in (["compressedDepth"], ["compressedDepth", "png"]):
        raise ValueError(f"Depth 압축 포맷 {message.format!r}: compressedDepth PNG 필요")
    data = np.frombuffer(message.data, dtype=np.uint8)  # ROS 바이트 버퍼를 복사 없이 읽는다.
    for offset in (0, DEPTH_HEADER_SIZE):
        if data[offset:offset + len(PNG_SIGNATURE)].tobytes() == PNG_SIGNATURE:
            break  # 정확히 PNG 시작 위치 또는 설정 헤더 직후에 있는 시그니처만 허용한다.
    else:
        raise ValueError("Depth 압축 데이터에 PNG 시그니처가 없습니다")
    try:
        depth = cv2.imdecode(data[offset:], cv2.IMREAD_UNCHANGED)  # 원본 비트 깊이와 채널 유지
    except cv2.error as exc:
        raise ValueError("Depth PNG 디코딩 실패") from exc
    if depth is None:
        raise ValueError("Depth PNG 디코딩 실패")
    return depth  # 배열 타입과 크기는 raw와 같은 검사 경로에서 확인한다.


# 3×3 내부 파라미터에서 로그와 API에 표시할 [fx, fy, cx, cy]를 꺼낸다.
def intrinsic_values(matrix):
    return [float(matrix[0, 0]), float(matrix[1, 1]), float(matrix[0, 2]), float(matrix[1, 2])]


@dataclass
class Arrival:
    time: float
    matched: bool = False


@dataclass
# 같은 촬영 쌍에서 나온 깊이 배열과 유효 표시, 보정표, 시각, 브라우저용 메타데이터를 묶는다.
class Frame:
    received_at: float
    depth: np.ndarray
    valid: np.ndarray
    depth_cal: Calibration
    measurement_k: np.ndarray  # 정렬이 끝난 픽셀의 좌표 계산에만 사용하는 내부 파라미터
    rgb_shape: tuple
    rgb_maps: tuple | None
    rgb_stamp: int
    depth_stamp: int
    metadata: dict
    capture_epoch: int = 0  # 촬영 시계가 재시작되면 이전 프레임과 구별한다.

    # 화면의 점을 깊이 1인 평면으로 옮긴 방향(X/Z, Y/Z)을 반환한다.
    # 보정 영상의 경우 중심(cx, cy)에서 벗어난 픽셀 수를 초점 거리(fx, fy)로 나눈다.
    # 원본 영상은 렌즈 왜곡이 포함돼 geometry.Calibration.ray에서 먼저 보정한다.
    def ray(self, u, v):
        if self.metadata["mode"] == "raw":
            ray = self.depth_cal.ray(u, v)
        else:
            ray = (
                (u - float(self.measurement_k[0, 2])) / float(self.measurement_k[0, 0]),
                (v - float(self.measurement_k[1, 2])) / float(self.measurement_k[1, 1]),
            )
        if not all(map(isfinite, ray)):
            raise ValueError("픽셀 역투영 결과가 유한하지 않습니다")
        return ray


# 로봇 한 대의 RGB·Depth와 보정 메시지를 받아 짝을 만들고, 해당 로봇의 TF 저장소를 관리한다.
class Camera(Node):
    # 실행 옵션과 로봇 네임스페이스로 영상·보정 구독과 로봇별 TF를 구성한다.
    def __init__(self, options, namespace):
        super().__init__("depth_localization_viewer", namespace=f"/{namespace}")
        self.options = options
        self.focal_scale = options.focal_scale  # 두 로봇에 같은 실행 옵션을 적용한다.
        self.bridge = CvBridge()
        self.lock = Lock()
        self.mode = options.mode
        self.info = [None, None]
        self.arrivals = [deque(maxlen=300), deque(maxlen=300)]
        self.pending = [{}, {}]
        self.last_stamps = [None, None]
        self.frames = deque(maxlen=20)
        self.previews = [None, None]
        self.preview_times = [0.0, 0.0]
        self.preview_errors = [None, None]
        self.sequence = 0
        self.error = None
        self.maps = {}
        filters = [SimpleFilter(), SimpleFilter()]
        # 시간 동기화는 헤더의 촬영 시각이 가까운 두 메시지를 짝짓는 과정이다.
        # ROS 동기화 함수는 허용차를 초로 받으므로 CLI의 ms 값을 1,000으로 나눈다.
        self.sync = ApproximateTimeSynchronizer(filters, SYNC_QUEUE_SIZE, options.slop_ms / 1000)
        self.sync.registerCallback(self.on_pair)
        prefix = f"/{namespace}" if namespace else ""
        self.transforms = RobotTransforms(self, namespace, options)
        self.get_logger().info("ROS 환경 " + " ".join(
            f"{key}={os.environ.get(key, '<unset>')}" for key in ROS_ENV
        ))
        image_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        # 표시용 정렬 모드와 별도로 Depth 전송 방식에 맞는 메시지 타입과 토픽을 고른다.
        depth_transport = options.depth_transport
        depth_type, depth_suffix = (
            (CompressedImage, "/image_raw/compressedDepth")
            if depth_transport == "compressedDepth" else (Image, "/image_raw")
        )
        rgb_topic = f"{prefix}/oakd/rgb"
        depth_topic = f"{prefix}/oakd/stereo"
        streams = (
            (rgb_topic, CompressedImage, "/image_raw/compressed"),
            (depth_topic, depth_type, depth_suffix),
        )
        self.get_logger().info(
            f"구독 {rgb_topic}/image_raw/compressed, {depth_topic}{depth_suffix} "
            f"(Depth 전송 방식: {depth_transport}) "
            f"(BEST_EFFORT, VOLATILE, depth={image_qos.depth}), RGB·Depth CameraInfo "
            f"(sensor_data QoS, depth={qos_profile_sensor_data.depth})"
        )
        self.get_logger().info(f"{namespace} 좌표 계산용 초점거리 배율: {self.focal_scale}")
        # 두 전송 방식 모두 원래 메시지 헤더를 동기화 콜백에 전달한다.
        for index, (topic, image_type, image_suffix) in enumerate(streams):
            self.create_subscription(
                image_type, topic + image_suffix,
                lambda msg, i=index: self.on_image(i, filters[i], msg), image_qos,
            )
            self.create_subscription(
                CameraInfo, topic + "/camera_info",
                lambda msg, i=index: self.on_info(i, msg),
                qos_profile_sensor_data,
            )

    # Depth 메시지를 uint16 mm 배열로 변환한다. CameraInfo가 있으면 배열의 원본 크기를 비교한다.
    # 동기화 전 미리보기는 CameraInfo가 아직 없어도 배열 검사를 통과하면 표시한다.
    def decode_depth(self, msg, info):
        if self.options.depth_transport == "compressedDepth":
            depth = decode_compressed_depth(msg)  # CompressedImage에는 encoding과 width·height가 없다.
        else:
            if msg.encoding != "16UC1":
                raise ValueError(f"Depth 인코딩 {msg.encoding}: 16UC1 필요")
            depth = self.bridge.imgmsg_to_cv2(msg, "passthrough")  # Raw의 행 간격과 바이트 순서는 CvBridge가 처리한다.
        if depth.ndim != 2 or depth.dtype != np.uint16 or depth.size == 0:
            raise ValueError("Depth 배열은 비어 있지 않은 단일 채널 uint16이어야 합니다")
        if info is not None and depth.shape != (info.height, info.width):
            raise ValueError("Depth 영상과 CameraInfo 해상도가 일치해야 합니다")
        return depth

    # 보정 정보가 실질적으로 바뀌면 보정표와 이전 프레임을 비워 서로 다른 보정 기준을 섞지 않는다.
    def on_info(self, index, msg):
        previous = self.info[index]
        if previous is not None and all(
            np.array_equal(getattr(previous, field), getattr(msg, field))
            for field in ("k", "d", "p", "r")
        ) and all(
            getattr(previous, field) == getattr(msg, field)
            for field in ("width", "height", "distortion_model", "binning_x", "binning_y", "roi")
        ) and previous.header.frame_id == msg.header.frame_id:
            return
        self.info[index] = msg
        self.maps.clear()
        with self.lock:
            self.frames.clear()

    # 수신 경과 시간(서버 단조 시계)과 촬영 시각(메시지 헤더)을 별도로 보관한다.
    # 연결이 끊겼다 돌아오거나 촬영 시계가 크게 역행하면 기존 큐와 프레임을 초기화한다.
    def on_image(self, index, image_filter, msg):
        now = monotonic()
        current_stamp = stamp(msg)
        with self.lock:
            arrivals = self.arrivals[index]
            last_stamp = self.last_stamps[index]
            rewound = (
                0 < current_stamp and last_stamp is not None
                and current_stamp < last_stamp - 1_000_000_000
            )
            if rewound:
                # 동기화 큐의 기존 350ms 대기 범위를 새 촬영 구간에서 허용할 TF 선행 시간으로 사용한다.
                self.transforms.reset_capture(current_stamp, int(SYNC_MAX_WAIT * 1e9), now)
            if current_stamp > 0 and not self.transforms.advance_capture(current_stamp, now):
                return  # 이전 구간의 영상이 늦게 도착한 경우에는 새 동기화 큐에 넣지 않는다.
            if rewound or (arrivals and now - arrivals[-1].time >= self.options.timeout):
                for queue in self.sync.queues:
                    queue.clear()
                for pending in self.pending:
                    pending.clear()
                self.frames.clear()
                for stream_arrivals in self.arrivals:
                    stream_arrivals.clear()
                self.last_stamps = [None, None]
                self.previews = [None, None]
                self.preview_times = [0.0, 0.0]
                self.preview_errors = [None, None]
                self.error = None
            arrival = Arrival(now)
            arrivals.append(arrival)
            if current_stamp > 0:
                self.last_stamps[index] = current_stamp
        if current_stamp > 0:
            self.sync_image(index, image_filter, msg, current_stamp, arrival)
        with self.lock:
            needs_preview = (
                (not self.frames or now - self.frames[-1].received_at > 0.4)
                and now - self.preview_times[index] >= 0.25
            )
            if needs_preview:
                self.preview_times[index] = now
        if needs_preview:
            try:
                if index == 0:
                    image = decode_rgb(msg)
                else:
                    depth = self.decode_depth(msg, self.info[index])  # 미리보기에도 같은 Depth 검사 적용
                    image, _ = self.depth_colors(depth)
                jpeg = self.encode_jpeg(image)
            except Exception as exc:
                with self.lock:
                    self.previews[index] = None
                    self.preview_errors[index] = str(exc)
            else:
                with self.lock:
                    self.previews[index] = (now, jpeg)
                    self.preview_errors[index] = None

    # 새 영상이 들어올 때 오래 기다린 미매칭 데이터를 정리하고 로봇별 동기화 큐에 이번 영상을 넣는다.
    def sync_image(self, index, image_filter, message, timestamp, arrival):
        # The single ROS executor owns the ATS queues and pending arrival metadata.
        for queue, pending in zip(self.sync.queues, self.pending):
            for old_stamp, old_arrival in list(pending.items()):
                if old_stamp not in queue or arrival.time - old_arrival.time > SYNC_MAX_WAIT:
                    queue.pop(old_stamp, None)
                    del pending[old_stamp]
        self.pending[index][timestamp] = arrival
        image_filter.signalMessage(message)

    @staticmethod
    def encode_jpeg(image):
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            raise ValueError("JPEG 인코딩 실패")
        return base64.b64encode(jpeg).decode("ascii")

    # 깊이(mm)를 유효 여부와 화면용 색으로 바꾼다. 거리는 색으로 계산하지 않고 원래 수치를 사용한다.
    def depth_colors(self, depth):
        minimum, maximum = self.options.min_mm, self.options.max_mm
        valid = valid_depth(depth, minimum, maximum)
        scale = np.clip((depth.astype(np.float32) - minimum) * 255 / (maximum - minimum), 0, 255)
        colors = cv2.applyColorMap(255 - scale.astype(np.uint8), cv2.COLORMAP_TURBO)
        colors[~valid] = 0
        return colors, valid

    # 두 헤더가 시간상 맞으면 매칭 통계를 먼저 기록한다. 영상 처리 실패와 헤더 매칭은 별개 지표다.
    def on_pair(self, rgb_msg, depth_msg):
        with self.lock:
            for pending, message in zip(self.pending, (rgb_msg, depth_msg)):
                pending[stamp(message)].matched = True
        try:
            self.process_pair(rgb_msg, depth_msg)
        except Exception as exc:
            # Prevent a conversion failure from interrupting the synchronizer.
            with self.lock:
                self.frames.clear()
                self.error = str(exc)

    # 시간상 짝을 이룬 입력을 공통 픽셀 격자에 맞춘다. 이 공간 정렬이 되어야
    # RGB에서 선택한 위치의 Depth를 읽을 수 있다. 표와 광학 프레임이 다르면 계산을 중단한다.
    def process_pair(self, rgb_msg, depth_msg):
        with self.lock:
            mode = self.mode
        rgb_stamp, depth_stamp = stamp(rgb_msg), stamp(depth_msg)
        if rgb_stamp <= 0 or depth_stamp <= 0:
            raise ValueError("RGB·Depth 촬영 시각이 필요합니다")
        if any(info is None for info in self.info):
            raise ValueError("RGB·Depth CameraInfo 대기 중")
        rgb_info, depth_info = self.info
        # both는 RGB 기준으로 두 영상을 보정하고, rgb 모드는 이미 정류된 Depth 기준에 RGB만 맞춘다.
        # raw는 보정표를 쓰지 않는다. 같은 크기여도 카메라에서 이미 정렬한 경우에만 픽셀 대응을 기대할 수 있다.
        if mode not in self.maps:
            rgb_cal = Calibration(rgb_info)
            depth_cal = Calibration(depth_info, rectified=(mode == "rgb"))
            alignment_k = rgb_cal.k if mode == "both" else depth_cal.k
            size = depth_cal.size if mode == "rgb" else rgb_cal.size
            rgb_maps = rgb_cal.maps(alignment_k, size) if mode != "raw" else None
            depth_maps = depth_cal.maps(alignment_k, size) if mode == "both" else None
            # 정렬용 행렬을 복사한 뒤 fx/fy만 곱한다. 보정표 캐시를 만들 때 한 번만 계산한다.
            measurement_k = alignment_k.copy()
            fx = float(alignment_k[0, 0]) * self.focal_scale
            fy = float(alignment_k[1, 1]) * self.focal_scale
            if not all(isfinite(value) and value > 0 for value in (fx, fy)):
                raise ValueError("초점거리 배율 적용 후 fx/fy가 유효한 양수 범위를 벗어났습니다")
            measurement_k[0, 0], measurement_k[1, 1] = fx, fy
            self.get_logger().info(
                f"{mode} Fx, Fy, Cx, Cy · 보정 전 {intrinsic_values(alignment_k)} "
                f"· 보정 후 {intrinsic_values(measurement_k)} · 배율 {self.focal_scale}"
            )
            self.maps[mode] = rgb_cal, depth_cal, alignment_k, measurement_k, rgb_maps, depth_maps
        rgb_cal, depth_cal, alignment_k, measurement_k, rgb_maps, depth_maps = self.maps[mode]
        frame = rgb_msg.header.frame_id
        if not frame or frame != depth_msg.header.frame_id or frame != rgb_cal.frame or frame != depth_cal.frame:
            raise ValueError("RGB·Depth 영상 및 CameraInfo의 광학 프레임이 일치해야 합니다")
        rgb = decode_rgb(rgb_msg)
        rgb_shape = rgb.shape[:2]
        if rgb_cal.size != rgb_shape[::-1]:
            raise ValueError("RGB 영상과 CameraInfo 해상도가 일치해야 합니다")
        depth = self.decode_depth(depth_msg, depth_info)  # 정렬 전에 원본 픽셀 격자와 자료형 검사
        if rgb_maps is not None:
            rgb = cv2.remap(rgb, *rgb_maps, cv2.INTER_LINEAR)
        # 색 영상은 주변 값을 보간한다. Depth는 물체 경계에서 앞·뒤 거리가 섞이지 않도록 한 픽셀을 택한다.
        if depth_maps is not None:
            depth = cv2.remap(depth, *depth_maps, cv2.INTER_NEAREST)
        if rgb.shape[:2] != depth.shape:
            raise ValueError("Raw 모드는 동일한 영상 해상도가 필요합니다")
        colors, valid = self.depth_colors(depth)
        blended = cv2.addWeighted(rgb, 0.55, colors, 0.45, 0)
        overlay = rgb.copy()
        overlay[valid] = blended[valid]
        jpeg = self.encode_jpeg(np.hstack((rgb, colors, overlay)))
        with self.lock:
            if mode != self.mode:
                return
            self.sequence += 1
            self.frames.append(Frame(monotonic(), depth, valid, depth_cal, measurement_k,
                                     rgb_shape, rgb_maps, rgb_stamp, depth_stamp, {
                "id": self.sequence,
                "mode": mode,
                "image": jpeg,
                "width": depth.shape[1],
                "height": depth.shape[0],
                "delta_ms": (rgb_stamp - depth_stamp) / 1e6,
                "rgb_stamp_ns": str(rgb_stamp),
                "depth_stamp_ns": str(depth_stamp),
                "valid_pct": 100 * float(valid.mean()),
                "frame": frame,
                "rgb_d": list(rgb_info.d),
                "depth_d": list(depth_info.d),
                "intrinsics": intrinsic_values(alignment_k),  # 기존 API 필드는 정렬 기준을 유지한다.
                "measurement_intrinsics": intrinsic_values(measurement_k),
                "focal_scale": self.focal_scale,
                "capture_epoch": self.transforms.capture_epoch,
            }, capture_epoch=self.transforms.capture_epoch))
            self.error = None

    # 최근 5초에 앱에 도착한 두 스트림 메시지 중 동기화 큐에서 짝을 찾은 비율(%)을 반환한다.
    # 앱에 도착하기 전에 유실된 메시지와 매칭 후 보정 성공 여부는 이 비율에 반영되지 않는다.
    def sync_success_pct(self, now):
        recent = [sample for arrivals in self.arrivals for sample in arrivals
                  if now - sample.time < SYNC_STATS_WINDOW]
        if not recent:
            return None
        return 100 * sum(sample.matched for sample in recent) / len(recent)

    def stream_receiving(self, now):
        return [bool(arrivals) and now - arrivals[-1].time < self.options.timeout
                for arrivals in self.arrivals]

    def status(self, now):
        fps = []
        for arrivals in self.arrivals:
            recent = [sample.time for sample in arrivals if now - sample.time < self.options.timeout]
            fps.append(round((len(recent) - 1) / (recent[-1] - recent[0]), 1)
                       if len(recent) > 1 and recent[-1] > recent[0] else 0)
        missing = [name for name, receiving in zip(STREAMS, self.stream_receiving(now))
                   if not receiving]
        if missing:
            return "수신 중단 또는 대기 중: " + ", ".join(missing), fps
        if not self.frames or now - self.frames[-1].received_at >= self.options.timeout:
            missing_info = [name for name, info in zip(STREAMS, self.info) if info is None]
            if missing_info:
                return "CameraInfo 미수신: " + ", ".join(missing_info), fps
            if self.error:
                return self.error, fps
            if all(value is not None for value in self.last_stamps):
                delta = (self.last_stamps[0] - self.last_stamps[1]) / 1e6
                return (f"동기화 대기 중 · 최근 RGB−Depth {delta:+.1f} ms "
                        f"· 허용차 {self.options.slop_ms:g} ms"), fps
            return "동기화 영상 대기 중", fps
        return "연결됨", fps


# 로봇별 센서 저장소와 지도 데이터를 읽는 웹 API를 만든다. 탐지 제공자는 나중에 주입할 수 있다.
def web_app(cameras, map_image, *, detection_provider=None):
    """Create the viewer. An optional provider returns the latest DetectionBatch per robot."""
    app = Flask(__name__)
    app.config["MAX_CONTENT_LENGTH"] = 8 * 1024 * 1024
    first_robot = next(iter(cameras))

    @app.get("/")
    def index():
        return send_file(Path(__file__).with_name("index.html"))

    @app.get("/detection-view.js")
    def detection_script():
        return send_file(Path(__file__).with_name("detection_view.js"), mimetype="text/javascript")

    @app.get("/config")
    def config():
        return jsonify(robots=list(cameras), map=map_image.metadata())

    @app.get("/map.png")
    def occupancy_map():
        return send_file(BytesIO(map_image.png), mimetype="image/png")

    @app.get("/poses")
    def poses():
        result = {}
        for robot, camera in cameras.items():
            pose, status = camera.transforms.current_pose()
            result[robot] = dict(pose=pose, status=status, frame=camera.transforms.map_frame)
        return jsonify(result)

    @app.get("/frame")
    def frame():
        camera = cameras.get(request.args.get("robot", first_robot))
        if camera is None:
            return jsonify(error="알 수 없는 로봇"), 404
        latest = None
        with camera.lock:
            now = monotonic()
            status, fps = camera.status(now)
            result = {"status": status, "fps": fps, "mode": camera.mode,
                      "stream_receiving": camera.stream_receiving(now),
                      "sync_success_pct": camera.sync_success_pct(now),
                      "camera_info": [info is not None for info in camera.info]}
            result["focal_scale"] = camera.focal_scale  # 프레임 대기 중에도 UI 모드 선택에 사용한다.
            if status == "연결됨":
                latest = camera.frames[-1]
                if request.args.get("after") != str(latest.metadata["id"]):
                    result["frame"] = latest.metadata
            else:
                result["previews"] = [
                    preview[1] if preview and now - preview[0] < camera.options.timeout else None
                    for preview in camera.previews
                ]
                result["preview_errors"] = camera.preview_errors.copy()
            # TF 조회도 프레임 선택과 같은 잠금에서 수행해 역행 직후 새 TF를 섞지 않는다.
            result["tf_status"] = (
                camera.transforms.at_capture(latest.metadata["frame"], latest.depth_stamp)[2]
                if latest else "촬영 시점 TF 확인 대기 중"
            )
        return jsonify(result)

    @app.post("/mode")
    def mode():
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            return jsonify(error="JSON 객체가 필요합니다"), 400
        camera = cameras.get(request.args.get("robot", first_robot))
        selected = body.get("mode")
        if camera is None or selected not in MODES:
            return jsonify(error="지원하지 않는 로봇 또는 정렬 모드입니다"), 400
        if selected == "raw" and camera.focal_scale != 1.0:
            return jsonify(error=FOCAL_RAW_ERROR), 400
        with camera.lock:
            if camera.mode != selected:
                camera.mode = selected
                camera.frames.clear()
        return jsonify(mode=selected)

    # 연결 중이고 서버에서 프레임을 만든 뒤 만료 시간이 지나지 않았을 때만 화면과 측정에 사용한다.
    def find_frame(camera, predicate):
        now = monotonic()
        with camera.lock:
            status, _ = camera.status(now)
            if status == "연결됨":
                return next((frame for frame in reversed(camera.frames)
                             if now - frame.received_at < camera.options.timeout
                             and predicate(frame)), None)
        return None

    @app.get("/detections")
    # 외부 탐지 결과의 두 촬영 시각에 맞는 영상만 보낸다. 모델 미연동·대기·만료를 구분한다.
    def detection_results():
        robot_ns = request.args.get("robot", first_robot)
        camera = cameras.get(robot_ns)
        if camera is None:
            return jsonify(error="알 수 없는 로봇"), 404
        if detection_provider is None:
            return jsonify(state="unconnected")
        batch = detection_provider(robot_ns)
        if batch is None:
            return jsonify(state="waiting")
        matched = find_frame(camera, lambda item: item.rgb_stamp == batch.rgb_stamp_ns
                             and item.depth_stamp == batch.depth_stamp_ns
                             and getattr(item, "capture_epoch", 0) == batch.capture_epoch)
        if matched is None:
            return jsonify(state="expired")
        frame_id = matched.metadata["id"]
        if request.args.get("after") == str(frame_id):
            return jsonify(state="ready", frame_id=frame_id)
        result = dict(state="ready", frame_id=frame_id, items=view_items(batch.records, matched, robot_ns))
        if request.args.get("include_frame") == "1":
            result["frame"] = matched.metadata
        return jsonify(result)

    # 카메라 거리·좌표에 Depth 촬영 시점의 Base·Map 변환 결과와 측정 프레임의 시각을 붙인다.
    def localized(camera, frame, result):
        with camera.lock:
            if getattr(frame, "capture_epoch", 0) != getattr(camera.transforms, "capture_epoch", 0):
                return jsonify(error="촬영 시각이 초기화되었습니다. 최신 프레임을 사용하세요."), 409
            coordinates = camera.transforms.locate(result["xyz_m"], frame.metadata["frame"], frame.depth_stamp)
        return jsonify(
            **result,
            **coordinates,
            camera_frame=frame.metadata["frame"],
            rgb_stamp_ns=frame.metadata["rgb_stamp_ns"],
            depth_stamp_ns=frame.metadata["depth_stamp_ns"],
        )

    @app.post("/measure")
    # 화면 프레임 ID와 클릭 픽셀을 사용한다. 오래된 ID나 영상 밖 좌표는 오류로 알려 준다.
    def measurement():
        camera = cameras.get(request.args.get("robot", first_robot))
        body = request.get_json(silent=True)
        if camera is None:
            return jsonify(error="알 수 없는 로봇"), 404
        if not isinstance(body, dict) or any(type(body.get(key)) is not int for key in ("id", "u", "v")):
            return jsonify(error="프레임 ID와 정수 픽셀 좌표가 필요합니다"), 400
        frame = find_frame(camera, lambda item: item.metadata["id"] == body["id"])
        if frame is None:
            return jsonify(error="프레임이 만료되었습니다. 최신 영상에서 다시 클릭하세요."), 409
        u, v = body["u"], body["v"]
        if not (0 <= u < frame.depth.shape[1] and 0 <= v < frame.depth.shape[0]):
            return jsonify(error="이미지 범위를 벗어난 좌표입니다"), 400
        try:
            result = measure(frame.depth, frame.valid, u, v, camera.options.radius, frame.ray(u, v))
        except (ValueError, OverflowError, cv2.error) as exc:
            return jsonify(error=str(exc)), 400
        return localized(camera, frame, result)

    @app.post("/localize")
    # 기존 단일 탐지 API다. 원본 RGB 시각에 맞는 프레임을 찾아 기본 영역 또는 선택한 BBox 중심 방식으로 잰다.
    def localize_detection():
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or not isinstance(body.get("robot"), str):
            return jsonify(error="로봇 네임스페이스가 필요합니다"), 400
        camera = cameras.get(body["robot"])
        if camera is None:
            return jsonify(error="알 수 없는 로봇"), 404
        timestamp = body.get("rgb_stamp_ns")
        if not isinstance(timestamp, str) or not timestamp.isascii() or not timestamp.isdecimal():
            return jsonify(error="RGB 헤더의 나노초 타임스탬프를 문자열로 지정해야 합니다"), 400
        if ("bbox" in body) == ("mask" in body):
            return jsonify(error="bbox 또는 mask 하나를 지정해야 합니다"), 400
        method = body.get("depth_method", "region")
        if method not in ("region", "bbox_center") or (method == "bbox_center" and "bbox" not in body):
            return jsonify(error="depth_method는 region 또는 BBox와 함께 bbox_center를 사용해야 합니다"), 400
        frame = find_frame(camera, lambda item: item.metadata["rgb_stamp_ns"] == timestamp)
        if frame is None:
            return jsonify(error="해당 RGB 시각에 동기화된 Depth 프레임 없음"), 409
        try:
            result = measure_detection(
                frame.depth, frame.valid, frame.rgb_shape, frame.rgb_maps, body, frame.ray,
                center_radius=camera.options.bbox_radius if method == "bbox_center" else None,
            )
        except (ValueError, OverflowError, cv2.error) as exc:
            return jsonify(error=str(exc)), 400
        return localized(camera, frame, result)

    @app.after_request
    def prevent_cache(response):
        response.headers["Cache-Control"] = "no-store"
        return response

    return app


# 실행 인자로 로봇별 구독을 구성하고 ROS 수신과 Flask 서버를 시작한다.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", action="append", help="로봇 네임스페이스 (기본 robot1, robot2)")
    parser.add_argument("--map-yaml", type=Path, default=Path(__file__).resolve().parents[3]
                        / "trace_bringup/maps/map.yaml")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--tf-topic", default="/{namespace}/tf")
    parser.add_argument("--tf-static-topic", default="/{namespace}/tf_static")
    parser.add_argument("--tf-max-age", type=float, default=5)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--mode", choices=MODES, default="both")
    # 정렬 이후 좌표 계산의 fx/fy 배율이며 기본값 1.0은 CameraInfo의 값을 그대로 사용한다.
    parser.add_argument("--focal-scale", type=float, default=1.0,
                        help="양쪽 로봇의 좌표 계산용 fx/fy 배율 (기본 1.0)")
    # 기본 raw는 기존 Image 토픽을 사용한다. compressedDepth는 PNG CompressedImage 토픽을 선택한다.
    parser.add_argument("--depth-transport", choices=DEPTH_TRANSPORTS, default="raw",
                        help="Depth 전송 방식 (기본 raw)")
    # 도 단위의 설치 기울기 보정값이다. 양수는 실물 광축이 아래로 기울어진 경우에 사용한다.
    parser.add_argument("--robot1-camera-pitch-deg", type=float, default=0.0,
                        help="robot1 카메라 하향 기울기 보정각(도, 기본 0)")
    # 클릭과 BBox 중심 표본 창 반경은 픽셀 단위다. 기본 2는 중심 포함 5×5이며, 넓히면 배경도 섞일 수 있다.
    parser.add_argument("--radius", type=int, default=2)
    parser.add_argument("--bbox-radius", type=int, default=2)
    parser.add_argument("--min-mm", type=int, default=200)
    parser.add_argument("--max-mm", type=int, default=10000)
    # 기본 45 ms는 촬영 시각의 매칭 허용차다. 늘리면 짝이 늘 수 있지만 움직일 때 실제 장면 차이도 커질 수 있다.
    # 기본 2초 만료 제한은 연결 판정과 서버가 만든 프레임의 재사용에 적용된다.
    parser.add_argument("--slop-ms", type=float, default=45)
    parser.add_argument("--timeout", type=float, default=2)
    options = parser.parse_args()
    if not isfinite(options.focal_scale) or options.focal_scale <= 0:
        parser.error("--focal-scale에는 유한한 양수가 필요합니다")
    if options.mode == "raw" and options.focal_scale != 1.0:
        parser.error(FOCAL_RAW_ERROR)
    if not isfinite(options.robot1_camera_pitch_deg):
        parser.error("--robot1-camera-pitch-deg에는 유한한 각도(도)가 필요합니다")
    if not (0 < options.min_mm < options.max_mm < 65535 and
            options.radius >= 0 and options.bbox_radius >= 0 and
            0 < options.slop_ms < float("inf") and
            0 < options.timeout < float("inf") and 0 < options.tf_max_age < float("inf")):
        parser.error("유효한 깊이 범위, 반경, 동기화 허용차 및 타임아웃이 필요합니다")
    try:
        map_image = MapImage(options.map_yaml)
    except (OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
        parser.error(f"지도 로드 실패: {exc}")
    namespaces = dict.fromkeys(name.strip("/") for name in options.namespace or ("robot1", "robot2"))
    if "" in namespaces:
        parser.error("비어 있지 않은 로봇 네임스페이스가 필요합니다")
    if len(namespaces) > 1 and any("{namespace}" not in topic for topic in
                                  (options.tf_topic, options.tf_static_topic)):
        parser.error("두 로봇의 TF 분리를 위해 TF 토픽에 {namespace}가 필요합니다")
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    cameras = {}
    try:
        for name in namespaces:
            cameras[name] = Camera(options, name)
            executor.add_node(cameras[name])
        worker = Thread(target=executor.spin, daemon=True)
        worker.start()
        web_app(cameras, map_image).run(host=options.host, port=options.port)
    finally:
        executor.shutdown()
        if "worker" in locals():
            worker.join()
        for camera in cameras.values():
            camera.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
