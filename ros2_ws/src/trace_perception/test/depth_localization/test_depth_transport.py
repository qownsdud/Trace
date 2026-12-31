# 합성 ROS 메시지로 Depth 구독부터 동기화와 mm 배열 저장까지 확인한다.
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip("rclpy")

from sensor_msgs.msg import CameraInfo, CompressedImage, Image

import app


# ROS 초기화 없이 구독 인자와 로그를 수집한다. 실제 동기화·디코딩·정렬 코드는 그대로 실행한다.
@pytest.fixture
def make_camera(monkeypatch):
    monkeypatch.setattr(app.Node, "__init__", lambda *args, **kwargs: None)
    # 로봇과 실행 옵션을 받아 카메라, 토픽별 콜백, 로그를 반환한다. 실제 TF 처리를 사용한다.
    def create(namespace, transport, **overrides):
        subscriptions = {}  # 토픽 이름으로 메시지 타입과 콜백을 조회한다.
        logs = []
        monkeypatch.setattr(app.Node, "get_logger", lambda self: SimpleNamespace(info=logs.append))
        monkeypatch.setattr(
            app.Node, "create_subscription",
            lambda self, msg_type, topic, callback, qos:
                subscriptions.update({topic: (msg_type, callback)}),
        )
        options = SimpleNamespace(
            depth_transport=transport, mode="both", slop_ms=45, timeout=2,
            min_mm=200, max_mm=10000,
            focal_scale=1.0, robot1_camera_pitch_deg=0.0,
            base_frame="base_link", map_frame="map", tf_max_age=5,
            tf_topic="/{namespace}/tf", tf_static_topic="/{namespace}/tf_static",
            radius=2, bbox_radius=2,
        )
        vars(options).update(overrides)  # 테스트마다 필요한 실행 옵션을 덮어쓴다.
        return app.Camera(options, namespace), subscriptions, logs

    return create


# 합성 픽셀을 PNG로 저장한 메시지 바이트를 만든다. 인코딩 실패는 테스트를 중단한다.
def png_bytes(pixels):
    success, data = cv2.imencode(".png", pixels)
    assert success
    return data.tobytes()


# 두 로봇에서 구독 타입과 토픽이 선택과 일치하고, 헤더 기반 동기화 후 mm 값이 보존되는지 확인한다.
@pytest.mark.parametrize("robot", ["robot1", "robot2"])
@pytest.mark.parametrize("transport, prefix", [
    ("raw", b""),
    ("compressedDepth", b""),
    ("compressedDepth", b"\xff\xff\xff\xff" + bytes(8)),
])
def test_depth_subscription_and_synchronized_pixels(make_camera, robot, transport, prefix):
    camera, subscriptions, logs = make_camera(robot, transport)
    rgb_base = f"/{robot}/oakd/rgb"
    depth_base = f"/{robot}/oakd/stereo"
    # 8비트보다 큰 깊이와 무효 픽셀도 원본 배열에서 정확히 보존되어야 한다.
    pixels = np.array([[0, 256, 1234], [4000, 10000, 65535]], dtype=np.uint16)
    rgb = CompressedImage(format="png", data=png_bytes(np.zeros((2, 3, 3), dtype=np.uint8)))
    if transport == "raw":
        topic = depth_base + "/image_raw"
        depth = Image(
            encoding="16UC1", width=3, height=2, step=6, is_bigendian=1,
            data=pixels.astype(">u2").tobytes(),  # Raw의 바이트 순서 처리도 확인한다.
        )
    else:
        topic = depth_base + "/image_raw/compressedDepth"
        depth = CompressedImage(format="16UC1; compressedDepth png", data=prefix + png_bytes(pixels))
    assert {key for key in subscriptions if key.startswith(depth_base)} == {
        topic, depth_base + "/camera_info",
    }
    assert subscriptions[topic][0] is type(depth)
    assert any(topic in log and f"Depth 전송 방식: {transport}" in log for log in logs)

    for base in (rgb_base, depth_base):
        info = CameraInfo(width=3, height=2, k=[100., 0., 1., 0., 100., 1., 0., 0., 1.])
        info.header.frame_id = "optical"
        subscriptions[base + "/camera_info"][1](info)
    rgb.header.frame_id = depth.header.frame_id = "optical"
    rgb.header.stamp.sec = depth.header.stamp.sec = 1
    depth.header.stamp.nanosec = 1_000_000  # 허용차 안에서 두 촬영 시각이 다른 경우를 재현한다.

    subscriptions[topic][1](depth)
    assert camera.previews[1] is not None  # RGB 없이도 올바른 Depth를 미리 볼 수 있다.
    subscriptions[rgb_base + "/image_raw/compressed"][1](rgb)
    assert camera.error is None
    frame = camera.frames[-1]
    assert frame.depth.dtype == np.uint16
    np.testing.assert_array_equal(frame.depth, pixels)
    assert (frame.rgb_stamp, frame.depth_stamp) == (1_000_000_000, 1_001_000_000)


# 잘못된 포맷과 손상된 데이터, 크기 불일치가 측정용 프레임으로 이어지지 않는지 시험한다.
@pytest.mark.parametrize("format, payload, error", [
    ("32FC1; compressedDepth png", "valid", "16UC1 필요"),
    ("16UC1; compressedDepth rvl", "valid", "압축 포맷"),
    ("16UC1; png", "valid", "압축 포맷"),
    ("16UC1; compressedDepth png", "missing", "PNG 시그니처"),
    ("16UC1; compressedDepth png", "truncated", "PNG 디코딩 실패"),
    ("16UC1; compressedDepth png", "uint8", "단일 채널 uint16"),
    ("16UC1; compressedDepth png", "color", "단일 채널 uint16"),
    ("16UC1; compressedDepth", "valid", "CameraInfo 해상도"),
])
def test_invalid_compressed_messages_report_errors(make_camera, format, payload, error):
    camera, subscriptions, _ = make_camera("robot1", "compressedDepth")
    rgb_base = "/robot1/oakd/rgb"
    depth_base = "/robot1/oakd/stereo"
    pixels = np.full((2, 3), 1200, dtype=np.uint16)
    data = {
        "valid": png_bytes(pixels),
        "missing": b"broken",
        "truncated": png_bytes(pixels)[:40],  # 시그니처 이후의 PNG 본문이 잘린 경우
        "uint8": png_bytes(pixels.astype(np.uint8)),
        "color": png_bytes(np.repeat(pixels[:, :, None], 3, axis=2)),
    }[payload]
    depth = CompressedImage(format=format, data=data)
    rgb = CompressedImage(format="png", data=png_bytes(np.zeros((2, 4, 3), dtype=np.uint8)))
    info = CameraInfo(width=4, height=2, k=[100., 0., 1., 0., 100., 1., 0., 0., 1.])
    info.header.frame_id = rgb.header.frame_id = depth.header.frame_id = "optical"
    rgb.header.stamp.sec = depth.header.stamp.sec = 1
    for base in (rgb_base, depth_base):
        subscriptions[base + "/camera_info"][1](info)

    subscriptions[depth_base + "/image_raw/compressedDepth"][1](depth)
    assert error in camera.preview_errors[1]
    assert camera.previews[1] is None
    subscriptions[rgb_base + "/image_raw/compressed"][1](rgb)
    assert error in camera.error
    assert not camera.frames
