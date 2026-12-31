# ROS 메시지와 Flask 테스트 요청으로 카메라 수신 처리 및 클릭·탐지 API를 확인한다. DDS 실장비 테스트는 아니다.
from collections import deque
from threading import Lock
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from sensor_msgs.msg import CameraInfo

from app import Camera


def test_repeated_camera_info_preserves_frames_until_calibration_changes():
    # 같은 보정값을 다시 받으면 기존 프레임을 유지하고, 보정값이 바뀌면 폐기하는지 확인한다.
    original = CameraInfo(width=704, height=704, d=[0.1, 0.2])
    state = SimpleNamespace(
        info=[original, None], maps={"raw": object()}, frames=deque(["frame"]), lock=Lock()
    )
    repeated = CameraInfo(width=704, height=704, d=[0.1, 0.2])
    repeated.header.stamp.sec = 1

    Camera.on_info(state, 0, repeated)
    assert state.info[0] is original
    assert state.frames[0] == "frame"
    assert "raw" in state.maps

    repeated.d = [0.1, 0.3]
    Camera.on_info(state, 0, repeated)
    assert state.info[0] is repeated
    assert not state.frames
    assert not state.maps


def test_missing_tf_leaves_base_and_map_coordinates_empty():
    # TF가 없을 때 로봇·지도 좌표가 임의의 값으로 채워지지 않는지 확인한다.
    from localization import RobotTransforms
    from tf2_ros import Buffer

    transforms = RobotTransforms.__new__(RobotTransforms)
    transforms.buffer = Buffer()
    transforms.base_frame = "base_link"
    transforms.map_frame = "map"

    result = transforms.locate(None, "optical", 0)
    assert result["base_xyz_m"] is None
    assert result["map_xyz_m"] is None
    assert result["horizontal_m"] is None
    assert transforms.at_capture("optical", 1)[:2] == (None, None)


def test_compressed_rgb_decodes_bgr_without_changing_camera_header():
    # 압축 RGB에서 올바른 BGR 픽셀을 읽되 촬영 시각과 원래 프레임 이름은 유지하는지 확인한다.
    import cv2
    import numpy as np
    from sensor_msgs.msg import CompressedImage

    from app import decode_rgb, stamp

    bgr = np.full((8, 10, 3), (10, 50, 200), dtype=np.uint8)
    encoded, png = cv2.imencode(".png", bgr)
    assert encoded
    message = CompressedImage(format="bgr8; png compressed bgr8", data=png.tobytes())
    message.header.stamp.sec = 4
    message.header.stamp.nanosec = 10
    message.header.frame_id = "oakd_rgb_camera_optical_frame"

    assert np.array_equal(decode_rgb(message), bgr)
    assert stamp(message) == 4_000_000_010
    assert message.header.frame_id == "oakd_rgb_camera_optical_frame"


def test_sync_success_uses_only_recent_arrivals_from_both_streams():
    # 성공률이 두 스트림 모두를 포함하되 최근 시간 범위의 수신 건만 세는지 검증한다.
    from app import Arrival

    state = SimpleNamespace(arrivals=[
        [Arrival(10, True), Arrival(12, True)],
        [Arrival(12, True), Arrival(13)],
    ])
    assert Camera.sync_success_pct(state, 15) == pytest.approx(200 / 3)
    assert Camera.sync_success_pct(state, 18) is None


def test_sync_queue_expires_unmatched_frames_by_receive_time():
    # 짝 없는 프레임은 촬영 시계가 아니라 수신 후 경과 시간으로 만료되는지 확인한다.
    from app import Arrival

    stale = object()
    waiting = object()
    queues = [{123: stale}, {456: waiting}]
    state = SimpleNamespace(sync=SimpleNamespace(queues=queues),
                            pending=[{123: Arrival(1.0)}, {456: Arrival(1.3)}])
    received = []
    image_filter = SimpleNamespace(signalMessage=received.append)
    message = object()

    Camera.sync_image(state, 0, image_filter, message, 789, Arrival(1.4))

    assert queues == [{}, {456: waiting}]
    assert 123 not in state.pending[0]
    assert received == [message]


# 단일 영역·중심 BBox와 클릭이 같은 피치 보정을 적용하며 원본 측정값을 유지하는지 비교한다.
@pytest.mark.parametrize("pitch_deg", [0.0, 4.0])
def test_depth_methods_and_click_measurement_through_web_routes(pitch_deg):
    # 기존 클릭·전체 영역과 신규 BBox 중심 측정의 응답을 비교하고 실패 시 Map 값이 비는지 확인한다.
    from time import monotonic

    import numpy as np

    from app import web_app
    from geometry import valid_depth
    from test_localization import add_camera, robot_transforms

    depth = np.full((7, 7), 3000)
    depth[1:6, 1:6] = 1000
    transforms = robot_transforms(pitch_deg=pitch_deg)
    add_camera(transforms)  # Base TF만 제공해 Map 누락 상태에서도 보정을 확인한다.
    frame = SimpleNamespace(
        received_at=monotonic(), depth=depth, valid=valid_depth(depth, 200, 10000),
        rgb_shape=depth.shape, rgb_maps=None, depth_stamp=1, ray=lambda u, v: (0, 0),
        metadata={"id": 1, "rgb_stamp_ns": "1", "depth_stamp_ns": "1", "frame": "optical"},
    )
    camera = SimpleNamespace(
        lock=Lock(), frames=[frame], status=lambda now: ("연결됨", None), transforms=transforms,
        options=SimpleNamespace(timeout=10, bbox_radius=2, radius=2),
    )
    client = web_app({"robot1": camera}, None).test_client()
    assert client.get("/").status_code == 200
    body = {"robot": "robot1", "rgb_stamp_ns": "1", "bbox": [0, 0, 7, 7]}
    legacy = client.post("/localize", json=body).get_json()
    assert legacy["samples"] == 49
    assert "depth_status" not in legacy
    centered = client.post("/localize", json=dict(body, depth_method="bbox_center")).get_json()
    assert centered["median_mm"] == 1000
    assert centered["samples"] == 25
    expected_base = [1.1975640503, .1, .4302435263] if pitch_deg else [1.2, .1, .5]
    assert centered["base_xyz_m"] == pytest.approx(expected_base)
    assert centered["map_xyz_m"] is None
    failed = client.post("/localize", json=dict(body, depth_method="bbox_center", bbox=[3, 3, 4, 4]))
    assert failed.status_code == 200
    assert failed.json["depth_status"] == "insufficient_samples"
    assert all(failed.json[key] is None for key in ("xyz_m", "base_xyz_m", "map_xyz_m"))
    click = client.post("/measure", json={"id": 1, "u": 3, "v": 3}).get_json()
    assert click["median_mm"] == 1000
    assert "depth_status" not in click
    # 전체 영역과 중심 창은 이 합성 영상에서 같은 1m 중앙값을 사용한다.
    for result in (legacy, centered, click):
        assert result["xyz_m"] == [0., 0., 1.]
        assert result["distance_m"] == 1.
        assert result["base_xyz_m"] == pytest.approx(expected_base)


# NaN과 무한대는 지도 로드나 ROS 초기화 전에 CLI 오류로 거부한다.
@pytest.mark.parametrize("angle", ["nan", "inf", "-inf"])
def test_nonfinite_pitch_rejected_by_cli(monkeypatch, capsys, angle):
    import sys

    from app import main

    monkeypatch.setattr(sys, "argv", ["app.py", f"--robot1-camera-pitch-deg={angle}"])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert "유한한 각도" in capsys.readouterr().err
