# 가상 카메라 없이 테스트 자료로 서버 표시 API와 브라우저용 데이터 정리를 검증한다. 실제 화면 검증은 별도다.
import json
from pathlib import Path
import re
import shutil
import subprocess
from threading import Lock
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from detection_view import DetectionBatch, overlay_geometry, view_items


def test_raw_overlay_clips_only_box_and_keeps_geometric_center():
    # 상자는 화면 경계에서 자르되 원래 중심을 유지하고, 화면 밖 중심은 숨기는지 확인한다.
    assert overlay_geometry([-2, 1, 6, 8], (6, 8), None) == {
        "bbox": [0, 1, 6, 6], "center": [2., 4.5],
    }
    assert overlay_geometry([-8, 1, 2, 4], (6, 8), None)["center"] is None
    assert overlay_geometry([9, 1, 10, 4], (6, 8), None) is None


def test_aligned_overlay_uses_same_rgb_remap_as_depth_estimation():
    # 표시용 상자와 중심이 Depth 추정과 동일한 RGB 픽셀 보정표를 따르는지 확인한다.
    shape = (7, 7)
    map_y, map_x = np.indices(shape, dtype=np.float32)
    assert overlay_geometry([2, 2, 5, 5], shape, (map_x + 1, map_y - 1)) == {
        "bbox": [1, 3, 4, 6], "center": [2.5, 4.5],
    }
    assert overlay_geometry([0, 0, 2, 2], shape, (map_x + 6, map_y)) is None


@pytest.fixture
def stage7_record():
    from detection_data import build_detection_records

    frame = SimpleNamespace(
        rgb_shape=(6, 8), rgb_maps=None, received_at=monotonic(),
        rgb_stamp=2_000_000_123, depth_stamp=2_000_000_000, metadata={"id": 7, "frame": "camera"},
    )
    detections = [{"bbox": [1, 2, 5, 4], "score": .72, "item_name": "가방", "object_id": "bag"}]
    locations = [{
        "index": 0, "robot_ns": "robot1", "rgb_stamp_ns": str(frame.rgb_stamp),
        "depth_stamp_ns": str(frame.depth_stamp), "bbox": (1, 2, 5, 4), "object_id": "bag",
        "camera_frame": "camera", "base_frame": "base_link", "map_frame": "map",
        "status": "success", "reason": None, "distance_m": 1., "xyz_m": [0., 0., 1.],
        "base_xyz_m": [1., 0., 0.], "map_xyz_m": [4., 3., 0.],
        "stabilization": {"status": "stable", "stable_distance_m": 1.05,
                          "stable_map_xyz_m": [4.1, 3., 0.], "valid_samples": 5, "required_samples": 3},
    }]
    image = np.zeros((*frame.rgb_shape, 3), dtype=np.uint8)
    (record,) = build_detection_records(image, detections, locations, robot_ns="robot1",
                                        rgb_stamp_ns=frame.rgb_stamp)
    return frame, record


def test_view_filters_robot_and_both_capture_stamps(stage7_record):
    # 로봇과 두 촬영 시각이 모두 일치하는 측정만 화면 자료로 남기는지 확인한다.
    frame, record = stage7_record
    assert view_items([record], frame, "robot1") == [
        {"record": record, "overlay": {"bbox": [1, 2, 5, 4], "center": [3., 3.]}}
    ]
    assert view_items([record], frame, "robot2") == []
    frame.rgb_stamp += 1
    assert view_items([record], frame, "robot1") == []
    frame.rgb_stamp -= 1
    frame.depth_stamp += 1
    assert view_items([record], frame, "robot1") == []


def test_detection_route_default_ready_review_and_expired(stage7_record):
    # 탐지 API가 모델 미연동·대기·준비·만료를 구분하고 요청 시에만 영상 데이터를 보내는지 확인한다.
    pytest.importorskip("rclpy")
    from app import web_app

    frame, record = stage7_record
    camera = SimpleNamespace(
        frames=[frame], lock=Lock(), status=lambda _: ("연결됨", [30., 30.]),
        options=SimpleNamespace(timeout=2.),
    )
    cameras = {"robot1": camera}
    default_client = web_app(cameras, None).test_client()
    assert default_client.get("/").status_code == 200
    assert default_client.get("/detection-view.js").mimetype == "text/javascript"
    assert default_client.get("/detections").json == {"state": "unconnected"}
    assert default_client.get("/detections?robot=robot2").status_code == 404

    provider = Mock(return_value=None)
    client = web_app(cameras, None, detection_provider=provider).test_client()
    assert client.get("/detections").json == {"state": "waiting"}
    provider.return_value = DetectionBatch(frame.rgb_stamp, frame.depth_stamp, [record])
    live = client.get("/detections").json
    assert live["state"] == "ready"
    assert live["frame_id"] == 7
    assert "frame" not in live
    assert live["items"][0]["record"] == record
    assert client.get("/detections?after=7").json == {"state": "ready", "frame_id": 7}
    assert client.get("/detections?include_frame=1").json["frame"] == frame.metadata
    provider.assert_called_with("robot1")

    provider.return_value = DetectionBatch(frame.rgb_stamp, frame.depth_stamp + 1, [record])
    assert client.get("/detections").json == {"state": "expired"}
    provider.return_value = DetectionBatch(frame.rgb_stamp, frame.depth_stamp, [record])
    frame.received_at -= 3
    assert client.get("/detections").json == {"state": "expired"}


def test_rgb_and_depth_reception_states_are_independent():
    # RGB만 들어오는 경우 Depth가 별도의 대기 상태로 표시되는지 확인한다.
    pytest.importorskip("rclpy")
    from app import Arrival, Camera, web_app

    now = monotonic()
    camera = Camera.__new__(Camera)
    camera.lock = Lock()
    camera.options = SimpleNamespace(timeout=2.)
    camera.mode = "both"
    camera.focal_scale = 1.0  # 수신 대기 중에도 프레임 API가 현재 배율을 반환한다.
    camera.arrivals = [[Arrival(now)], [Arrival(now - 3)]]
    camera.info = [object(), None]
    camera.previews = [None, None]
    camera.preview_errors = [None, None]
    client = web_app({"robot1": camera}, None).test_client()
    state = client.get("/frame").json
    assert state["stream_receiving"] == [True, False]
    assert state["camera_info"] == [True, False]
    assert state["focal_scale"] == 1.0
    assert state["status"] == "수신 중단 또는 대기 중: Depth"
    assert state["tf_status"] == "촬영 시점 TF 확인 대기 중"


def test_frontend_data_helpers_with_stage7_record(stage7_record):
    # 실제 브라우저를 띄우지 않고 JavaScript로 원본·안정화 표시, 지도 좌표 유효성, 프레임 일치 조건을 확인한다.
    interpreter = shutil.which("gjs")
    if interpreter is None:
        pytest.skip("gjs is required to execute the JavaScript rendering helpers")
    directory = Path(__file__).parent
    frame, record = stage7_record
    items = view_items([record], frame, "robot1")
    inline = re.search(r"<script>(.*?)</script>", (directory / "index.html").read_text(),
                       re.DOTALL).group(1)
    program = (directory / "detection_view.js").read_text() + "\n"
    program += "new Function(" + json.dumps(inline) + ");\n"
    program += "const items = " + json.dumps(items) + ";\n"
    program += """
function check(condition, message) {
  if (!condition) throw new Error(message);
}
const [row] = detectionView.rows(items);
check(row.name === '가방' && row.score === '0.72', 'detection metadata');
check(row.cropUrl.startsWith('data:image/png;base64,'), 'crop preview');
check(row.raw[0][1] === '1.000 m' && row.stable[0][1] === '1.050 m', 'raw vs stable');
check(row.mapPoint[0] === 4.1, 'use valid stable map position');
check(detectionView.overlays([row], 7, 7).length === 1, 'same-frame overlay');
check(detectionView.overlays([row], 7, 8).length === 0, 'exclude stale overlay');

const data = items[0].record.internal;
data.measurement.stabilization.status = 'warming_up';
check(detectionView.rows(items)[0].mapPoint[0] === 4, 'fall back to raw map position');
data.measurement.raw.map_xyz_m = null;
data.measurement.reason = 'insufficient_samples';
data.crop = {media_type: 'image/png'};
const [failed] = detectionView.rows(items);
check(failed.mapPoint === null, 'missing map position must not create a marker');
check(failed.cropUrl === null, 'missing crop data');
check(failed.reason === '유효 Depth 샘플 부족', 'show depth failure reason');
"""
    run = subprocess.run([interpreter, "-c", program], capture_output=True, text=True, timeout=10)
    assert run.returncode == 0, run.stderr
