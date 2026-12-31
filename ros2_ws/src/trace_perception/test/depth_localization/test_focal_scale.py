# 합성 RGB·Depth·TF로 초점거리 배율의 정렬 분리, API 전달, CLI 검사를 검증한다.
import sys

import numpy as np
import pytest

pytest.importorskip("rclpy")

from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from app import FOCAL_RAW_ERROR, main, web_app
from batch_localization import localize_batch
from stabilization import MeasurementStabilizer
from test_depth_transport import make_camera, png_bytes
from test_localization import add_camera, transform

# 팀원 제안값은 실측치 대신 배율 비교용 합성 입력으로 사용한다.
PROPOSED_SCALE = 1280 / 704


# 합성 메시지를 실제 구독 콜백에 넣고 첫 프레임을 만든다. 반환한 콜백으로 새 프레임도 만들 수 있다.
def sample_camera(make_camera, robot, transport, mode, scale):
    camera, subscriptions, logs = make_camera(
        robot, transport, mode=mode, focal_scale=scale, robot1_camera_pitch_deg=4.0,
    )
    rgb_base = f"/{robot}/oakd/rgb"
    depth_base = f"/{robot}/oakd/stereo"
    rgb_info = CameraInfo(
        width=9, height=9, k=[12., 0., 2., 0., 14., 2., 0., 0., 1.],
    )
    depth_info = CameraInfo(
        width=9, height=9, k=[12., 0., 2., 0., 14., 2., 0., 0., 1.],
        p=[16., 0., 2., 0., 0., 18., 2., 0., 0., 0., 1., 0.],
        r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
    )
    for base, info in ((rgb_base, rgb_info), (depth_base, depth_info)):
        info.header.frame_id = "optical"
        subscriptions[base + "/camera_info"][1](info)
    rgb = CompressedImage(format="png", data=png_bytes(np.zeros((9, 9, 3), dtype=np.uint8)))
    pixels = np.full((9, 9), 1500, dtype=np.uint16)  # 합성 깊이 단위는 mm다.
    if transport == "compressedDepth":
        depth = CompressedImage(format="16UC1; compressedDepth png", data=png_bytes(pixels))
        depth_path = depth_base + "/image_raw/compressedDepth"
    else:
        depth = Image(encoding="16UC1", width=9, height=9, step=18,
                      is_bigendian=0, data=pixels.astype("<u2").tobytes())
        depth_path = depth_base + "/image_raw"
    rgb.header.frame_id = depth.header.frame_id = "optical"
    add_camera(camera.transforms, translation=(0., 0., 0.))
    for sec in (2, 3):
        camera.transforms.on_tf(transform("map", "base_link", sec, (2., 3., 0.)))

    # 인자로 받은 촬영 시각의 쌍을 수신하고 새 Frame을 반환한다.
    def push(sec):
        rgb.header.stamp.sec = depth.header.stamp.sec = sec
        subscriptions[rgb_base + "/image_raw/compressed"][1](rgb)
        subscriptions[depth_path][1](depth)
        assert camera.error is None
        return camera.frames[-1]

    return camera, push(2), push, logs


# 두 로봇·두 정렬 기준에서 remap과 원본 K/P는 보존되고 XY 광선만 1/배율로 변하는지 검증한다.
@pytest.mark.parametrize("robot, transport", [("robot1", "compressedDepth"), ("robot2", "raw")])
@pytest.mark.parametrize("mode, focal_pair", [("both", [12., 14.]), ("rgb", [16., 18.])])
def test_focal_scale_in_measurement_paths(make_camera, robot, transport, mode, focal_pair):
    _, reference, _, _ = sample_camera(make_camera, robot, transport, mode, 1.0)
    camera, first, push, logs = sample_camera(make_camera, robot, transport, mode, PROPOSED_SCALE)
    expected_k = focal_pair + [2., 2.]
    np.testing.assert_allclose(reference.ray(4, 4), [2. / value for value in focal_pair])
    assert reference.metadata["measurement_intrinsics"] == expected_k
    assert first.metadata["intrinsics"] == reference.metadata["intrinsics"] == expected_k
    assert first.metadata["measurement_intrinsics"] == [
        *(value * PROPOSED_SCALE for value in focal_pair), 2., 2.,
    ]
    assert any("보정 전" in log and "보정 후" in log and str(PROPOSED_SCALE) in log for log in logs)
    for actual, expected in zip(first.rgb_maps, reference.rgb_maps):
        np.testing.assert_array_equal(actual, expected)
    np.testing.assert_array_equal(first.depth, reference.depth)
    assert list(camera.info[0].k) == [12., 0., 2., 0., 14., 2., 0., 0., 1.]
    assert list(camera.info[1].p) == [16., 0., 2., 0., 0., 18., 2., 0., 0., 0., 1., 0.]

    client = web_app({robot: camera}, None).test_client()
    metadata = client.get("/frame").get_json()
    assert metadata["focal_scale"] == metadata["frame"]["focal_scale"] == PROPOSED_SCALE
    response = client.post("/mode", json={"mode": "raw"})
    assert response.status_code == 400
    assert response.get_json()["error"] == FOCAL_RAW_ERROR
    assert camera.mode == mode and camera.frames[-1] is first  # 거부해도 기존 프레임을 유지한다.

    bbox = [3, 3, 6, 6]
    click = client.post("/measure", json={"id": first.metadata["id"], "u": 4, "v": 4}).get_json()
    single = client.post("/localize", json={
        "robot": robot, "rgb_stamp_ns": str(first.rgb_stamp), "bbox": bbox,
        "depth_method": "bbox_center",
    }).get_json()
    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: 0.)
    detection = {"bbox": bbox, "object_id": "target"}
    second = push(3)
    assert second.metadata["measurement_intrinsics"] == first.metadata["measurement_intrinsics"]
    assert second.measurement_k is first.measurement_k  # 같은 모드의 캐시에서 재배율 없이 가져온다.
    for frame in (first, second):
        (batch,) = localize_batch(frame, [detection], camera.transforms,
                                  robot_id=robot, stabilizer=stabilizer)

    for result, (u, v) in ((click, (4, 4)), (single, single["pixel"]), (batch, batch["pixel"])):
        expected_xy = np.array(reference.ray(u, v)) * 1.5 / PROPOSED_SCALE
        assert result["xyz_m"] == pytest.approx([*expected_xy, 1.5])
        assert result["median_mm"] == 1500
        # robot1은 배율 적용 후 기존 4도 피치를 거치며 robot2는 광학→Base TF만 거친다.
        x, y = expected_xy
        if robot == "robot1":
            y, z = .9975640503 * y + .0697564737 * 1.5, -.0697564737 * y + .9975640503 * 1.5
        else:
            z = 1.5
        assert result["base_xyz_m"] == pytest.approx([z, -x, -y])
        assert result["map_xyz_m"] == pytest.approx([z + 2., 3. - x, -y])
    assert batch["stabilization"]["status"] == "stable"
    assert batch["stabilization"]["stable_map_xyz_m"] == pytest.approx(batch["map_xyz_m"])


# 단위 배율에서 웹의 원본 모드 전환과 기존 CameraInfo 광선 계산을 확인한다.
def test_raw_mode_remains_available_at_unit_scale(make_camera):
    camera, _, push, _ = sample_camera(make_camera, "robot2", "raw", "both", 1.0)
    client = web_app({"robot2": camera}, None).test_client()
    assert client.post("/mode", json={"mode": "raw"}).get_json() == {"mode": "raw"}
    frame = push(3)
    assert frame.metadata["mode"] == "raw"
    assert frame.ray(4, 4) == pytest.approx([2. / 12., 2. / 14.])


# 유효하지 않은 배율은 ROS를 시작하기 전에 거부한다.
@pytest.mark.parametrize("scale", ["0", "-2", "nan", "inf", "-inf"])
def test_invalid_focal_scale_cli(monkeypatch, capsys, scale):
    monkeypatch.setattr(sys, "argv", ["app.py", f"--focal-scale={scale}"])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert "--focal-scale에는 유한한 양수" in capsys.readouterr().err


# CLI에서도 비단위 배율과 원본 픽셀 모드의 조합을 거부한다.
def test_nonunit_focal_scale_rejected_in_raw_cli(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["app.py", "--mode", "raw", "--focal-scale", str(PROPOSED_SCALE)])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert FOCAL_RAW_ERROR in capsys.readouterr().err


# 극단 배율의 비유한 광선·좌표·직선거리를 거부하고, 다른 BBox는 계속 측정하는지 검증한다.
@pytest.mark.parametrize("scale", [1e-310, 3.9e-309])
def test_extreme_focal_scale_returns_standard_json_and_isolates_batch_error(make_camera, scale):
    import json

    camera, frame, _, _ = sample_camera(make_camera, "robot1", "compressedDepth", "both", scale)
    client = web_app({"robot1": camera}, None).test_client()
    for response in (
        client.post("/measure", json={"id": frame.metadata["id"], "u": 8, "v": 8}),
        client.post("/localize", json={
            "robot": "robot1", "rgb_stamp_ns": str(frame.rgb_stamp), "bbox": [6, 6, 9, 9],
            "depth_method": "bbox_center",
        }),
    ):
        assert response.status_code == 400
        assert "유한하지 않습니다" in response.get_json()["error"]
        json.dumps(response.get_json(), allow_nan=False)

    stabilizer = MeasurementStabilizer(min_samples=1, clock=lambda: 0.)
    broken, valid = localize_batch(
        frame, [{"bbox": [6, 6, 9, 9], "object_id": "far"}, {"bbox": [1, 1, 4, 4], "object_id": "center"}],
        camera.transforms, robot_id="robot1", stabilizer=stabilizer,
    )
    assert broken["reason"] == "depth_measurement_error"
    assert broken["xyz_m"] is None
    assert valid["status"] == "success"
    assert valid["stabilization"]["valid_samples"] == 1
    assert stabilizer.update("robot1", "far", capture_stamp_ns=3_000_000_000,
                             distance_m=None, map_xyz_m=None).valid_samples == 0
    json.dumps([broken, valid], allow_nan=False)
