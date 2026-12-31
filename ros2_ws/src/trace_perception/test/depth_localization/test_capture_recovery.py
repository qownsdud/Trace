# 합성 영상·TF로 정상 재연결과 촬영 시계 역행 이후의 로봇별 복구를 검증한다.
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import app
import localization
from batch_localization import localize_batch
from detection_view import DetectionBatch
from stabilization import MeasurementStabilizer
from test_focal_scale import make_camera, sample_camera
from test_localization import transform


# 시각이 계속 증가하는 재연결에서는 영상만 갱신하고 기존 TF를 사용할 수 있다.
def test_reconnect_without_rewind_preserves_valid_tf(make_camera, monkeypatch):
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr(app, "monotonic", lambda: clock.now)
    camera, previous, push, _ = sample_camera(make_camera, "robot1", "raw", "both", 1.)
    clock.now += camera.options.timeout + 1.
    frame = push(3)
    assert list(camera.frames) == [frame]
    assert frame.capture_epoch == previous.capture_epoch
    assert camera.transforms.at_capture("optical", frame.depth_stamp)[1] is not None


# 이전 TF가 먼저 처리되거나 큐에 남아 있어도 폐기하고, 해당 로봇의 이력만 초기화한다.
def test_clock_rewind_isolates_old_frames_tf_and_stabilization(make_camera, monkeypatch):
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr(app, "monotonic", lambda: clock.now)
    monkeypatch.setattr(localization, "time_ns", lambda: 100)
    first, old_frame, push, _ = sample_camera(make_camera, "robot1", "compressedDepth", "both", 1.)
    second, other_frame, _, _ = sample_camera(make_camera, "robot2", "raw", "both", 1.)
    provider = SimpleNamespace(batch=DetectionBatch(old_frame.rgb_stamp, old_frame.depth_stamp, []))
    client = app.web_app({"robot1": first, "robot2": second}, None,
                         detection_provider=lambda robot: provider.batch).test_client()
    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: clock.now)
    detection = {"bbox": [1, 1, 4, 4], "object_id": "box"}

    # 배치는 안정화 모듈을 연결하며, 다른 로봇에서도 이름이 같은 객체를 별개로 기록한다.
    for robot, camera, frame in (("robot1", first, old_frame), ("robot2", second, other_frame)):
        (result,) = localize_batch(frame, [detection], camera.transforms,
                                   robot_id=robot, stabilizer=stabilizer)
        assert result["stabilization"]["status"] == "warming_up"
    first.transforms.on_tf(transform("map", "base_link", 6, (20., 30., 0.)))
    last = push(6)
    (result,) = localize_batch(last, [detection], first.transforms, robot_id="robot1", stabilizer=stabilizer)
    assert result["stabilization"]["status"] == "stable"

    # 새 영상보다 먼저 실행된 TF 콜백과 이미 받은 TF를 새 프레임에 사용할 수 없다.
    queued_tf = transform("map", "base_link", 2, (99., 0., 0.))
    first.transforms.on_tf(queued_tf)
    recovered = push(2)
    assert recovered.capture_epoch == 1
    assert list(first.frames) == [recovered]
    first.transforms.on_tf(queued_tf, {"received_timestamp": 99})
    first.transforms.on_tf(transform("map", "base_link", 6, (99., 0., 0.)), {"received_timestamp": 101})
    first.transforms.on_tf(transform("map", "base_link", 1, (99., 0., 0.)), {"received_timestamp": 101})
    assert push(6) is recovered  # 이전 구간의 지연 영상도 새 큐에 들어가지 않는다.

    measurement = {"id": recovered.metadata["id"], "u": 2, "v": 2}
    waiting = client.post("/measure", json=measurement).get_json()
    assert waiting["base_xyz_m"] is not None  # 정적 카메라 TF는 유지한다.
    assert waiting["map_xyz_m"] is None
    assert first.transforms.current_pose()[0] is None
    assert second.transforms.at_capture("optical", other_frame.depth_stamp)[1] is not None
    assert client.get("/detections").get_json()["state"] == "expired"

    # 새 구간의 TF가 도착하면 Map 좌표를 복구하고 이력은 새 표본 하나부터 시작한다.
    first.transforms.on_tf(transform("map", "base_link", 2, (42., 0., 0.)), {"received_timestamp": 101})
    current = client.post("/measure", json=measurement).get_json()
    assert current["map_xyz_m"][0] == pytest.approx(42. + current["base_xyz_m"][0])
    provider.batch = DetectionBatch(recovered.rgb_stamp, recovered.depth_stamp, [], recovered.capture_epoch)
    assert client.get("/detections").get_json()["state"] == "ready"
    (stale,) = localize_batch(old_frame, [detection], first.transforms, robot_id="robot1", stabilizer=stabilizer)
    assert stale["reason"] == "capture_epoch_expired"
    assert stale["map_xyz_m"] is None
    (new,) = localize_batch(recovered, [detection], first.transforms, robot_id="robot1", stabilizer=stabilizer)
    assert new["stabilization"]["status"] == "warming_up"
    assert new["stabilization"]["valid_samples"] == 1
    (unaffected,) = localize_batch(other_frame, [detection], second.transforms,
                                   robot_id="robot2", stabilizer=stabilizer)
    assert unaffected["stabilization"]["status"] == "stale_measurement"
    assert unaffected["stabilization"]["valid_samples"] == 1
