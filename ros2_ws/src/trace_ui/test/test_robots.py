"""관리자 화면의 로봇 상태와 카메라 시험. ROS 없이 값 정리와 권한만 확인한다."""

import json
from math import nan, pi

import pytest
from fastapi.testclient import TestClient

from test_gateway import CODES, client, submit, token_of, wait  # noqa: F401  같은 준비 코드를 쓴다.

from backend import robots
from backend.contract import camera_topic, load_zones
from backend.main import app

POSE = {"x": -2.0, "y": 4.0, "yaw": 0.0, "zone_id": "", "is_localized": True, "covariance": 0.02}
MOVING = {"active": True, "index": 0, "total": 2, "zone_id": "zone_a", "progress": 0.0}


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(robots, "monotonic", lambda: now[0])
    return now


@pytest.fixture
def cache(clock):
    return robots.Robots(load_zones(provisional=True)["zones"])


def test_nothing_received_is_not_normal(cache):
    assert cache.payload()["robot1"] == {"pose": None, "last_seen_sec": None, "nav": None, "plan": None, "vision": None}


# 위치가 끊기면 마지막 값을 지금 상태처럼 보여 주지 않는다.
def test_lost_robot_is_hidden(cache, clock):
    cache.put("robot1", "pose", POSE)
    cache.put("robot1", "nav", MOVING)
    assert cache.one("robot1")["nav"] == MOVING
    clock[0] += robots.TIMEOUT + 1
    lost = cache.one("robot1")
    assert lost["pose"] is None and lost["nav"] is None and lost["last_seen_sec"] == robots.TIMEOUT + 1
    assert cache.one("robot2")["last_seen_sec"] is None


# 로봇이 보낸 구역을 먼저 쓰고, 비어 있으면 지도 범위로 정한다.
@pytest.mark.parametrize("sent, shown", [("", "zone_a"), ("zone_b", "zone_b")])
def test_zone_of_robot(cache, sent, shown):
    cache.put("robot1", "pose", {**POSE, "zone_id": sent})
    assert cache.one("robot1")["pose"]["zone_id"] == shown


# 주행하지 않을 때 온 경로는 관제의 경로 확인 계산이므로 그리지 않는다. 오래된 경로도 지운다.
def test_plan_only_while_driving(cache, clock):
    cache.put("robot1", "pose", POSE)
    cache.put("robot1", "plan", robots.shorten([(0, 0), (3, 4)]))
    assert cache.one("robot1")["plan"]["distance_m"] == 5.0
    cache.put("robot1", "nav", {"active": False})
    assert cache.one("robot1")["plan"] is None
    cache.put("robot1", "nav", MOVING)
    clock[0] += robots.TIMEOUT + 1
    cache.put("robot1", "pose", POSE)
    assert cache.one("robot1")["nav"] == MOVING and cache.one("robot1")["plan"] is None


@pytest.mark.parametrize("count", [2, 80, 81, 159, 160, 1000])
def test_long_plan_is_shortened(count):
    plan = robots.shorten([(index * 0.05, 0) for index in range(count)])
    assert len(plan["points"]) <= robots.MAX_POINTS
    assert plan["points"][0]["x"] == 0 and plan["points"][-1]["x"] == round((count - 1) * 0.05, 3)
    assert plan["distance_m"] == pytest.approx((count - 1) * 0.05, abs=0.01)


def test_bad_numbers_do_not_break_json():
    assert robots.number(nan) is None and robots.shorten([(nan, 0), (1, 1)]) is None and robots.shorten([]) is None
    json.dumps(robots.number(float("inf")), allow_nan=False)
    assert robots.yaw_of(0, 0, 1, 0) == pytest.approx(pi)


def test_camera_topic_can_be_changed(monkeypatch):
    monkeypatch.delenv("TRACE_CAMERA_TOPIC", raising=False)
    assert camera_topic().format(ns="robot1").startswith("/robot1/")
    monkeypatch.setenv("TRACE_CAMERA_TOPIC", "/{ns}/other/compressed")
    assert camera_topic().format(ns="robot2") == "/robot2/other/compressed"


# 카메라에는 이용객이 찍힐 수 있으므로 관리자만 보고 브라우저에도 남기지 않는다.
def test_camera_is_admin_only(client):  # noqa: F811
    path = "/api/robots/robot1/camera"
    frame = client.get(path)
    assert frame.content.startswith(b"\xff\xd8") and frame.headers["cache-control"] == "no-store"
    assert client.get("/api/robots/robot3/camera").status_code == 422
    staff = {"Authorization": f"Bearer {token_of(client, 'staff')}"}
    client.event_hooks = {"request": []}
    assert client.get(path, headers=staff).status_code == 403
    assert client.get(path, headers={"Authorization": ""}).status_code == 401


@pytest.mark.parametrize("frame", [None, {"data": b"\xff\xd8", "media_type": "image/jpeg", "age": 10.0}])
def test_missing_or_old_camera_is_empty(client, monkeypatch, frame):  # noqa: F811
    monkeypatch.setattr(app.state.bridge, "camera", lambda robot: frame, raising=False)
    result = client.get("/api/robots/robot2/camera")
    assert result.status_code == 204 and not result.content and "/robot2/" in result.headers["x-camera-topic"]


def test_robot_state_is_admin_only(client):  # noqa: F811
    status = app.state.status
    assert status.payload()["robots"] == {} == status.payload("staff")["robots"]
    submit(client)
    wait(lambda mission: mission["fc_stage"] == "FC-04")
    robot = status.payload("admin")["robots"]["robot1"]
    assert robot["pose"]["zone_id"] and robot["vision"]["mode"] == 3
    wait(lambda mission: mission["fc_stage"] == "FC-06")
    stopped = status.payload("admin")["robots"]["robot1"]
    assert stopped["nav"] == {"active": False} and stopped["plan"] is None


# 미션 상태가 새로 오지 않아도 관리자에게는 로봇 상태가 계속 간다. 관제 노드가 꺼져 있는 경우다.
def test_status_repeats_without_coordinator(client):  # noqa: F811
    client.portal.call(app.state.bridge.close)
    app.state.status.mission = None
    with client.websocket_connect("/ws/status") as socket:
        socket.receive_json()
        socket.send_text(token_of(client, "admin"))
        frames = [socket.receive_json() for _ in range(4)]
    assert frames[-1]["mission"] is None and set(frames[-1]["robots"]) == {"robot1", "robot2"}
