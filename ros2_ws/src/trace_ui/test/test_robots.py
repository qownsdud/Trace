"""관리자 화면의 로봇 상태와 카메라 시험. ROS 없이 값 정리와 권한만 확인한다."""

import json
from math import nan, pi

import pytest
from fastapi.testclient import TestClient

from test_gateway import CODES, client, submit, token_of, wait  # noqa: F401  같은 준비 코드를 쓴다.

from backend import fixture, robot_log, robots
from backend.contract import camera_topic, load_zones
from backend.main import app
from backend.robot_log import RobotLog

POSE = {"x": -2.0, "y": 4.0, "yaw": 0.0, "zone_id": "", "is_localized": True, "covariance": 0.02}
MOVING = {"active": True, "index": 0, "total": 2, "zone_id": "zone_a", "progress": 0.0}


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(robots, "monotonic", lambda: now[0])
    return now


@pytest.fixture
def cache(clock):
    return robots.Robots(load_zones()["zones"])


def test_nothing_received_is_not_normal(cache):
    assert cache.payload()["robot1"] == {"pose": None, "last_seen_sec": None, "nav": None, "plan": None, "vision": None,
                                         "docked": None, "after_undock": False}


# 위치가 끊기면 마지막 값을 지금 상태처럼 보여 주지 않는다.
def test_lost_robot_is_hidden(cache, clock):
    cache.put("robot1", "pose", POSE)
    cache.put("robot1", "nav", MOVING)
    assert cache.one("robot1")["nav"] == MOVING
    clock[0] += robots.TIMEOUT + 1
    lost = cache.one("robot1")
    assert lost["pose"] is None and lost["nav"] is None and lost["last_seen_sec"] == robots.TIMEOUT + 1
    assert cache.one("robot2")["last_seen_sec"] is None


# 도킹 여부는 위치가 끊겨도 남고, 오래되면 모르는 것으로 바꾼다.
def test_docked_without_pose(cache, clock):
    cache.put("robot1", "pose", POSE)
    cache.put("robot1", "dock", True)
    clock[0] += robots.TIMEOUT + 1
    assert cache.one("robot1")["pose"] is None and cache.one("robot1")["docked"] is True
    assert cache.one("robot2")["docked"] is None
    clock[0] += robots.DOCK_TIMEOUT
    assert cache.one("robot1")["docked"] is None


# 위치가 없는 시간은 도킹된 때가 아니라 도크에서 나온 때부터 센다.
@pytest.mark.parametrize("had_pose", [True, False])
def test_lost_time_starts_after_undock(cache, clock, had_pose):
    if had_pose:
        cache.put("robot1", "pose", POSE)
    for _ in range(850):
        clock[0] += 1
        cache.put("robot1", "dock", True)
    clock[0] += 1
    cache.put("robot1", "dock", False)
    assert cache.one("robot1")["last_seen_sec"] == 0 and cache.one("robot1")["after_undock"]
    for _ in range(7):
        clock[0] += 1
        cache.put("robot1", "dock", False)
    assert cache.one("robot1")["last_seen_sec"] == 7 and cache.one("robot1")["docked"] is False
    # 위치가 다시 왔다가 끊기면 마지막 위치부터 센다.
    cache.put("robot1", "pose", POSE)
    clock[0] += 5
    lost = cache.one("robot1")
    assert lost["last_seen_sec"] == 5 and not lost["after_undock"]


# 도킹 신호가 끊긴 채 나왔으면 마지막으로 도킹을 확인한 때부터 센다.
def test_lost_time_without_undock_signal(cache, clock):
    cache.put("robot1", "pose", POSE)
    clock[0] += 850
    cache.put("robot1", "dock", True)
    clock[0] += robots.DOCK_TIMEOUT + 2
    lost = cache.one("robot1")
    assert lost["docked"] is None and lost["last_seen_sec"] == robots.DOCK_TIMEOUT + 2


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


def test_robot_state_is_admin_only(client, monkeypatch):  # noqa: F811
    monkeypatch.setattr(fixture, "STEP_DELAY", 0.4)  # 탐색 단계를 놓치지 않게 한다.
    status = app.state.status
    assert status.payload()["robots"] == {} == status.payload("staff")["robots"]
    submit(client)
    # 로봇은 광장에서 출발하므로 탐색 구역에 들어갈 때까지 기다린다.
    wait(lambda mission: mission["fc_stage"] == "FC-04" and status.payload("admin")["robots"]["robot1"]["pose"]["zone_id"])
    assert status.payload("admin")["robots"]["robot1"]["vision"]["mode"] == 3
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


HEALTH = {"severity": 0, "error_code": "", "message": "정상"}


# 바뀐 때만 한 줄씩 남기고, 신호 끊김과 오류는 error로 구분한다.
def test_robot_log(cache, clock):
    log = RobotLog(load_zones()["zones"])
    mission = {"mission_id": "", "fc_stage": "FC-01", "status_message": "대기", "robot1_role": 0, "robot2_role": 0}

    def rows(health=HEALTH, robot="robot1", **values):
        before = len(log.rows[robot])
        for _ in range(3):
            log.update({**mission, **values}, cache.payload(), {robot: health})
        return [(row["level"], row["text"]) for row in list(log.rows[robot])[:len(log.rows[robot]) - before]][::-1]

    assert rows() == [("info", "임무: 대기")]
    cache.put("robot1", "pose", POSE)
    cache.put("robot1", "nav", {"active": False})
    assert rows() == [("good", "위치 신호 수신 시작")]
    cache.put("robot1", "nav", MOVING)
    cache.put("robot1", "vision", {"mode": 3, "error_code": "", "frame_age_sec": 0.1})
    working = {"mission_id": "m1", "fc_stage": "FC-04", "status_message": "탐색 중", "robot1_role": 2}
    assert rows(**working) == [("info", "미션 FC-04 · 탐색 중"), ("info", "임무: 탐색"),
                               ("info", "주행: 탐색 구역 A(으)로 이동 · 지점 1/2"), ("info", "비전: 탐색")]
    fault = {"severity": 2, "error_code": "ERR_COMM_LOST", "message": "통신 장애"}
    assert rows(fault, **working) == [("error", "장애 감시: 중대 장애 · ERR_COMM_LOST · 통신 장애")]
    cache.put("robot1", "vision", {"mode": 3, "error_code": "ERR_CAMERA_LOST", "frame_age_sec": 5.0})
    cache.put("robot1", "nav", {"active": False, "result": 6})
    assert rows(**working) == [("error", "주행 실패"), ("error", "비전 오류 ERR_CAMERA_LOST"), ("good", "장애 감시: 정상")]
    clock[0] += robots.TIMEOUT + 1
    assert rows(**working) == [("error", "위치 신호 끊김 (3초 넘게 받지 못함)")]
    cache.put("robot1", "pose", {**POSE, "is_localized": False})
    assert rows(**working) == [("good", "위치 신호 회복"), ("warn", "지도에서 위치를 찾는 중")]
    # 도킹 중에 위치가 멈추는 것은 오류가 아니고, 도크에서 나온 뒤에도 없으면 경고한다.
    cache.put("robot1", "dock", True)
    assert rows(**working) == [("good", "도킹됨")]
    clock[0] += robots.TIMEOUT + 1
    assert rows(**working) == [("info", "위치 신호 없음 (도킹 중)")]
    cache.put("robot1", "dock", False)
    assert rows(**working) == [("info", "도크에서 나옴"), ("warn", "도크에서 나왔지만 위치 신호 없음")]
    # 다른 로봇의 기록과 섞이지 않고, 최근 기록만 남긴다.
    assert not any("ERR_COMM_LOST" in row["text"] for row in log.rows["robot2"])
    for _ in range(robot_log.LIMIT + 5):
        log.add("robot2", "info", "반복")
    assert len(log.rows["robot2"]) == robot_log.LIMIT


# 작업 기록은 관리자만 보고, 관리자 화면이 없어도 쌓인다.
def test_logs_are_for_admin(client):
    client.event_hooks = {}
    client.headers.pop("Authorization")
    assert client.get("/api/robot-logs").status_code == 401
    assert client.get("/api/robot-logs", headers={"Authorization": f"Bearer {token_of(client, 'staff')}"}).status_code == 403
    logs = client.get("/api/robot-logs", headers={"Authorization": f"Bearer {token_of(client, 'admin')}"}).json()
    assert set(logs) == {"robot1", "robot2"} and any("위치 신호" in row["text"] for row in logs["robot1"])
