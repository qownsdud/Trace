"""Gateway API 단위테스트. 가상 관제와 임시 DB만 사용한다."""

from datetime import datetime, timedelta, timezone
from pathlib import Path
import sys
import time

from fastapi.testclient import TestClient
import pytest

# pytest를 어느 폴더에서 실행해도 backend를 찾게 한다.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from backend import fixture  # noqa: E402
from backend.accounts import SIGNUP_CODE, AccountStore  # noqa: E402
from backend.main import app  # noqa: E402

BODY = {"item_type": "가방", "color": "검정", "features": "흰 키링",
        "selected_zones": ["zone_a", "zone_b"], "user_wait_zone_id": "wait_desk"}


# 시험마다 새 DB로 Gateway를 켜고, 가상 단계의 대기 시간을 줄인다.
@pytest.fixture
def client(tmp_path, monkeypatch):
    monkeypatch.setenv("TRACE_UI_DATA", str(tmp_path))
    monkeypatch.setenv("ROS_MODE", "mock")
    monkeypatch.delenv("TRACE_FAKE_FAULT", raising=False)
    monkeypatch.delenv("TRACE_FAKE_BLOCKED", raising=False)
    monkeypatch.delenv("TRACE_PATROL_DB", raising=False)
    monkeypatch.setattr(fixture, "STEP_DELAY", 0.05)
    monkeypatch.setattr(fixture, "INTERVAL", 0.02)
    monkeypatch.setenv("TRACE_ADMIN_DB", str(tmp_path / "admin.sqlite3"))
    AccountStore(tmp_path / "admin.sqlite3").add("tester", "test-pw")
    with TestClient(app) as test_client:
        sign_in(test_client)
        yield test_client


# 로그인해 받은 임시 표를 이후 요청에 붙인다.
def sign_in(client):
    token = client.post("/api/login", json={"login_id": "tester", "password": "test-pw"}).json()["token"]
    client.headers["Authorization"] = f"Bearer {token}"


# 조건에 맞는 미션 상태가 될 때까지 최대 5초 기다린다.
def wait(condition):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        mission = app.state.status.mission
        if condition(mission):
            return mission
        time.sleep(0.01)
    raise AssertionError(f"기대한 상태가 오지 않음: {mission['fc_stage']} {mission['status_message']}")


def submit(client, **changes):
    result = client.post("/api/missions", json={**BODY, **changes}).json()
    assert result["accepted"], result
    return result["mission_id"]


# 현재 후보에 응답하고 응답한 후보 정보를 돌려준다.
def answer(client, mission_id, accept, previous=None):
    found = wait(lambda m: m["pending_candidate"] and m["pending_candidate"]["candidate_id"] != previous)
    candidate = found["pending_candidate"]
    reply = client.post(f"/api/candidates/{candidate['candidate_id']}/decision",
                        json={"mission_id": mission_id, "accept": accept})
    assert reply.json()["processed"]
    return candidate


@pytest.mark.parametrize("path", ["/", "/staff", "/verify", "/static/api/gateway.js",
                                  "/static/pages/UserView.js", "/static/pages/StaffView.js",
                                  "/static/pages/style.css", "/static/api/phone.js"])
def test_pages_are_served(client, path):
    assert client.get(path).status_code == 200


def test_patrol_records_are_searchable(client):
    items = client.get("/api/observations").json()
    assert {item["label"] for item in items} == {"black bag", "brown wallet", "laptop"}
    # 가상 순찰은 가방을 두 번 보지만 같은 물품으로 갱신한다.
    bag, = client.get("/api/observations", params={"words": "bag", "zone_id": "zone_a"}).json()
    assert bag["seen_count"] == 2 and bag["robot_id"] == "robot2"
    assert client.get(bag["image_uri"]).content.startswith(b"\xff\xd8")
    assert client.get("/api/observations", params={"words": "bag", "zone_id": "zone_b"}).json() == []


# Gateway에는 관측과 미해결 요청을 바꾸는 주소가 없어야 한다.
@pytest.mark.parametrize("path", ["/api/observations", "/api/unresolved"])
def test_patrol_data_is_read_only(client, path):
    assert client.post(path, json={}).status_code == 405


@pytest.mark.parametrize("change", [
    {"item_type": "  "}, {"selected_zones": ["none"]}, {"selected_zones": []},
    {"user_wait_zone_id": "none"}, {"features": "가" * 50},
    {"lost_at": (datetime.now(timezone.utc) + timedelta(hours=1)).isoformat()},
])
def test_invalid_report_never_reaches_coordinator(client, monkeypatch, change):
    calls = []
    monkeypatch.setattr(app.state.bridge, "call", lambda *args: calls.append(args))
    assert client.post("/api/missions", json={**BODY, **change}).status_code == 422
    assert calls == [] and client.get("/api/reports").json() == []


def test_report_is_saved_as_entered(client):
    lost_at = "2026-12-29T10:30:00+09:00"
    mission_id = submit(client, lost_at=lost_at)
    report, = client.get("/api/reports").json()
    assert report["mission_id"] == mission_id and report["query_text"] == "검정 가방 흰 키링"
    assert report["lost_place"] == "탐색 구역 A, 탐색 구역 B"
    assert datetime.fromisoformat(report["lost_at"]) == datetime.fromisoformat(lost_at)


def test_timeout_keeps_report(client, monkeypatch):
    # 관제 서비스가 응답하지 않는 상황을 만든다.
    async def silent(*_):
        raise TimeoutError
    monkeypatch.setattr(app.state.bridge, "call", silent)
    response = client.post("/api/missions", json=BODY)
    assert response.status_code == 504 and response.json()["receipt_no"]
    report, = client.get("/api/reports").json()
    assert report["mission_id"] is None


# 두 번째 후보는 로봇 2가 찾으므로 역할이 반대로 배정되는지도 함께 본다.
@pytest.mark.parametrize("rejects, roles", [(0, (3, 4)), (1, (4, 3))])
def test_accept_guide_and_finish(client, rejects, roles):
    mission_id = submit(client)
    previous = None
    for _ in range(rejects):
        previous = answer(client, mission_id, False, previous)["candidate_id"]
    answer(client, mission_id, True, previous)
    mission = wait(lambda m: m["waiting_departure_confirm"])
    assert (mission["robot1_role"], mission["robot2_role"]) == roles
    assert client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True}).json()["started"]
    wait(lambda m: "완료" in m["status_message"])
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "FINISH"}).json()["success"]
    wait(lambda m: m["mission_id"] == "")
    assert client.get("/api/unresolved").json() == []
    # 찾아간 가방만 지워지고, 거절한 가방과 다른 물품은 남는다.
    left = [(item["label"], item["zone_id"]) for item in client.get("/api/observations").json()]
    assert sorted(left) == sorted([("brown wallet", "zone_b"), ("laptop", "zone_c")]
                                  + [("black bag", "zone_a")] * rejects)
    assert submit(client) != mission_id


def test_not_found_request_is_kept(client):
    mission_id = submit(client)
    first = answer(client, mission_id, False)
    answer(client, mission_id, False, first["candidate_id"])
    wait(lambda m: m["fc_stage"] == "FC-08")
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "FINISH"}).json()["success"]
    wait(lambda m: m["mission_id"] == "")
    # 미션이 끝난 뒤에도 요청이 남아 있어야 한다.
    item, = client.get("/api/unresolved").json()
    assert item["mission_id"] == mission_id and item["reason"] == "NOT_FOUND"
    assert (item["item_type"], item["color"], item["selected_zones"]) == ("가방", "검정", ["zone_a", "zone_b", "zone_d", "zone_c"])


def test_abort_is_kept_and_invalid_control_is_refused(client):
    mission_id = submit(client)
    for command in ("RESUME", "FINISH"):
        assert not client.post(f"/api/missions/{mission_id}/control", json={"command": command}).json()["success"]
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "RESTART"}).status_code == 422
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "ABORT"}).json()["success"]
    assert client.get("/api/unresolved").json()[0]["reason"] == "ABORTED"


def test_reconnect_receives_current_state(client):
    mission_id = submit(client)
    wait(lambda m: m["pending_candidate"])
    for _ in range(2):
        with client.websocket_connect("/ws/status") as socket:
            mission = socket.receive_json()["mission"]
            assert mission["mission_id"] == mission_id and mission["pending_candidate"]["image_uri"]


@pytest.mark.parametrize("path", ["/snapshots/patrol/none.jpg", "/snapshots/patrol/..%2Fpatrol.sqlite3",
                                  "/snapshots/..%2F..%2Fx/a.jpg"])
def test_only_snapshots_are_exposed(client, path):
    assert client.get(path).status_code == 404


def control(client, mission_id, command):
    return client.post(f"/api/missions/{mission_id}/control", json={"command": command}).json()["success"]


# 탐색 중 막히면 탐색으로, 안내 중 막히면 안내로 돌아가야 한다.
def test_blocked_path_resumes_previous_stage(client):
    app.state.bridge.fixture.simulate_blocked = True
    mission_id = submit(client)
    moving = wait(lambda m: "돌아가고" in m["status_message"])
    # 로봇이 돌아오는 동안에는 아직 묻지 않는다.
    assert not moving["can_retry"]
    question = wait(lambda m: m["can_retry"])
    assert question["fc_stage"] == "FC-09" and not question["pending_candidate"]
    # Monitor의 오류가 없어도 질문은 표시된다.
    assert app.state.status.health["system"]["severity"] == 0
    assert control(client, mission_id, "RESUME")
    answer(client, mission_id, True)
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    wait(lambda m: m["can_retry"])
    assert control(client, mission_id, "RESUME")
    # 후보 확인과 출발 확인을 다시 거치지 않고 안내를 마친다.
    mission = wait(lambda m: m["fc_stage"] == "FC-07")
    assert not mission["waiting_departure_confirm"]
    wait(lambda m: "완료" in m["status_message"])


def test_blocked_path_give_up_is_kept(client):
    app.state.bridge.fixture.simulate_blocked = True
    mission_id = submit(client)
    wait(lambda m: m["can_retry"])
    assert control(client, mission_id, "ABORT")
    wait(lambda m: m["mission_id"] == "")
    assert client.get("/api/unresolved").json()[0]["mission_id"] == mission_id


# 통신 장애는 회복된 뒤에도 이용객에게 재개를 묻지 않는다.
def test_comm_fault_is_not_a_user_question(client):
    app.state.bridge.fixture.simulate_fault = True
    submit(client)
    assert not wait(lambda m: m["fc_stage"] == "FC-09")["can_retry"]
    assert not wait(lambda m: "회복" in m["status_message"])["can_retry"]


# 단계가 바뀌거나 미션이 끝나도 로봇이 순간이동하지 않아야 한다.
def test_robot_positions_are_continuous(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(fixture, "monotonic", lambda: clock[0])
    monkeypatch.setattr(fixture, "STEP_DELAY", 1.0)
    robot = fixture.CoordinatorFixture(simulate_fault=True, simulate_blocked=True)
    request = {"item_type": "가방", "color": "", "features": "", "selected_zones": ["zone_a"]}
    previous, phases = robot.positions(), set()

    # 0.02초마다 상태를 갱신하며 한 번에 움직인 거리를 확인한다.
    def run(phase):
        nonlocal previous
        for _ in range(500):
            clock[0] += 0.02
            robot.advance()
            current = robot.positions()
            for before, after in zip(previous, current):
                # 가장 먼 이동(약 6 m)을 1초에 마치는 속도보다 빠르면 순간이동이다.
                assert abs(after["x"] - before["x"]) + abs(after["y"] - before["y"]) < 0.2, robot.phase
            previous = current
            phases.add(robot.phase)
            if robot.phase == phase:
                return
        raise AssertionError(f"{phase} 단계에 도달하지 못함: {robot.phase}")

    def control(command):
        assert robot.control({"mission_id": robot.mission_id, "command": fixture.COMMANDS[command]})["success"]

    def decide(accept):
        candidate = robot.candidate
        # 후보 위치에 발견한 로봇이 실제로 가 있어야 한다.
        finder = previous[robot.finder - 1]
        assert abs(finder["x"] - candidate["object_pose"]["x"]) < 1e-6
        assert robot.decision({"mission_id": robot.mission_id, "candidate_id": candidate["candidate_id"],
                               "accept": accept})["processed"]

    robot.submit(request)
    run("fault")
    clock[0] += 3
    robot.advance()
    control("RESUME")
    run("blocked")
    control("RESUME")
    run("candidate")
    decide(False)
    run("candidate")
    decide(True)
    run("departure")
    assert robot.departure({"mission_id": robot.mission_id, "confirmed": True})["started"]
    run("blocked")
    control("RESUME")
    run("arrived")
    last = previous
    control("FINISH")
    run("ready")
    assert previous == last
    # 다음 신고도 마지막 위치에서 출발한다.
    robot.submit(request)
    run("fault")


# 신고한 종류의 DB 물품을 보여 주고, 찾아가면 재시작해도 되살아나지 않는다.
def test_db_item_is_offered_and_removed(client):
    row, = client.get("/api/observations", params={"words": "laptop"}).json()
    mission_id = submit(client, item_type="노트북")
    candidate = answer(client, mission_id, True)
    assert (candidate["label"], candidate["zone_id"]) == ("laptop", "zone_c")
    assert candidate["object_pose"]["x"] == row["x"]
    assert client.get(candidate["image_uri"]).content == client.get(row["image_uri"]).content
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    wait(lambda m: m["outcome"] == "ARRIVED")
    # 도착만으로는 지우지 않고, 찾았다고 확인한 뒤에 지운다.
    assert client.get("/api/observations", params={"words": "laptop"}).json()
    assert control(client, mission_id, "FINISH")
    assert client.get("/api/observations", params={"words": "laptop"}).json() == []
    with TestClient(app) as again:
        sign_in(again)
        assert {item["label"] for item in again.get("/api/observations").json()} == {"black bag", "brown wallet"}


def test_missing_item_is_kept(client):
    mission_id = submit(client, item_type="지갑")
    answer(client, mission_id, True)
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    wait(lambda m: m["outcome"] == "ARRIVED")
    assert control(client, mission_id, "ABORT")
    assert client.get("/api/observations", params={"words": "wallet"}).json()
    assert client.get("/api/unresolved").json()[0]["mission_id"] == mission_id


def test_unknown_item_is_not_found(client):
    mission_id = submit(client, item_type="우산")
    assert wait(lambda m: m["outcome"])["outcome"] == "NOT_FOUND"
    assert control(client, mission_id, "FINISH")
    assert submit(client)


# 누른 좌표를 구역으로 바꾸고, 계산한 순서를 관제 요청과 상태 응답에 넣는다.
def test_route_order_reaches_coordinator(client):
    mission_id = submit(client, selected_zones=["zone_b"], selected_points=[{"x": -2.147, "y": -1.169}])
    request = app.state.bridge.fixture.request
    assert request["selected_zones"][:2] == ["zone_b", "zone_c"]
    assert sorted(request["selected_zones"]) == ["zone_a", "zone_b", "zone_c", "zone_d"]
    route = app.state.status.payload(staff=True)["route"]
    assert route["mission_id"] == mission_id and route["sequence"] == request["selected_zones"]
    assert route["visited"] == ["zone_b", "zone_c"]
    # Gateway를 다시 켰을 때 읽을 값도 같다.
    assert app.state.reports.last_route() == route
    report, = client.get("/api/reports").json()
    assert report["lost_place"] == "탐색 구역 B, 탐색 구역 C"
    client.post(f"/api/missions/{mission_id}/control", json={"command": "ABORT"})
    assert app.state.status.payload(staff=True)["route"] is None


# DB에 없는 물건은 순서상 첫 구역부터 찾는다.
def test_mock_follows_route_order(client):
    mission_id = submit(client, item_type="텀블러", selected_zones=["zone_d", "zone_c"])
    first = answer(client, mission_id, False)
    second = answer(client, mission_id, True, first["candidate_id"])
    assert [first["zone_id"], second["zone_id"]] == ["zone_d", "zone_c"]


def test_point_outside_zones_is_refused(client):
    assert client.post("/api/missions", json={**BODY, "selected_points": [{"x": 9, "y": 9}]}).status_code == 422


# 로그인하지 않으면 직원 데이터와 순찰 사진을 볼 수 없다.
def test_staff_data_needs_login(client):
    uri = client.get("/api/observations").json()[0]["image_uri"]
    token = client.headers.pop("Authorization")
    for path in ("/api/reports", "/api/observations", "/api/unresolved", uri):
        assert client.get(path).status_code == 401
        assert client.get(path, headers={"Authorization": "Bearer wrong"}).status_code == 401
        assert client.get(path, headers={"Authorization": token}).status_code == 200
    # 이용객이 쓰는 주소는 그대로 열린다.
    for path in ("/", "/api/zones", "/api/map"):
        assert client.get(path).status_code == 200


@pytest.mark.parametrize("login_id, password", [("tester", "wrong"), ("none", "test-pw"), ("", ""),
                                                ("' OR 1=1 --", "x")])
def test_wrong_login_is_refused(client, login_id, password):
    response = client.post("/api/login", json={"login_id": login_id, "password": password})
    assert response.status_code == 401 and "token" not in response.json()


# WebSocket은 임시 표를 보낸 연결에만 로봇 정보를 준다.
def test_status_hides_staff_fields(client):
    token = client.headers["Authorization"].removeprefix("Bearer ")

    def until(socket, condition):
        return next(frame for frame in iter(socket.receive_json, None) if condition(frame))

    with client.websocket_connect("/ws/status") as socket:
        frame = socket.receive_json()
        assert not frame["staff"] and frame["health"] == {} and "robot1_pose" not in frame["mission"]
        socket.send_text("wrong")
        until(socket, lambda f: f["type"] == "login_required")
        socket.send_text(token)
        frame = until(socket, lambda f: f.get("staff"))
        assert frame["mission"]["robot1_pose"] and frame["health"]["robot1"]
        # 로그인 시간이 끝나면 같은 연결에서도 직원 정보를 더 보내지 않는다.
        app.state.sessions.expires.clear()
        until(socket, lambda f: f["type"] == "status" and not f["staff"])


# 이용객은 질문을 받은 때의 답만 보낼 수 있고, 진행 중인 미션을 마음대로 끝낼 수 없다.
def test_customer_control_is_limited(client):
    app.state.bridge.fixture.simulate_blocked = True
    client.headers.pop("Authorization")
    mission_id = submit(client)
    path = f"/api/missions/{mission_id}/control"
    for command in ("RESUME", "ABORT", "FINISH"):
        assert client.post(path, json={"command": command}).status_code == 401
    wait(lambda m: m["can_retry"])
    assert client.post(path, json={"command": "FINISH"}).status_code == 401
    assert control(client, mission_id, "RESUME")
    answer(client, mission_id, True)
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    wait(lambda m: m["can_retry"])
    assert control(client, mission_id, "RESUME")
    wait(lambda m: m["outcome"] == "ARRIVED")
    assert control(client, mission_id, "FINISH")


def test_accounts_store_no_plain_password(tmp_path):
    path = tmp_path / "admin.sqlite3"
    store = AccountStore(path)
    assert not store.check("a", "b")
    store.add("first", "secret-one")
    store.add("second", "secret-two")
    assert store.ids() == ["first", "second"] and b"secret" not in path.read_bytes()
    store.add("first", "changed")
    assert store.check("first", "changed") and not store.check("first", "secret-one")
    assert store.remove("second") and not store.check("second", "secret-two")
    assert path.stat().st_mode & 0o077 == 0


# 인증코드가 맞고 새 아이디일 때만 가입되며, 기존 계정의 비밀번호는 바뀌지 않는다.
def test_signup_needs_code_and_new_id(client):
    def signup(login_id="new", password="pw", code=SIGNUP_CODE):
        return client.post("/api/signup", json={"login_id": login_id, "password": password, "code": code}).status_code

    accounts = app.state.accounts
    assert [signup(code="000000"), signup(code=""), signup(code="가")] == [403] * 3
    assert signup(login_id="") == signup(login_id="a b") == signup(password="") == 422
    assert accounts.ids() == ["tester"]
    assert signup("tester", "hacked") == 409 and accounts.check("tester", "test-pw")
    assert signup() == 200 and accounts.check("new", "pw")
    # 서버를 다시 켜도 계정이 남는다.
    with TestClient(app) as again:
        assert again.post("/api/login", json={"login_id": "new", "password": "pw"}).status_code == 200


# 미발견일 때만 연락처를 받고, 직원만 볼 수 있으며, 기간이 지나면 번호까지 지운다.
def test_contact_after_not_found(client, tmp_path):
    token = client.headers.pop("Authorization")
    mission_id = submit(client, item_type="우산")
    path = f"/api/missions/{mission_id}/contact"
    assert client.post(path, json={"phone": "+821012345678"}).status_code == 409
    wait(lambda m: m["outcome"] == "NOT_FOUND")
    for phone in ("", "01012345678", "+82101234567", "+8210123456789", "+1212555123", "+821000000000", "+82-10-1234"):
        assert client.post(path, json={"phone": phone}).status_code == 422, phone
    assert client.post(path, json={"phone": "+819012345678"}).status_code == 200
    # 다시 보내면 번호를 바꾸고 이전 번호는 파일에서도 지운다.
    assert client.post(path, json={"phone": "+821012345678"}).status_code == 200
    assert control(client, mission_id, "FINISH")
    assert client.post(path, json={"phone": "+821012345678"}).status_code == 409
    assert b"819012345678" not in (tmp_path / "contacts.sqlite3").read_bytes()
    assert b"821012345678" not in (tmp_path / "trace_ui.sqlite3").read_bytes()
    assert (tmp_path / "contacts.sqlite3").stat().st_mode & 0o077 == 0

    assert client.get("/api/unresolved").status_code == 401
    client.headers["Authorization"] = token
    for name in ("unresolved", "reports"):
        assert client.get(f"/api/{name}").json()[0]["phone"] == "+821012345678"
    with app.state.reports.connect() as database:
        database.execute("UPDATE report_contacts SET expires_at = '2026-01-01T00:00:00+00:00'")
    assert client.get("/api/unresolved").json()[0]["phone"] is None
    assert b"821012345678" not in (tmp_path / "contacts.sqlite3").read_bytes()
