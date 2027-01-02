"""Gateway API 단위테스트. 가상 관제와 임시 DB만 사용한다."""

import base64
from contextlib import closing
from datetime import datetime, timedelta, timezone
import io
from pathlib import Path
import sqlite3
import sys
import time

from fastapi.testclient import TestClient
from PIL import Image
import pytest

# pytest를 어느 폴더에서 실행해도 backend를 찾게 한다.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from backend import accounts, fixture  # noqa: E402
from backend.accounts import SIGNUP_CODE_NAMES, AccountStore, hash_password  # noqa: E402
from backend.main import app  # noqa: E402
from backend.words import LANGUAGES, NEAREST_CLASS, Words  # noqa: E402

CODES = {"staff": "test-code", "admin": "test-admin-code"}  # 시험에서만 쓰는 값
STAFF_PATHS = ("/api/items", "/api/reports", "/api/unresolved", "/snapshots/items/")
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
    for role, name in SIGNUP_CODE_NAMES.items():
        monkeypatch.setenv(name, CODES[role])
    monkeypatch.setattr(fixture, "STEP_DELAY", 0.05)
    monkeypatch.setattr(fixture, "INTERVAL", 0.02)
    monkeypatch.setenv("TRACE_ADMIN_DB", str(tmp_path / "admin.sqlite3"))
    for role in CODES:
        AccountStore(tmp_path / "admin.sqlite3").add(role, "tester", "test-pw")
    with TestClient(app) as test_client:
        sign_in(test_client)
        yield test_client


def token_of(client, role):
    return client.post("/api/login", json={"role": role, "login_id": "tester", "password": "test-pw"}).json()["token"]


# 관리자로 로그인하고, 신고·습득물 주소에는 직원 표를 대신 보낸다. 표를 빼면 두 역할 모두 로그아웃된다.
def sign_in(client):
    staff, admin = (f"Bearer {token_of(client, role)}" for role in ("staff", "admin"))

    def choose(request):
        if request.headers.get("Authorization") == admin and request.url.path.startswith(STAFF_PATHS):
            request.headers["Authorization"] = staff
    client.event_hooks = {"request": [choose]}
    client.headers["Authorization"] = admin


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


@pytest.mark.parametrize("path", ["/", "/staff", "/admin", "/verify", "/static/api/gateway.js",
                                  "/static/pages/UserView.js", "/static/pages/StaffView.js", "/static/pages/AdminView.js",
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
    wait(lambda m: m["mission_result"] == 1)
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
    assert (item["item_type"], item["color"], item["selected_zones"]) == ("bag", "black", ["zone_a", "zone_b", "zone_c"])
    assert item["name"] == "검정 가방"


def test_abort_is_kept_and_invalid_control_is_refused(client):
    mission_id = submit(client)
    for command in ("RESUME", "FINISH"):
        assert not client.post(f"/api/missions/{mission_id}/control", json={"command": command}).json()["success"]
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "RESTART"}).status_code == 422
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "ABORT"}).json()["success"]
    assert client.get("/api/unresolved").json()[0]["reason"] == "ABORTED"
    # 직원 중단은 길 막힘과 구분하고, 종료 명령을 받은 뒤 새 신고를 받는다.
    wait(lambda m: m["mission_result"] == 3)
    assert app.state.status.payload()["result"]["outcome"] == "STOPPED"
    assert not client.post("/api/missions", json=BODY).json()["accepted"]
    assert control(client, mission_id, "FINISH")
    assert submit(client)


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


# 길이 막히면 관제가 자동으로 대기로 돌아가고, 결과는 화면이 답할 때까지 남는다.
def blocked(client, mission_id):
    wait(lambda m: m["mission_id"] == "")
    result = app.state.status.payload()["result"]
    assert (result["mission_id"], result["outcome"]) == (mission_id, "BLOCKED")
    return result


def test_blocked_mission_ends_without_command(client, monkeypatch):
    app.state.bridge.fixture.simulate_blocked = 1
    calls, call = [], app.state.bridge.call

    async def spy(service, values):
        calls.append(service)
        return await call(service, values)
    monkeypatch.setattr(app.state.bridge, "call", spy)
    mission_id = submit(client)
    # 로봇이 돌아오는 동안에는 아직 결과가 없다.
    assert wait(lambda m: "돌아가고" in m["status_message"])["mission_result"] == 0
    assert blocked(client, mission_id)["can_retry"]
    assert client.get("/api/unresolved").json()[0]["mission_id"] == mission_id
    # 다시 찾기는 새 신고이며, 이전 요청은 미해결 목록에 두 번 남지 않는다.
    again = submit(client)
    assert again != mission_id and wait(lambda m: m["mission_id"] == again)["blocked_retry_count"] == 1
    assert client.get("/api/unresolved").json() == []
    assert calls == ["submit", "submit"]
    answer(client, again, True)


def test_blocked_while_guiding(client):
    app.state.bridge.fixture.simulate_blocked = 1
    app.state.bridge.fixture.block_phase = "escort"
    mission_id = submit(client)
    answer(client, mission_id, True)
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    assert blocked(client, mission_id)["can_retry"]


# 세 번까지 다시 찾을 수 있고, 넘으면 끝난 미션에도 연락처를 남길 수 있다.
def test_retry_limit_opens_contact(client):
    app.state.bridge.fixture.simulate_blocked = 4
    for count in range(4):
        mission_id = submit(client)
        result = blocked(client, mission_id)
        assert (result["blocked_retry_count"], result["can_retry"]) == (count, count < 3)
        status = client.post(f"/api/missions/{mission_id}/contact", json={"phone": "+821000000001"}).status_code
        assert status == (409 if count < 3 else 200)
    item, = client.get("/api/unresolved").json()
    assert (item["mission_id"], item["phone"]) == (mission_id, "+821000000001")
    # 다른 물건을 신고하면 횟수를 새로 센다.
    submit(client, item_type="노트북")
    assert wait(lambda m: m["pending_candidate"])["blocked_retry_count"] == 0


# 관제에 보내는 신고 ID는 DB에 저장한 값과 같아야 한다.
def test_report_id_reaches_coordinator(client):
    submit(client)
    report, = client.get("/api/reports").json()
    assert app.state.bridge.fixture.request["report_id"] == report["report_id"]


# 안내 문구가 바뀌거나 비어도 화면 구분과 권한은 결과 번호로만 정해진다.
def test_status_text_is_display_only(client):
    mission = app.state.bridge.fixture.mission()
    client.headers.pop("Authorization")
    texts = ("", "안내를 완료했습니다.", "다시 찾아보시겠습니까?", "물건을 찾지 못했습니다.")
    cases = {0: "", 1: "COMPLETED", 2: "NOT_FOUND", 3: "BLOCKED"}
    status = app.state.status
    for number, outcome in cases.items():
        for text in texts:
            for stage in ("FC-04", "FC-09"):
                status.on_mission({**mission, "mission_id": "m1", "fc_stage": stage, "status_message": text,
                                   "mission_result": number})
                frame = status.payload()
                assert frame["mission"]["outcome"] == outcome
                assert (frame["result"] or {}).get("outcome", "") == outcome


def test_guard_missing_turns_on_and_off(client):
    app.state.bridge.fixture.simulate_guard = True
    mission_id = submit(client)
    answer(client, mission_id, True)
    assert wait(lambda m: m["guard_missing"])["mission_result"] == 0
    # 알림이 켜져도 안내는 계속되고, 다시 확인하면 꺼진다.
    assert not wait(lambda m: m["waiting_departure_confirm"])["guard_missing"]


PHOTO = base64.b64encode(fixture.PHOTO.read_bytes()).decode()
ITEM = {"description": "검정 우산", "found_place": "2번 출구 앞", "found_at": "2026-12-29T10:30:00+09:00",
        "staff_team": "안내팀", "pickup_place": "유실물관리소"}


# 직원 등록과 로봇 발견 물품을 구분해 보여 준다.
def test_items_from_staff_and_robot(client):
    saved = client.post("/api/items", json={**ITEM, "photo": PHOTO})
    assert saved.status_code == 200 and saved.json()["source"] == "STAFF"
    item, = client.get("/api/items", params={"source": "STAFF"}).json()
    assert item == saved.json() and item["description"] == "검정 우산"
    assert datetime.fromisoformat(item["found_at"]) == datetime.fromisoformat(ITEM["found_at"])
    assert client.get(item["photo_uri"]).content.startswith(b"\xff\xd8")
    assert {row["source"] for row in client.get("/api/items").json()} == {"STAFF", "ROBOT"}
    robots = client.get("/api/items", params={"source": "ROBOT", "words": "LAPTOP"}).json()
    assert [(row["description"], row["label"]) for row in robots] == [("노트북", "laptop")]
    assert client.get("/api/items", params={"words": "출구 우산"}).json() == [item]
    # 등록 여부와 사진 모두 로그인한 직원만 볼 수 있다.
    client.headers.pop("Authorization")
    assert client.get(item["photo_uri"]).status_code == 401
    assert client.get("/api/items").status_code == client.post("/api/items", json=ITEM).status_code == 401


@pytest.mark.parametrize("change", [
    {"description": " "}, {"description": "가" * 101}, {"found_place": ""}, {"staff_team": ""}, {"pickup_place": ""},
    {"found_at": "2026-12-29T10:30:00"}, {"found_at": (datetime.now(timezone.utc) + timedelta(hours=1)).isoformat()},
    {"photo": "가"}, {"photo": base64.b64encode(b"not a photo").decode()},
])
def test_invalid_item_is_refused(client, change):
    assert client.post("/api/items", json={**ITEM, **change}).status_code == 422
    assert client.get("/api/items", params={"source": "STAFF"}).json() == []


# 로봇이 영어로 남긴 물품명을 한국어로 보여 주고, 비슷한 말로도 찾는다.
@pytest.mark.parametrize("words, expected", [
    ("검은색 가방", ["검정 가방"]), ("bag", ["검정 가방"]), ("노트", ["노트북"]), ("갈색", ["갈색 지갑"]),
    ("notebook computer", ["노트북"]), ("빨간 가방", []), ("핸드폰", []),
])
def test_items_are_found_by_similar_words(client, words, expected):
    rows = client.get("/api/items", params={"source": "ROBOT", "words": words}).json()
    assert [row["description"] for row in rows] == expected
    assert [row["name"] for row in client.get("/api/observations", params={"words": words}).json()] == expected


# 비전 모델이 주는 이름 모양(밑줄, 관사)과 상관없이 한국어로 바꾸고, 모르는 말은 원문을 남긴다.
@pytest.mark.parametrize("label, name", [
    ("phone", "휴대폰"), ("neck_pillow", "목베개"), ("Black Backpack", "검정 백팩"), ("a laptop computer", "노트북"),
    ("black bag", "검정 가방"), ("earrings", "귀걸이"), ("black", "black"), ("red gizmo", "red gizmo"),
    ("검정 가방", "검정 가방"), ("", ""),
])
def test_english_label_is_shown_in_korean(client, label, name):
    assert app.state.words.name(label) == name


@pytest.mark.parametrize("words, label, found", [
    ("핸드폰", "phone", True), ("手机", "phone", True), ("スマホ", "phone", True), ("téléphone", "phone", True),
    ("mochila negra", "black backpack", True), ("sac à dos", "backpack", True), ("가방", "backpack", True),
    ("배낭", "handbag", False), ("반지", "earrings", False), ("열쇠", "keyboard", False), ("펜", "pencil case", False),
    ("노", "laptop", True), ("lap", "laptop", True), ("梳子", "comb", True), ("梳子", "hairbrush", True),
    ("bag", "backpack", True), ("없는말", "phone", False), ("", "phone", True),
])
def test_search_in_six_languages(client, words, label, found):
    table = app.state.words
    assert table.match(words, f"{label} {table.name(label)}") is found


# 여섯 언어의 신고를 영문 클래스명과 영문 색상으로 바꿔 관제에 보내고, 신고 DB에는 쓴 그대로 남긴다.
@pytest.mark.parametrize("locale, item, color, sent, translated", [
    ("ko", "검은 가방", "검정", ("bag", "black"), True),
    ("ko", "핸드폰", "", ("phone", ""), True),
    ("ko", "노트북 가방", "회색", ("bag", "gray"), True),
    ("ko", "검정가방이요", "", ("bag", "black"), True),
    ("ko", "무선 이어폰", "하얀색", ("earbuds", "white"), True),
    ("ko", "모르는물건", "검정", ("모르는물건", "black"), False),
    ("ko", "의자", "", ("의자", ""), False),
    ("en", "Backpack", "black", ("bag", "black"), True),
    ("en", "my black bags", "black", ("bag", "black"), True),
    ("en", "neck pillow", "sky", ("neck_pillow", "sky"), True),
    ("es", "mochila negra", "", ("bag", "black"), True),
    ("es", "telefono movil", "azul oscuro", ("phone", "blue"), True),
    ("fr", "Écouteurs sans fil", "blanc", ("earbuds", "white"), True),
    ("fr", "laptop", "", ("laptop", ""), True),
    ("zh", "黑色的双肩包", "", ("bag", "black"), True),
    ("ja", "黒いノートパソコン", "", ("laptop", "black"), True),
    ("en", "gizmo", "black", ("gizmo", "black"), False),
    ("en", "black", "mauve", ("black", "mauve"), False),
])
def test_report_is_sent_as_vision_class(client, monkeypatch, locale, item, color, sent, translated):
    calls = []
    real = app.state.bridge.call

    async def call(name, values):
        calls.append(values)
        return await real(name, values)
    monkeypatch.setattr(app.state.bridge, "call", call)
    body = {**BODY, "item_type": item, "color": color, "features": "", "locale": locale}
    result = client.post("/api/missions", json=body).json()
    assert result["accepted"] and result["translated"] is translated
    assert (calls[0]["item_type"], calls[0]["color"]) == sent and "locale" not in calls[0]
    row = client.get("/api/reports").json()[0]
    assert row["query_text"] == " ".join(filter(None, (color, item))) and row["locale"] == locale
    assert bool(row["query_ko"]) is (locale != "ko" and translated)


# 비전의 영문 이름을 이용객이 고른 언어로 보여 줄 수 있게 여섯 언어로 준다.
def test_candidate_name_in_six_languages(client):
    submit(client)
    names = wait(lambda mission: mission["pending_candidate"])["pending_candidate"]["names"]
    assert names == {"ko": "검정 가방", "en": "Black Bag", "zh": "黑色 包", "ja": "黒 かばん", "fr": "Sac (noir)",
                     "es": "Bolsa (negro)"}
    assert app.state.words.name("red gizmo", "es") == "red gizmo"


# 관제로 가는 물품명은 비전의 물품 목록에 있는 이름이어야 한다.
def test_every_word_becomes_a_vision_class(client):
    words = app.state.words
    known = set(words.korean) - words.colors - {"chair"} - set(NEAREST_CLASS)
    assert len(known) == 75 and set(NEAREST_CLASS.values()) <= known
    for language in LANGUAGES:
        for name, key in words.shown[language]:
            if key not in words.colors and key != "chair":
                assert words.to_class(name, language) in known, (language, name)


def test_words_for_each_language(client):
    client.headers.pop("Authorization")
    for locale, item, color in (("ko", "휴대폰", "검정"), ("en", "Phone", "Black"), ("ja", "スマートフォン", "黒")):
        options = client.get("/api/words", params={"locale": locale}).json()
        assert item in options["items"] and color in options["colors"] and color not in options["items"]
    assert client.get("/api/words", params={"locale": "de"}).status_code == 422
    assert client.post("/api/missions", json={**BODY, "locale": "de"}).status_code == 422


# 모든 물품에 여섯 언어 이름이 있고, 예전 단어가 있던 DB도 켤 때 새 단어장과 같아진다.
def test_word_table_is_synced(client):
    connect = app.state.reports.connect
    with closing(connect()) as database, database:
        total = database.execute("SELECT count(*) FROM item_classes").fetchone()[0]
        assert total >= 75
        languages = dict(tuple(row) for row in database.execute(
            "SELECT language_code, count(*) FROM class_translations GROUP BY language_code"))
        assert languages == dict.fromkeys(("ko", "en", "zh", "ja", "fr", "es"), total)
        database.execute("INSERT INTO item_classes VALUES ('smartphone', 'smartphone', 'phone', 1)")
        database.execute("INSERT INTO class_translations VALUES ('smartphone', 'ko', '스마트폰')")
        database.execute("UPDATE class_translations SET translated_name = '틀린 이름' WHERE class_key = 'bag'")
    words = Words(connect)
    assert words.name("bag") == "가방" and "smartphone" not in words.names
    with closing(connect()) as database:
        assert database.execute("SELECT count(*) FROM item_classes").fetchone()[0] == total


# Monitor가 없어도 화면과 미션은 계속 동작한다.
def test_works_without_monitor(client, monkeypatch):
    monkeypatch.setattr(app.state.bridge.fixture, "health", lambda: [])
    app.state.status.health.clear()
    mission_id = submit(client)
    answer(client, mission_id, True)
    assert app.state.status.payload("admin")["health"] == {}


# 통신 장애는 회복된 뒤에도 이용객에게 재개를 묻지 않는다.
def test_comm_fault_is_not_a_user_question(client):
    app.state.bridge.fixture.simulate_fault = True
    mission_id = submit(client)
    wait(lambda m: "회복" in m["status_message"])
    assert app.state.status.payload()["result"] is None
    client.headers.pop("Authorization")
    path = f"/api/missions/{mission_id}/control"
    assert client.post(path, json={"command": "RESUME"}).status_code == 401


# 단계가 바뀌거나 미션이 끝나도 로봇이 순간이동하지 않아야 한다.
def test_robot_positions_are_continuous(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(fixture, "monotonic", lambda: clock[0])
    monkeypatch.setattr(fixture, "STEP_DELAY", 1.0)
    robot = fixture.CoordinatorFixture(simulate_fault=True, simulate_blocked=1)
    request = {"item_type": "bag", "color": "", "features": "", "selected_zones": ["zone_a"], "report_id": "r1"}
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
    # 길이 막히면 대기 위치로 돌아와 미션이 끝나고, 새로 신고해 이어서 찾는다.
    run("blocked")
    run("ready")
    robot.submit(request)
    run("fault")
    clock[0] += 3
    robot.advance()
    control("RESUME")
    run("candidate")
    decide(False)
    run("candidate")
    decide(True)
    run("departure")
    assert robot.departure({"mission_id": robot.mission_id, "confirmed": True})["started"]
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
    wait(lambda m: m["mission_result"] == 1)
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
    wait(lambda m: m["mission_result"] == 1)
    client.headers, saved = {}, client.headers
    assert control(client, mission_id, "ABORT")
    wait(lambda m: m["mission_result"] == 3)
    assert control(client, mission_id, "FINISH")
    client.headers = saved
    assert client.get("/api/observations", params={"words": "wallet"}).json()
    assert client.get("/api/unresolved").json()[0]["mission_id"] == mission_id


def test_unknown_item_is_not_found(client):
    mission_id = submit(client, item_type="우산")
    assert wait(lambda m: m["mission_result"])["mission_result"] == 2
    assert control(client, mission_id, "FINISH")
    assert submit(client)


# 누른 좌표를 구역으로 바꾸고, 계산한 순서를 관제 요청과 상태 응답에 넣는다.
def test_route_order_reaches_coordinator(client):
    mission_id = submit(client, selected_zones=["zone_b"], selected_points=[{"x": -2.147, "y": -1.169}])
    request = app.state.bridge.fixture.request
    assert request["selected_zones"][:2] == ["zone_b", "zone_c"]
    assert sorted(request["selected_zones"]) == ["zone_a", "zone_b", "zone_c"]
    route = app.state.status.payload("admin")["route"]
    assert route["mission_id"] == mission_id and route["sequence"] == request["selected_zones"]
    assert app.state.bridge.order == route["order"] == {"zone_b": 1, "zone_c": 2, "zone_a": 3}
    assert route["visited"] == ["zone_b", "zone_c"]
    # Gateway를 다시 켰을 때 읽을 값도 같다.
    assert app.state.reports.last_route() == route
    report, = client.get("/api/reports").json()
    assert report["lost_place"] == "탐색 구역 B, 탐색 구역 C"
    for command in ("ABORT", "FINISH"):
        assert control(client, mission_id, command)
    wait(lambda m: m["mission_id"] == "")
    assert app.state.status.payload("admin")["route"] is None


# DB에 없는 물건은 순서상 첫 구역부터 찾는다.
def test_mock_follows_route_order(client):
    mission_id = submit(client, item_type="텀블러", selected_zones=["zone_c", "zone_b"])
    first = answer(client, mission_id, False)
    second = answer(client, mission_id, True, first["candidate_id"])
    assert [first["zone_id"], second["zone_id"]] == ["zone_c", "zone_b"]


# 가운데 광장과 없어진 구역 D도 받지 않는다.
def test_point_outside_zones_is_refused(client):
    assert client.post("/api/missions", json={**BODY, "selected_points": [{"x": -1.4, "y": 1.1}]}).status_code == 422
    assert client.post("/api/missions", json={**BODY, "selected_zones": ["zone_d"]}).status_code == 422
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
    response = client.post("/api/login", json={"role": "admin", "login_id": login_id, "password": password})
    assert response.status_code == 401 and "token" not in response.json()


# 직원은 로봇 기능을, 관리자는 신고와 연락처를 쓸 수 없다.
def test_staff_and_admin_are_separate(client, monkeypatch):
    # 탐색이 끝나기 전의 응답을 확인하므로 가상 단계를 조금 늦춘다.
    monkeypatch.setattr(fixture, "STEP_DELAY", 0.4)
    staff, admin = ({"Authorization": f"Bearer {token_of(client, role)}"} for role in ("staff", "admin"))
    client.event_hooks = {}
    client.headers.pop("Authorization")
    for path in ("/api/items", "/api/reports", "/api/unresolved"):
        assert (client.get(path, headers=staff).status_code, client.get(path, headers=admin).status_code) == (200, 403)
    assert client.post("/api/items", json=ITEM, headers=admin).status_code == 403
    assert client.get("/api/observations", headers=staff).status_code == 403
    photo = client.get("/api/observations", headers=admin).json()[0]["image_uri"]
    assert client.get(photo, headers=staff).status_code == client.get(photo, headers=admin).status_code == 200

    mission_id = submit(client, item_type="우산")
    path = f"/api/missions/{mission_id}/control"
    for command in ("RESUME", "ABORT", "FINISH"):
        assert client.post(path, json={"command": command}, headers=staff).status_code == 403
    # 이용객이 결과에 답하지 않고 떠나면 직원이 대신 마칠 수 있다.
    wait(lambda m: m["mission_result"] == 2)
    for command in ("RESUME", "ABORT"):
        assert client.post(path, json={"command": command}, headers=staff).status_code == 403
    assert client.post(path, json={"command": "FINISH"}, headers=staff).json()["success"]


# WebSocket의 로봇 정보는 관리자에게만 준다.
def test_status_depends_on_role(client):
    def until(socket, condition):
        return next(frame for frame in iter(socket.receive_json, None) if condition(frame))

    with client.websocket_connect("/ws/status") as socket:
        frame = socket.receive_json()
        assert frame["role"] == "" and frame["health"] == {} and "robot1_pose" not in frame["mission"]
        socket.send_text("wrong")
        until(socket, lambda f: f["type"] == "login_required")
        socket.send_text(token_of(client, "staff"))
        frame = until(socket, lambda f: f.get("role") == "staff")
        assert frame["health"] == {} and frame["route"] is None and "robot1_pose" not in frame["mission"]
        socket.send_text(token_of(client, "admin"))
        frame = until(socket, lambda f: f.get("role") == "admin")
        assert frame["mission"]["robot1_pose"] and frame["health"]["robot1"]
        # 로그인 시간이 끝나면 같은 연결에서도 관리자 정보를 더 보내지 않는다.
        app.state.sessions.opened.clear()
        until(socket, lambda f: f["type"] == "status" and not f["role"])


# 이용객은 질문을 받은 때의 답만 보낼 수 있고, 진행 중인 미션을 마음대로 끝낼 수 없다.
def test_customer_control_is_limited(client):
    client.headers.pop("Authorization")
    mission_id = submit(client)
    path = f"/api/missions/{mission_id}/control"

    def refused(*commands):
        return all(client.post(path, json={"command": command}).status_code == 401 for command in commands)

    assert refused("RESUME", "ABORT", "FINISH")
    answer(client, mission_id, True)
    wait(lambda m: m["waiting_departure_confirm"])
    client.post(f"/api/missions/{mission_id}/departure", json={"confirmed": True})
    wait(lambda m: m["mission_result"] == 1)
    assert refused("RESUME")
    assert control(client, mission_id, "FINISH")


# 이용객은 직원이 중단한 미션을 종료할 수 없다.
def test_customer_cannot_finish_staff_abort(client):
    mission_id = submit(client)
    assert control(client, mission_id, "ABORT")
    wait(lambda m: m["mission_result"] == 3)
    client.headers.pop("Authorization")
    assert client.post(f"/api/missions/{mission_id}/control", json={"command": "FINISH"}).status_code == 401


def test_accounts_store_no_plain_password(tmp_path):
    path = tmp_path / "admin.sqlite3"
    store = AccountStore(path)
    assert not store.check("staff", "a", "b")
    store.add("staff", "first", "secret-one")
    store.add("staff", "second", "secret-two")
    assert store.ids("staff") == ["first", "second"] and store.ids("admin") == []
    assert b"secret" not in path.read_bytes()
    # 같은 아이디라도 역할이 다르면 비밀번호가 따로다.
    store.add("admin", "first", "other")
    assert store.check("admin", "first", "other") and not store.check("admin", "first", "secret-one")
    store.add("staff", "first", "changed")
    assert store.check("staff", "first", "changed") and not store.check("staff", "first", "secret-one")
    assert store.remove("staff", "first") and store.ids("admin") == ["first"]
    assert path.stat().st_mode & 0o077 == 0


# 역할을 나누기 전에 만든 계정은 같은 비밀번호의 관리자 계정이 되고, 지우면 되살아나지 않는다.
def test_old_accounts_become_admin(tmp_path):
    path = tmp_path / "admin.sqlite3"
    salt = bytes(range(16))
    with closing(sqlite3.connect(path)) as database, database:
        database.execute("CREATE TABLE admins (login_id TEXT PRIMARY KEY, salt BLOB, password_hash BLOB, created_at TEXT)")
        database.execute("INSERT INTO admins VALUES ('old', ?, ?, '2026-12-30')", (salt, hash_password("old-pw", salt)))
    store = AccountStore(path)
    assert store.check("admin", "old", "old-pw") and store.ids("staff") == []
    assert store.remove("admin", "old")
    assert AccountStore(path).ids("admin") == []


# 그 역할의 인증코드가 맞고 새 아이디일 때만 가입되며, 기존 계정의 비밀번호는 바뀌지 않는다.
@pytest.mark.parametrize("role, other", [("staff", "admin"), ("admin", "staff")])
def test_signup_needs_code_and_new_id(client, role, other):
    def signup(login_id="new", password="pw", code=CODES[role]):
        return client.post("/api/signup", json={"role": role, "login_id": login_id, "password": password,
                                                "code": code}).status_code

    accounts = app.state.accounts
    assert [signup(code=code) for code in ("000000", "", "가", CODES[other])] == [403] * 4
    assert signup(login_id="") == signup(login_id="a b") == signup(password="") == 422
    assert accounts.ids(role) == ["tester"]
    assert signup("tester", "hacked") == 409 and accounts.check(role, "tester", "test-pw")
    assert signup() == 200 and accounts.check(role, "new", "pw") and not accounts.check(other, "new", "pw")
    # 서버를 다시 켜도 계정이 남는다.
    with TestClient(app) as again:
        body = {"role": role, "login_id": "new", "password": "pw"}
        assert again.post("/api/login", json=body).status_code == 200
        assert again.post("/api/login", json={**body, "role": other}).status_code == 401


# 인증코드를 정하지 않은 역할은 어떤 값으로도 가입할 수 없고, 기존 계정 로그인은 된다.
@pytest.mark.parametrize("value", [None, "", "  "])
@pytest.mark.parametrize("role", ["staff", "admin"])
def test_signup_is_closed_without_code(client, monkeypatch, role, value):
    name = SIGNUP_CODE_NAMES[role]
    monkeypatch.delenv(name) if value is None else monkeypatch.setenv(name, value)
    for code in ("", "  ", *CODES.values()):
        body = {"role": role, "login_id": "new", "password": "pw", "code": code}
        assert client.post("/api/signup", json=body).status_code == 503
    assert app.state.accounts.ids(role) == ["tester"]
    sign_in(client)


# 관리자가 바꾼 인증코드는 바로 쓰이고, 서버를 다시 켜도 환경변수보다 먼저 쓰인다.
@pytest.mark.parametrize("role, other", [("staff", "admin"), ("admin", "staff")])
def test_admin_changes_signup_code(client, monkeypatch, tmp_path, role, other):
    def signup(target, login_id, code, role=role):
        return target.post("/api/signup", json={"role": role, "login_id": login_id, "password": "pw",
                                                "code": code}).status_code

    admin, staff = ({"Authorization": f"Bearer {token_of(client, name)}"} for name in ("admin", "staff"))
    client.event_hooks = {}
    client.headers.pop("Authorization")
    body = {"role": role, "current": CODES[role], "code": "new-code-1"}
    for headers, status in (({}, 401), (staff, 403)):
        assert client.post("/api/signup-code", json=body, headers=headers).status_code == status
        assert client.get("/api/signup-code", headers=headers).status_code == status
    for code in ("", "12345", "with space", "a" * 51):
        assert client.post("/api/signup-code", json={**body, "code": code}, headers=admin).status_code == 422
    assert client.post("/api/signup-code", json={**body, "code": CODES[other]}, headers=admin).status_code == 409
    assert signup(client, "before", CODES[role]) == 200
    # 현재 코드가 틀리거나 없거나 다른 역할의 코드이면 바뀌지 않는다.
    for current in ("wrong-code", "", CODES[other]):
        assert client.post("/api/signup-code", json={**body, "current": current}, headers=admin).status_code == 403
    assert client.post("/api/signup-code", json={"role": role, "code": "new-code-1"}, headers=admin).status_code == 403
    assert signup(client, "still", CODES[role]) == 200

    # 환경변수가 없어 막혀 있던 가입도 화면에서 코드를 정하면 열린다.
    monkeypatch.delenv(SIGNUP_CODE_NAMES[role])
    assert client.get("/api/signup-code", headers=admin).json() == {role: False, other: True}
    assert client.post("/api/signup-code", json=body, headers=admin).json() == {"staff": True, "admin": True}
    # 한 번 정한 뒤에는 새로 정한 코드를 알아야 다시 바꿀 수 있다.
    assert client.post("/api/signup-code", json={**body, "code": "new-code-2"}, headers=admin).status_code == 403
    monkeypatch.setenv(SIGNUP_CODE_NAMES[role], CODES[role])
    with TestClient(app) as again:
        assert signup(again, "old-code", CODES[role]) == 403
        assert signup(again, "after", "new-code-1") == 200
        # 다른 역할의 코드는 그대로다.
        assert signup(again, "after", "new-code-1", other) == 403
        assert signup(again, "after", CODES[other], other) == 200
        assert again.post("/api/login", json={"role": role, "login_id": "before", "password": "pw"}).status_code == 200
    # 코드 원문은 DB 파일에 남지 않는다.
    assert b"new-code-1" not in app.state.accounts.path.read_bytes()


# 미발견일 때만 연락처를 받고, 직원만 볼 수 있으며, 기간이 지나면 번호까지 지운다.
def test_contact_after_not_found(client, tmp_path, monkeypatch):
    # 탐색이 끝나기 전의 응답을 확인하므로 가상 단계를 조금 늦춘다.
    monkeypatch.setattr(fixture, "STEP_DELAY", 0.4)
    token = client.headers.pop("Authorization")
    mission_id = submit(client, item_type="우산")
    path = f"/api/missions/{mission_id}/contact"
    assert client.post(path, json={"phone": "+821012345678"}).status_code == 409
    wait(lambda m: m["mission_result"] == 2)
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


# 현재 코드를 잊어버리면 서버 PC의 명령으로 새로 정한다.
def test_code_command(client, monkeypatch, capsys):
    def run(code, role="staff"):
        monkeypatch.setattr("sys.argv", ["accounts", "code", "--role", role])
        monkeypatch.setattr("sys.stdin", io.StringIO(code + "\n"))
        accounts.main()

    run("forgot-1")
    assert "새로 정했습니다" in capsys.readouterr().out
    assert app.state.accounts.check_code("staff", "forgot-1") and not app.state.accounts.check_code("staff", CODES["staff"])
    for code, role in (("short", "staff"), ("has space", "staff"), ("forgot-1", "admin")):
        with pytest.raises(SystemExit):
            run(code, role)


KEPT = {"found_place": "2번 출구", "found_at": "2026-01-01T00:00:00+00:00", "staff_team": "안내팀", "pickup_place": "1층 유실물관리소"}


# 직원이 등록한 물품을 어느 언어의 신고와도 비슷한 말로 비교한다.
@pytest.mark.parametrize("description, locale, item, color, same", [
    ("검정색 백팩", "zh", "背包", "黑色", True),
    ("검정색 백팩", "zh", "黑色双肩包", "", True),
    ("검정색 백팩", "ko", "가방", "", True),
    ("검정색 백팩", "es", "mochila", "rojo", False),
    ("검정색 백팩", "en", "umbrella", "black", False),
    ("백팩입니다", "en", "backpack", "black", True),
    ("갈색 반지갑", "ko", "반지", "", False),
    ("파란 드론", "ko", "드론", "", True),
])
def test_report_is_compared_with_kept_items(client, description, locale, item, color, same):
    assert client.post("/api/items", json={**KEPT, "description": description}).status_code == 200
    client.post("/api/missions", json={**BODY, "item_type": item, "color": color, "features": "", "locale": locale})
    similar = client.get("/api/reports").json()[0]["similar"]
    assert [row["description"] for row in similar] == ([description] if same else [])


# 관제가 응답하지 않아도 신고를 저장하고 직원 화면에 바로 알린다.
def test_report_without_coordinator_reaches_staff(client, monkeypatch):
    async def call(name, values):
        raise TimeoutError
    monkeypatch.setattr(app.state.bridge, "call", call)
    before = app.state.status.changes
    assert client.post("/api/missions", json=BODY).status_code == 504
    assert app.state.status.payload("staff")["changes"] == before + 1
    assert len(client.get("/api/reports").json()) == 1


# 다듬은 지도도 원본과 같은 좌표를 써야 한다. 구역 입구는 바닥, 원본의 벽은 벽 색이어야 한다.
def test_map_picture_keeps_coordinates(client):
    info = client.get("/api/map").json()
    picture = Image.open(io.BytesIO(client.get(info["image_url"]).content)).convert("L")
    scale = picture.width / info["width"]
    assert picture.height == info["height"] * scale

    def shade(x, y):
        column, row = (x - info["origin"][0]) / info["resolution"], info["height"] - (y - info["origin"][1]) / info["resolution"]
        return picture.getpixel((int(column * scale), int(row * scale)))
    for zone in client.get("/api/zones").json()["zones"]:
        assert all(shade(point["x"], point["y"]) > 215 for point in zone["search_waypoints"])
    # 원본 map.pgm에서 A와 B 사이 벽의 가운데(열 39, 행 90)이다.
    assert shade(-3.243 + 39.5 * 0.05, -2.387 + (222 - 90.5) * 0.05) < 110


# 길 막힘(BLOCKED) 뒤 mission_id가 남아 있으면 관리자는 FINISH로 대기에 돌아갈 수 있고, 이용객 권한은 넓히지 않는다.
def test_admin_can_finish_blocked_mission_with_remaining_id(client, monkeypatch):
    mission_id = "MIS-BLOCKED-1"
    base = app.state.bridge.fixture.mission()
    state = {
        **base,
        "mission_id": mission_id,
        "fc_stage": "FC-09",
        "mission_result": 3,
        "blocked_retry_count": 0,
        "has_pending_candidate": False,
        "status_message": "robot1 경로가 막혔습니다. 도크 복귀 실패.",
    }
    app.state.status.on_mission(state)
    payload = app.state.status.payload("admin")
    assert payload["mission"]["mission_id"] == mission_id
    assert payload["mission"]["outcome"] == "BLOCKED"
    assert payload["result"]["outcome"] == "BLOCKED"

    # 이용객 권한(customer_commands)은 BLOCKED에서 FINISH를 허용하지 않는다.
    saved_auth = client.headers.pop("Authorization")
    try:
        assert client.post(f"/api/missions/{mission_id}/control", json={"command": "FINISH"}).status_code == 401
    finally:
        client.headers["Authorization"] = saved_auth

    # 관제가 ROUTE_FAILED(BLOCKED)에서 CMD_FINISH를 수락하고 IDLE(빈 mission_id)을 발행하는 경로를 검증한다.
    sent = []

    async def fake_control(name, values):
        sent.append((name, values))
        app.state.status.on_mission({**base, "mission_id": "", "fc_stage": "FC-01", "mission_result": 0})
        return {"success": True, "message": "종료 요청을 접수했습니다."}

    monkeypatch.setattr(app.state.bridge, "call", fake_control)
    assert control(client, mission_id, "FINISH")
    assert sent == [("control", {"mission_id": mission_id, "command": 2, "reason": ""})]
    assert app.state.status.payload("admin")["mission"]["mission_id"] == ""
