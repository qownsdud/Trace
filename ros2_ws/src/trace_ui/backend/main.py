"""TRACE Web Gateway 독립 검증 및 Fake DDS 연결용 FastAPI 앱."""

import asyncio
import base64
import binascii
from contextlib import asynccontextmanager, suppress
from datetime import datetime, timezone
import io
import logging
import os
from pathlib import Path
import re
from typing import Annotated, Literal

from fastapi import Depends, FastAPI, Header, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from PIL import Image, ImageOps
from pydantic import AwareDatetime, BaseModel, Field, FiniteFloat, StringConstraints
import yaml

from .accounts import ROLE_NAMES, AccountStore, Sessions, account_path
from .robot_log import RobotLog
from .robots import TIMEOUT, Robots
from .route import RoutePlanner, visited_zones, zone_at
from . import map_image
from .contract import (ABORTED, BRINGUP, COMMANDS, COMPLETED, MAX_BLOCKED_RETRIES, NOT_FOUND, camera_topic,
                       load_zones, pose_stamped)
from .store import DESCRIPTION_LIMIT, ReportStore, describe, valid_phone
from .words import LANGUAGES, Words

# contract가 trace_storage 경로를 준비한 뒤에 불러온다.
from trace_storage import PatrolStore

LOGGER = logging.getLogger(__name__)
HERE = Path(__file__).resolve().parent
FRONTEND = HERE.parent / "frontend/src"
UI = FRONTEND / "pages/verification"
ID = re.compile(r"[A-Za-z0-9_-]{1,128}")
STATUS_PERIOD = 0.5  # 관리자 화면에 로봇 상태를 보내는 간격(초). 위치는 15 Hz로 와서 받을 때마다 보내지 않는다.
Text = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=128)]


# 지도 좌표는 공통 map 프레임의 미터로 받는다.
class Point(BaseModel):
    x: FiniteFloat
    y: FiniteFloat
    z: FiniteFloat = 0.0


# 웹에서만 필요한 신고 시각과 대기 구역 ID를 ROS 요청과 분리한다.
class MissionRequest(BaseModel):
    item_type: Text
    color: str = Field(default="", max_length=50)
    features: str = Field(default="", max_length=200)
    selected_zones: list[Text] = Field(default_factory=list, max_length=30)
    selected_points: list[Point] = Field(default_factory=list, max_length=100)
    user_wait_zone_id: Text
    lost_at: AwareDatetime | None = None
    locale: Literal["ko", "en", "zh", "ja", "fr", "es"] = "ko"  # 이용객이 고른 화면 언어


# 직원이 등록하는 습득물이다. 사진은 5 MB 이하 파일을 base64 글자로 받는다.
class ItemRequest(BaseModel):
    description: Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=100)]
    found_place: Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=50)]
    found_at: AwareDatetime
    staff_team: Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=50)]
    pickup_place: Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=50)]
    photo: str = Field(default="", max_length=7_000_000)


# URL의 후보 ID와 함께 관제에 전달하는 확인 응답이다.
class DecisionRequest(BaseModel):
    mission_id: Text
    accept: bool


# 출발 신호는 관제에서 허용한 미션에 전달한다.
class DepartureRequest(BaseModel):
    confirmed: bool


# 웹의 명령 문자열을 ROS 서비스의 번호로 변환한다.
class ControlRequest(BaseModel):
    command: Literal["RESUME", "ABORT", "FINISH"]
    reason: str = Field(default="", max_length=200)


# 관리자 로그인 입력이다.
class LoginRequest(BaseModel):
    role: Literal["staff", "admin"]
    login_id: str = Field(max_length=50)
    password: str = Field(max_length=128)


# 관리자 회원가입 입력이다. 비밀번호 확인은 화면에서 비교한다.
class SignupRequest(BaseModel):
    role: Literal["staff", "admin"]
    login_id: str = Field(min_length=1, max_length=50, pattern=r"^\S+$")
    password: str = Field(min_length=1, max_length=128)
    code: str = Field(max_length=50)


# 새 회원가입 인증코드다. 6자는 쉽게 맞히지 못하게 정한 최소 길이다.
class SignupCodeRequest(BaseModel):
    role: Literal["staff", "admin"]
    current: str = Field(default="", max_length=50)   # 지금 쓰는 코드. 정한 코드가 없을 때만 비울 수 있다.
    code: str = Field(min_length=6, max_length=50, pattern=r"^\S+$")


# 찾지 못한 이용객이 남기는 국제번호 형식의 연락처다.
class ContactRequest(BaseModel):
    phone: str = Field(max_length=16)


# 최신 미션과 로봇별 건강 상태가 재접속에서 바로 보이도록 보관한다.
class Snapshots:
    def __init__(self, folder, mode, robots, log, words):
        self.words = words
        self.folder = folder
        self.robots = robots
        self.log = log   # 관리자 화면의 로봇별 작업 기록
        self.mode = mode
        self.mission = None
        self.route = None   # 마지막으로 관제에 보낸 탐색 순서
        self.health = {}
        self.subscribers = set()
        self.changes = 0   # 신고나 연락처를 저장한 횟수. 관제가 없어도 직원 화면이 목록을 다시 읽게 한다.
        self.current = ""   # 마지막으로 진행한 미션 ID
        self.results = {}   # 끝난 미션의 결과. 관제가 대기로 돌아가며 값을 비워도 화면에 보여 준다.
        self.stopped = {}   # 이 Gateway로 중단한 미션 ID와 명령한 쪽("admin", "customer")

    # 사진 바이트는 파일 한 개로 저장하고 브라우저에는 URL만 전달한다.
    def on_mission(self, value):
        mission = dict(value)
        candidate = mission.pop("pending_candidate", None)
        mission["pending_candidate"] = None
        if mission["has_pending_candidate"] and candidate:
            candidate = dict(candidate)
            photo = candidate.pop("snapshot_jpeg", {}).get("data")
            mission_id = candidate["mission_id"]
            candidate_id = candidate["candidate_id"]
            if (mission_id == mission["mission_id"] and ID.fullmatch(mission_id)
                    and ID.fullmatch(candidate_id)):
                directory = self.folder / mission_id
                path = directory / f"{candidate_id}.jpg"
                if photo and not path.exists():
                    try:
                        directory.mkdir(parents=True, exist_ok=True)
                        temporary = path.with_suffix(".tmp")
                        temporary.write_bytes(bytes(photo))
                        temporary.replace(path)
                    except OSError:
                        LOGGER.exception("후보 사진 저장 실패")
                candidate["image_uri"] = f"/snapshots/{mission_id}/{candidate_id}.jpg" if path.is_file() else None
                # 비전의 영문 이름을 여섯 언어로 바꿔 두고, 화면이 이용객의 언어를 골라 쓴다.
                candidate["names"] = {language: self.words.name(candidate["label"], language) for language in LANGUAGES}
                mission["pending_candidate"] = candidate
        self.mission = mission
        self.keep_result(mission)
        self.record()
        self.notify()

    # 미션 결과를 미션 ID별로 남긴다. 최근 20건이면 화면이 답을 마칠 때까지 충분하다.
    def keep_result(self, mission):
        self.current = mission["mission_id"] or self.current
        if mission["mission_result"] and self.current:
            self.results[self.current] = {name: mission[name] for name in
                                          ("mission_result", "blocked_retry_count", "status_message")}
            for old in list(self.results)[:-20]:
                del self.results[old]
                self.stopped.pop(old, None)
        elif mission["mission_id"]:
            self.results.pop(mission["mission_id"], None)

    # 결과 번호를 화면이 구분할 이름으로 바꾼다.
    # [임시] 길 막힘과 직원 중단은 같은 번호(ABORTED)다. 관제와 구분 방법을 정할 때까지
    # 이 Gateway로 중단 명령을 보낸 미션인지로 나눈다. 다시 찾기 횟수도 관제가 보낸 값만 쓴다.
    def result(self, mission_id):
        kept = self.results.get(mission_id)
        if kept is None:
            return None
        outcome = {COMPLETED: "COMPLETED", NOT_FOUND: "NOT_FOUND",
                   ABORTED: "STOPPED" if mission_id in self.stopped else "BLOCKED"}.get(kept["mission_result"], "")
        blocked = outcome == "BLOCKED"
        active = bool(self.mission) and self.mission["mission_id"] == mission_id
        can_retry = blocked and kept["blocked_retry_count"] < MAX_BLOCKED_RETRIES
        return {**kept, "mission_id": mission_id, "outcome": outcome, "can_retry": can_retry,
                # 끝내 찾지 못했거나 더는 다시 찾을 수 없으면 연락처를 받는다. 길 막힘은 미션이 끝난 뒤에도 받는다.
                "can_leave_contact": (active and outcome == "NOT_FOUND") or (blocked and not can_retry)}

    # 전체 상태와 로봇 상태를 한 값으로 덮어쓰지 않는다.
    def on_health(self, value):
        self.health[value["robot_id"] or "system"] = value
        self.record()
        self.notify()

    # 바뀐 로봇 상태를 작업 기록에 남긴다.
    def record(self):
        self.log.update(self.mission, self.robots.payload(), self.health)

    # 저장한 신고나 연락처가 있음을 직원 화면에 바로 알린다.
    def changed(self):
        self.changes += 1
        self.notify()

    # 느린 브라우저에는 누적 프레임 대신 최신 상태를 제공한다.
    def notify(self):
        for signal in self.subscribers:
            signal.set()

    # 두 브리지 모드가 공통으로 쓰는 WebSocket 응답이다.
    # 로그인하지 않은 화면에는 로봇 위치·역할, 장애 정보, 탐색 순서를 보내지 않는다.
    # 로봇 위치·역할, 장애, 탐색 순서는 관리자에게만 보낸다. 직원에게는 목록을 다시 읽을 때를 함께 알린다.
    def payload(self, role=""):
        result = self.result(self.current)
        mission = self.mission
        if mission:
            running = result and mission["mission_id"] == self.current
            mission = {**mission, "outcome": result["outcome"] if running else ""}
        if role != "admin":
            mission = mission and {name: value for name, value in mission.items()
                                   if not name.startswith(("robot1_", "robot2_"))}
            return {"type": "status", "role": role, "transport": self.mode, "mission": mission,
                    "result": result, "health": {}, "robots": {}, "route": None, "changes": self.changes if role else 0}
        # 순서는 그 미션이 진행 중일 때만 보낸다.
        current = self.route and self.mission and self.route["mission_id"] == self.mission["mission_id"]
        return {"type": "status", "role": role, "transport": self.mode, "mission": mission,
                "result": result, "health": self.health, "robots": self.robots.payload(), "changes": self.changes,
                "route": self.route if current else None, "log_count": self.log.count}


# 관리자 화면이 닫혀 있어도 신호 끊김과 주행 변화를 기록한다.
async def keep_log(status):
    while True:
        status.record()
        await asyncio.sleep(STATUS_PERIOD)


# 설정으로 Mock 또는 ROS DDS 브리지를 고르고 앱이 종료될 때 정리한다.
@asynccontextmanager
async def lifespan(app):
    mode = os.environ.get("ROS_MODE", "mock")
    data_dir = Path(os.environ.get("TRACE_UI_DATA", str(HERE.parents[3] / "runtime/logs/trace-ui-verification")))
    data_dir.mkdir(parents=True, exist_ok=True)
    app.state.reports = ReportStore(data_dir / "trace_ui.sqlite3")
    app.state.words = Words(app.state.reports.connect)
    app.state.accounts = AccountStore(account_path())
    app.state.sessions = Sessions()
    # 관측·미해결 DB는 관제가 쓰고 Gateway는 읽기만 한다.
    patrol_path = Path(os.environ.get("TRACE_PATROL_DB", str(data_dir / "patrol.sqlite3")))
    app.state.patrol = PatrolStore(patrol_path, read_only=True)
    app.state.zones = load_zones()
    app.state.robots = Robots(app.state.zones["zones"])
    app.state.status = Snapshots(data_dir / "snapshots", mode, app.state.robots,
                                 RobotLog(app.state.zones["zones"]), app.state.words)
    app.state.status.route = app.state.reports.last_route()

    # 브라우저에는 PGM 대신 PNG와 좌표 변환용 값을 제공한다.
    maps = BRINGUP / "maps"
    metadata = yaml.safe_load((maps / "map.yaml").read_text(encoding="utf-8"))
    with Image.open(maps / metadata["image"]) as image:
        app.state.planner = RoutePlanner(app.state.zones["zones"], image, metadata)
    # 화면에는 벽을 반듯하게 편 그림을 준다. 거리 계산은 원본 지도로 한다.
    layout = yaml.safe_load((HERE.parent / "config/map_layout.yaml").read_text(encoding="utf-8"))
    app.state.image, view = map_image.render(layout, metadata["resolution"], app.state.zones["zones"])
    app.state.map = {**view, "frame_id": app.state.zones["map_frame"], "image_url": "/map.png"}

    if mode == "mock":
        from .fixture import MockBridge, record_patrol
        # Mock에서는 가상 관제가 쓰기 연결을 따로 가진다.
        first_run = not patrol_path.exists()
        writer = PatrolStore(patrol_path)
        # 찾아간 물품이 재시작 때 되살아나지 않도록 가상 순찰은 새 DB에만 기록한다.
        record_patrol(writer if first_run else None, data_dir / "snapshots")
        bridge = MockBridge(app.state.status.on_mission, app.state.status.on_health,
                            os.environ.get("TRACE_FAKE_FAULT") == "1", writer,
                            int(os.environ.get("TRACE_FAKE_BLOCKED") or 0),
                            os.environ.get("TRACE_FAKE_GUARD") == "1",
                            app.state.robots.put, app.state.planner)
    elif mode == "real":
        from .ros_bridge import ROSBridge
        bridge = ROSBridge(app.state.status.on_mission, app.state.status.on_health, app.state.robots.put)
    else:
        raise ValueError("ROS_MODE must be mock or real")
    app.state.bridge = bridge
    await bridge.start()
    log = asyncio.create_task(keep_log(app.state.status))
    try:
        yield
    finally:
        log.cancel()
        with suppress(asyncio.CancelledError):
            await log
        await bridge.close()


app = FastAPI(title="TRACE Gateway 검증", lifespan=lifespan)
app.mount("/assets", StaticFiles(directory=UI), name="assets")
app.mount("/static", StaticFiles(directory=FRONTEND), name="static")


# 기존 설계의 ROS 이름을 공통 브리지에 위임한다.
async def service(name, values):
    try:
        return await app.state.bridge.call(name, values)
    except TimeoutError as error:
        raise HTTPException(504, "관제 서비스 응답 시간이 초과됐습니다.") from error


# Authorization 헤더의 임시 표로 로그인한 역할을 확인한다.
def current_role(authorization: Annotated[str, Header()] = ""):
    return app.state.sessions.role(authorization.removeprefix("Bearer "))


Role = Annotated[str, Depends(current_role)]


# 로그인하지 않았으면 401, 다른 역할로 로그인했으면 403으로 막는다.
def require(role, *allowed):
    if role in allowed:
        return
    names = "·".join(ROLE_NAMES[name] for name in allowed)
    raise HTTPException(403 if role else 401, f"{names} 로그인이 필요합니다.")


def staff_only(role: Role):
    require(role, "staff")


def admin_only(role: Role):
    require(role, "admin")


# 맞는 계정이면 이 화면에서만 쓸 임시 표를 준다.
@app.post("/api/login")
def login(request: LoginRequest):
    accounts = app.state.accounts
    if accounts.check(request.role, request.login_id, request.password):
        return {"token": app.state.sessions.open(request.role)}
    if not accounts.ids(request.role):
        raise HTTPException(401, f"등록된 {ROLE_NAMES[request.role]} 계정이 없습니다. 회원가입을 먼저 해 주세요.")
    raise HTTPException(401, "아이디 또는 비밀번호가 맞지 않습니다.")


# 역할별 인증코드가 맞을 때만 그 역할의 새 계정을 만든다.
@app.post("/api/signup")
def signup(request: SignupRequest):
    if not app.state.accounts.signup_open(request.role):
        raise HTTPException(503, "서버에 인증코드가 설정되지 않아 회원가입을 할 수 없습니다. 서버 담당자에게 문의해 주세요.")
    if not app.state.accounts.check_code(request.role, request.code):
        raise HTTPException(403, "인증코드가 맞지 않습니다.")
    if not app.state.accounts.create(request.role, request.login_id, request.password):
        raise HTTPException(409, "이미 사용 중인 아이디입니다.")
    return {"login_id": request.login_id}


# 역할별로 회원가입을 받을 수 있는지만 알려 준다. 코드 값은 해시로 저장해 보여 줄 수 없다.
@app.get("/api/signup-code", dependencies=[Depends(admin_only)])
def signup_code_state():
    return {role: app.state.accounts.signup_open(role) for role in ROLE_NAMES}


# 관리자가 지금 코드를 맞게 넣어야 인증코드를 바꾼다. 이미 만든 계정에는 영향이 없다.
# 정한 코드가 없으면 비교할 값이 없으므로 처음 한 번은 그냥 정한다.
@app.post("/api/signup-code", dependencies=[Depends(admin_only)])
def change_signup_code(request: SignupCodeRequest):
    accounts = app.state.accounts
    if accounts.signup_open(request.role) and not accounts.check_code(request.role, request.current):
        raise HTTPException(403, "현재 인증코드가 맞지 않아 바꿀 수 없습니다.")
    # 두 코드가 같으면 직원 코드를 아는 사람이 관리자로 가입할 수 있다.
    if any(accounts.check_code(role, request.code) for role in ROLE_NAMES if role != request.role):
        raise HTTPException(409, "직원과 관리자의 인증코드는 서로 달라야 합니다.")
    accounts.set_code(request.role, request.code)
    return signup_code_state()


# 로봇별 최근 작업 기록이다. 상태와 같은 스레드에서 읽도록 async로 둔다.
@app.get("/api/robot-logs", dependencies=[Depends(admin_only)])
async def robot_logs():
    return {robot: list(rows) for robot, rows in app.state.status.log.rows.items()}


# 이용객, 공항 직원, 로봇 관리자 화면을 주소로 나눈다.
@app.get("/", include_in_schema=False)
def user_view():
    return FileResponse(FRONTEND / "pages/UserView.html")


@app.get("/staff", include_in_schema=False)
def staff_view():
    return FileResponse(FRONTEND / "pages/StaffView.html")


@app.get("/admin", include_in_schema=False)
def admin_view():
    return FileResponse(FRONTEND / "pages/AdminView.html")


# 기존 Gateway 검증 화면은 비교할 수 있게 남겨 둔다.
@app.get("/verify", include_in_schema=False)
def verification():
    return FileResponse(UI / "index.html")


# 구역, 지도, 신고 조회는 ROS 명령을 발생시키지 않는다.
@app.get("/api/zones")
def zones():
    return app.state.zones


@app.get("/api/map")
def map_metadata():
    return app.state.map


@app.get("/map.png", include_in_schema=False)
def map_picture():
    return Response(app.state.image, media_type="image/png")


@app.get("/api/reports", dependencies=[Depends(staff_only)])
def reports():
    # 외국어 신고는 직원이 읽을 수 있게 한국어로 바꾼 물품명을, 신고마다 직원이 보관한 비슷한 물품을 함께 준다.
    kept = app.state.reports.items()
    return [{**row, "query_ko": None if row["locale"] == "ko"
             else app.state.words.to_korean(row["query_text"], row["locale"]),
             "similar": [{name: item[name] for name in ("item_id", "description", "pickup_place")}
                         for item in kept if app.state.words.similar(row["query_text"], row["locale"], item["description"])]}
            for row in app.state.reports.reports()]


# 순찰 관측과 미해결 요청은 조회만 제공한다. 등록과 변경은 관제가 한다.
@app.get("/api/observations", dependencies=[Depends(admin_only)])
def observations(words: str = Query(default="", max_length=100), zone_id: str | None = None):
    # 물품명은 영어로 저장돼 있어 한국어 이름을 더하고, 비슷한 말로도 찾는다.
    rows = [{**row, "name": app.state.words.name(row["label"])}
            for row in app.state.patrol.find_observations(zone_id=zone_id, limit=500)]
    return [row for row in rows if app.state.words.match(words, f"{row['label']} {row['name']}")][:50]


# 로봇 카메라의 가장 최근 화면 한 장을 준다. 공항 이용객이 찍힐 수 있어 관리자에게만 보내고 저장하지 않는다.
# 요청이 있는 동안만 토픽을 구독하므로 처음 몇 번은 204(아직 없음)가 나올 수 있다.
@app.get("/api/robots/{robot_id}/camera", dependencies=[Depends(admin_only)])
async def camera(robot_id: Literal["robot1", "robot2"]):
    frame = app.state.bridge.camera(robot_id)
    headers = {"Cache-Control": "no-store", "X-Camera-Topic": camera_topic().format(ns=robot_id)}
    # 끊긴 화면을 지금 화면으로 착각하지 않게 오래된 사진은 보내지 않는다.
    if frame is None or frame["age"] > TIMEOUT:
        return Response(status_code=204, headers=headers)
    return Response(frame["data"], media_type=frame["media_type"], headers=headers)


@app.get("/api/unresolved", dependencies=[Depends(staff_only)])
def unresolved():
    contacts = app.state.reports.contacts()
    # 관제는 영문 클래스명으로 저장하므로 직원이 읽을 한국어 이름을 더한다.
    return [{**item, "name": app.state.words.name(f"{item['color']} {item['item_type']}".strip()),
             "phone": contacts.get(item["mission_id"])} for item in app.state.patrol.find_unresolved()]


# 직원이 등록한 습득물과 로봇이 발견한 물품을 같은 형식으로 모아 최근 순으로 보여 준다.
@app.get("/api/items", dependencies=[Depends(staff_only)])
def items(source: Literal["STAFF", "ROBOT"] | None = None, words: str = Query(default="", max_length=100)):
    names = {zone["zone_id"]: zone["name"] for zone in app.state.zones["zones"]}
    rows = app.state.reports.items() + [
        {"item_id": row["observation_id"], "source": "ROBOT", "description": app.state.words.name(row["label"]), "label": row["label"],
         "found_place": names.get(row["zone_id"], row["zone_id"]), "found_at": row["last_seen_at"],
         "staff_team": None, "pickup_place": None, "photo_uri": row["image_uri"],
         "x": row["x"], "y": row["y"], "seen_count": row["seen_count"], "robot_id": row["robot_id"]}
        for row in app.state.patrol.find_observations(limit=500)]
    rows = [row for row in rows if source in (None, row["source"])
            and app.state.words.match(words, f"{row['description']} {row.get('label', '')} {row['found_place']}")]
    return sorted(rows, key=lambda row: datetime.fromisoformat(row["found_at"]), reverse=True)[:100]


# 직원이 습득물을 등록한다. 로봇이 발견한 물품은 관제가 저장하므로 여기서 받지 않는다.
@app.post("/api/items", dependencies=[Depends(staff_only)])
def add_item(request: ItemRequest):
    if request.found_at > datetime.now(timezone.utc):
        raise HTTPException(422, "발견 시각은 현재보다 앞서야 합니다.")
    photo = b""
    if request.photo:
        try:
            with Image.open(io.BytesIO(base64.b64decode(request.photo, validate=True)), formats=("JPEG", "PNG")) as image:
                # 다시 저장해 촬영 위치 같은 부가 정보를 없애고 크기를 줄인다.
                upright = ImageOps.exif_transpose(image).convert("RGB")
                upright.thumbnail((1280, 1280))
                output = io.BytesIO()
                upright.save(output, "JPEG", quality=85)
                photo = output.getvalue()
        except (binascii.Error, OSError, ValueError, Image.DecompressionBombError) as error:
            raise HTTPException(422, "사진은 5 MB 이하의 JPEG 또는 PNG 파일로 올려 주세요.") from error
    return app.state.reports.add_item(request.model_dump(exclude={"photo"}), photo, app.state.status.folder / "items")


# 신고 화면이 입력 칸에 제안할 물품과 색상 이름이다.
@app.get("/api/words")
def word_options(locale: Literal["ko", "en", "zh", "ja", "fr", "es"] = "ko"):
    return app.state.words.options(locale)


# 이용객이 쓴 물품과 색상을 비전이 쓰는 영문 클래스명과 영문 색상으로 바꾼다. 한국어 신고도 같다.
# 특징은 문장이라 바꾸지 않는다. 바꾸지 못한 말은 원문을 보내고 translated를 False로 알린다.
def translate(request):
    words, locale = app.state.words, request.locale
    item = words.to_class(request.item_type, locale)
    # 물품 칸에 "검은 가방"처럼 색상까지 쓸 수 있어 두 칸에서 모두 찾는다.
    typed = words.to_colors(request.color, locale)
    colors = list(dict.fromkeys(words.to_colors(request.item_type, locale) + typed)) if item else typed
    rest = [request.color] if request.color and not typed else []
    return {"item_type": item or request.item_type, "color": " ".join(colors + rest)}, item is not None


# 신고와 대기 위치를 검증하고 ROS에 필요한 필드만 관제에 보낸다.
@app.post("/api/missions")
async def submit(request: MissionRequest):
    zone_names = {zone["zone_id"]: zone["name"] for zone in app.state.zones["zones"]}
    wait = {zone["zone_id"]: zone["pose"] for zone in app.state.zones["user_wait_zones"]}
    if (request.user_wait_zone_id not in wait or set(request.selected_zones) - zone_names.keys()
            or not (request.selected_zones or request.selected_points)):
        raise HTTPException(422, "등록된 구역·경로와 대기 지점을 선택해 주세요.")
    if request.lost_at and request.lost_at > datetime.now(timezone.utc):
        raise HTTPException(422, "분실 시각은 현재보다 앞서야 합니다.")
    # 저장할 때 설명이 잘리면 다시 조회한 값이 입력과 달라지므로 먼저 알린다.
    if len(describe(request.item_type, request.color, request.features)) > DESCRIPTION_LIMIT:
        raise HTTPException(422, f"종류, 색상, 특징을 합쳐 {DESCRIPTION_LIMIT}자 이내로 적어 주세요.")
    # 누른 좌표를 구역으로 바꾼다. 고객 화면은 방문한 순서대로 selected_zones를 보낸다.
    zones = app.state.zones["zones"]
    points = [(point.x, point.y) for point in request.selected_points]
    if any(zone_at(zones, *point) is None for point in points):
        raise HTTPException(422, "탐색 구역 밖의 지점이 있습니다. 색칠된 구역 안을 눌러 주세요.")
    visited = visited_zones(zones, request.selected_zones, points)
    route = app.state.planner.plan(visited)
    places = [zone_names[name] for name in visited]
    report = app.state.reports.save(request.item_type, request.color, request.features,
                                    ", ".join(places), request.lost_at, request.locale)
    values = request.model_dump(exclude={"user_wait_zone_id", "lost_at", "locale"})
    # 신고 DB에는 이용객이 쓴 말을 남기고, 관제와 비전에는 영문 클래스명과 영문 색상을 보낸다.
    spoken, translated = translate(request)
    values |= spoken
    # 배열 순서가 곧 탐색 순서다. 관제는 이 순서로 ExecuteRoute의 waypoints와 zone_ids를 만든다.
    values["selected_zones"] = route["sequence"]
    # 관제가 missions에 신고를 연결할 수 있게 저장한 신고 ID를 보낸다.
    values["report_id"] = report["report_id"]
    # 관제가 응답하지 않아도 직원 화면에 신고가 바로 나오게 한다.
    app.state.status.changed()
    values["user_wait_pose"] = pose_stamped(wait[request.user_wait_zone_id])
    try:
        result = await service("submit", values)
    except HTTPException as error:
        return JSONResponse(status_code=error.status_code, content={**report, "detail": error.detail})
    if result["accepted"]:
        app.state.reports.link(report["report_id"], result["mission_id"])
        route["mission_id"] = result["mission_id"]
        app.state.reports.save_route(route)
        app.state.status.route = route
        app.state.bridge.send_order(route["order"])
        app.state.status.changed()
    return {**report, **result, "translated": translated}


# URL과 폼에서 받은 식별자를 관제의 검증 로직에 전달한다.
@app.post("/api/candidates/{candidate_id}/decision")
async def decision(candidate_id: Text, request: DecisionRequest):
    return await service("decision", {"candidate_id": candidate_id, **request.model_dump()})


@app.post("/api/missions/{mission_id}/departure")
async def departure(mission_id: Text, request: DepartureRequest):
    return await service("departure", {"mission_id": mission_id, "confirmed": request.confirmed})


# 끝내 찾지 못했거나 길 막힘 횟수를 넘은 미션에만 연락처를 남길 수 있다.
# 길 막힘은 관제가 자동으로 대기로 돌아가므로 이미 끝난 미션도 받는다. 번호는 직원 조회로만 볼 수 있다.
@app.post("/api/missions/{mission_id}/contact")
def contact(mission_id: Text, request: ContactRequest):
    result = app.state.status.result(mission_id)
    if not result or not result["can_leave_contact"]:
        raise HTTPException(409, "지금은 연락처를 남길 수 없습니다. 직원에게 문의해 주세요.")
    if not valid_phone(request.phone):
        raise HTTPException(422, "전화번호를 확인해 주세요.")
    if not app.state.reports.save_contact(mission_id, request.phone):
        raise HTTPException(409, "연결된 신고를 찾지 못했습니다. 직원에게 문의해 주세요.")
    app.state.status.changed()
    return {"saved": True, "message": ""}


# 로그인하지 않은 이용객은 화면에서 질문을 받은 때에 그 답에 해당하는 명령만 보낼 수 있다.
# 이용객이 답하지 않고 떠나면 공항 직원이 같은 답을 대신 보낼 수 있다.
# 재개와 진행 중인 미션의 중단은 로봇 관리자만 할 수 있다.
def customer_commands(mission_id):
    status = app.state.status
    if not status.mission or status.mission["mission_id"] != mission_id:
        return ()
    # 도착했는데 물건이 없어 스스로 중단했으면 이어서 종료까지 할 수 있다.
    if status.stopped.get(mission_id) == "customer":
        return ("FINISH",)
    result = status.result(mission_id)
    return {"COMPLETED": ("FINISH", "ABORT"), "NOT_FOUND": ("FINISH",)}.get(result and result["outcome"], ())


@app.post("/api/missions/{mission_id}/control")
async def control(mission_id: Text, request: ControlRequest, role: Role):
    if request.command not in customer_commands(mission_id):
        require(role, "admin")
    stopped = app.state.status.stopped
    first = request.command == "ABORT" and mission_id not in stopped
    # 응답보다 상태가 먼저 올 수 있으므로 보내기 전에 기록하고, 거절되면 지운다.
    if first:
        stopped[mission_id] = "admin" if role == "admin" else "customer"
    result = await service("control", {"mission_id": mission_id, "command": COMMANDS[request.command],
                                       "reason": request.reason})
    if first and not result["success"]:
        stopped.pop(mission_id, None)
    return result


# 사용자 입력을 식별자로 제한하고 이미 저장된 JPEG만 전달한다.
@app.get("/snapshots/{mission_id}/{filename}")
def snapshot(mission_id: str, filename: str, role: Role):
    # 습득물 사진은 직원만, 순찰 사진은 직원과 관리자가 본다. 후보 사진은 이용객이 확인해야 하므로 미션 ID를 아는 화면에 보여 준다.
    if mission_id == "items":
        require(role, "staff")
    elif mission_id == "patrol":
        require(role, "staff", "admin")
    if not (ID.fullmatch(mission_id) and filename.endswith(".jpg") and ID.fullmatch(filename[:-4])):
        raise HTTPException(404)
    path = app.state.status.folder / mission_id / filename
    if not path.is_file():
        raise HTTPException(404)
    return FileResponse(path, media_type="image/jpeg")


# 연결 직후 최신 상태를 전송하고, 이후에는 상태 갱신을 기다린다.
@app.websocket("/ws/status")
async def status(websocket: WebSocket):
    # 브라우저 WebSocket에는 헤더를 넣을 수 없어 직원·관리자 화면은 연결 뒤 첫 메시지로 임시 표를 보낸다.
    await websocket.accept()
    token = ""
    cache = app.state.status
    signal = asyncio.Event()
    signal.set()
    cache.subscribers.add(signal)
    receive = asyncio.create_task(websocket.receive())
    update = asyncio.create_task(signal.wait())
    try:
        while True:
            # 관리자에게는 새 미션 상태가 없어도 로봇 상태를 일정한 간격으로 보낸다.
            period = STATUS_PERIOD if app.state.sessions.role(token) == "admin" else None
            done, _ = await asyncio.wait({receive, update}, timeout=period, return_when=asyncio.FIRST_COMPLETED)
            if not done:
                await websocket.send_json(cache.payload(app.state.sessions.role(token)))
                continue
            if receive in done:
                message = receive.result()
                if message["type"] == "websocket.disconnect":
                    break
                token = message.get("text") or ""
                if not app.state.sessions.role(token):
                    await websocket.send_json({"type": "login_required"})
                receive = asyncio.create_task(websocket.receive())
                signal.set()
            if update not in done:
                await update
            signal.clear()
            await websocket.send_json(cache.payload(app.state.sessions.role(token)))
            update = asyncio.create_task(signal.wait())
    except (WebSocketDisconnect, OSError):
        pass
    finally:
        cache.subscribers.discard(signal)
        for task in (receive, update):
            task.cancel()
            with suppress(asyncio.CancelledError, WebSocketDisconnect):
                await task
