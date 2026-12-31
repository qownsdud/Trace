"""webUI 스키마를 사용하는 검증 전용 SQLite 저장소."""

from contextlib import closing
from datetime import datetime, timedelta, timezone
import json
import re
from pathlib import Path
import sqlite3
from uuid import uuid4

# schema.sql의 reports.query_text 길이 제한과 같다.
DESCRIPTION_LIMIT = 50
# 연락처를 보관하는 기간이다. 팀에서 정하기 전의 임시값이며 화면 안내 문구와 같아야 한다.
CONTACT_DAYS = 30


# 국제번호 형식인지 확인한다. 실제로 쓰는 번호인지는 확인하지 않는다.
def valid_phone(number):
    if not re.fullmatch(r"\+[1-9][0-9]{7,14}", number) or re.search(r"0{7,}$", number):
        return False
    if number.startswith("+8210"):
        return len(number) == 13
    return not number.startswith("+1") or len(number) == 12


# 색상, 종류, 특징을 신고 DB에 저장할 한 문장으로 합친다.
def describe(item_type, color, features):
    return " ".join(part.strip() for part in (color, item_type, features) if part.strip())


# 신고를 보존하고 Coordinator가 발급한 ID와 연결한다.
class ReportStore:
    def __init__(self, path):
        self.path = path
        # 전화번호는 신고 DB와 다른 파일에 두고, 신고 DB에는 참조값과 만료 시각만 남긴다.
        self.contact_path = path.with_name("contacts.sqlite3")
        with closing(self.connect_contacts()) as contacts, contacts:
            contacts.execute("CREATE TABLE IF NOT EXISTS phones (contact_ref TEXT PRIMARY KEY, phone TEXT NOT NULL)")
        self.contact_path.chmod(0o600)
        source = Path(__file__).resolve().parent
        with closing(self.connect()) as database:
            if database.execute("SELECT 1 FROM sqlite_master WHERE name = 'reports'").fetchone() is None:
                database.executescript((source / "schema.sql").read_text(encoding="utf-8"))
                database.executescript((source / "seed.sql").read_text(encoding="utf-8"))
            with database:
                # 검증용 연결 표다. 관제의 missions.state는 이 경로에서 쓰지 않는다.
                database.execute("""
                    CREATE TABLE IF NOT EXISTS gateway_mission_links (
                        mission_id TEXT PRIMARY KEY,
                        report_id TEXT NOT NULL REFERENCES reports(report_id)
                    )
                """)
                # 관제 상태에는 탐색 순서가 없으므로 Gateway를 다시 켜도 보이게 따로 남긴다.
                database.execute("""
                    CREATE TABLE IF NOT EXISTS gateway_routes (
                        id INTEGER PRIMARY KEY,
                        mission_id TEXT NOT NULL UNIQUE,
                        route TEXT NOT NULL
                    )
                """)

    # SQLite 외래 키 검사는 연결마다 켠다.
    def connect(self):
        database = sqlite3.connect(self.path)
        database.execute("PRAGMA foreign_keys = ON")
        database.row_factory = sqlite3.Row
        return database

    # 지운 번호가 파일에 남지 않도록 빈자리를 덮어쓰게 한다.
    def connect_contacts(self):
        contacts = sqlite3.connect(self.contact_path)
        contacts.execute("PRAGMA secure_delete = ON")
        return contacts

    # 미션에 연결된 신고에 연락처를 남긴다. 다시 보내면 새 번호로 바꾼다. 연결된 신고가 없으면 False이다.
    def save_contact(self, mission_id, phone):
        expires = datetime.now(timezone.utc) + timedelta(days=CONTACT_DAYS)
        with closing(self.connect()) as database, database:
            row = database.execute("SELECT report_id FROM gateway_mission_links WHERE mission_id = ?",
                                   (mission_id,)).fetchone()
            if row is None:
                return False
            reference = uuid4().hex
            with closing(self.connect_contacts()) as contacts, contacts:
                contacts.execute("INSERT INTO phones VALUES (?, ?)", (reference, phone))
            database.execute("INSERT OR REPLACE INTO report_contacts VALUES (?, ?, ?)",
                             (row["report_id"], reference, expires.isoformat()))
        self.contacts()
        return True

    # 만료된 연락처를 지우고 미션 ID별 전화번호를 돌려준다.
    def contacts(self):
        with closing(self.connect()) as database, database:
            database.execute("DELETE FROM report_contacts WHERE julianday(expires_at) <= julianday('now')")
            rows = database.execute("""
                SELECT g.mission_id, c.contact_ref FROM report_contacts AS c
                JOIN gateway_mission_links AS g USING (report_id)
            """).fetchall()
        with closing(self.connect_contacts()) as contacts, contacts:
            phones = dict(contacts.execute("SELECT contact_ref, phone FROM phones"))
            # 신고 DB가 더는 가리키지 않는 번호(만료, 수정 전 번호)를 지운다.
            unused = phones.keys() - {row["contact_ref"] for row in rows}
            contacts.executemany("DELETE FROM phones WHERE contact_ref = ?", [(name,) for name in unused])
        return {row["mission_id"]: phones.get(row["contact_ref"]) for row in rows}

    # 서비스 요청 전 신고를 남겨 미션이 거절되거나 응답이 끊겨도 조회할 수 있게 한다.
    def save(self, item_type, color, features, lost_place, lost_at):
        report_id = uuid4().hex
        receipt = f"TR-{report_id.upper()}"
        now = datetime.now(timezone.utc)
        event_time = (lost_at or now).astimezone(timezone.utc)
        description = describe(item_type, color, features)
        with closing(self.connect()) as database, database:
            database.execute(
                "INSERT INTO reports VALUES (?, ?, ?, 'ko', ?, ?, ?)",
                (report_id, receipt, description, lost_place, event_time.isoformat(), now.isoformat()),
            )
        return {"report_id": report_id, "receipt_no": receipt}

    # 관제가 수락한 요청에만 해당 미션 ID를 연결한다.
    def link(self, report_id, mission_id):
        with closing(self.connect()) as database, database:
            database.execute(
                "INSERT INTO gateway_mission_links (report_id, mission_id) VALUES (?, ?)",
                (report_id, mission_id),
            )

    # 관제에 보낸 탐색 순서를 미션 ID와 함께 저장한다.
    def save_route(self, route):
        with closing(self.connect()) as database, database:
            database.execute("INSERT INTO gateway_routes (mission_id, route) VALUES (?, ?)",
                             (route["mission_id"], json.dumps(route)))

    # 가장 최근에 보낸 탐색 순서를 돌려준다.
    def last_route(self):
        with closing(self.connect()) as database:
            row = database.execute("SELECT route FROM gateway_routes ORDER BY id DESC LIMIT 1").fetchone()
        return json.loads(row["route"]) if row else None

    # 직원이 등록한 습득물을 저장한다. 사진 파일을 먼저 써서 DB가 없는 사진을 가리키지 않게 한다.
    def add_item(self, item, photo, folder):
        item_id = uuid4().hex
        uri = None
        if photo:
            folder.mkdir(parents=True, exist_ok=True)
            (folder / f"{item_id}.jpg").write_bytes(photo)
            uri = f"/snapshots/items/{item_id}.jpg"
        found_at = item["found_at"].astimezone(timezone.utc).isoformat()
        row = {"item_id": item_id, "source": "STAFF", **item, "found_at": found_at, "photo_uri": uri}
        with closing(self.connect()) as database, database:
            database.execute(
                """INSERT INTO found_items
                   (item_id, source, description, found_place, found_at, staff_team, pickup_place, photo_uri)
                   VALUES (:item_id, :source, :description, :found_place, :found_at, :staff_team, :pickup_place,
                           :photo_uri)""", row)
        return row

    # 습득물 표를 최근 순으로 읽는다.
    def items(self):
        with closing(self.connect()) as database:
            return [dict(row) for row in database.execute("""
                SELECT item_id, source, description, found_place, found_at, staff_team, pickup_place, photo_uri
                FROM found_items ORDER BY julianday(found_at) DESC LIMIT 500
            """)]

    # 직원 검증 화면에서 최근 신고와 접수된 미션 ID를 확인한다.
    def reports(self):
        with closing(self.connect()) as database:
            rows = database.execute("""
                SELECT r.report_id, r.receipt_no, r.query_text, r.lost_place, r.lost_at, g.mission_id
                FROM reports AS r LEFT JOIN gateway_mission_links AS g USING (report_id)
                ORDER BY r.created_at DESC LIMIT 50
            """).fetchall()
        contacts = self.contacts()
        return [{**row, "phone": contacts.get(row["mission_id"])} for row in rows]
