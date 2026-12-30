"""webUI 스키마를 사용하는 검증 전용 SQLite 저장소."""

from contextlib import closing
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
from uuid import uuid4

# schema.sql의 reports.query_text 길이 제한과 같다.
DESCRIPTION_LIMIT = 50


# 색상, 종류, 특징을 신고 DB에 저장할 한 문장으로 합친다.
def describe(item_type, color, features):
    return " ".join(part.strip() for part in (color, item_type, features) if part.strip())


# 신고를 보존하고 Coordinator가 발급한 ID와 연결한다.
class ReportStore:
    def __init__(self, path):
        self.path = path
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

    # 직원 검증 화면에서 최근 신고와 접수된 미션 ID를 확인한다.
    def reports(self):
        with closing(self.connect()) as database:
            rows = database.execute("""
                SELECT r.report_id, r.receipt_no, r.query_text, r.lost_place, r.lost_at, g.mission_id
                FROM reports AS r LEFT JOIN gateway_mission_links AS g USING (report_id)
                ORDER BY r.created_at DESC LIMIT 50
            """).fetchall()
        return [dict(row) for row in rows]
