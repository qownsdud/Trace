"""순찰 관측 물품과 미해결 요청의 등록·갱신·조회."""

from contextlib import closing
from datetime import datetime, timezone
import json
from math import hypot
from pathlib import Path
import sqlite3
from uuid import uuid4

# 같은 이름의 물품이 이 거리 안에 다시 보이면 같은 물품으로 본다.
# 근거: 설계 문서의 후보 검증 기준(50 cm 일치)을 빌린 임시값. 실제 좌표 오차 측정 후 확정한다.
SAME_ITEM_RADIUS_M = 0.5


# 시간대가 있는 시각을 UTC 문자열로 통일한다. 문자열 크기 비교가 시각 비교와 같아진다.
def _utc(value):
    value = value or datetime.now(timezone.utc)
    if value.tzinfo is None:
        raise ValueError("시각에는 시간대가 필요합니다.")
    return value.astimezone(timezone.utc).isoformat(timespec="microseconds")


# 입력: DB 파일 경로. read_only=True이면 조회만 가능하고 파일을 만들지 않는다.
class PatrolStore:
    def __init__(self, path, read_only=False):
        self.path = Path(path)
        self.read_only = read_only
        # 쓰기 담당만 폴더와 테이블을 준비한다.
        if not read_only:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            schema = Path(__file__).with_name("schema.sql").read_text(encoding="utf-8")
            with closing(self._connect()) as database:
                database.executescript(schema)

    # 호출마다 새로 연결해 웹 서버의 여러 스레드에서도 안전하게 쓴다.
    def _connect(self):
        mode = "ro" if self.read_only else "rwc"
        database = sqlite3.connect(f"{self.path.resolve().as_uri()}?mode={mode}", uri=True, timeout=5)
        database.row_factory = sqlite3.Row
        # SQLite 외래 키 검사는 연결마다 켜야 한다.
        database.execute("PRAGMA foreign_keys = ON")
        return database

    # 조회 결과를 dict 목록으로 돌려준다. 아직 DB가 없는 조회 전용 연결은 빈 목록이다.
    def _read(self, sql, values=()):
        if self.read_only and not self.path.is_file():
            return []
        with closing(self._connect()) as database:
            return [dict(row) for row in database.execute(sql, values)]

    # 관측 1건을 등록하거나 같은 물품의 기록을 갱신한다.
    # 입력: DetectionEvent의 값. event_id에는 candidate_id를 넣는다.
    # 출력: (observation_id, 처리 결과). 결과는 created, updated, duplicate 중 하나다.
    def record_observation(self, event_id, label, zone_id, x, y, confidence, robot_id,
                           z=0.0, image_uri=None, seen_at=None):
        seen = _utc(seen_at)
        label = " ".join(label.lower().split())
        with closing(self._connect()) as database, database:
            # 찾기와 쓰기 사이에 다른 기록이 끼어들지 않도록 먼저 잠근다.
            database.execute("BEGIN IMMEDIATE")
            done = database.execute(
                "SELECT observation_id FROM observation_events WHERE event_id = ?", (event_id,)).fetchone()
            if done:
                return done["observation_id"], "duplicate"
            # 같은 구역·같은 이름 중 가장 가까운 물품을 찾는다.
            rows = database.execute(
                "SELECT * FROM observations WHERE zone_id = ? AND label = ? AND status = 'PRESENT'",
                (zone_id, label)).fetchall()
            near = min(rows, key=lambda row: hypot(row["x"] - x, row["y"] - y), default=None)
            if near is not None and hypot(near["x"] - x, near["y"] - y) <= SAME_ITEM_RADIUS_M:
                observation_id, result = near["observation_id"], "updated"
                # 늦게 도착한 과거 기록은 횟수와 최초 시각만 반영하고 최신 위치는 지킨다.
                if seen >= near["last_seen_at"]:
                    database.execute(
                        """UPDATE observations SET x = ?, y = ?, z = ?, confidence = ?, robot_id = ?,
                           image_uri = COALESCE(?, image_uri), last_seen_at = ?, seen_count = seen_count + 1
                           WHERE observation_id = ?""",
                        (x, y, z, confidence, robot_id, image_uri, seen, observation_id))
                else:
                    database.execute(
                        """UPDATE observations SET first_seen_at = MIN(first_seen_at, ?),
                           seen_count = seen_count + 1 WHERE observation_id = ?""",
                        (seen, observation_id))
            else:
                observation_id, result = uuid4().hex, "created"
                database.execute(
                    """INSERT INTO observations (observation_id, label, zone_id, x, y, z, confidence,
                       robot_id, image_uri, first_seen_at, last_seen_at)
                       VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                    (observation_id, label, zone_id, x, y, z, confidence, robot_id, image_uri, seen, seen))
            database.execute("INSERT INTO observation_events VALUES (?, ?)", (event_id, observation_id))
        return observation_id, result

    # 현장 재확인에서 물품이 없었을 때 표시한다. 기록은 지우지 않는다.
    def mark_gone(self, observation_id):
        with closing(self._connect()) as database, database:
            changed = database.execute(
                "UPDATE observations SET status = 'GONE' WHERE observation_id = ? AND status = 'PRESENT'",
                (observation_id,)).rowcount
        return changed == 1

    # 주인이 찾아간 물품의 기록을 지운다. 되돌릴 수 없으므로 전달이 확인된 뒤에만 호출한다.
    def remove_observation(self, observation_id):
        with closing(self._connect()) as database, database:
            # 외래 키 때문에 연결된 이벤트 ID를 먼저 지운다.
            database.execute("DELETE FROM observation_events WHERE observation_id = ?", (observation_id,))
            changed = database.execute(
                "DELETE FROM observations WHERE observation_id = ?", (observation_id,)).rowcount
        return changed == 1

    # 저장된 관측을 최근 순으로 조회한다. words는 영문 물품명에 모두 들어 있어야 할 단어다.
    def find_observations(self, words="", zone_id=None, include_gone=False, limit=50):
        where, values = ["1 = 1"], []
        for word in words.lower().split():
            # instr는 %와 _를 특수 문자로 해석하지 않는다.
            where.append("instr(label, ?) > 0")
            values.append(word)
        if zone_id:
            where.append("zone_id = ?")
            values.append(zone_id)
        if not include_gone:
            where.append("status = 'PRESENT'")
        return self._read(
            f"SELECT * FROM observations WHERE {' AND '.join(where)} ORDER BY last_seen_at DESC LIMIT ?",
            (*values, limit))

    # 찾지 못한 요청을 저장한다. 같은 미션을 다시 저장하면 기존 기록을 유지하고 False를 준다.
    def add_unresolved(self, mission_id, item_type, reason, color="", features="",
                       selected_zones=(), created_at=None):
        with closing(self._connect()) as database, database:
            changed = database.execute(
                """INSERT INTO unresolved_requests
                   (mission_id, item_type, color, features, selected_zones, reason, created_at)
                   VALUES (?, ?, ?, ?, ?, ?, ?) ON CONFLICT(mission_id) DO NOTHING""",
                (mission_id, item_type, color, features, json.dumps(list(selected_zones)),
                 reason, _utc(created_at))).rowcount
        return changed == 1

    # 다음 순찰에서 다시 찾은 횟수와 시각을 남긴다.
    def mark_retried(self, mission_id, at=None):
        with closing(self._connect()) as database, database:
            changed = database.execute(
                """UPDATE unresolved_requests SET retry_count = retry_count + 1, last_retry_at = ?
                   WHERE mission_id = ? AND status = 'OPEN'""", (_utc(at), mission_id)).rowcount
        return changed == 1

    # 물품을 찾은 요청을 해결로 바꾼다. 이미 해결된 요청은 그대로 둔다.
    def resolve(self, mission_id, at=None):
        with closing(self._connect()) as database, database:
            changed = database.execute(
                """UPDATE unresolved_requests SET status = 'RESOLVED', resolved_at = ?
                   WHERE mission_id = ? AND status = 'OPEN'""", (_utc(at), mission_id)).rowcount
        return changed == 1

    # 미해결 요청을 오래된 순으로 조회한다. 먼저 접수된 요청부터 다시 찾기 위해서다.
    def find_unresolved(self, include_resolved=False, limit=50):
        where = "" if include_resolved else "WHERE status = 'OPEN'"
        rows = self._read(f"SELECT * FROM unresolved_requests {where} ORDER BY created_at LIMIT ?", (limit,))
        for row in rows:
            row["selected_zones"] = json.loads(row["selected_zones"])
        return rows
