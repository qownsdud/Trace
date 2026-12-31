-- 순찰 관측·미해결 요청 스키마. 쓰기는 Coordinator 한 곳에서만 한다.
-- 시각은 모두 UTC ISO 8601 TEXT, 좌표는 공통 map 프레임의 미터이다.
BEGIN;

-- 순찰에서 본 물품 하나가 한 행이다. 같은 물품을 다시 보면 새 행 대신 갱신한다.
CREATE TABLE IF NOT EXISTS observations (
 observation_id TEXT PRIMARY KEY NOT NULL,
 label TEXT NOT NULL CHECK(length(trim(label)) > 0),
 zone_id TEXT NOT NULL,
 x REAL NOT NULL,
 y REAL NOT NULL,
 z REAL NOT NULL DEFAULT 0,
 confidence REAL NOT NULL CHECK(confidence BETWEEN 0 AND 1),
 robot_id TEXT NOT NULL CHECK(robot_id IN ('robot1', 'robot2')),
 image_uri TEXT,
 first_seen_at TEXT NOT NULL,
 last_seen_at TEXT NOT NULL,
 seen_count INTEGER NOT NULL DEFAULT 1 CHECK(seen_count > 0),
 status TEXT NOT NULL DEFAULT 'PRESENT' CHECK(status IN ('PRESENT', 'GONE')),
 CHECK(first_seen_at <= last_seen_at)
);
CREATE INDEX IF NOT EXISTS observations_by_place ON observations(zone_id, label, status);

-- 이미 반영한 탐지 이벤트 ID. 같은 메시지가 두 번 와도 횟수를 늘리지 않는다.
CREATE TABLE IF NOT EXISTS observation_events (
 event_id TEXT PRIMARY KEY NOT NULL,
 observation_id TEXT NOT NULL REFERENCES observations(observation_id)
);

-- 찾지 못했거나 중단된 요청. 미션이 끝난 뒤에도 남겨 다음 순찰에서 다시 찾는다.
CREATE TABLE IF NOT EXISTS unresolved_requests (
 mission_id TEXT PRIMARY KEY NOT NULL,
 item_type TEXT NOT NULL CHECK(length(trim(item_type)) > 0),
 color TEXT NOT NULL DEFAULT '',
 features TEXT NOT NULL DEFAULT '',
 selected_zones TEXT NOT NULL DEFAULT '[]',
 reason TEXT NOT NULL CHECK(reason IN ('NOT_FOUND', 'ABORTED')),
 status TEXT NOT NULL DEFAULT 'OPEN' CHECK(status IN ('OPEN', 'RESOLVED')),
 created_at TEXT NOT NULL,
 retry_count INTEGER NOT NULL DEFAULT 0,
 last_retry_at TEXT,
 resolved_at TEXT,
 CHECK((status = 'RESOLVED') = (resolved_at IS NOT NULL))
);
CREATE INDEX IF NOT EXISTS unresolved_by_status ON unresolved_requests(status, created_at);

COMMIT;
