-- TRACE / SQLite 설계안. 빈 DB에서 실행합니다. 모든 연결에서 외래 키를 활성화합니다.
-- ID는 앱이 생성하는 UUID, 시간은 UTC ISO 8601 TEXT입니다.
-- HTML 시안과 자동으로 연결되지 않습니다. 미션/후보의 상태 변경 권한은 Coordinator에 있습니다.
PRAGMA foreign_keys = ON;
BEGIN;
CREATE TABLE reports (
 report_id TEXT PRIMARY KEY NOT NULL,
 receipt_no TEXT NOT NULL UNIQUE,
 query_text TEXT NOT NULL CHECK(length(trim(query_text)) BETWEEN 1 AND 50),
 locale TEXT NOT NULL CHECK(locale IN ('ko','en','zh','ja','fr','es')),
 lost_place TEXT NOT NULL CHECK(length(trim(lost_place))>0),
 lost_at TEXT NOT NULL,
 created_at TEXT NOT NULL,
 CHECK(julianday(lost_at) IS NOT NULL AND julianday(created_at) IS NOT NULL AND julianday(lost_at)<=julianday(created_at))
);
-- 연락처 미입력 시 행을 만들지 않습니다. contact_ref는 별도 보호 저장소의 참조값입니다.
CREATE TABLE report_contacts (
 report_id TEXT PRIMARY KEY NOT NULL REFERENCES reports(report_id) ON DELETE CASCADE,
 contact_ref TEXT NOT NULL CHECK(length(trim(contact_ref))>0),
 expires_at TEXT NOT NULL CHECK(julianday(expires_at) IS NOT NULL)
);
-- 대기 지점은 지도 설정에서 검증합니다. 분실 추정 장소와 별도입니다.
CREATE TABLE missions (
 mission_id TEXT PRIMARY KEY NOT NULL,
 report_id TEXT NOT NULL REFERENCES reports(report_id),
 search_prompt TEXT NOT NULL,
 user_wait_zone_id TEXT NOT NULL,
 state TEXT NOT NULL CHECK(state IN ('IDLE','SEARCHING','WAITING_USER_CONFIRM','ROLE_SWITCHING','GUIDING_AND_GUARDING','ARRIVED_HANDOFF','NOT_FOUND','PAUSED_FAULT','ABORTED')),
 guard_robot TEXT CHECK(guard_robot IN ('robot1','robot2')),
 guide_robot TEXT CHECK(guide_robot IN ('robot1','robot2')),
 updated_at TEXT NOT NULL,
 CHECK(guard_robot IS NULL OR guide_robot IS NULL OR guard_robot<>guide_robot)
);
-- 한 물품을 여러 신고의 후보로 재사용할 수 있습니다.
CREATE TABLE found_items (
 item_id TEXT PRIMARY KEY NOT NULL,
 source TEXT NOT NULL CHECK(source IN ('STAFF','ROBOT')),
 description TEXT NOT NULL CHECK(length(trim(description)) BETWEEN 1 AND 100),
 found_place TEXT NOT NULL,
 found_at TEXT NOT NULL CHECK(julianday(found_at) IS NOT NULL),
 staff_team TEXT,
 pickup_place TEXT,
 photo_uri TEXT,
 CHECK(source<>'STAFF' OR (length(trim(coalesce(staff_team,'')))>0 AND length(trim(coalesce(pickup_place,'')))>0))
);
-- 로봇 관측값은 공통 map 좌표계입니다. 직원 등록 후보는 관측 필드를 비워 둘 수 있습니다.
CREATE TABLE candidates (
 candidate_id TEXT PRIMARY KEY NOT NULL,
 mission_id TEXT NOT NULL REFERENCES missions(mission_id),
 item_id TEXT NOT NULL REFERENCES found_items(item_id),
 robot_ns TEXT CHECK(robot_ns IN ('robot1','robot2')),
 zone_id TEXT,
 map_x REAL, map_y REAL, map_theta REAL,
 bbox_json TEXT, score REAL, image_uri TEXT,
 status TEXT NOT NULL DEFAULT 'PENDING' CHECK(status IN ('PENDING','ACCEPTED','REJECTED')),
 decided_at TEXT,
 CHECK((status='PENDING' AND decided_at IS NULL) OR (status<>'PENDING' AND decided_at IS NOT NULL)),
 CHECK(robot_ns IS NULL OR (zone_id IS NOT NULL AND map_x IS NOT NULL AND map_y IS NOT NULL AND map_theta IS NOT NULL AND image_uri IS NOT NULL)),
 UNIQUE(mission_id,item_id)
);
CREATE INDEX missions_by_report ON missions(report_id);
CREATE INDEX candidates_by_item ON candidates(item_id);
CREATE INDEX items_by_time ON found_items(found_at);
CREATE UNIQUE INDEX one_accepted_per_mission ON candidates(mission_id) WHERE status='ACCEPTED';

-- 모델의 숫자 인덱스와 독립적인 공통 키입니다.
CREATE TABLE item_classes (
 class_key TEXT PRIMARY KEY NOT NULL CHECK(length(trim(class_key))>0),
 english_name TEXT NOT NULL UNIQUE COLLATE NOCASE CHECK(length(trim(english_name))>0),
 category TEXT NOT NULL CHECK(length(trim(category))>0),
 is_lost_item INTEGER NOT NULL DEFAULT 0 CHECK(is_lost_item IN (0,1))
);
CREATE TABLE class_translations (
 class_key TEXT NOT NULL REFERENCES item_classes(class_key) ON DELETE CASCADE,
 language_code TEXT NOT NULL CHECK(language_code IN ('ko','en','zh','ja','fr','es')),
 translated_name TEXT NOT NULL CHECK(length(trim(translated_name))>0),
 PRIMARY KEY(class_key,language_code)
);
CREATE TABLE class_synonyms (
 class_key TEXT NOT NULL,
 language_code TEXT NOT NULL,
 synonym TEXT NOT NULL COLLATE NOCASE CHECK(length(trim(synonym))>0),
 PRIMARY KEY(class_key,language_code,synonym),
 FOREIGN KEY(class_key,language_code) REFERENCES class_translations(class_key,language_code) ON DELETE CASCADE
);
-- 미분류 물품은 class_key를 NULL로 두고 모델의 원문을 보존합니다.
ALTER TABLE found_items ADD COLUMN class_key TEXT REFERENCES item_classes(class_key);
ALTER TABLE found_items ADD COLUMN raw_label TEXT;
CREATE INDEX found_by_class ON found_items(class_key);
CREATE INDEX translations_lookup ON class_translations(language_code,translated_name COLLATE NOCASE);
CREATE INDEX synonyms_lookup ON class_synonyms(language_code,synonym);
COMMIT;
