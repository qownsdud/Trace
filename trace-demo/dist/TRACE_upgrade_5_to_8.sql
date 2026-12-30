-- 기존 5개 테이블이 있는 SQLite DB에서 한 번만 실행합니다. 신규 DB는 TRACE_schema.sql만 사용하세요.
PRAGMA foreign_keys=ON;
BEGIN;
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
