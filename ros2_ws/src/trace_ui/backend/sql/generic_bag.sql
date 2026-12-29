-- 설계 문서의 일반 가방 검색 예시도 세부 종류와 함께 지원한다.
BEGIN;
INSERT OR IGNORE INTO item_classes VALUES ('bag','bag','bag',1);
INSERT OR IGNORE INTO class_translations VALUES
 ('bag','ko','가방'), ('bag','en','Bag'), ('bag','zh','包'),
 ('bag','ja','バッグ'), ('bag','fr','Sac'), ('bag','es','Bolso');
COMMIT;
