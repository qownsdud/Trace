-- 단어 단위 예시입니다. 자유 문장은 UI에서 특징을 먼저 추출합니다.
-- 아래 세 입력값을 수정해 언어와 검색어를 변경하세요.
WITH input(src,keyword,dest) AS (VALUES ('ko','배낭','es')),
matches AS (
 SELECT t.class_key FROM class_translations t JOIN input i
 ON t.language_code=i.src AND t.translated_name=i.keyword COLLATE NOCASE
 UNION
 SELECT s.class_key FROM class_synonyms s JOIN input i
 ON s.language_code=i.src AND s.synonym=i.keyword COLLATE NOCASE
)
SELECT c.class_key, coalesce(t.translated_name,c.english_name) AS display_name
FROM matches m JOIN item_classes c USING(class_key)
CROSS JOIN input i
LEFT JOIN class_translations t ON t.class_key=c.class_key AND t.language_code=i.dest
WHERE c.is_lost_item=1 ORDER BY c.class_key;
