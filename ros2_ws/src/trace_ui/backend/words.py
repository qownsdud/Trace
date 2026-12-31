"""6개 언어 물품 단어장. 영어 물품명을 한국어로 보여 주고, 여섯 언어의 비슷한 말로 찾게 한다."""

from contextlib import closing
import csv
from pathlib import Path
import re

# 단어를 고칠 때는 이 파일만 고친다. 칸마다 첫 번째가 화면에 쓰는 이름이고, / 뒤는 비슷한 말이다.
WORD_FILE = Path(__file__).resolve().parents[1] / "config/item_words.csv"
LANGUAGES = ("ko", "en", "zh", "ja", "fr", "es")


# 비전 모델의 black_bag, 화면의 Black bag, 글의 black-bag을 같은 말로 본다.
def clean(text):
    return " ".join(re.sub(r"[_\-]", " ", text.lower()).split())


# 파일의 단어를 DB에 그대로 맞춘다. 파일에서 빠진 단어는 DB에서도 지운다.
def sync(database):
    with WORD_FILE.open(encoding="utf-8-sig", newline="") as file:
        rows = list(csv.DictReader(file))
    kept = {row["class_key"] for row in rows}
    old = [row[0] for row in database.execute("SELECT class_key FROM item_classes")]
    database.executemany("DELETE FROM item_classes WHERE class_key = ?", [(key,) for key in old if key not in kept])
    database.execute("DELETE FROM class_translations")  # 비슷한 말도 외래 키로 함께 지워진다.
    for row in rows:
        key = row["class_key"]
        database.execute("""INSERT INTO item_classes VALUES (?, ?, ?, ?) ON CONFLICT(class_key) DO UPDATE SET
                            english_name = excluded.english_name, category = excluded.category,
                            is_lost_item = excluded.is_lost_item""",
                         (key, clean(key), row["category"], int(row["is_lost_item"])))
        for language in LANGUAGES:
            name, *similar = row[language].split("/")
            database.execute("INSERT INTO class_translations VALUES (?, ?, ?)", (key, language, name))
            database.executemany("INSERT INTO class_synonyms VALUES (?, ?, ?)",
                                 [(key, language, word) for word in similar])


# 단어장은 실행 중에 바뀌지 않으므로 켤 때 한 번 읽어 쓴다.
class Words:
    def __init__(self, connect):
        with closing(connect()) as database:
            with database:
                sync(database)
            classes = [tuple(row) for row in database.execute("SELECT class_key, english_name, category FROM item_classes")]
            words = [tuple(row) for row in database.execute("""
                SELECT class_key, language_code, translated_name FROM class_translations
                UNION ALL SELECT class_key, language_code, synonym FROM class_synonyms""")]
            self.korean = dict(tuple(row) for row in database.execute(
                "SELECT class_key, translated_name FROM class_translations WHERE language_code = 'ko'"))
        self.colors = {key for key, _, category in classes if category == "color"}
        # 표시용: 영어 이름 하나는 물품 하나만 가리킨다. 검색용: 같은 말이 여러 물품을 가리킬 수 있다.
        self.english = {clean(name): key for key, language, name in words if language == "en"}
        self.english |= {name: key for key, name, _ in classes}
        self.keys, names = {}, {key: {name} for key, name, _ in classes}
        for key, _, name in words:
            names[key].add(clean(name))
        for key, group in names.items():
            for name in group:
                self.keys.setdefault(name, set()).add(key)
        self.names = dict(names)
        # "가방"처럼 분류와 이름이 같은 말은 그 분류의 물품을 모두 찾는다.
        for key, english, category in classes:
            if english == category:
                self.names[key] = set().union(*(names[other] for other, _, group in classes if group == category))

    # 띄어 쓴 단어를 긴 것부터 맞춰 (글자, 찾은 값)으로 나눈다. 표에 없으면 찾은 값이 None이다.
    @staticmethod
    def split(text, table):
        parts, found, start = clean(text).split(), [], 0
        while start < len(parts):
            end = next((end for end in range(len(parts), start, -1) if " ".join(parts[start:end]) in table), None)
            word = " ".join(parts[start:end or start + 1])
            found.append((word, table.get(word)))
            start = end or start + 1
        return found

    # 영어 물품명을 한국어로 바꾼다. 모르는 단어가 섞이면 뜻이 달라질 수 있어 원문을 그대로 둔다.
    def name(self, label):
        parts = [part for part in self.split(label, self.english) if part[0] not in ("a", "an", "the")]
        if any(key is None for _, key in parts) or all(key in self.colors for _, key in parts):
            return label
        return " ".join(self.korean[key] for _, key in parts)

    # 검색어의 모든 단어가, 여섯 언어의 비슷한 말을 포함해 글 안에 있는지 확인한다.
    def match(self, words, text):
        text = clean(text)

        # 비슷한 말이 알파벳이면 단어 단위로 비교한다. ring(반지)이 earrings(귀걸이)를 찾지 않게 한다.
        def contains(name):
            return name in text and (not name[0].isascii() or re.search(rf"\b{re.escape(name)}\b", text) is not None)
        # 표에 없는 말과 쓰다 만 말은 입력한 글자 그대로 찾는다.
        return all(any(contains(name) for key in keys for name in self.names[key]) if keys else word in text
                   for word, keys in self.split(words, self.keys))
