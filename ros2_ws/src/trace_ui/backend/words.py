"""물품 단어표로 영어 물품명을 한국어로 보여 주고, 비슷한 말로도 찾게 한다."""

from contextlib import closing

# 처음 단어표에 없던 말이다. 이미 쓰던 DB에도 켤 때마다 없는 것만 더한다.
# (공통 키, 영어, 분류, 유실물 여부, 한국어, 비슷한 말)
EXTRA = [
    ("bag", "bag", "bag", 1, "가방", ()),
    ("tumbler", "tumbler", "tumbler", 1, "텀블러", ("보온병",)),
    ("black", "black", "color", 0, "검정", ("검은", "검은색", "검정색", "까만")),
    ("white", "white", "color", 0, "흰색", ("하얀", "하얀색", "흰")),
    ("gray", "gray", "color", 0, "회색", ()),
    ("brown", "brown", "color", 0, "갈색", ()),
    ("red", "red", "color", 0, "빨강", ("빨간", "빨간색")),
    ("blue", "blue", "color", 0, "파랑", ("파란", "파란색")),
    ("green", "green", "color", 0, "초록", ("초록색", "녹색")),
    ("yellow", "yellow", "color", 0, "노랑", ("노란", "노란색")),
    ("pink", "pink", "color", 0, "분홍", ("분홍색", "핑크")),
]


# 없는 단어만 더하고, 이미 있는 단어는 바꾸지 않는다.
def add_missing(database):
    for key, english, category, lost, korean, synonyms in EXTRA:
        # 공통 키나 영어 이름이 이미 있으면 그 단어를 그대로 쓴다.
        if database.execute("INSERT OR IGNORE INTO item_classes VALUES (?, ?, ?, ?)",
                            (key, english, category, lost)).rowcount:
            database.execute("INSERT INTO class_translations VALUES (?, 'ko', ?)", (key, korean))
            database.executemany("INSERT INTO class_synonyms VALUES (?, 'ko', ?)", [(key, word) for word in synonyms])


# 단어표는 실행 중에 바뀌지 않으므로 켤 때 한 번 읽어 쓴다.
class Words:
    def __init__(self, connect):
        with closing(connect()) as database:
            with database:
                add_missing(database)
            classes = database.execute("SELECT class_key, english_name, category FROM item_classes").fetchall()
            korean = dict(tuple(row) for row in database.execute(
                "SELECT class_key, translated_name FROM class_translations WHERE language_code = 'ko'"))
            others = [tuple(row) for row in database.execute("""
                SELECT class_key, translated_name FROM class_translations WHERE language_code IN ('ko', 'en')
                UNION SELECT class_key, synonym FROM class_synonyms WHERE language_code IN ('ko', 'en')""")]
        self.colors = {key for key, _, category in classes if category == "color"}
        self.korean = korean
        self.keys = {name.lower(): key for key, name in others}
        self.keys |= {english.lower(): key for key, english, _ in classes}
        names = {}
        for name, key in self.keys.items():
            names.setdefault(key, set()).add(name)
        self.names = dict(names)
        # "가방"처럼 분류와 이름이 같은 말은 그 분류의 물품을 모두 찾는다.
        for key, english, category in classes:
            if english == category:
                self.names[key] = set().union(*(names[other] for other, _, group in classes if group == category))

    # 띄어 쓴 단어를 긴 것부터 맞춰 (글자, 단어표의 키)로 나눈다. 표에 없으면 키가 None이다.
    def split(self, text):
        parts, found, start = text.lower().split(), [], 0
        while start < len(parts):
            end = next((end for end in range(len(parts), start, -1) if " ".join(parts[start:end]) in self.keys), None)
            word = " ".join(parts[start:end or start + 1])
            found.append((word, self.keys.get(word)))
            start = end or start + 1
        return found

    # 영어 물품명을 한국어로 바꾼다. 모르는 단어가 섞이면 뜻이 달라질 수 있어 원문을 그대로 둔다.
    def name(self, label):
        parts = self.split(label)
        if any(key not in self.korean for _, key in parts) or all(key in self.colors for _, key in parts):
            return label
        return " ".join(self.korean[key] for _, key in parts)

    # 검색어의 모든 단어가, 비슷한 말을 포함해 글 안에 있는지 확인한다.
    def match(self, words, text):
        text = text.lower()
        return all(any(name in text for name in self.names.get(key, ()) or (word,)) or word in text
                   for word, key in self.split(words))
