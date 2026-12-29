"""실제 SQLite 저장소. 로봇이 보낸 원문과 표준 클래스 키를 구분한다."""
import base64
import io
import os
import re
import sqlite3
from datetime import datetime, timezone, timedelta
from pathlib import Path
from uuid import uuid4

from cryptography.fernet import Fernet
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent
COLORS = {
    'black': '검정 검은 까만 블랙 black noir negro 黑 黒 ブラック',
    'white': '흰 하얀 하양 화이트 white blanc blanco 白 ホワイト',
    'red': '빨간 빨강 레드 red rouge rojo roja 红 赤',
    'blue': '파란 파랑 블루 blue bleu azul 蓝 青',
    'green': '초록 녹색 green vert verde 绿 緑',
    'yellow': '노란 노랑 yellow jaune amarillo 黄',
    'brown': '갈색 brown marron 棕 茶色',
    'pink': '분홍 핑크 pink rose rosa 粉 ピンク',
}


# 식별자와 시각은 서버에서 생성한다.
def uid():
    return str(uuid4())


def now():
    return datetime.now(timezone.utc)


# 미래 일시와 시간대가 없는 값을 차단한다.
def date(value):
    dt = datetime.fromisoformat(value) if value else now()
    if not dt.tzinfo or dt > now():
        raise ValueError('Invalid date')
    return dt.astimezone(timezone.utc).isoformat()


# 라틴 문자 단어 내부의 부분 일치를 피한다.
def contains(text, word):
    if word.isascii() or word[0].isascii():
        return re.search(r'(?<![a-z])' + re.escape(word) + r'(?:s|e|es)?(?![a-z])', text.casefold())
    return word in text.casefold()


def color(text):
    return next((k for k, words in COLORS.items() if any(contains(text, w) for w in words.split())), '')


class Store:
    # 최초 실행 때만 기본 데이터와 모의 상태 복구용 테이블을 생성한다.
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        db = self.db = sqlite3.connect(self.root / 'trace.sqlite3')
        db.row_factory = sqlite3.Row
        db.execute('PRAGMA foreign_keys=ON')
        if not db.execute("SELECT 1 FROM sqlite_master WHERE name='reports'").fetchone():
            for name in ('schema', 'seed'):
                db.executescript((ROOT / f'sql/TRACE_{name}.sql').read_text())
        db.executescript((ROOT / "sql/generic_bag.sql").read_text())
        db.executescript("""
            CREATE TABLE IF NOT EXISTS mock_state(id INTEGER PRIMARY KEY, payload TEXT);
            CREATE TABLE IF NOT EXISTS photos(uri TEXT PRIMARY KEY, jpeg BLOB NOT NULL);
            CREATE TABLE IF NOT EXISTS observations(item_id TEXT PRIMARY KEY REFERENCES found_items,
                robot TEXT, zone TEXT, x REAL, y REAL, theta REAL, score REAL, bbox TEXT);
        """)
        key = self.root / 'contact.key'
        if not key.exists():
            with os.fdopen(os.open(key, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600), 'wb') as f:
                f.write(Fernet.generate_key())
        self.cipher = Fernet(key.read_bytes())
        self.words = db.execute("""
            SELECT lower(word) word,c.* FROM (
              SELECT class_key,translated_name word FROM class_translations
              UNION SELECT class_key,synonym FROM class_synonyms
              UNION SELECT class_key,english_name FROM item_classes
            ) JOIN item_classes c USING(class_key) ORDER BY length(word) DESC
        """).fetchall()

    # 장지갑처럼 긴 이름부터 검사한다.
    def classify(self, text):
        return next((r for r in self.words if contains(text.replace('_', ' '), r['word'].casefold())), None)

    def normalize(self, text):
        row = self.classify(text)
        if not row or not row['is_lost_item']:
            raise ValueError('Unsupported item')
        return (color(text) + ' ' + row['english_name'] + ' .').strip()

    # 연락처는 상태 메시지와 분리하고 만료된 값은 삭제한다.
    def report(self, data):
        rid = uid()
        self.db.execute('INSERT INTO reports VALUES(?,?,?,?,?,?,?)',
                        (rid, rid.upper(), data['query_text'], data['locale'], data['lost_place'],
                         date(data['lost_at']), now().isoformat()))
        if data['contact']:
            self.db.execute('INSERT INTO report_contacts VALUES(?,?,?)',
                            (rid, self.cipher.encrypt(data['contact'].encode()).decode(),
                             (now() + timedelta(days=30)).isoformat()))
        return rid

    # 이미지 메타데이터를 제거하고 JPEG로 재인코딩한다.
    def photo(self, encoded, owner, placeholder):
        if encoded:
            try:
                raw = base64.b64decode(encoded, validate=True)
                if len(raw) > 10485760:
                    raise ValueError
                img = Image.open(io.BytesIO(raw), formats=['JPEG', 'PNG', 'WEBP'])
                if img.width * img.height > 16000000:
                    raise ValueError
                img.thumbnail((1280, 1280))
                img = img.convert('RGB')
            except (OSError, ValueError, SyntaxError, Image.DecompressionBombError) as exc:
                raise ValueError('Invalid image') from exc
        elif placeholder:
            img = Image.new('RGB', (560, 280), '#152945')
            ImageDraw.Draw(img).text((32, 120), 'MOCK / ' + placeholder[:28].encode('ascii','replace').decode(),
                                     fill='white', font_size=22)
        else:
            return None
        out = io.BytesIO()
        img.save(out, 'JPEG')
        uri = f'/snapshots/{owner}/{uid()}.jpg'
        self.db.execute('INSERT INTO photos VALUES(?,?)', (uri, out.getvalue()))
        return uri

    # 미등록 라벨도 원문으로 남기며 시설물은 제외한다.
    def item(self, data, robot=False, owner=None):
        iid = uid()
        label = data.get('class_name')
        desc = (data.get('color', '') + ' ' + label).strip() if robot else data['description']
        row = self.classify(label or desc)
        if row and not row['is_lost_item']:
            raise ValueError('Not a lost item')
        uri = self.photo(data.get('photo'), owner or iid, desc if robot else None)
        self.db.execute('INSERT INTO found_items VALUES(?,?,?,?,?,?,?,?,?,?)',
                        (iid, 'ROBOT' if robot else 'STAFF', desc, data['found_place'],
                         date(data.get('found_at')), data.get('staff_team'), data.get('pickup_place'),
                         uri, row['class_key'] if row else None, label))
        return iid

    # 요청 언어로 조회하되 원본 설명은 보존한다.
    def items(self, lang):
        return [dict(r) for r in self.db.execute("""
            SELECT f.*,t.translated_name,c.category,o.robot,o.zone,o.x,o.y,o.theta,o.score,o.bbox
            FROM found_items f LEFT JOIN class_translations t ON f.class_key=t.class_key AND t.language_code=?
            LEFT JOIN item_classes c ON f.class_key=c.class_key LEFT JOIN observations o USING(item_id)
            ORDER BY found_at DESC
        """, (lang,))]
