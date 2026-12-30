"""관리자 계정 DB와 로그인 확인. 계정 추가: python3 -m backend.accounts add 아이디"""

import argparse
from contextlib import closing
from datetime import datetime, timezone
from getpass import getpass
import hashlib
import hmac
import os
from pathlib import Path
import secrets
import sqlite3
import sys
from time import monotonic

# 신고 데이터 폴더를 비워도 계정이 남도록 그 폴더 밖에 둔다. runtime/logs는 Git에 올라가지 않는다.
DEFAULT_PATH = Path(__file__).resolve().parents[4] / "runtime/logs/trace-ui-admin.sqlite3"
# 회원가입 인증코드를 담는 환경변수. 공개 저장소에 값을 남기지 않으며, 비어 있으면 회원가입을 막는다.
SIGNUP_CODE_NAME = "TRACE_SIGNUP_CODE"
# 화면을 계속 켜 둬도 이 시간이 지나면 다시 로그인한다(초). 근무 한 번을 넘기도록 정한 임시값이다.
SESSION_SECONDS = 12 * 60 * 60


def account_path():
    return Path(os.environ.get("TRACE_ADMIN_DB", str(DEFAULT_PATH)))


# 비밀번호 원문 대신 저장할 값을 만든다. 같은 비밀번호도 salt가 달라 결과가 다르다.
def hash_password(password, salt):
    return hashlib.scrypt(password.encode(), salt=salt, n=2 ** 14, r=8, p=1)


# 관리자 계정을 저장하고 비밀번호를 확인한다.
class AccountStore:
    def __init__(self, path):
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path)) as database, database:
            database.execute("""
                CREATE TABLE IF NOT EXISTS admins (
                    login_id TEXT PRIMARY KEY CHECK (length(login_id) BETWEEN 1 AND 50),
                    salt BLOB NOT NULL,
                    password_hash BLOB NOT NULL,
                    created_at TEXT NOT NULL
                )
            """)
        # 이 PC의 다른 사용자가 계정 DB를 읽지 못하게 한다.
        path.chmod(0o600)

    # 새 계정을 넣는다. 이미 있는 아이디면 비밀번호를 바꾼다. 서버 PC의 명령에서만 쓴다.
    def add(self, login_id, password):
        self.write(login_id, password, "DO UPDATE SET salt = excluded.salt, password_hash = excluded.password_hash")

    # 회원가입용이다. 이미 있는 아이디는 건드리지 않고 False를 돌려준다.
    def create(self, login_id, password):
        return self.write(login_id, password, "DO NOTHING")

    # 저장한 행이 있으면 True이다. conflict는 이 파일 안에서 정한 문장만 받는다.
    def write(self, login_id, password, conflict):
        if not login_id or not password:
            raise ValueError("아이디와 비밀번호를 모두 입력해 주세요.")
        salt = secrets.token_bytes(16)
        with closing(sqlite3.connect(self.path)) as database, database:
            return database.execute(
                f"INSERT INTO admins VALUES (?, ?, ?, ?) ON CONFLICT (login_id) {conflict}",
                (login_id, salt, hash_password(password, salt), datetime.now(timezone.utc).isoformat())).rowcount > 0

    def remove(self, login_id):
        with closing(sqlite3.connect(self.path)) as database, database:
            return database.execute("DELETE FROM admins WHERE login_id = ?", (login_id,)).rowcount > 0

    def ids(self):
        with closing(sqlite3.connect(self.path)) as database:
            return [row[0] for row in database.execute("SELECT login_id FROM admins ORDER BY created_at")]

    # 없는 아이디도 같은 계산을 거쳐 응답 시간으로 아이디를 알아낼 수 없게 한다.
    def check(self, login_id, password):
        with closing(sqlite3.connect(self.path)) as database:
            row = database.execute("SELECT salt, password_hash FROM admins WHERE login_id = ?", (login_id,)).fetchone()
        salt, expected = row or (bytes(16), bytes(64))
        return hmac.compare_digest(hash_password(password, salt), expected) and row is not None


# 회원가입 인증코드가 맞는지 확인한다.
def check_code(code):
    return signup_open() and hmac.compare_digest(code.encode(), os.environ[SIGNUP_CODE_NAME].encode())


# 서버에 인증코드가 정해져 있을 때만 회원가입을 받는다.
def signup_open():
    return bool(os.environ.get(SIGNUP_CODE_NAME, "").strip())


# 로그인한 화면에 준 임시 표를 메모리에만 둔다. Gateway를 다시 켜면 모두 다시 로그인한다.
class Sessions:
    def __init__(self):
        self.expires = {}

    def open(self):
        now = monotonic()
        self.expires = {token: until for token, until in self.expires.items() if until > now}
        token = secrets.token_urlsafe(32)
        self.expires[token] = now + SESSION_SECONDS
        return token

    def valid(self, token):
        return self.expires.get(token, 0) > monotonic()


# 터미널에서는 비밀번호를 화면에 보이지 않게 받고, 시험에서는 표준 입력으로 받는다.
def read_password():
    if not sys.stdin.isatty():
        return sys.stdin.readline().rstrip("\n")
    password = getpass("비밀번호: ")
    if password != getpass("비밀번호 확인: "):
        raise SystemExit("두 비밀번호가 다릅니다.")
    return password


def main():
    parser = argparse.ArgumentParser(description="TRACE 관리자 계정 관리")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("add", help="계정 추가 또는 비밀번호 변경").add_argument("login_id")
    commands.add_parser("remove", help="계정 삭제").add_argument("login_id")
    commands.add_parser("list", help="아이디 목록")
    options = parser.parse_args()
    store = AccountStore(account_path())
    if options.command == "add":
        try:
            store.add(options.login_id, read_password())
        except (ValueError, sqlite3.IntegrityError) as error:
            raise SystemExit(f"추가하지 못했습니다: {error}") from error
        print(f"저장했습니다: {options.login_id}")
    elif options.command == "remove":
        print("삭제했습니다." if store.remove(options.login_id) else "없는 아이디입니다.")
    else:
        print("\n".join(store.ids()) or "등록된 계정이 없습니다.")


if __name__ == "__main__":
    main()
