"""직원·관리자 계정 DB와 로그인 확인. 계정 추가: python3 -m backend.accounts add 아이디 --role staff"""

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
# 직원(staff)은 공항 직원, 관리자(admin)는 로봇을 유지보수하는 사람이다. 서로의 기능은 쓸 수 없다.
# 값은 회원가입 인증코드를 담는 환경변수. 관리자 화면에서 바꾼 코드가 DB에 있으면 그 코드만 쓴다.
# 공개 저장소에 코드를 남기지 않으며, 둘 다 없으면 그 역할의 가입을 막는다.
SIGNUP_CODE_NAMES = {"staff": "TRACE_SIGNUP_CODE", "admin": "TRACE_ADMIN_SIGNUP_CODE"}
ROLE_NAMES = {"staff": "직원", "admin": "관리자"}
# 화면을 계속 켜 둬도 이 시간이 지나면 다시 로그인한다(초). 근무 한 번을 넘기도록 정한 임시값이다.
SESSION_SECONDS = 12 * 60 * 60


def account_path():
    return Path(os.environ.get("TRACE_ADMIN_DB", str(DEFAULT_PATH)))


# 비밀번호 원문 대신 저장할 값을 만든다. 같은 비밀번호도 salt가 달라 결과가 다르다.
def hash_password(password, salt):
    return hashlib.scrypt(password.encode(), salt=salt, n=2 ** 14, r=8, p=1)


# 역할별 계정을 저장하고 비밀번호를 확인한다. 같은 아이디도 역할이 다르면 다른 계정이다.
class AccountStore:
    def __init__(self, path):
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path)) as database, database:
            # 도중에 멈춰도 예전 계정이 사라지지 않게 옮기는 과정을 한 번에 저장한다.
            database.execute("BEGIN IMMEDIATE")
            database.execute("""
                CREATE TABLE IF NOT EXISTS accounts (
                    role TEXT NOT NULL CHECK (role IN ('staff', 'admin')),
                    login_id TEXT NOT NULL CHECK (length(login_id) BETWEEN 1 AND 50),
                    salt BLOB NOT NULL,
                    password_hash BLOB NOT NULL,
                    created_at TEXT NOT NULL,
                    PRIMARY KEY (role, login_id)
                )
            """)
            # 관리자 화면에서 바꾼 인증코드. 비밀번호처럼 원문은 저장하지 않는다.
            database.execute("""
                CREATE TABLE IF NOT EXISTS signup_codes (
                    role TEXT PRIMARY KEY CHECK (role IN ('staff', 'admin')),
                    salt BLOB NOT NULL,
                    code_hash BLOB NOT NULL,
                    updated_at TEXT NOT NULL
                )
            """)
            # 역할을 나누기 전의 계정은 관리자로 옮긴다.
            if database.execute("SELECT 1 FROM sqlite_master WHERE name = 'admins'").fetchone():
                database.execute("""
                    INSERT OR IGNORE INTO accounts
                    SELECT 'admin', login_id, salt, password_hash, created_at FROM admins
                """)
                database.execute("DROP TABLE admins")
        # 이 PC의 다른 사용자가 계정 DB를 읽지 못하게 한다.
        path.chmod(0o600)

    # 새 계정을 넣는다. 이미 있는 아이디면 비밀번호를 바꾼다. 서버 PC의 명령에서만 쓴다.
    def add(self, role, login_id, password):
        self.write(role, login_id, password, "DO UPDATE SET salt = excluded.salt, password_hash = excluded.password_hash")

    # 회원가입용이다. 이미 있는 아이디는 건드리지 않고 False를 돌려준다.
    def create(self, role, login_id, password):
        return self.write(role, login_id, password, "DO NOTHING")

    # 저장한 행이 있으면 True이다. conflict는 이 파일 안에서 정한 문장만 받는다.
    def write(self, role, login_id, password, conflict):
        if not login_id or not password:
            raise ValueError("아이디와 비밀번호를 모두 입력해 주세요.")
        salt = secrets.token_bytes(16)
        with closing(sqlite3.connect(self.path)) as database, database:
            return database.execute(
                f"INSERT INTO accounts VALUES (?, ?, ?, ?, ?) ON CONFLICT (role, login_id) {conflict}",
                (role, login_id, salt, hash_password(password, salt), datetime.now(timezone.utc).isoformat())).rowcount > 0

    def remove(self, role, login_id):
        with closing(sqlite3.connect(self.path)) as database, database:
            return database.execute("DELETE FROM accounts WHERE role = ? AND login_id = ?",
                                    (role, login_id)).rowcount > 0

    def ids(self, role):
        with closing(sqlite3.connect(self.path)) as database:
            return [row[0] for row in database.execute(
                "SELECT login_id FROM accounts WHERE role = ? ORDER BY created_at", (role,))]

    # 없는 아이디도 같은 계산을 거쳐 응답 시간으로 아이디를 알아낼 수 없게 한다.
    def check(self, role, login_id, password):
        with closing(sqlite3.connect(self.path)) as database:
            row = database.execute("SELECT salt, password_hash FROM accounts WHERE role = ? AND login_id = ?",
                                   (role, login_id)).fetchone()
        salt, expected = row or (bytes(16), bytes(64))
        return hmac.compare_digest(hash_password(password, salt), expected) and row is not None

    # 인증코드를 바꾼다. 이전 코드는 환경변수로 정한 값이라도 바로 쓸 수 없다.
    def set_code(self, role, code):
        salt = secrets.token_bytes(16)
        with closing(sqlite3.connect(self.path)) as database, database:
            database.execute("INSERT OR REPLACE INTO signup_codes VALUES (?, ?, ?, ?)",
                             (role, salt, hash_password(code, salt), datetime.now(timezone.utc).isoformat()))

    def saved_code(self, role):
        with closing(sqlite3.connect(self.path)) as database:
            return database.execute("SELECT salt, code_hash FROM signup_codes WHERE role = ?", (role,)).fetchone()

    # 인증코드가 정해져 있을 때만 회원가입을 받는다.
    def signup_open(self, role):
        return self.saved_code(role) is not None or bool(os.environ.get(SIGNUP_CODE_NAMES[role], "").strip())

    # 회원가입 인증코드가 맞는지 확인한다.
    def check_code(self, role, code):
        saved = self.saved_code(role)
        if saved:
            return hmac.compare_digest(hash_password(code, saved[0]), saved[1])
        return self.signup_open(role) and hmac.compare_digest(code.encode(), os.environ[SIGNUP_CODE_NAMES[role]].encode())


# 로그인한 화면에 준 임시 표를 메모리에만 둔다. Gateway를 다시 켜면 모두 다시 로그인한다.
class Sessions:
    def __init__(self):
        self.opened = {}   # 임시 표: (역할, 만료 시각)

    def open(self, role):
        now = monotonic()
        self.opened = {token: session for token, session in self.opened.items() if session[1] > now}
        token = secrets.token_urlsafe(32)
        self.opened[token] = (role, now + SESSION_SECONDS)
        return token

    # 로그인한 역할을 돌려준다. 로그인하지 않았거나 만료됐으면 빈 글자이다.
    def role(self, token):
        role, until = self.opened.get(token, ("", 0))
        return role if until > monotonic() else ""


# 터미널에서는 비밀번호를 화면에 보이지 않게 받고, 시험에서는 표준 입력으로 받는다.
def read_password(name="비밀번호"):
    if not sys.stdin.isatty():
        return sys.stdin.readline().rstrip("\n")
    password = getpass(f"{name}: ")
    if password != getpass(f"{name} 확인: "):
        raise SystemExit("두 값이 다릅니다.")
    return password


def main():
    parser = argparse.ArgumentParser(description="TRACE 직원·관리자 계정 관리")
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text in (("add", "계정 추가 또는 비밀번호 변경"), ("remove", "계정 삭제")):
        command = commands.add_parser(name, help=text)
        command.add_argument("login_id")
        command.add_argument("--role", choices=list(ROLE_NAMES), required=True, help="staff는 공항 직원, admin은 로봇 관리자")
    command = commands.add_parser("code", help="회원가입 인증코드 새로 정하기 (잊어버렸을 때)")
    command.add_argument("--role", choices=list(ROLE_NAMES), required=True, help="staff는 공항 직원, admin은 로봇 관리자")
    commands.add_parser("list", help="역할과 아이디 목록")
    options = parser.parse_args()
    store = AccountStore(account_path())
    if options.command == "add":
        try:
            store.add(options.role, options.login_id, read_password())
        except (ValueError, sqlite3.IntegrityError) as error:
            raise SystemExit(f"추가하지 못했습니다: {error}") from error
        print(f"저장했습니다: {ROLE_NAMES[options.role]} {options.login_id}")
    # 화면에서는 현재 코드를 알아야 바꿀 수 있으므로, 잊어버리면 서버 PC에서 새로 정한다.
    elif options.command == "code":
        code = read_password("새 인증코드")
        if len(code) < 6 or len(code) > 50 or any(letter.isspace() for letter in code):
            raise SystemExit("띄어쓰기 없이 6~50자로 정해 주세요.")
        if any(store.check_code(role, code) for role in ROLE_NAMES if role != options.role):
            raise SystemExit("직원과 관리자의 인증코드는 서로 달라야 합니다.")
        store.set_code(options.role, code)
        print(f"{ROLE_NAMES[options.role]} 인증코드를 새로 정했습니다.")
    elif options.command == "remove":
        print("삭제했습니다." if store.remove(options.role, options.login_id) else "없는 아이디입니다.")
    else:
        print("\n".join(f"{name}  {login_id}" for role, name in ROLE_NAMES.items() for login_id in store.ids(role)) or "등록된 계정이 없습니다.")


if __name__ == "__main__":
    main()
