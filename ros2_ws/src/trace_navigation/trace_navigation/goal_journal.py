"""Nav2 전송 전에 목표 UUID를 기록하고, 재시작 뒤에도 같은 목표의 종결을 확인한다."""
from pathlib import Path
import sqlite3
import threading
from uuid import uuid4

from action_msgs.msg import GoalStatus
from unique_identifier_msgs.msg import UUID

# Future 완료와 별개로, Nav2가 반환한 이 세 상태만 종결 증거로 쓴다.
TERMINAL_GOAL_STATES = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)


class GoalJournal:
    """프로세스가 중간에 끝나도 DB 커밋을 마친 미확인 UUID를 보존한다."""

    def __init__(self, path: str):
        """로컬 SQLite 파일을 연다. 메모리 DB는 테스트용이다."""
        if path != ':memory:':
            Path(path).parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()  # 여러 ROS 콜백의 DB 접근을 직렬화한다.
        self._db = sqlite3.connect(path, timeout=0.1, check_same_thread=False)
        self._db.execute('PRAGMA synchronous=FULL')  # 전송 전에 디스크 커밋을 마쳐야 한다.
        with self._db:
            self._db.execute(
                'CREATE TABLE IF NOT EXISTS pending_goal ('
                'slot INTEGER PRIMARY KEY CHECK(slot=1), endpoint TEXT NOT NULL, uuid BLOB NOT NULL)')

    def record(self, endpoint: str) -> UUID:
        """보내려는 액션 주소를 저장하고 UUID를 반환한다. 빈 슬롯이 없으면 전송을 막는다."""
        token = uuid4().bytes  # 액션 전송부터 복구까지 같은 UUID를 쓴다.
        with self._lock, self._db:
            self._db.execute('INSERT INTO pending_goal VALUES (1, ?, ?)', (endpoint, token))
        return UUID(uuid=list(token))

    def pending(self):
        """미확인 목표의 액션 주소와 UUID를 반환한다. 비어 있으면 None이다."""
        with self._lock:
            return self._db.execute('SELECT endpoint, uuid FROM pending_goal').fetchone()

    def forget(self, goal_id: UUID) -> None:
        """명시적으로 거부됐거나 종결 응답을 확인한 UUID만 지운다."""
        with self._lock, self._db:
            self._db.execute('DELETE FROM pending_goal WHERE uuid = ?', (bytes(goal_id.uuid),))

    def close(self) -> None:
        """콜백을 멈춘 뒤 DB를 닫는다. 미확인 목표 행은 유지한다."""
        with self._lock:
            self._db.close()
