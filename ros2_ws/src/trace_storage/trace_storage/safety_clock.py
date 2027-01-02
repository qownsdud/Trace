"""안전 근거에 사용할 ROS 시계의 연속성을 검사하고 불신 상태를 보존한다."""

from contextlib import closing
from pathlib import Path
import sqlite3
from threading import Lock
import time


# 단조 시계와 ROS 시계의 진행 차이 허용폭이다. 양쪽 장비의 동기화 오차와 별개다.
CLOCK_CONTINUITY_NS = 50_000_000
# 기존 운용 조건인 발행자와 수신자 사이 최대 시계 차이다.
PUBLISHER_SKEW_NS = 50_000_000
# 두 사건 사이 로컬 시계 오차(양끝 각 50 ms)와 발행자 오차를 모두 반영한다.
RECEIPT_ORDER_MARGIN_NS = 2 * CLOCK_CONTINUITY_NS + PUBLISHER_SKEW_NS
STAMP_ORDER_MARGIN_NS = 2 * CLOCK_CONTINUITY_NS + 2 * PUBLISHER_SKEW_NS


class SafetyClock:
    """연속성을 잃으면 새 발행 구간을 증명할 때까지 시각 근거를 차단한다.

    운영 경로는 SQLite에 첫 ROS·단조 시각 차이와 차단 상태를 저장한다.
    같은 Linux 부팅의 프로세스 재시작은 복구로 보지 않는다. 저장소 오류도 차단한다.
    """

    def __init__(self, path=None, *, steady_ns=time.monotonic_ns):
        """선택적인 상태 파일과 단조 시계를 받는다. 파일 없는 모드는 시험용이다."""
        self._path = Path(path) if path is not None else None
        self._steady_ns = steady_ns
        self._lock = Lock()
        self._offset = None  # 단조 시계를 ROS 시각으로 환산하는 첫 기준
        self._high = 0  # 연속 구간에서 읽은 가장 큰 ROS 시각
        self._blocked = False
        self._boot = None
        if self._path is not None:
            try:
                self._boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
                self._path.parent.mkdir(parents=True, exist_ok=True)
                with closing(self._connect()) as db, db:
                    db.execute(
                        'CREATE TABLE IF NOT EXISTS clock_state ('
                        'id INTEGER PRIMARY KEY CHECK(id=1), boot TEXT, offset INTEGER, blocked INTEGER)')
                    db.execute('INSERT OR IGNORE INTO clock_state VALUES (1, ?, NULL, 0)', (self._boot,))
                    boot, self._offset, blocked = db.execute(
                        'SELECT boot, offset, blocked FROM clock_state WHERE id=1').fetchone()
                self._blocked = bool(blocked) or boot != self._boot
            except (OSError, sqlite3.Error):
                self._blocked = True  # 읽을 수 없는 저장소를 새 정상 세션으로 해석하지 않는다.

    def _connect(self):
        """상태를 읽거나 기록할 때만 짧게 쓰는 동기 SQLite 연결을 반환한다."""
        db = sqlite3.connect(self._path, timeout=0.1)
        db.execute('PRAGMA synchronous=FULL')
        return db

    def _block_locked(self):
        """메모리부터 차단하고 가능한 경우 디스크에 같은 상태를 남긴다."""
        self._blocked = True
        if self._path is not None:
            try:
                with closing(self._connect()) as db, db:
                    db.execute('UPDATE clock_state SET blocked=1 WHERE id=1')
            except sqlite3.Error:
                pass  # 파일 오류가 있어도 이 프로세스에서 정지·복구 근거를 허용하지 않는다.

    def invalidate(self):
        """ROS 시각 역행 또는 시각 출처 변경 알림을 받아 차단한다."""
        with self._lock:
            if not self._blocked:
                self._block_locked()

    def observe(self, ros_ns: int) -> bool:
        """ROS 시각이 기존 연속 구간에 속하는지 반환한다. 높은 숫자가 다시 와도 차단은 유지한다."""
        with self._lock:
            if self._blocked:
                return False
            if ros_ns <= 0:
                self._block_locked()  # 원점에 있는 시계는 이전 발행 구간과 구별할 수 없다.
                return False
            offset = ros_ns - self._steady_ns()
            if self._offset is None:
                # 첫 기준을 저장한 뒤에만 메시지를 정지나 장애 해제 근거로 사용한다.
                self._offset = offset
                if self._path is not None:
                    try:
                        with closing(self._connect()) as db, db:
                            db.execute('UPDATE clock_state SET offset=? WHERE id=1 AND offset IS NULL',
                                       (offset,))
                            self._offset, blocked = db.execute(
                                'SELECT offset, blocked FROM clock_state WHERE id=1').fetchone()
                        if blocked:
                            self._blocked = True
                            return False
                    except sqlite3.Error:
                        self._block_locked()
                        return False
            if ros_ns < self._high or abs(offset - self._offset) > CLOCK_CONTINUITY_NS:
                self._block_locked()
                return False
            self._high = ros_ns
            return True
