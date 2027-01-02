"""관제가 살아 있는지 감시한다. 새 통신 계약을 만들지 않고 기존 `/mission/ui_state`를 생존 신호로 쓴다.

근거:
- 관제는 `/mission/ui_state`를 4Hz로 계속 발행한다(`RELIABLE + TRANSIENT_LOCAL`). 내용은 읽지 않고 수신 시각만 쓴다.
- 제한 시간 3.0초는 관제가 로봇 신호의 끊김을 판단하는 `READY_FRESH_SEC=3.0`과 같은 값이며 4Hz 기준 12회 누락이다.
  실제 무선망에서 잰 값이 아니므로 현장에서 바꿀 때는 수신 간격을 측정하고 기록한다.
"""
import math
import threading
import time
from typing import Callable, Optional

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.msg import MissionUiState

CONTROL_LINK_TIMEOUT_SEC = 3.0  # 관제 신호가 이 시간(초) 넘게 없으면 단절로 본다
CONTROL_LINK_TOPIC = '/mission/ui_state'  # 기존 관제 상태 토픽
COORDINATOR_MISSION_PREFIX = 'MIS-'  # 관제가 만드는 미션 ID의 앞부분


class ControlLinkMonitor:
    """한 경로를 실행하는 동안 관제 신호가 끊겼는지 판단한다.

    주의: 관제 없이 경로를 보내는 기존 시험 도구가 있으므로, 관제가 보냈다는 근거가 있는 경로만 감시한다.
    근거는 (1) 관제 형식의 미션 ID 또는 (2) 경로 시작 직전이나 실행 중에 받은 관제 신호다.
    """

    def __init__(self, node, timeout_sec: float = CONTROL_LINK_TIMEOUT_SEC,
                 callback_group=None, clock: Callable[[], float] = time.monotonic):
        """관제 상태 토픽을 구독한다.

        입력: ROS 2 노드(None이면 구독하지 않음), 단절 제한 시간(초, 양의 유한값), 콜백 그룹, 단조 시계.
        """
        self._timeout_sec = float(timeout_sec)
        if not math.isfinite(self._timeout_sec) or self._timeout_sec <= 0.0:
            raise ValueError('control_link_timeout_sec는 0보다 큰 유한값이어야 합니다.')  # 감시를 몰래 끄지 못하게 함
        self._clock = clock
        self._lock = threading.Lock()  # 구독 콜백과 실행 스레드의 동시 접근 보호
        self._last_signal: Optional[float] = None  # 마지막 관제 신호의 단조 시각(초)
        self._route_start = 0.0  # 현재 경로를 수락한 단조 시각(초)
        self._required = False  # 현재 경로가 관제 형식의 미션인지
        self._subscription = None
        if node is not None:
            qos = QoSProfile(  # VOLATILE 구독은 기존 TRANSIENT_LOCAL 발행과 호환되고 과거 저장분을 받지 않음
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._subscription = node.create_subscription(
                MissionUiState, CONTROL_LINK_TOPIC, self.on_signal, qos,
                callback_group=callback_group, raw=True)  # 내용을 쓰지 않아 역직렬화하지 않음

    def on_signal(self, _message=None) -> None:
        """관제 신호를 받은 시각을 기록한다."""
        with self._lock:
            self._last_signal = self._clock()

    def start_route(self, mission_id: str) -> None:
        """새 경로를 수락할 때 호출한다. 이 시각부터 감시 여부와 단절을 판단한다."""
        with self._lock:
            self._route_start = self._clock()
            self._required = mission_id.startswith(COORDINATOR_MISSION_PREFIX)

    def lost_reason(self) -> str:
        """현재 경로에서 관제 연결이 끊겼으면 이유를, 아니면 빈 문자열을 반환한다."""
        with self._lock:
            now, last = self._clock(), self._last_signal
            start, required = self._route_start, self._required
        # 수락 직전까지 신호가 왔거나 실행 중에 신호를 받았으면 관제가 있는 환경이다.
        seen = last is not None and last >= start - self._timeout_sec
        if not (seen or required):  # 관제 없이 쓰는 시험 도구의 경로
            return ''
        # 신호를 한 번도 못 받은 관제 미션은 수락 시각부터 센다(토픽 연결 시간을 줌).
        age = now - max(start, last if last is not None else start)
        if age <= self._timeout_sec:
            return ''
        return f'관제 신호가 {age:.1f}초 동안 없습니다.'
