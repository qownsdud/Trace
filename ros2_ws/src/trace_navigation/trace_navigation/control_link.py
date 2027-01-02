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

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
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
                 clock: Callable[[], float] = time.monotonic):
        """관제 상태 토픽을 전용 노드와 스레드에서 구독한다.

        입력: 주행 노드(None이면 구독하지 않음), 단절 제한 시간(초, 양의 유한값), 단조 시계.
        주의: 주행 노드의 실행기에서 함께 구독하면 안 된다. 관제는 상태를 발행한 직후 STOP을 보내는데,
              한 실행기에 두 메시지가 겹치면 NavControl 처리가 최대 0.1초쯤 늦어졌다(FAKE 측정).
              끝낼 때는 `close()`를 불러 스레드를 정리한다.
        """
        self._timeout_sec = float(timeout_sec)
        if not math.isfinite(self._timeout_sec) or self._timeout_sec <= 0.0:
            raise ValueError('control_link_timeout_sec는 0보다 큰 유한값이어야 합니다.')  # 감시를 몰래 끄지 못하게 함
        self._clock = clock
        self._lock = threading.Lock()  # 구독 콜백과 실행 스레드의 동시 접근 보호
        self._last_signal: Optional[float] = None  # 마지막 관제 신호의 단조 시각(초)
        self._route_start = 0.0  # 현재 경로를 수락한 단조 시각(초)
        self._required = False  # 현재 경로가 관제 형식의 미션인지
        self._node = None  # 구독 전용 노드
        self._executor = None
        self._thread = None
        self._failure = ''  # 감시 스레드가 멈춘 이유. 한 번 멈추면 노드를 다시 켜야 함
        if node is not None:
            qos = QoSProfile(  # VOLATILE 구독은 기존 TRANSIENT_LOCAL 발행과 호환되고 과거 저장분을 받지 않음
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._node = rclpy.create_node(  # 전역 이름 변경이 노드 이름에 적용되지 않게 함
                f'{node.get_name()}_control_link', namespace=node.get_namespace(), context=node.context,
                use_global_arguments=False, enable_rosout=False, start_parameter_services=False)
            self._node.create_subscription(  # 토픽 이름 변경은 주행 노드 기준으로 적용
                MissionUiState, node.resolve_topic_name(CONTROL_LINK_TOPIC), self.on_signal, qos,
                raw=True)  # 내용을 쓰지 않아 역직렬화하지 않음
            self._executor = SingleThreadedExecutor(context=node.context)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name='control_link', daemon=True)
            self._thread.start()

    def _spin(self) -> None:
        """구독 콜백을 처리한다. 예외로 멈추면 이유를 남겨 모든 경로를 정지시킨다."""
        try:
            self._executor.spin()
        except ExternalShutdownException:  # 바깥에서 통신을 닫음
            pass
        except Exception as exc:  # 감시할 수 없으면 관제가 살아 있다고 볼 수 없음
            self._failure = f'관제 감시 스레드가 오류로 멈췄습니다: {exc!r}'

    def failure(self) -> str:
        """감시 스레드가 오류로 멈췄으면 이유를, 아니면 빈 문자열을 반환한다."""
        return self._failure

    def close(self) -> None:
        """구독 스레드와 노드를 정리한다. 통신을 닫기 전에 부르며 여러 번 불러도 된다."""
        if self._node is None:
            return
        self._executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=1.0)
        self._node.destroy_node()
        self._node = None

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
        """현재 경로에서 관제 연결이 끊겼으면 이유를, 아니면 빈 문자열을 반환한다.

        주의: 감시 스레드가 죽으면 관제가 나타나도 알 수 없으므로 감시 대상이 아니던 경로도 단절로 본다.
        """
        if self._failure:
            return self._failure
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
