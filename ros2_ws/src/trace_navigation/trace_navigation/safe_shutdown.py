"""SIGINT·SIGTERM을 받으면 통신을 살려 둔 채 로봇을 먼저 멈추고 노드를 끝낸다.

rclpy 기본 신호 처리는 신호 즉시 통신을 닫아 Nav2 취소 응답과 odom을 받을 수 없다.
그래서 호출자는 `SignalHandlerOptions.NO`로 초기화하고, 여기서 신호를 받아 순서대로 종료한다.
"""
import os
import signal
import sys
import threading
import time
from typing import Callable, Optional, Tuple

from rclpy.executors import ExternalShutdownException

# 정지 확인에 쓰는 전체 시간(초). ros2 launch 기본값은 SIGINT 5초 뒤 SIGTERM, 다시 5초 뒤 SIGKILL이므로
# 강제 종료(10초)보다 먼저 끝나도록 정했다. 실물 로봇의 정지 시간을 잰 값은 아니다.
SAFE_STOP_TIMEOUT_SEC = 7.0
RESULT_FLUSH_SEC = 0.3  # 경로 결과 응답을 관제로 보낼 시간(초)
EXIT_NODE_ERROR = 1  # 콜백 예외로 종료
EXIT_STOP_UNCONFIRMED = 3  # 정지를 확인하지 못한 종료


def run_until_shutdown(
    executor,
    safe_stop: Optional[Callable[[float], Tuple[bool, str]]],
    logger,
) -> Tuple[int, Optional[BaseException]]:
    """종료 신호가 올 때까지 실행기를 돌리고, 신호가 오면 정지를 확인한 뒤 실행기를 끝낸다.

    입력: 노드를 등록한 실행기, 정지 함수(제한 시간 -> (확인 여부, 설명), 없으면 None), 로거.
    출력: `(종료 코드, 실행 중 난 예외)`. 정상 0, 콜백 예외 1, 정지 미확인 3.
    주의:
    - 메인 스레드에서 호출해야 한다(Python 신호 처리 제약). 두 번째 신호가 와도 정지 절차를 건너뛰지 않는다.
    - 정지를 확인하지 못하면 남은 스레드가 종료를 막지 않도록 프로세스를 오류 코드로 즉시 끝낸다.
    """
    requested = threading.Event()  # 종료 요청
    finished = threading.Event()  # 실행기 스레드를 끝내도 됨
    failures = []  # 콜백에서 난 첫 예외

    def spin() -> None:
        """예외가 나도 정지 절차가 끝날 때까지 콜백 처리를 이어 간다."""
        while not finished.is_set():
            try:
                executor.spin()
                return  # 정상 종료
            except ExternalShutdownException:  # 바깥에서 통신을 닫음
                requested.set()
                return
            except BaseException as exc:  # noqa: B902  어떤 예외든 로봇을 먼저 멈춰야 함
                if not failures:
                    failures.append(exc)
                requested.set()

    previous = {  # 두 신호 모두 종료 요청만 기록
        number: signal.signal(number, lambda *_: requested.set())
        for number in (signal.SIGINT, signal.SIGTERM)
    }
    thread = threading.Thread(target=spin, name='ros_spin', daemon=True)
    thread.start()
    try:
        while not requested.wait(0.2):  # 짧게 깨어나 신호 처리 기회를 줌
            pass
        code = EXIT_NODE_ERROR if failures else 0
        if failures:  # 정지 미확인으로 바로 끝나더라도 원인을 남김
            logger.error(f'콜백 예외로 종료합니다: {failures[0]!r}')
        if safe_stop is not None:
            try:
                stopped, message = safe_stop(SAFE_STOP_TIMEOUT_SEC)
            except Exception as exc:  # 정지 절차의 예외도 미확인으로 처리
                stopped, message = False, f'정지 처리 예외: {exc}'
            if stopped:
                logger.info(f'종료 전 정지를 확인했습니다: {message}')
                time.sleep(RESULT_FLUSH_SEC)
            else:
                logger.error(f'정지를 확인하지 못한 채 종료합니다. 로봇을 직접 확인하세요: {message}')
                sys.stdout.flush()
                sys.stderr.flush()
                os._exit(EXIT_STOP_UNCONFIRMED)
        finished.set()
        executor.shutdown(timeout_sec=3.0)  # 진행 중인 콜백이 끝날 시간을 줌
        thread.join(timeout=3.0)
        return code, failures[0] if failures else None
    finally:
        finished.set()
        for number in previous:  # 정리하는 중에 신호가 더 와도 끝까지 정리
            signal.signal(number, signal.SIG_IGN)
