"""통합 시험 부모가 강제 종료되어도 자신이 띄운 ROS launch 그룹을 정리한다."""

import os
import selectors
import signal
import subprocess
import sys
from time import monotonic, sleep


# 그룹 소속 프로세스의 존재만 확인한다. 권한·기타 오류는 호출자에게 전달한다.
def group_exists(group):
    try:
        os.killpg(group, 0)
    except ProcessLookupError:
        return False
    return True


# 시작한 launch와 자식에게만 신호를 보낸다. launch PID 종료 뒤에도 그룹을 확인한다.
def stop_group(proc):
    group = proc.pid
    for sig, seconds in ((signal.SIGINT, 10), (signal.SIGKILL, 5)):
        if group_exists(group):
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                pass  # 검사 직후 이미 종료된 그룹이다.
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            proc.poll()  # 부모 프로세스를 회수한 뒤 남은 그룹을 확인한다.
            if not group_exists(group):
                return
            sleep(0.05)
    raise RuntimeError(f'시험 launch 프로세스 그룹 {group} 정리 불완전')


# stdin은 pytest가 소유하는 파이프다. 정상 정리 또는 부모 강제 종료 모두 EOF로 전달된다.
def main():
    with selectors.DefaultSelector() as detector:
        detector.register(sys.stdin.buffer, selectors.EVENT_READ)
        proc = subprocess.Popen(sys.argv[1:], stdin=subprocess.DEVNULL, start_new_session=True)
        try:
            while proc.poll() is None:
                if detector.select(timeout=0.25) and not sys.stdin.buffer.read(1):
                    return 0
            return proc.returncode or 1  # 종료 요청 전에 launch가 사라지면 시험 실패다.
        finally:
            stop_group(proc)


if __name__ == '__main__':
    raise SystemExit(main())
