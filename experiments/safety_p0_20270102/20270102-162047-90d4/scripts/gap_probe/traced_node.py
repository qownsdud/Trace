#!/usr/bin/env python3
"""기존 traced_node.py를 그대로 실행하되, 관제가 비전 상태를 처리한 시각과 감시 주기를 함께 기록한다."""
import json
import os
from pathlib import Path
import runpy
import sys
import time

ORIGINAL = Path(__file__).resolve().parents[4] / 'additional_validation/scripts/traced_node.py'


# 기능: 함수 호출 시각을 사건 파일에 덧붙이고 원래 함수를 그대로 부른다.
def record(cls, name, kind, detail=lambda *_: {}):
    original, sink = getattr(cls, name), open(os.environ['TRACE_EVENTS'], 'a', buffering=1)

    def wrapper(self, *args, **kwargs):
        sink.write(json.dumps({'t': time.monotonic(), 'pid': os.getpid(), 'kind': kind, **detail(*args)}) + '\n')
        return original(self, *args, **kwargs)

    setattr(cls, name, wrapper)


if __name__ == '__main__':
    if sys.argv[1] == 'coordinator':
        from trace_coordinator.coordinator_node import TraceCoordinatorNode as Node
        record(Node, '_on_perception_status', 'perc_status', lambda robot, msg: {
            'robot': robot, 'age': time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9})
        record(Node, '_watchdog_tick', 'watchdog')
    sys.argv[0] = str(ORIGINAL)
    runpy.run_path(str(ORIGINAL), run_name='__main__')
