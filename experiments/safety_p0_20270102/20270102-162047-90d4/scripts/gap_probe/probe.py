#!/usr/bin/env python3
"""관제를 짧게 멈췄다 깨울 때 비전 상태가 언제 처리되는지 본다(FAKE, 측정만).

사용법: probe.py OUT_DIR DOMAIN NAME
"""
import json
import os
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT / 'experiments/additional_validation/scripts'))
import stack  # noqa: E402

stack.HERE = Path(__file__).resolve().parent  # 수신 시각을 더 기록하는 실행기를 쓴다.
out, domain, name = Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
with stack.Stack(out, name, domain=domain) as s:
    s.ready()
    for robot in stack.ROBOTS:
        s.nav(robot, 'travel_sec', 60.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    s.spin(2.0)
    begin = time.monotonic()
    wakes = []
    for _ in range(3):
        os.killpg(s.procs['coordinator'].pid, signal.SIGSTOP)
        time.sleep(1.0)
        os.killpg(s.procs['coordinator'].pid, signal.SIGCONT)
        wakes.append(round(time.monotonic() - begin, 3))
        s.spin(1.0)
    events = s.read_events()
rows = [{**e, 't': round(e['t'] - begin, 3)} for e in events
        if e['t'] >= begin - 2.5 and e['kind'] in ('perc_status', 'watchdog', 'fault')]
fault = next((e for e in rows if e['kind'] == 'fault'), None)
last = {r: max((e['t'] for e in rows if e['kind'] == 'perc_status' and e['robot'] == r
                and (fault is None or e['t'] <= fault['t'])), default=None) for r in stack.ROBOTS}
(out / f'{name}.gap.json').write_text(json.dumps({'wakes': wakes, 'fault': fault, 'last_status': last, 'rows': rows}, indent=1))
print(name, 'wakes', wakes, 'fault', fault and (fault['t'], fault['detail'][:60]), 'last_status', last)
for robot in stack.ROBOTS:
    print(' ', robot, [(e['t'], round(e['age'], 2)) for e in rows if e['kind'] == 'perc_status' and e['robot'] == robot])
