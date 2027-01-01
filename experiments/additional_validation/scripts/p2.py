#!/usr/bin/env python3
"""P2: Monitor 제한 시간 3조건의 감지·복구·오탐, 계측 부하, 일시정지 종료 멈춤의 스택 덤프(FAKE).

사용법: p2.py OUT_DIR [sensitivity overhead hangdump]
"""

import csv
import json
import os
from pathlib import Path
import signal
import sys
import time

from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from stack import ROBOTS, Stack, usage
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import SystemHealth
from trace_interfaces.srv import NavControl
from geometry_msgs.msg import PoseStamped

OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)


# 기능: 제한 시간별 감지·복구 시간과 정상 구간 오탐을 잰다.
def sensitivity():
    rows, false_alarm = [], []
    for limit in (2.0, 3.0, 4.0):  # heartbeat_timeout_sec와 camera_timeout_sec를 함께 바꾼다.
        with Stack(OUT / 'nodes', f'sens-{limit:g}', monitor=True,
                   monitor_params={'heartbeat_timeout_sec': limit, 'camera_timeout_sec': limit}) as s:
            seen = []
            latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            s.node.create_subscription(
                SystemHealth, '/system/health_status',
                lambda m: seen.append((time.monotonic(), m.robot_id, int(m.severity), m.error_code)), latched)
            s.ready()
            s.spin(8.0)
            mark = time.monotonic()
            s.spin(60.0)  # 정상 신호 구간
            window = [x for x in seen if x[0] >= mark]
            false_alarm.append({'limit_sec': limit, 'window_sec': 60, 'messages': len(window),
                                'critical': sum(x[2] == SystemHealth.SEVERITY_CRITICAL for x in window),
                                'warn': sum(x[2] == SystemHealth.SEVERITY_WARN for x in window)})
            print(false_alarm[-1], flush=True)
            for fault in ('pose', 'camera'):
                for trial in (1, 2, 3):
                    inject = (lambda v: s.nav('robot1', 'publish_pose', v)) if fault == 'pose' else (
                        lambda v: s.perc('robot1', 'publish_status', v))
                    s.spin(3.0 + 0.27 * trial)
                    t0 = inject(False)
                    detect = recover = None
                    end = t0 + 15
                    while time.monotonic() < end and detect is None:
                        s.spin(0.02)
                        detect = next((x for x in seen if x[0] > t0 and x[1] == 'robot1'
                                       and x[2] == SystemHealth.SEVERITY_CRITICAL), None)
                    s.spin(1.0)
                    t1 = inject(True)
                    end = t1 + 15
                    while time.monotonic() < end and recover is None:
                        s.spin(0.02)
                        recover = next((x for x in seen if x[0] > t1 and x[1] == 'robot1'
                                        and x[2] == SystemHealth.SEVERITY_OK), None)
                    rows.append({'limit_sec': limit, 'fault': fault, 'trial': trial,
                                 'detect_sec': round(detect[0] - t0, 3) if detect else '',
                                 'error_code': detect[3] if detect else '',
                                 'recover_sec': round(recover[0] - t1, 3) if recover else ''})
                    print(rows[-1], flush=True)
    (OUT / 'sensitivity.json').write_text(json.dumps({'faults': rows, 'normal': false_alarm}, indent=1))
    with (OUT / 'sensitivity.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)


# 기능: 계측을 켠 경우와 끈 경우의 CPU·RSS를 잰다.
def overhead():
    rows = []
    for trial in (1, 2, 3):
        for plain in (False, True):
            if plain:
                os.environ['TRACE_PLAIN'] = '1'
            else:
                os.environ.pop('TRACE_PLAIN', None)
            with Stack(OUT / 'nodes', f'overhead-{"plain" if plain else "traced"}-{trial}') as s:
                for r in ROBOTS:
                    s.nav(r, 'travel_sec', 120.0)
                s.ready()
                s.submit(['zone_a', 'zone_b'])
                s.spin(3.0)
                a = {k: usage(p.pid) for k, p in s.procs.items()}
                t = time.monotonic()
                s.spin(30.0)
                b = {k: usage(p.pid) for k, p in s.procs.items()}
                dt = time.monotonic() - t
                for k in a:
                    rows.append({'trial': trial, 'plain': plain, 'process': k,
                                 'cpu_percent': round(100 * (b[k]['cpu_sec'] - a[k]['cpu_sec']) / dt, 2),
                                 'rss_mib': b[k]['rss_mib']})
                s.control('ABORT')
                s.spin(1.0)
    os.environ.pop('TRACE_PLAIN', None)
    with (OUT / 'overhead.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    for plain in (False, True):
        v = [r['cpu_percent'] for r in rows if r['plain'] == plain and r['process'] == 'coordinator']
        print('coordinator cpu%', 'plain' if plain else 'traced', v, flush=True)


# 기능: 일시정지 중 종료 신호를 보내 멈춘 스택을 남긴다.
def hangdump():
    with Stack(OUT / 'nodes', 'hangdump') as s:
        s.ready()
        client = ActionClient(s.node, ExecuteRoute, '/robot1/execute_route')
        assert client.wait_for_server(10)
        pose = PoseStamped()
        pose.header.frame_id, pose.pose.position.x, pose.pose.orientation.w = 'map', 20.0, 1.0
        s.nav('robot1', 'travel_sec', 60.0)
        future = client.send_goal_async(ExecuteRoute.Goal(mission_id='HANG', task_type=1, zone_ids=['zone_a'], waypoints=[pose]))
        s.executor.spin_until_future_complete(future, timeout_sec=10)
        s.spin(1.0)
        nav = s.node.create_client(NavControl, '/robot1/nav_control')
        assert nav.wait_for_service(5)
        reply = nav.call_async(NavControl.Request(command=0, reason='hang dump'))
        s.executor.spin_until_future_complete(reply, timeout_sec=10)
        proc = s.procs['fake_nav_robot1']
        os.killpg(proc.pid, signal.SIGINT)
        time.sleep(3)
        alive = proc.poll() is None
        if alive:
            os.killpg(proc.pid, signal.SIGUSR1)
            time.sleep(1)
            os.killpg(proc.pid, signal.SIGKILL)
        print('hung', alive, flush=True)


for name in sys.argv[2:]:
    globals()[name]()
