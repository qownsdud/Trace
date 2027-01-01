#!/usr/bin/env python3
"""P1-05: 상태(대기·주행 중·일시정지)와 신호별로 노드가 끝나는지 확인한다(FAKE).

사용법: shutdown.py OUT_DIR
여기서 켠 프로세스 그룹에만 신호를 보내고, 남은 것은 그 PID로 SIGKILL한다.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from stack import Stack, isolate, SHARE, REPO
from rclpy.action import ActionClient
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl
from geometry_msgs.msg import PoseStamped

OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)


# 기능: 프로세스 그룹에 남은 PID 목록.
def members(pgid):
    found = []
    for stat in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = stat.read_text().rsplit(')', 1)[1].split()
        except OSError:
            continue
        if int(fields[2]) == pgid and fields[0] != 'Z':
            found.append(int(stat.parent.name))
    return found


# 기능: 이 시험이 띄운 프로세스 그룹만 강제로 정리한다.
def kill_group(pgid, grace=10.0):
    end = time.monotonic() + grace
    while members(pgid) and time.monotonic() < end:
        time.sleep(0.2)
    left = members(pgid)
    if left:
        os.killpg(pgid, signal.SIGKILL)
        time.sleep(0.5)
    return left


# 기능: 가짜 주행 노드 하나를 원하는 상태로 만든 뒤 신호를 보내 끝나는지 본다.
def fake_nav_case(state, how, trial):
    stack = Stack(OUT / 'nodes', f'{state}-{how}-{trial}', domain=90)
    with stack as s:
        s.ready()
        # 스택에서 robot1 주행 노드만 시험 대상으로 삼는다.
        proc = s.procs['fake_nav_robot1']
        if state != 'idle':
            client = ActionClient(s.node, ExecuteRoute, '/robot1/execute_route')
            assert client.wait_for_server(10)
            goal = ExecuteRoute.Goal(mission_id='SHUT', task_type=1, zone_ids=['zone_a'])
            pose = PoseStamped()
            pose.header.frame_id, pose.pose.position.x, pose.pose.orientation.w = 'map', 20.0, 1.0
            goal.waypoints = [pose]
            s.nav('robot1', 'travel_sec', 60.0)
            future = client.send_goal_async(goal)
            s.executor.spin_until_future_complete(future, timeout_sec=10)
            assert future.result().accepted
            s.spin(1.0)
            if state == 'paused':
                nav = s.node.create_client(NavControl, '/robot1/nav_control')
                assert nav.wait_for_service(5)
                reply = nav.call_async(NavControl.Request(command=0, reason='shutdown test'))
                s.executor.spin_until_future_complete(reply, timeout_sec=10)
                assert reply.result().success, reply.result().message
        sig = {'sigint': [signal.SIGINT], 'sigint2': [signal.SIGINT, signal.SIGINT], 'sigterm': [signal.SIGTERM]}[how]
        began = time.monotonic()
        for index, item in enumerate(sig):
            if index:
                time.sleep(0.05)
            os.killpg(proc.pid, item)
        try:
            proc.wait(10)
            hung = False
        except subprocess.TimeoutExpired:
            hung = True
        took = round(time.monotonic() - began, 2)
        threads = len(list(Path(f'/proc/{proc.pid}/task').iterdir())) if hung else 0
        term_ignored = None
        if hung:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(5)
                term_ignored = False
            except subprocess.TimeoutExpired:
                term_ignored = True
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(5)
    return {'state': state, 'signal': how, 'trial': trial, 'hung_10s': hung, 'exit_sec': None if hung else took,
            'threads_when_hung': threads, 'sigterm_after_ignored': term_ignored, 'returncode': proc.returncode}


# 기능: ros2 launch 전체 스택에 SIGINT를 보낸다. idle 또는 후보 확인(두 로봇 일시정지) 상태.
def launch_case(state, trial):
    env = isolate(91)
    log = (OUT / f'launch-{state}-{trial}.log').open('w')
    command = ['ros2', 'launch', 'trace_bringup', 'central_system.launch.py', 'use_coordinator:=true',
               'use_fake_navigation:=true', 'use_fake_perception:=true', 'scenario:=robot1_finds',
               f'patrol_db_path:={OUT / "launch.sqlite3"}']
    proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    probe = Stack(OUT / 'nodes', f'launch-probe-{state}-{trial}', domain=91)
    probe._driver()
    probe.missions = []
    try:
        probe.ready(40)
        if state == 'paused':
            probe.submit(['zone_a', 'zone_b', 'zone_c'])
            probe.wait(lambda m: m.has_pending_candidate, 30, '후보')
            probe.spin(1.0)
        before = len(members(proc.pid))
        os.killpg(proc.pid, signal.SIGINT)
        left = kill_group(proc.pid, 25.0)
        proc.wait(5)
    finally:
        probe.executor.shutdown()
        probe.node.destroy_node()
        import rclpy
        rclpy.try_shutdown(context=probe.context)
        if members(proc.pid):
            os.killpg(proc.pid, signal.SIGKILL)
    return {'state': state, 'signal': 'launch-group-sigint', 'trial': trial, 'processes': before,
            'left_after_25s': len(left)}


results = []
for state in ('idle', 'driving', 'paused'):
    for how in ('sigint', 'sigint2', 'sigterm'):
        for trial in (1, 2, 3):
            try:
                results.append(fake_nav_case(state, how, trial))
            except Exception as exc:  # noqa: BLE001
                results.append({'state': state, 'signal': how, 'trial': trial, 'error': repr(exc)})
            print(results[-1], flush=True)
            (OUT / 'shutdown.json').write_text(json.dumps(results, indent=1))
for state in ('idle', 'paused'):
    for trial in (1, 2, 3):
        try:
            results.append(launch_case(state, trial))
        except Exception as exc:  # noqa: BLE001
            results.append({'state': state, 'signal': 'launch-group-sigint', 'trial': trial, 'error': repr(exc)})
        print(results[-1], flush=True)
        (OUT / 'shutdown.json').write_text(json.dumps(results, indent=1))
