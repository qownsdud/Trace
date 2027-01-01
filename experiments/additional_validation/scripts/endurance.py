#!/usr/bin/env python3
"""한 스택에서 정상·거절·미발견·중단·장애 복구·길 막힘 미션을 섞어 30회 연속 실행한다(FAKE).

사용법: endurance.py OUT_DIR [미션 수]
"""

import csv
import json
from pathlib import Path
import sys
import threading
import time
import traceback

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from stack import ROBOTS, Stack, usage, violations
from trace_interfaces.msg import MissionUiState, PerceptionStatus, RobotPose, SystemHealth

OUT = Path(sys.argv[1])
TOTAL = int(sys.argv[2]) if len(sys.argv) > 2 else 30
TYPES = ('success', 'reject_success', 'not_found', 'abort', 'fault_resume', 'blocked')


# 기능: 미션 1건을 종류별로 실행하고 결과를 돌려준다.
def mission(s, kind, extra):
    if kind in ('success', 'reject_success', 'fault_resume'):
        s.item('robot1', 'zone_a', 1.0)
    if kind == 'reject_success':
        s.item('robot2', 'zone_b', 2.5)
    if kind == 'fault_resume':
        s.item('robot1', 'zone_c', 1.0)
    if kind == 'blocked':
        s.nav('robot1', 'block_at', 1)
    # 과거 기록(black bag) 재확인으로 빠지지 않게 다른 물품명으로 신고한다.
    res = s.submit(['zone_a', 'zone_b', 'zone_c'] if kind == 'fault_resume' else ['zone_a', 'zone_b'],
                   item='wallet', color='')
    assert res.accepted, res.message
    if kind in ('success', 'reject_success', 'fault_resume'):
        if kind == 'fault_resume':
            s.spin(1.0)
            s.nav('robot2', 'publish_pose', False)
            s.wait(lambda m: m.fc_stage == 'FC-09', 15, '장애')
            restored = s.nav('robot2', 'publish_pose', True)
            # Monitor의 2초 안정화 뒤에 관제의 3초 안정화가 시작되므로 받아질 때까지 다시 요청한다.
            while True:
                s.spin(0.5)
                r = s.control('RESUME')
                if r.success:
                    break
                assert time.monotonic() - restored < 15, r.message
            extra['restore_to_resume_sec'] = round(time.monotonic() - restored, 2)
        s.wait(lambda m: m.has_pending_candidate, 40, '후보')
        if kind == 'reject_success':
            assert s.decide(False).processed
            s.item('robot1', None)  # robot2의 zone_b 물품만 남긴다.
            s.wait(lambda m: m.has_pending_candidate, 40, '두 번째 후보')
        assert s.decide(True).processed
        s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')
        assert s.depart().started
        s.wait(lambda m: m.mission_result == 1, 40, '도착')
        assert s.control('FINISH').success
    elif kind == 'not_found':
        s.wait(lambda m: m.mission_result == 2, 90, '미발견')
        assert s.control('FINISH').success
    elif kind == 'abort':
        s.spin(2.0)
        assert s.control('ABORT').success
        s.spin(1.0)
        assert s.control('FINISH').success
    elif kind == 'blocked':
        s.wait(lambda m: m.mission_result == 3, 30, '길 막힘')
        s.nav('robot1', 'block_at', -1)  # 복귀는 정상으로 끝나게 한다.
    s.idle(90)
    for robot in ROBOTS:
        s.item(robot, None)


# 기능: 미션을 반복 실행하고 잔여 상태와 자원을 기록한다.
def main():
    stack = Stack(OUT, 'endurance', params={'use_health_monitor': True}, monitor=True)
    results, samples, topics = [], [], {}
    stop = threading.Event()
    try:
        with stack as s:
            # 기능: 토픽별 수신 수와 바이트를 세는 콜백을 만든다.
            def count(name, cls, qos):
                topics[name] = [0, 0]

                # 기능: 수신 메시지를 직렬화 길이와 함께 누적한다.
                def got(data):
                    topics[name][0] += 1
                    topics[name][1] += len(data)
                s.node.create_subscription(cls, name, got, qos, raw=True)

            best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            s.ready()
            count('/mission/ui_state', MissionUiState, latched)
            count('/robot1/robot_pose', RobotPose, best)
            count('/robot1/perception/status', PerceptionStatus, best)
            count('/system/health_status', SystemHealth, latched)
            began = time.monotonic()

            # 기능: 프로세스별 CPU·RSS를 주기적으로 모은다.
            def sampler():
                while not stop.is_set():
                    row = {'t': time.monotonic() - began}
                    for key, proc in s.procs.items():
                        row[key] = usage(proc.pid)
                    samples.append(row)
                    stop.wait(1.0)

            thread = threading.Thread(target=sampler, daemon=True)
            thread.start()
            for index in range(TOTAL):
                kind = TYPES[index % len(TYPES)]
                t0, ui_from = time.monotonic(), len(s.ui_log)
                rec = {'index': index + 1, 'type': kind, 'ok': True, 'error': ''}
                try:
                    mission(s, kind, rec)
                except Exception as exc:  # noqa: BLE001
                    rec.update(ok=False, error=f'{type(exc).__name__}: {exc}', trace=traceback.format_exc())
                rec['duration_sec'] = round(time.monotonic() - t0, 2)
                rec['stages'] = [[round(e['t'] - t0, 3), e['fc'], e['result']] for e in s.ui_log[ui_from:]]
                rec['idle_after'] = s.ui.mission_id == '' and s.ui.fc_stage == 'FC-01'
                # 복귀까지 끝난 뒤의 관제 내부 상태로 잔류 데이터를 확인한다.
                mark = time.monotonic()
                try:
                    snap = s.wait_event('snapshot', mark, 40, lambda e: e['state'] == 'IDLE'
                                        and not e['return_job'] and not e['stop_batch'])
                except TimeoutError:
                    s.spin(0.5)
                    snap = s.since(mark, 'snapshot')[-1]
                s.spin(1.0)
                snap = s.since(time.monotonic() - 0.6, 'snapshot')[-1]
                rec['residue'] = {k: snap[k] for k in (
                    'pending_goals', 'stop_batch', 'return_job', 'handover', 'candidate', 'spot',
                    'rejected', 'stop_unconfirmed', 'route_tokens', 'goal_handles', 'service_pending',
                    'action_pending', 'timers')}
                rec['ros_nodes'] = len(s.node.get_node_names())
                rec['rss_mib'] = {k: (usage(p.pid) or {}).get('rss_mib') for k, p in s.procs.items()}
                rec['threads'] = {k: (usage(p.pid) or {}).get('threads') for k, p in s.procs.items()}
                results.append(rec)
                print(f"{rec['index']:02d} {kind:15s} ok={rec['ok']} {rec['duration_sec']}s "
                      f"nodes={rec['ros_nodes']} {rec['error']}", flush=True)
                if not rec['ok']:  # 실패 조건을 남기고 다음 미션을 위해 정리한다.
                    for robot in ROBOTS:
                        s.item(robot, None)
                    if s.ui.mission_id:
                        s.control('ABORT')
                        s.spin(1.5)
                        s.control('FINISH')
                    s.idle(90)
            stop.set()
            thread.join(3)
            wall = time.monotonic() - began
            found = violations(s.read_events())
    finally:
        stop.set()
    summary = {
        'total': len(results), 'ok': sum(r['ok'] for r in results), 'wall_sec': round(wall, 1),
        'violations': found, 'shutdown': stack.shutdown,
        'topics': {k: {'msgs': n, 'hz': round(n / wall, 2), 'bytes_per_sec': round(b / wall, 1)}
                   for k, (n, b) in topics.items()},
    }
    (OUT / 'endurance.json').write_text(json.dumps(
        {'summary': summary, 'missions': results}, ensure_ascii=False, indent=1))
    keys = list(stack.procs)
    with (OUT / 'resources.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t_sec'] + [f'{k}_{m}' for k in keys for m in ('cpu_sec', 'rss_mib', 'threads')])
        for row in samples:
            writer.writerow([round(row['t'], 2)] + [
                (row[k] or {}).get(m, '') for k in keys for m in ('cpu_sec', 'rss_mib', 'threads')])
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
