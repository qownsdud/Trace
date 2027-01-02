#!/usr/bin/env python3
"""수정한 안전 처리를 FAKE 전체 스택(관제 1, 가짜 주행 2, 가짜 비전 2)에서 장애를 주입해 확인한다.

사용법: p0_scenarios.py OUT_DIR DOMAIN [시나리오 ...]
기존 additional_validation 도구를 그대로 가져다 쓴다. 실물 로봇, 실제 Nav2와 카메라는 쓰지 않는다.
판정: 모든 조건이 참이고 기존 안전 불변식 위반이 0건이며 모든 프로세스가 스스로 0으로 끝나야 통과다.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'experiments/additional_validation/scripts'))
from scenarios import Checks, cleanup, goals  # noqa: E402  기존 판정 도구
from stack import HERE, ROBOTS, Stack, violations  # noqa: E402  기존 FAKE 스택
from trace_interfaces.msg import DetectionEvent  # noqa: E402
from trace_interfaces.srv import SetPerceptionMode  # noqa: E402

PAUSE, RESUME, STOP = 0, 1, 2
FAILED = 3  # ExecuteRoute.Result.STATUS_FAILED
LINK_SEC = 3.0  # 제품의 관제 단절 제한(초)
LINK_MAX = LINK_SEC + 1.0  # 마지막 신호 간격 0.25초, 폴링 0.05초, 기록 시간을 더한 상한(초)
REPLY_SEC = 15.0  # 관제의 정지 응답 제한(초)
SCENARIOS = {}


# 기능: 시나리오 함수를 이름으로 등록한다.
def scenario(fn):
    SCENARIOS[fn.__name__] = fn
    return fn


# 기능: 두 로봇을 오래 걸리는 탐색 경로로 출발시킨다. 출력: 주행 시작 뒤의 시각.
def drive(s, sec=60.0):
    for robot in ROBOTS:
        s.nav(robot, 'travel_sec', sec)
    assert s.submit(['zone_a', 'zone_b', 'zone_c']).accepted
    began = time.monotonic() - 5
    for robot in ROBOTS:
        s.wait_event('route_start', began, 10, lambda e, r=robot: e['robot'] == r)
    s.spin(1.0)


# 기능: 로봇마다 t 이후 첫 경로 종료 사건을 기다린다.
def ends(s, t, timeout=8):
    return [s.wait_event('route_end', t, timeout, lambda e, r=r: e['robot'] == r) for r in ROBOTS]


# 기능: 후보 화면까지 진행한다. robot1이 물품을 본다.
def candidate(s):
    drive(s)
    s.item('robot1', 'zone_a', 0.5)
    s.wait(lambda m: m.has_pending_candidate, 30, '후보')


# 기능: 수락된 Goal마다 그 로봇의 단절 이후 STOP 성공이 먼저 있었는지 확인한다.
def moved_without_stop(events, t):
    bad = []
    for goal in goals(events, t):
        stops = [e for e in events if e['kind'] == 'nav_done' and e['robot'] == goal['robot']
                 and e['command'] == STOP and e['ok'] and t <= e['t'] <= goal['t']]
        if not stops:
            bad.append(goal)
    return bad


# 기능: 관제를 강제 종료하고 정지, 재시작 뒤 자동 출발 없음, 명시적 정지 뒤 복구를 확인한다.
@scenario
def link_kill_driving(s, c):
    drive(s)
    plan = s.procs['coordinator'].args
    env = dict(os.environ, TRACE_EVENTS=str(s.event_path), TRACE_PATROL_DB=s.db)
    t = time.monotonic()
    os.killpg(s.procs['coordinator'].pid, signal.SIGKILL)
    s.procs.pop('coordinator').wait(5)
    done = ends(s, t)
    took = [round(e['t'] - t, 2) for e in done]
    c.add('LINK-1', '주행 중 관제 종료: 제한 시간 안에 두 로봇 정지, 경로 실패',
          all(e['status'] == FAILED for e in done) and max(took) <= LINK_MAX, stop_sec=took)
    s.ui = None  # 이전 관제의 화면 상태를 버린다.
    s.procs['coordinator'] = subprocess.Popen(plan, env=env, stdout=s.log, stderr=subprocess.STDOUT,
                                              start_new_session=True)
    back = time.monotonic()
    s.ready()
    s.spin(3.0)
    ev = s.since(back)
    c.add('LINK-2', '관제 재시작 뒤 자동 재개와 새 주행 0건',
          not goals(ev, back) and not [e for e in ev if e['kind'] == 'nav_recv' and e['command'] == RESUME])
    sent = time.monotonic()
    first = s.submit(['zone_a'])
    s.wait(lambda m: m.mission_result == 3 or m.fc_stage == 'FC-09', 20, '첫 요청 실패 표시')
    rejected = goals(s.since(sent), sent, accepted=False)
    s.expected = [f"중복/거절 Goal: {e['robot']} task={e['task']}" for e in rejected]  # 의도한 거부
    c.add('LINK-3', '정지 확인 전 첫 Goal은 거부되고 관제가 STOP을 보냄',
          first.accepted and len(rejected) >= 1, rejected=len(rejected))
    cleanup(s)
    c.add('LINK-4', '단절 뒤 수락된 모든 Goal보다 먼저 STOP 성공이 있음',
          not moved_without_stop(s.read_events(), t))
    for robot in ROBOTS:
        s.nav(robot, 'travel_sec', 1.0)
    again = time.monotonic()
    assert s.submit(['zone_a']).accepted
    end = s.wait_event('route_end', again, 30, lambda e: e['task'] == 1)  # 먼저 취소되는 도크 복귀는 제외
    c.add('LINK-5', '정지 확인 뒤 새 미션은 정상 주행', end['status'] == 0, status=end['status'])
    cleanup(s)


# 기능: 관제를 SIGSTOP으로 멈췄다가 되살린다. 일시정지 중인 로봇도 경로를 끝내고 재개하지 않아야 한다.
@scenario
def link_freeze_paused(s, c):
    candidate(s)
    began = time.monotonic() - 3
    for robot in ROBOTS:
        s.wait_event('nav_done', began, 5, lambda e, r=robot: e['robot'] == r and e['command'] == PAUSE)
    t = time.monotonic()
    os.killpg(s.procs['coordinator'].pid, signal.SIGSTOP)
    try:
        done = ends(s, t)
    finally:
        os.killpg(s.procs['coordinator'].pid, signal.SIGCONT)
    took = [round(e['t'] - t, 2) for e in done]
    c.add('LINK-6', '일시정지 중 관제 멈춤: 경로 실패로 종료',
          all(e['status'] == FAILED for e in done) and max(took) <= LINK_MAX, stop_sec=took)
    s.spin(4.0)
    ev = s.since(t)
    resumed = [e for e in ev if e['kind'] == 'nav_done' and e['command'] == RESUME and e['ok']]
    c.add('LINK-7', '관제가 돌아와도 재개 0건, STOP 없는 출발 0건',
          not resumed and not moved_without_stop(s.read_events(), t), status=s.ui.status_message)
    cleanup(s)


# 기능: 제한 시간보다 짧은 멈춤은 주행을 끊지 않는다(오판 방지).
# 주의: 관제 자신도 깨어난 뒤 1Hz 비전 신호가 3초 넘게 비면 장애로 멈추므로 여기서는 1.0초만 멈춘다.
#       관제를 얼리지 않는 2.0초 끊김은 test_navigation_process.py에서 확인한다.
@scenario
def link_short_gap(s, c):
    drive(s)
    t = time.monotonic()
    for _ in range(3):
        os.killpg(s.procs['coordinator'].pid, signal.SIGSTOP)
        time.sleep(1.0)
        os.killpg(s.procs['coordinator'].pid, signal.SIGCONT)
        s.spin(1.0)
    c.add('LINK-8', '1.0초 멈춤 3회에는 경로를 유지',
          not [e for e in s.since(t) if e['kind'] == 'route_end'], status=s.ui.status_message)
    cleanup(s)


# 기능: PAUSE가 전달되지 않는 로봇이 있으면 기한에 두 로봇을 STOP으로 멈춘다.
@scenario
def pause_silent(s, c):
    s.nav('robot2', 'hold_command', PAUSE)
    t = time.monotonic()
    candidate(s)
    sent = s.wait_event('nav_send', t, 5, lambda e: e['robot'] == 'robot2' and e['command'] == PAUSE)
    s.wait(lambda m: m.fc_stage == 'FC-09', REPLY_SEC + 3, '안전 정지')
    done = ends(s, t, 5)
    moving = round(done[1]['t'] - sent['t'], 2)
    c.add('PAUSE-1', 'PAUSE 무응답: 기한 뒤 두 로봇 STOP', moving <= REPLY_SEC + 1.5, robot2_moving_sec=moving)
    s.nav('robot2', 'hold_command', -1)  # 늦은 PAUSE가 이제 처리된다.
    s.spin(2.0)
    c.add('PAUSE-2', '늦은 PAUSE 처리 뒤에도 새 주행 0건', not goals(s.since(done[1]['t']), done[1]['t']))
    cleanup(s)


# 기능: PAUSE를 계속 거부하는 로봇이 있으면 한 번 재시도한 뒤 두 로봇을 STOP으로 멈춘다.
@scenario
def pause_rejected(s, c):
    s.nav('robot2', 'reject_pause', True)
    t = time.monotonic()
    candidate(s)
    s.wait(lambda m: m.fc_stage == 'FC-09', 8, '안전 정지')
    done = ends(s, t, 5)
    pauses = [e for e in s.since(t) if e['kind'] == 'nav_recv' and e['robot'] == 'robot2' and e['command'] == PAUSE]
    c.add('PAUSE-3', 'PAUSE 거부: 재시도 1회 뒤 두 로봇 STOP', len(pauses) == 2 and len(done) == 2,
          pauses=len(pauses), robot2_moving_sec=round(done[1]['t'] - pauses[0]['t'], 2))
    cleanup(s)


# 기능: STOP이 거부되거나 답이 없으면 정지로 표시하지 않고 새 Goal을 보내지 않으며, 확인 뒤 끝낼 수 있다.
def stop_fault(s, c, name, on, off):
    drive(s)
    s.nav('robot2', name, on)
    t = time.monotonic()
    assert s.control('ABORT').success
    s.spin(REPLY_SEC + 4.0)
    text = s.ui.status_message
    c.add(f'STOP-{name}', '정지 미확인 동안 새 Goal 0건, 대기 상태로 돌아가지 않음',
          not goals(s.since(t), t) and s.ui.fc_stage != 'FC-01', status=text)
    s.nav('robot2', name, off)
    s.spin(1.0)
    for _ in range(3):  # 운영자가 다시 정지·종료를 요청한다.
        if s.ui.mission_id:
            s.control('ABORT')
            s.spin(1.5)
            s.control('FINISH')
            s.spin(1.5)
    s.idle(90)
    c.add(f'STOP-{name}-복구', '정지 확인 뒤 복구, STOP 없는 출발 0건',
          not moved_without_stop(s.read_events(), t))


# 기능: STOP 무응답.
@scenario
def stop_silent(s, c):
    stop_fault(s, c, 'hold_command', STOP, -1)


# 기능: STOP 거부.
@scenario
def stop_rejected(s, c):
    stop_fault(s, c, 'reject_stop', True, False)


# 기능: 정지 근거를 잃은 로봇은 PAUSE에 성공으로 답하지 않고, 근거가 돌아와 STOP이 성공해야 다시 움직인다.
@scenario
def evidence_lost(s, c):
    s.nav('robot2', 'lose_stop_evidence', True)
    t = time.monotonic()
    candidate(s)
    s.wait(lambda m: m.fc_stage == 'FC-09', 10, '안전 정지')
    s.spin(3.0)
    ok = [e for e in s.since(t) if e['kind'] == 'nav_done' and e['robot'] == 'robot2'
          and e['command'] in (PAUSE, STOP) and e['ok']]
    c.add('ODOM-1', '정지 근거 없이 성공 응답 0건, 이후 새 Goal 0건',
          not ok and len(goals(s.since(t), t)) == 2, goals=len(goals(s.since(t), t)), status=s.ui.status_message)
    s.nav('robot2', 'lose_stop_evidence', False)
    s.spin(1.0)
    cleanup(s)
    first = next(e['t'] for e in s.read_events() if e['kind'] == 'route_end' and e['t'] >= t)
    c.add('ODOM-2', '근거가 돌아온 뒤 STOP 없는 출발 0건', not moved_without_stop(s.read_events(), first))


# 기능: 경로를 마친 robot2의 후보가 robot1의 재개 확인 중에 오면, 재개를 마친 뒤 띄우고 robot1을 다시 멈추는지 확인한다.
# 주의: 가짜 비전은 대기 모드에서 후보를 보내지 않으므로 늦게 도착한 메시지를 시험 도구가 직접 발행한다.
@scenario
def late_detection(s, c):
    s.nav('robot1', 'travel_sec', 60.0)
    s.nav('robot2', 'travel_sec', 1.0)
    t = time.monotonic()
    assert s.submit(['zone_a', 'zone_b', 'zone_c']).accepted
    s.wait_event('route_end', t, 30, lambda e: e['robot'] == 'robot2')
    s.item('robot1', 'zone_a', 0.5)
    s.wait(lambda m: m.has_pending_candidate, 30, '첫 후보')
    s.spin(1.0)
    s.nav('robot1', 'hold_command', RESUME)  # 재개 응답을 늦춰 확인 구간을 만든다.
    mission = s.ui.mission_id
    s.decide(False)
    s.item('robot1')  # robot1은 더 찾지 않는다.
    msg = DetectionEvent()
    msg.header.frame_id, msg.header.stamp = 'map', s.node.get_clock().now().to_msg()
    msg.mission_id, msg.candidate_id, msg.robot_id = mission, 'robot2-late', 'robot2'
    msg.mode, msg.label, msg.confidence = SetPerceptionMode.Request.MODE_ACTIVE_SEARCH, 'bag', 0.9
    msg.zone_id = 'zone_b'
    msg.object_pose.x, msg.object_pose.y = 50.0, 50.0  # 거절한 물품과 0.6 m 넘게 떨어진 시험용 좌표
    sent = time.monotonic()
    s.det_pubs['robot2'].publish(msg)
    s.spin(1.5)
    c.add('DET-1', '재개 확인 중에는 후보를 띄우지 않음', not s.ui.has_pending_candidate)
    s.nav('robot1', 'hold_command', -1)
    try:
        s.wait(lambda m: m.has_pending_candidate, 8, '늦은 후보')
    except TimeoutError:  # 수정 전 코드에서는 후보가 사라진다.
        pass
    s.spin(1.0)
    c.add('DET-2', '재개 뒤 늦은 후보를 띄움', s.ui.has_pending_candidate
          and s.ui.pending_candidate.candidate_id == 'robot2-late', status=s.ui.status_message)
    commands = [e['command'] for e in s.since(sent) if e['kind'] == 'nav_done' and e['robot'] == 'robot1' and e['ok']]
    c.add('DET-3', '재개한 robot1을 다시 일시 정지함', commands == [RESUME, PAUSE], commands=commands)
    cleanup(s)


# 기능: 시나리오 하나를 실행하고 결과를 저장한다. 출력: 통과하면 True.
def run(name, out, domain):
    checks, record = Checks(), {'scenario': name, 'started': time.time(), 'mode': 'FAKE', 'ros_domain_id': domain}
    stack = Stack(out, name, domain=domain)
    began = time.monotonic()
    try:
        with stack as s:
            s.ready()
            SCENARIOS[name](s, checks)
            s.spin(0.5)
    except Exception:  # noqa: BLE001  실패도 기록으로 남긴다.
        record['error'] = traceback.format_exc()
    found, record['expected_violations'] = violations(stack.read_events()), getattr(stack, 'expected', [])
    for item in record['expected_violations']:  # 시나리오가 의도한 거부만 한 건씩 뺀다.
        found.remove(item)
    record['violations'] = found
    record['shutdown'] = getattr(stack, 'shutdown', None)
    record['checks'] = checks
    record['duration_sec'] = round(time.monotonic() - began, 1)
    clean = all(not v['forced'] and v['returncode'] == 0 for v in (record['shutdown'] or {'x': {
        'forced': True, 'returncode': None}}).values())
    record['passed'] = bool(checks) and all(x['pass'] is True for x in checks) and clean \
        and not record['violations'] and 'error' not in record
    (Path(out) / f'{name}.json').write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str))
    print(f"{name}: {'PASS' if record['passed'] else 'FAIL'} {record['duration_sec']}s clean_exit={clean} "
          f"violations={len(record['violations'])} "
          + ' '.join(f"{x['id']}={x['pass']}{x['evidence']}" for x in checks)
          + (' ERROR ' + record['error'].strip().splitlines()[-1] if 'error' in record else ''), flush=True)
    return record['passed']


if __name__ == '__main__':
    assert HERE.is_dir()
    results = [run(item, sys.argv[1], int(sys.argv[2])) for item in sys.argv[3:] or list(SCENARIOS)]
    sys.exit(0 if all(results) else 1)
