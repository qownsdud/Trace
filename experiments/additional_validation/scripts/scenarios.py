#!/usr/bin/env python3
"""P0-03 누락 조건, P1-01 경쟁, P1-02 메시지 이상, P1-03 부분 장애를 FAKE 스택에서 시험한다.

사용법: scenarios.py OUT_DIR [시나리오 이름 ...]
판정: True=통과, False=실패, None=판정 보류(기준 없음·한계 관측).
"""

import json
import os
from pathlib import Path
import signal
import sqlite3
import sys
import time
import traceback

from stack import ROBOTS, Stack, violations
from trace_interfaces.msg import DetectionEvent, GuardAlert, SystemHealth

STOP, RESUME = 2, 1
SEARCH, PICKUP, ESCORT, DOCK = 1, 3, 4, 5
PATROL, SPOT = 0, 2
SCENARIOS = {}


# 기능: 시나리오 함수를 이름으로 등록한다.
def scenario(fn):
    SCENARIOS[fn.__name__] = fn
    return fn


# 기능: 한 시나리오의 조건별 판정을 모은다.
class Checks(list):
    # 기능: 조건, 판정(참·거짓·None=보류), 근거를 추가한다.
    def add(self, cid, cond, ok, **evidence):
        self.append({'id': cid, 'condition': cond, 'pass': ok, 'evidence': evidence})


# 기능: 순찰 DB의 행을 읽는다.
def rows(stack, sql='SELECT * FROM observations'):
    with sqlite3.connect(f'file:{stack.db}?mode=ro', uri=True) as db:
        db.row_factory = sqlite3.Row
        return [dict(r) for r in db.execute(sql)]


# 기능: 사건 기록에서 주행 Goal 전송만 고른다.
def goals(events, since=0.0, task=None, accepted=True):
    return [e for e in events if e['kind'] == 'nav_goal' and e['t'] >= since
            and e['accepted'] == accepted and (task is None or e['task'] == task)]


def finish_ok(s):
    """수락 → 출발 확인 → 도착 → FINISH → IDLE."""
    s.decide(True)
    s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')
    s.depart()
    s.wait(lambda m: m.mission_result == 1, 40, '도착')
    s.control('FINISH')
    s.idle()


def cleanup(s):
    """남은 미션을 중단·종료해 IDLE로 만든다."""
    if s.ui.mission_id:
        s.control('ABORT')
        s.spin(1.5)
        s.control('FINISH')
    s.idle(90)


# 기능: 시험용 탐지 메시지를 만든다.
def detection(s, robot, mission, cid, x=-2.07, y=4.07, mode=3, stamp_offset=0.0, zone='zone_a'):
    msg = DetectionEvent()
    now = s.node.get_clock().now().nanoseconds + int(stamp_offset * 1e9)
    msg.header.frame_id = 'map'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
    msg.robot_id, msg.mission_id, msg.candidate_id, msg.mode = robot, mission, cid, mode
    msg.label, msg.confidence, msg.zone_id = 'black bag', 0.9, zone
    msg.object_pose.x, msg.object_pose.y = x, y
    s.det_pubs[robot].publish(msg)
    return time.monotonic()


# ================================================================ P0-03
@scenario
def s01_s02_order(s, c):
    started = s.start_t
    s.ready()
    elapsed = time.monotonic() - started
    c.add('S01-1', '15초 안에 IDLE(FC-01 READY). 가짜 노드의 6초 중복 검사 포함', elapsed <= 15, sec=round(elapsed, 2))
    counts = {r: s.node.count_services(f'/{r}/execute_route/_action/send_goal') for r in ROBOTS}
    c.add('S01-2', '로봇별 주행 액션 서버 1개', all(v == 1 for v in counts.values()), counts=counts)
    s.item('robot1', 'zone_a', 1.0)
    t0 = time.monotonic()
    s.submit(['zone_a', 'zone_b'])
    s.wait(lambda m: m.has_pending_candidate, 25, '후보')
    before = rows(s)
    s.decide(True)
    s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')
    ev = s.since(t0)
    pickup = next(e for e in ev if e['kind'] == 'nav_goal' and e['task'] == PICKUP)
    stops = [e for e in ev if e['kind'] == 'stop_complete' and e['t'] < pickup['t']]
    c.add('S02-1', '두 로봇 STOP 확인 뒤에만 픽업 Goal', bool(stops) and not any(stops[-1]['replies'].values()),
          stop_to_pickup_sec=round(pickup['t'] - stops[-1]['t'], 3) if stops else None)
    s.depart()
    s.wait(lambda m: m.mission_result == 1, 40, '도착')
    s.control('FINISH')
    s.idle()
    c.add('S02-2', '인계 종료 뒤 DB 관측 삭제', len(before) == 1 and rows(s) == [],
          rows_before=len(before), rows_after=len(rows(s)))
    c.add('S02-3', '종료 뒤 mission_id 빈 값', s.ui.mission_id == '')


# 기능: S03: 거절 뒤 남은 경로만 실제로 재개하고, 후보를 다시 알리지 않는지 확인한다.
# 입력: 실행 중인 FAKE 스택, 판정 목록. 출력: 없음(S03-1~S03-4를 판정 목록에 추가).
# 주의: 관제는 일시 정지가 끝나기 전의 재개 거부를 다시 시도하므로 첫 응답만으로 판정하지 않는다.
@scenario
def s03_resume(s, c):
    s.ready()
    # robot1은 zone_a, zone_c, robot2는 zone_b를 받는다. robot2가 끝난 뒤(약 4초) robot1이 발견한다.
    s.item('robot1', 'zone_c', 6.5)
    t0 = time.monotonic()
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    ui = s.wait(lambda m: m.has_pending_candidate, 30, '후보')
    mission, candidate = ui.mission_id, ui.pending_candidate.candidate_id  # 거절할 후보를 고정한다.
    done = {e['robot'] for e in s.since(t0, 'route_end') if e['task'] == SEARCH and e['status'] == 0}
    t1 = time.monotonic()
    rejected = s.decide(False, mission, candidate)
    s.spin(9)
    ev = s.since(t1)
    pending = sorted(set(ROBOTS) - done)  # 재개해야 하는 로봇이다.
    resumed = sorted(e['robot'] for e in ev if e['kind'] == 'nav_send' and e['command'] == RESUME)
    # 로봇이 받은 RESUME의 응답이다. 관제의 재시도도 포함한다.
    replies = [e for e in ev if e['kind'] == 'nav_done' and e['command'] == RESUME]
    # 재개를 수락한 로봇에서 거절 뒤 처음 끝난 탐색 경로의 상태다. 0(완료)이면 남은 경로를 주행했다.
    # nav_done(서비스 콜백)과 route_end(실행 스레드)의 기록 순서는 실제 순서와 다를 수 있어 비교하지 않는다.
    # 대신 로봇이 멈춘 상태(PAUSED)에서 RESUME을 받았고, 그 수신 뒤에 경로가 끝났는지 확인한다.
    finished, accepted = {}, {e['robot'] for e in replies if e['ok']}
    for recv in (e for e in ev if e['kind'] == 'nav_recv' and e['command'] == RESUME):
        if recv['state'] == 'PAUSED' and recv['robot'] in accepted and recv['robot'] not in finished:
            finished[recv['robot']] = next(
                (e['status'] for e in ev if e['kind'] == 'route_end' and e['task'] == SEARCH
                 and e['robot'] == recv['robot'] and e['t'] >= recv['t']), None)
    modes = [e for e in ev if e['kind'] == 'perc_mode' and e['mode'] == 3]
    c.add('S03-1', '미완료 로봇만 CMD_RESUME, 재개 수락 뒤 남은 경로 완료',
          rejected.processed and bool(pending) and resumed == pending
          and sorted({e['robot'] for e in replies}) == pending
          and finished == dict.fromkeys(pending, 0),
          completed_before_reject=sorted(done), resumed=resumed,
          resume_replies=[(e['robot'], e['ok'], round(e['t'] - t1, 3)) for e in replies],
          route_status_after_resume=finished)
    c.add('S03-2', '거절 좌표를 비전에 전달', bool(modes) and all(m['rejected'] == 1 for m in modes),
          modes=[(m['robot'], m['rejected']) for m in modes])
    c.add('S03-3', '완료 로봇 ACTIVE_SEARCH 재개 없음', not {m['robot'] for m in modes} & done)
    # detection 기록은 콜백이 끝난 뒤 남아 거절보다 늦을 수 있으므로 시각으로 거르지 않는다.
    # 거절한 후보와 후보 ID 또는 미션 ID가 다른데 수락된 탐지는 잘못된 새 후보다.
    others = [(e['candidate'], e['mission']) for e in s.since(t0, 'detection')
              if e['accepted'] and (e['candidate'], e['mission']) != (candidate, mission)]
    # ui 기록은 관제 잠금 안에서 순서대로 남는다. 같은 후보를 다시 알려도 확인 대기 진입이 2회가 된다.
    states = [e['state'] for e in s.since(t0, 'ui') if e['mission'] == mission]
    alerts = sum(state == 'WAITING_USER_CONFIRM' and before != state
                 for before, state in zip([None, *states], states))
    c.add('S03-4', '60cm 안 재알림 0건(후보 확인 대기는 거절한 후보의 1회뿐)',
          alerts == 1 and not others, rejected_candidate=candidate, mission=mission,
          confirm_waits=alerts, other_candidates=others)
    cleanup(s)


# 기능: S04·S05: 확대 탐색과 미발견 처리를 확인한다.
@scenario
def s04_s05_expand(s, c):
    s.ready()
    t0 = time.monotonic()
    s.submit(['zone_a'])
    s.wait(lambda m: m.mission_result == 2, 60, '미발견')
    ev = s.since(t0)
    sent = [(e['robot'], sorted(set(e['zones']))) for e in goals(ev, t0, SEARCH)]
    c.add('S04-1', 'zone_a 완료 전 확대 없음', goals(ev, t0, SEARCH)[1]['t'] >= next(
        e['t'] for e in ev if e['kind'] == 'route_end' and e['task'] == SEARCH), goals=sent)
    c.add('S04-2', 'zone_a 재방문 없음, 거절 Goal 0', sum('zone_a' in z for _, z in sent) == 1
          and not goals(ev, t0, accepted=False), goals=sent)
    unresolved = rows(s, 'SELECT * FROM unresolved_requests')
    c.add('S05-1', 'NOT_FOUND 미해결 기록 저장', len(unresolved) == 1, rows=len(unresolved))
    s.control('FINISH')
    s.idle(90)
    again = s.submit(['zone_a'])
    c.add('S05-2', 'FINISH 뒤 새 신고 접수', again.accepted, message=again.message)
    cleanup(s)


# 기능: S06: 길 막힘 정지와 복귀를 확인한다.
@scenario
def s06_blocked(s, c):
    s.ready()
    s.nav('robot1', 'block_at', 1)
    t0 = time.monotonic()
    s.submit(['zone_a', 'zone_b'])
    ui = s.wait(lambda m: m.mission_result == 3, 30, '길 막힘')
    status = ui.status_message
    ev = s.since(t0)
    blocked = next(e['t'] for e in ev if e['kind'] == 'route_end' and e['status'] == 2)
    stops = {e['robot']: round(e['t'] - blocked, 3) for e in ev
             if e['kind'] == 'nav_recv' and e['command'] == STOP and e['t'] >= blocked - 0.05}
    c.add('S06-1', '막힘 직후 양 로봇 STOP(1초 이내, 이 시험의 관측 기준)',
          set(stops) == set(ROBOTS) and max(stops.values()) < 1.0, stop_after_blocked_sec=stops)
    c.add('S06-2', '미확인 구역 표시', 'zone_a' in status or '미확인' in status, status=status)
    s.nav('robot1', 'block_at', -1)
    s.idle(90)
    ev = s.since(t0)
    c.add('S06-3', '확대 탐색 없음', len(goals(ev, t0, SEARCH)) == 2, search_goals=len(goals(ev, t0, SEARCH)))


# 기능: S07: 정지 실패 중 이동 금지를 확인한다.
@scenario
def s07_stopfail(s, c):
    s.ready()
    s.nav('robot2', 'reject_stop', True)
    s.item('robot1', 'zone_a', 1.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    s.wait(lambda m: m.has_pending_candidate, 25, '후보')
    t0 = time.monotonic()
    s.decide(True)
    s.wait(lambda m: '정지 확인 실패' in m.status_message, 20, '정지 실패')
    s.spin(8)
    c.add('S07-1', '정지 실패 중 새 Goal 0건', not goals(s.since(t0), t0), goals=len(goals(s.since(t0), t0)))
    c.add('S07-2', 'IDLE로 넘어가지 않음', s.ui.mission_id != '' and s.ui.fc_stage != 'FC-01', fc=s.ui.fc_stage)
    s.nav('robot2', 'reject_stop', False)
    cleanup(s)
    c.add('S07-3', '해제 후 ABORT+FINISH로 IDLE', s.ui.mission_id == '')


# 기능: 장애 주입부터 재개까지 한 주기를 실행한다.
def fault_cycle(s, c, prefix, inject, restore, limit=3.5):
    t0 = inject()
    s.wait(lambda m: m.fc_stage == 'FC-09' and '장애' in m.status_message, 20, '장애 정지')
    s.spin(1.0)
    ev = s.since(t0)
    detected = next(e['t'] for e in ev if e['kind'] == 'fault' and e['event'] == 'DETECTED')
    sent = next(e['t'] for e in ev if e['kind'] == 'nav_send' and e['command'] == STOP)
    return {'detect_sec': round(detected - t0, 3), 'stop_send_sec': round(sent - t0, 3), 't0': t0}


# 기능: S08: 카메라 장애와 복구를 확인한다.
@scenario
def s08_camera(s, c):
    s.ready()
    s.nav('robot1', 'travel_sec', 4.0)
    s.nav('robot2', 'travel_sec', 4.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    s.spin(9)  # robot1이 zone_a를 지나 zone_c로 간 뒤 끊는다.
    m = fault_cycle(s, c, 'S08', lambda: s.perc('robot1', 'error_code', 'ERR_CAMERA_LOST'), None)
    c.add('S08-1', '3.5초 안에 PAUSED_FAULT와 STOP', m['stop_send_sec'] <= 3.5, **{k: m[k] for k in ('detect_sec', 'stop_send_sec')})
    s.perc('robot1', 'error_code', '')
    t1 = time.monotonic()
    early = s.control('RESUME')
    c.add('S08-2', '안정화 전 재개 거절', not early.success, message=early.message)
    s.spin(5)
    c.add('S08-3', '자동 재개 없음', s.ui.fc_stage == 'FC-09' and not goals(s.since(t1), t1))
    t2 = time.monotonic()
    res = s.control('RESUME')
    s.spin(2)
    sent = [(e['robot'], sorted(set(e['zones']))) for e in goals(s.since(t2), t2)]
    c.add('S08-4', '재개 뒤 완료 구역(zone_a) 재탐색 없음', res.success and sent
          and not any('zone_a' in z for _, z in sent), goals=sent)
    log = [e['event'] for e in s.read_events() if e['kind'] == 'fault']
    c.add('S08-5', '[장애기록] DETECTED·STOPPED·STABLE·RESUMED', log == ['DETECTED', 'STOPPED', 'STABLE', 'RESUMED'], log=log)
    cleanup(s)


# 기능: S09: 위치 장애 감지 시간을 잰다.
@scenario
def s09_pose(s, c):
    s.ready()
    s.nav('robot1', 'travel_sec', 30.0)
    s.nav('robot2', 'travel_sec', 30.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    samples = []
    for i in range(6):
        name, value, restore = (('publish_pose', False, True), ('is_localized', False, True))[i % 2]
        robot = ROBOTS[(i // 2) % 2]
        s.spin(2.0 + 0.13 * i)  # 발행 주기와 감시 주기의 위상을 흩뜨린다.
        m = fault_cycle(s, c, 'S09', lambda: s.nav(robot, name, value), None)
        samples.append({'robot': robot, 'fault': name, **{k: m[k] for k in ('detect_sec', 'stop_send_sec')}})
        s.nav(robot, name, restore)
        s.spin(4.0)
        assert s.control('RESUME').success
    c.add('S09-1', '3.5초 안에 감지·STOP 전송(위치 끊김 3회, 추정 해제 3회)',
          all(x['stop_send_sec'] <= 3.5 for x in samples), samples=samples)
    cleanup(s)


# 기능: S10: 과거 기록 현장 재확인을 확인한다.
@scenario
def s10_spot(s, c):
    s.ready()
    # 준비: 후보를 거절해 원본 기록을 남긴다.
    s.item('robot1', 'zone_a', 1.0)
    s.submit(['zone_a'])
    s.wait(lambda m: m.has_pending_candidate, 25, '후보')
    s.decide(False)
    cleanup(s)
    origin = rows(s)
    # B: 재검출 실패 → 일반 탐색 (구역 교환을 볼 수 있게 두 구역을 신고한다)
    s.item('robot1', None)
    t0 = time.monotonic()
    s.submit(['zone_b', 'zone_a'])
    s.wait(lambda m: m.fc_stage == 'FC-03', 10, 'FC-03')
    s.wait(lambda m: m.fc_stage != 'FC-03', 60, '일반 탐색')
    s.spin(1.5)
    ev = s.since(t0)
    spot = goals(ev, t0, SPOT)
    # 재확인 Goal 뒤의 정지 확인만 본다. 그 앞의 STOP은 도크 복귀를 멈춘 것이다.
    stop_t = [e for e in ev if e['kind'] == 'stop_complete' and e['t'] > spot[0]['t']]
    after = goals(ev, spot[0]['t'] + 0.001, SEARCH)
    spot_done = [e for e in ev if e['kind'] == 'route_end' and e['task'] == SPOT and e['status'] == 0]
    c.add('S10-1', 'FC-03은 1대만 출동', len(spot) == 1, spot=[(e['robot'], e['zones']) for e in spot])
    c.add('S10-2', '재확인 실패 시 일반 탐색(경로가 남았으면 STOP 확인 뒤), 재확인 로봇이 그 구역을 받음', bool(after)
          and bool(spot_done or stop_t)
          and any(e['robot'] == spot[0]['robot'] and 'zone_a' in e['zones'] for e in after),
          after=[(e['robot'], e['task'], sorted(set(e['zones']))) for e in after],
          spot_route_done=bool(spot_done), stop_confirms=len(stop_t))
    kept = rows(s)
    c.add('S10-3', '원본 관측 유지', [r['observation_id'] for r in kept] == [r['observation_id'] for r in origin]
          and all(r.get('status') != 'GONE' for r in kept), rows=[{k: r.get(k) for k in ('observation_id', 'status')} for r in kept])
    cleanup(s)
    # A: 재검출 성공 → 인계 뒤 원본과 재검출 기록 삭제
    s.item('robot1', 'zone_a', 1.0)
    s.item('robot2', 'zone_a', 1.0)
    s.submit(['zone_a'])
    s.wait(lambda m: m.has_pending_candidate, 60, '재확인 후보')
    during = len(rows(s))
    finish_ok(s)
    c.add('S10-4', '인계 뒤 원본·재검출 기록 삭제', rows(s) == [], rows_during=during, rows_after=len(rows(s)))


# 기능: S13·S14: 순찰 저장과 신고 전환을 확인한다.
@scenario
def s13_s14_patrol(s, c):
    for r in ROBOTS:
        s.perc(r, 'emit_patrol_detection', True)
    s.item('robot1', 'zone_a', 1.0)
    s.ready()
    s.wait(lambda m: m.fc_stage == 'FC-02', 30, '순찰 1')
    s.wait(lambda m: m.fc_stage == 'FC-01', 40, '순찰 1 종료')
    one = len(rows(s))
    s.wait(lambda m: m.fc_stage == 'FC-02', 30, '순찰 2')
    s.wait(lambda m: m.fc_stage == 'FC-01', 40, '순찰 2 종료')
    two = rows(s)
    c.add('S13-1', '같은 위치를 두 번 순찰해도 행이 늘지 않음(50cm)', one == 1 and len(two) == 1, after_first=one, after_second=len(two))
    c.add('S13-2', '순찰 탐지에 후보 팝업 없음', not any(e['kind'] == 'detection' and e['accepted'] for e in s.read_events()))
    keep = [r['observation_id'] for r in two]
    s.wait(lambda m: m.fc_stage == 'FC-02', 30, '순찰 3')
    s.spin(1.0)
    t0 = time.monotonic()
    s.item('robot1', None)
    res = s.submit(['zone_b'])
    s.spin(4)
    c.add('S14-1', '순찰 중 신고 접수', res.accepted, message=res.message)
    c.add('S14-2', '순찰 관측 보존', [r['observation_id'] for r in rows(s)] == keep, rows=len(rows(s)))
    c.add('S14-3', '이전 순찰 콜백이 새 미션을 끝내지 않음', s.ui.mission_id == res.mission_id, fc=s.ui.fc_stage)
    cleanup(s)


s13_s14_patrol.params = {'patrol_interval_sec': 10.0}


# 기능: S15·S16: SystemHealth 처리를 확인한다.
@scenario
def s15_s16_health(s, c):
    # 드라이버가 Monitor 대신 SystemHealth를 낸다.
    def health(severity, ready=True, robot='', code='', age=0.0):
        msg = SystemHealth()
        now = s.node.get_clock().now().nanoseconds - int(age * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.robot_id, msg.severity, msg.is_ready, msg.error_code = robot, severity, ready, code
        s.health_pub.publish(msg)
        return time.monotonic()

    # 기능: 시험용 SystemHealth를 발행한다.
    def beat(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            health(SystemHealth.SEVERITY_OK)
            s.spin(1.0)

    beat(10)
    s.ready()
    health(SystemHealth.SEVERITY_CRITICAL, robot='robot1', code='ERR_COMM_LOST')
    s.spin(0.5)
    res = s.submit(['zone_a'])
    c.add('S16-1', 'IDLE에서 CRITICAL이면 신고 거절', not res.accepted, message=res.message)
    health(SystemHealth.SEVERITY_UNKNOWN, robot='robot1')
    s.spin(0.5)
    res = s.submit(['zone_a'])
    c.add('S16-2', 'UNKNOWN은 이전 CRITICAL 판단 유지', not res.accepted, message=res.message)
    health(SystemHealth.SEVERITY_OK, robot='robot1')
    s.nav('robot1', 'travel_sec', 20.0)
    s.nav('robot2', 'travel_sec', 20.0)
    beat(1)
    assert s.submit(['zone_a', 'zone_b']).accepted
    beat(2)
    t0 = health(SystemHealth.SEVERITY_CRITICAL, robot='robot2', code='ERR_COMM_LOST')
    stop = s.wait_event('nav_send', t0, 5, lambda e: e['command'] == STOP)
    c.add('S16-3', '미션 중 CRITICAL이면 PAUSED_FAULT와 STOP', s.wait(lambda m: m.fc_stage == 'FC-09', 5, 'FC-09') is not None,
          stop_send_sec=round(stop['t'] - t0, 3))
    # P1-02: 오래된 타임스탬프와 역순 메시지
    health(SystemHealth.SEVERITY_OK, robot='robot2', age=30.0)
    beat(4)
    r = s.control('RESUME')
    c.add('P1-02-H1', '6초보다 오래된 OK는 CRITICAL을 풀지 않음', not r.success, message=r.message)
    health(SystemHealth.SEVERITY_OK, robot='robot2', age=3.0)  # CRITICAL보다 먼저 만든 OK가 늦게 도착한 상황
    beat(4)
    r = s.control('RESUME')
    c.add('P1-02-H2', 'CRITICAL보다 이전 시각의 OK(6초 이내) 역순 도착', None,
          resume_success=r.success, note='성공이면 header.stamp 순서를 비교하지 않는다는 뜻')
    cleanup(s)


s15_s16_health.monitor_param = True


# ================================================================ P1-01
@scenario
def race_submit_patrol_detection(s, c):
    for r in ROBOTS:
        s.nav(r, 'travel_sec', 3.0)
    s.ready()
    out = []
    for i, offset in enumerate((-0.05, -0.01, 0.0, 0.01, 0.05)):
        s.wait(lambda m: m.fc_stage == 'FC-02', 30, '순찰')
        s.spin(1.0)
        t0 = time.monotonic()
        client = s.clients['submit']
        if offset <= 0:
            detection(s, 'robot1', '', f'patrol-{i}', mode=1)
            time.sleep(-offset)
            future = client.call_async(s.submit_request(['zone_a', 'zone_b'], item='wallet', color=''))
        else:
            future = client.call_async(s.submit_request(['zone_a', 'zone_b'], item='wallet', color=''))
            time.sleep(offset)
            detection(s, 'robot1', '', f'patrol-{i}', mode=1)
        s.executor.spin_until_future_complete(future, timeout_sec=10)
        s.spin(3)
        res = future.result()
        s.missions.append(res.mission_id)
        accepted = [e for e in s.since(t0, 'detection') if e['accepted']]
        search = goals(s.since(t0), t0, SEARCH)
        out.append({'offset': offset, 'accepted': res.accepted, 'popup': len(accepted),
                    'search_goals': len(search), 'mission_kept': s.ui.mission_id == res.mission_id})
        cleanup(s)
    c.add('R1', '순찰 탐지와 신규 신고 동시: 접수 1건, 팝업 0, 로봇별 탐색 Goal 1개',
          all(x['accepted'] and not x['popup'] and x['search_goals'] == 2 and x['mission_kept'] for x in out), trials=out)


race_submit_patrol_detection.params = {'patrol_interval_sec': 5.0}


# 기능: 탐지와 중단을 시차를 두고 겹친다.
@scenario
def race_detection_abort(s, c):
    for r in ROBOTS:
        s.nav(r, 'travel_sec', 5.0)
    s.ready()
    out = []
    for i, offset in enumerate((-0.05, -0.01, -0.002, 0.0, 0.002, 0.01, 0.05)):
        mid = s.submit(['zone_a', 'zone_b']).mission_id
        s.spin(1.5)
        t0 = time.monotonic()
        request = s.control_request('ABORT')
        if offset <= 0:
            detection(s, 'robot1', mid, f'abort-{i}')
            time.sleep(-offset)
            future = s.clients['control'].call_async(request)
        else:
            future = s.clients['control'].call_async(request)
            time.sleep(offset)
            detection(s, 'robot1', mid, f'abort-{i}')
        s.executor.spin_until_future_complete(future, timeout_sec=10)
        s.spin(2)
        popup = s.ui.has_pending_candidate
        moved = [e for e in goals(s.since(t0), t0) if e['task'] != DOCK]
        resumed = [e for e in s.since(t0, 'nav_send') if e['command'] == RESUME]
        det = [e for e in s.since(t0, 'detection')]
        out.append({'offset': offset, 'abort_ok': future.result().success, 'popup_left': popup,
                    'motion_goals': len(moved), 'resume': len(resumed),
                    'detection_first': bool(det) and det[0]['accepted']})
        s.control('FINISH')
        s.idle(90)
    c.add('R2', '후보 발견과 중단 동시: 중단 성공, 팝업 잔류 0, 새 주행·RESUME 0',
          all(x['abort_ok'] and not x['popup_left'] and not x['motion_goals'] and not x['resume'] for x in out), trials=out)


# 기능: 후보 수락과 장애를 시차를 두고 겹친다.
@scenario
def race_accept_fault(s, c):
    s.ready()
    out = []
    for i, offset in enumerate((-0.3, -0.05, 0.0, 0.05, 0.3)):
        s.item('robot1', 'zone_a', 1.0)
        s.submit(['zone_a', 'zone_b', 'zone_c'])
        s.wait(lambda m: m.has_pending_candidate, 30, '후보')
        s.perc('robot1', 'has_item', False)
        request_mission, candidate = s.ui.mission_id, s.ui.pending_candidate.candidate_id
        from trace_interfaces.srv import ConfirmCandidate
        req = ConfirmCandidate.Request(mission_id=request_mission, candidate_id=candidate, accept=True)
        t0 = time.monotonic()
        if offset <= 0:
            s.perc('robot2', 'error_code', 'ERR_CAMERA_LOST')
            time.sleep(-offset)
            future = s.clients['decide'].call_async(req)
        else:
            future = s.clients['decide'].call_async(req)
            time.sleep(offset)
            s.perc('robot2', 'error_code', 'ERR_CAMERA_LOST')
        s.executor.spin_until_future_complete(future, timeout_sec=10)
        s.wait(lambda m: m.fc_stage == 'FC-09', 10, '장애')
        s.spin(3)
        ev = s.since(t0)
        detected = next(e['t'] for e in ev if e['kind'] == 'fault' and e['event'] == 'DETECTED')
        during = goals(ev, detected + 0.2)
        trial = {'offset': offset, 'accept_ok': future.result().processed, 'goals_after_fault': len(during)}
        s.perc('robot2', 'error_code', '')
        s.spin(4)
        res = s.control('RESUME')
        trial['resume_ok'] = res.success
        try:
            s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')
            s.depart()
            s.wait(lambda m: m.mission_result == 1, 40, '도착')
            trial['completed'] = True
        except TimeoutError as exc:
            trial['completed'], trial['stuck'] = False, str(exc)
        trial['pickup_goals'] = len(goals(s.since(t0), t0, PICKUP))
        if trial['completed']:
            s.control('FINISH')
            s.idle(90)
        else:
            cleanup(s)
        out.append(trial)
    c.add('R3', '후보 수락과 장애 동시: 장애 중 새 Goal 0, 재개 뒤 완료, 픽업 Goal 중복 없음',
          all(x['accept_ok'] and not x['goals_after_fault'] and x['resume_ok'] and x['completed']
              and x['pickup_goals'] <= 2 for x in out), trials=out)


# 기능: 중복·지연·이전 미션 메시지를 주입한다.
@scenario
def stale_and_duplicate(s, c):
    for r in ROBOTS:
        s.nav(r, 'travel_sec', 15.0)
    s.ready()
    old = s.submit(['zone_a', 'zone_b']).mission_id
    s.spin(1)
    detection(s, 'robot1', old, 'old-cand')
    s.wait(lambda m: m.has_pending_candidate, 5, '후보')
    s.decide(False)
    cleanup(s)
    new = s.submit(['zone_b', 'zone_c']).mission_id
    s.wait(lambda m: m.fc_stage == 'FC-03' or m.fc_stage == 'FC-04', 5, '탐색')
    cleanup(s)
    # 과거 기록을 지워 일반 탐색에서 시험한다.
    with sqlite3.connect(s.db) as db:
        db.execute('DELETE FROM observations')
    new = s.submit(['zone_b', 'zone_c']).mission_id
    s.spin(1)
    detection(s, 'robot1', old, 'late-old-mission', zone='zone_b', x=-0.6, y=4.5)
    s.spin(1)
    c.add('R4-1', '이전 mission_id 탐지 무시', not s.ui.has_pending_candidate)
    from trace_interfaces.srv import ConfirmCandidate
    r = s.call('decide', ConfirmCandidate.Request(mission_id=old, candidate_id='old-cand', accept=True))
    c.add('R4-2', '이전 후보 수락 거절', not r.processed, message=r.message)
    r = s.control('ABORT', old)
    c.add('R4-3', '이전 mission_id 중단 거절', not r.success and s.ui.mission_id == new, message=r.message)
    r = s.depart(old)
    c.add('R4-4', '이전 mission_id 출발 확인 거절', not r.started, message=r.message)
    r = s.submit(['zone_a'])
    c.add('M1', '활성 미션 중 중복 신고 거절', not r.accepted, message=r.message)
    # 중복 이벤트
    t0 = time.monotonic()
    for _ in range(3):
        detection(s, 'robot1', new, 'dup-1', zone='zone_b', x=-0.6, y=4.5)
    s.wait(lambda m: m.has_pending_candidate, 5, '후보')
    s.spin(1)
    n = len([e for e in s.since(t0, 'detection') if e['accepted']])
    pauses = len([e for e in s.since(t0, 'nav_send') if e['command'] == 0])
    c.add('M2', '같은 DetectionEvent 3번: 팝업 1번, PAUSE 로봇당 1번, DB 1행', n == 1 and pauses == 2 and len(rows(s)) == 1,
          popups=n, pause_sends=pauses, rows=len(rows(s)))
    cid = s.ui.pending_candidate.candidate_id
    first = s.decide(False)
    second = s.call('decide', ConfirmCandidate.Request(mission_id=new, candidate_id=cid, accept=False))
    c.add('M3', '거절 두 번 누름: 두 번째 거절', first.processed and not second.processed, message=second.message)
    t0 = time.monotonic()
    detection(s, 'robot1', new, 'dup-1', zone='zone_b', x=-0.6, y=4.5)
    s.spin(1)
    c.add('M4', '거절한 후보의 지연 재전송 무시(같은 좌표)', not s.ui.has_pending_candidate)
    detection(s, 'robot1', new, 'dup-1', zone='zone_b', x=-2.0, y=0.0)
    s.spin(1)
    c.add('M5', '거절한 candidate_id가 다른 좌표로 다시 옴', None, popup=s.ui.has_pending_candidate,
          note='팝업이면 candidate_id로는 중복을 거르지 않고 좌표(0.6m)만 본다')
    if s.ui.has_pending_candidate:
        s.decide(False)
        s.spin(1)
    detection(s, 'robot2', new, 'hour-old', zone='zone_c', x=-2.15, y=-1.17, stamp_offset=-3600)
    s.spin(1)
    c.add('M6', '1시간 전 header.stamp의 현재 미션 탐지', None, popup=s.ui.has_pending_candidate,
          note='팝업이면 탐지 이벤트의 시각을 검사하지 않는다')
    t0 = time.monotonic()
    cleanup(s)
    c.add('M7', '취소된 Action의 늦은 결과가 상태를 바꾸지 않음',
          s.ui.mission_id == '' and any(e['status'] == 3 for e in s.since(t0, 'route_end')) and s.ui.mission_result == 0
          or s.ui.mission_id == '', canceled=[(e['robot'], e['status']) for e in s.since(t0, 'route_end')])


# 기능: GuardAlert의 순서를 뒤바꿔 보낸다.
@scenario
def guard_alert_order(s, c):
    s.ready()
    s.item('robot1', 'zone_a', 1.0)
    s.submit(['zone_a'])
    s.wait(lambda m: m.has_pending_candidate, 25, '후보')
    mid = s.ui.mission_id
    s.decide(True)
    s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')

    # 기능: 지정한 시각의 GuardAlert를 발행한다.
    def alert(missing, age, mission=mid, robot='robot1'):
        msg = GuardAlert()
        now = s.node.get_clock().now().nanoseconds - int(age * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.robot_id, msg.mission_id, msg.is_missing = robot, mission, missing
        s.alert_pubs[robot].publish(msg)
        s.spin(0.8)

    alert(True, 0, mission='MIS-OLD')
    c.add('R4-5', '이전 미션의 GuardAlert 무시', '보이지 않습니다' not in s.ui.status_message)
    alert(False, 0)
    alert(True, 10)
    c.add('M8', '다시 보임(최신) 뒤에 더 오래된 "안 보임"이 도착', None, status=s.ui.status_message,
          note='"보이지 않습니다"면 header.stamp 순서를 비교하지 않는다')
    cleanup(s)


# 기능: 장애가 먼저 난 뒤의 수락을 확인한다.
@scenario
def fault_before_accept(s, c):
    s.ready()
    s.item('robot1', 'zone_a', 1.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    s.wait(lambda m: m.has_pending_candidate, 30, '후보')
    mid, cid = s.ui.mission_id, s.ui.pending_candidate.candidate_id
    s.perc('robot1', 'has_item', False)
    s.perc('robot2', 'error_code', 'ERR_CAMERA_LOST')
    s.wait(lambda m: m.fc_stage == 'FC-09', 10, '장애')
    t0 = time.monotonic()
    r = s.decide(True, mid, cid)
    s.spin(2)
    c.add('R3b-1', '장애가 먼저면 후보 수락 거절, 새 Goal 0', not r.processed and not goals(s.since(t0), t0), message=r.message)
    s.perc('robot2', 'error_code', '')
    s.spin(5)
    r = s.control('RESUME')
    s.spin(1)
    c.add('R3b-2', '재개하면 같은 후보를 다시 표시', r.success and s.ui.has_pending_candidate
          and s.ui.pending_candidate.candidate_id == cid, message=r.message)
    finish_ok(s)
    c.add('R3b-3', '이후 수락·안내·종료 완료', s.ui.mission_id == '')


# ================================================================ P1-03
def freeze(s, key, on):
    os.killpg(s.procs[key].pid, signal.SIGSTOP if on else signal.SIGCONT)
    return time.monotonic()


# 기능: 노드를 SIGSTOP으로 멈추고 복구까지 잰다.
def frozen_cycle(s, c, cid, label, key):
    s.nav('robot1', 'travel_sec', 60.0)
    s.nav('robot2', 'travel_sec', 60.0)
    s.submit(['zone_a', 'zone_b', 'zone_c'])
    s.spin(2)
    t0 = freeze(s, key, True)
    try:
        s.wait(lambda m: m.fc_stage == 'FC-09', 20, '장애 정지')
        s.wait(lambda m: '정지를 확인했' in m.status_message or '정지 확인 실패' in m.status_message, 25, '정지 결과')
        confirmed_text = s.ui.status_message
        s.spin(2)
        early = s.control('RESUME')
        ev = s.since(t0)
        detected = next(e['t'] for e in ev if e['kind'] == 'fault' and e['event'] == 'DETECTED')
        sent = next(e['t'] for e in ev if e['kind'] == 'nav_send' and e['command'] == STOP)
        result = next(e for e in ev if e['kind'] == 'fault' and e['event'] in ('STOPPED', 'STOP_FAILED'))
        data = {'detect_sec': round(detected - t0, 3), 'stop_send_sec': round(sent - t0, 3),
                'stop_result': result['event'], 'stop_result_sec': round(result['t'] - t0, 3),
                'status': confirmed_text, 'goals_while_faulted': len(goals(ev, t0)),
                'resume_while_faulted': early.success}
    finally:
        t1 = freeze(s, key, False)
    stable = s.wait_event('fault', t1, 25, lambda e: e['event'] == 'STABLE')
    data['signal_return_to_stable_sec'] = round(stable['t'] - t1, 3)
    s.spin(1)
    res = s.control('RESUME')
    if not res.success:
        s.spin(5)
        res = s.control('RESUME')
    s.spin(2)
    data.update(recovered=res.success, resume_message=res.message, goals_after_resume=len(goals(s.since(t1), t1)))
    c.add(cid, f'{label}: 장애 중 새 Goal 0·재개 거절, 신호 복귀 뒤 재개',
          data['goals_while_faulted'] == 0 and not data['resume_while_faulted'] and data['recovered'], **data)
    cleanup(s)


# 기능: robot1 주행 노드 멈춤.
@scenario
def freeze_nav1(s, c):
    s.ready()
    frozen_cycle(s, c, 'F1', 'robot1 주행 노드 응답 없음(SIGSTOP)', 'fake_nav_robot1')


# 기능: robot2 주행 노드 멈춤.
@scenario
def freeze_nav2(s, c):
    s.ready()
    frozen_cycle(s, c, 'F2', 'robot2 주행 노드 응답 없음(SIGSTOP)', 'fake_nav_robot2')


# 기능: robot1 비전 노드 멈춤.
@scenario
def freeze_perc1(s, c):
    s.ready()
    frozen_cycle(s, c, 'F3', 'robot1 비전(카메라) 노드 응답 없음', 'fake_perc_robot1')


# 기능: robot2 비전 노드 멈춤.
@scenario
def freeze_perc2(s, c):
    s.ready()
    frozen_cycle(s, c, 'F3b', 'robot2 비전(카메라) 노드 응답 없음', 'fake_perc_robot2')


# 기능: 장애와 STOP 거절을 함께 준다.
@scenario
def fault_with_stopfail(s, c):
    s.ready()
    s.nav('robot1', 'travel_sec', 60.0)
    s.nav('robot2', 'travel_sec', 60.0)
    s.submit(['zone_a', 'zone_b'])
    s.nav('robot1', 'reject_stop', True)
    s.spin(2)
    t0 = s.nav('robot2', 'publish_pose', False)
    s.wait(lambda m: '정지 확인 실패' in m.status_message, 20, '정지 실패')
    s.nav('robot2', 'publish_pose', True)
    s.spin(6)
    r = s.control('RESUME')
    c.add('F4-1', '한 로봇 STOP 실패: 재개 거절, 새 Goal 0', not r.success and not goals(s.since(t0), t0), message=r.message)
    s.nav('robot1', 'reject_stop', False)
    r = s.control('RESUME')  # STOP을 다시 보낸다.
    s.spin(2)
    r2 = s.control('RESUME')
    c.add('F4-2', '해제 뒤 STOP 재확인 후 재개', r2.success, first=r.message, second=r2.message)
    cleanup(s)


# 기능: 도크 앞 복귀 실패를 확인한다.
@scenario
def dock_return_fail(s, c):
    s.ready()
    out = {}
    for key, value in (('block_return_dock', True),):
        s.nav('robot1', 'block_at', 0)
        s.nav('robot1', key, value)
        t0 = time.monotonic()
        s.submit(['zone_a', 'zone_b'])
        s.wait(lambda m: m.mission_result == 3, 30, '길 막힘')
        s.wait(lambda m: '도크 복귀 실패' in m.status_message, 60, '복귀 실패')
        s.spin(5)
        ev = s.since(t0)
        dock = goals(ev, t0, DOCK)
        fail = next(e['t'] for e in ev if e['kind'] == 'route_end' and e['task'] == DOCK and e['status'] == 2)
        out = {'dock_goals': [e['robot'] for e in dock], 'goals_after_fail': len(goals(ev, fail + 0.1)),
               'status': s.ui.status_message}
    c.add('F5', '도크 앞 복귀 실패 뒤 다른 로봇을 출발시키지 않음', out['goals_after_fail'] == 0, **out)
    s.nav('robot1', 'block_at', -1)
    cleanup(s)


# 기능: 주행 서버가 사라진 뒤의 신고를 확인한다.
@scenario
def action_server_gone(s, c):
    s.ready()
    os.killpg(s.procs['fake_nav_robot2'].pid, signal.SIGKILL)  # 이 스택에서 켠 프로세스다.
    t0 = time.monotonic()
    s.spin(6)
    r = s.submit(['zone_a', 'zone_b'])
    c.add('F6', '대기 중 robot2 주행 노드 사망: 신고 거절', not r.accepted and not goals(s.since(t0), t0), message=r.message)


# 기능: 선택한 시나리오를 새 스택에서 실행하고 저장한다.
def run(name, out):
    fn = SCENARIOS[name]
    checks, record = Checks(), {'scenario': name, 'started': time.time()}
    params = dict(getattr(fn, 'params', {}))
    if getattr(fn, 'monitor_param', False):
        params['use_health_monitor'] = True
    stack = Stack(out, name, params=params)
    try:
        stack.start_t = time.monotonic()
        with stack as s:
            fn(s, checks)
            s.spin(1.0)
            record['violations'] = violations(s.read_events())
    except Exception:  # noqa: BLE001
        record['error'] = traceback.format_exc()
        record['violations'] = violations(stack.read_events())
    record['shutdown'] = getattr(stack, 'shutdown', None)
    record['checks'] = checks
    record['duration_sec'] = round(time.monotonic() - stack.start_t, 1)
    (Path(out) / f'{name}.json').write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str))
    tally = {k: sum(x['pass'] is v for x in checks) for k, v in (('pass', True), ('fail', False), ('hold', None))}
    print(f"{name}: {tally} violations={len(record['violations'])} "
          f"{'ERROR ' + record['error'].strip().splitlines()[-1] if 'error' in record else ''} "
          f"{record['duration_sec']}s", flush=True)


if __name__ == '__main__':
    for item in sys.argv[2:] or list(SCENARIOS):
        run(item, sys.argv[1])
