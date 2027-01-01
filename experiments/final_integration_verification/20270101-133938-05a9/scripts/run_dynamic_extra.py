#!/usr/bin/env python3
"""run_dynamic_s01_s17.py가 다루지 않는 시나리오(S03~S10, S13~S17)를 가짜 ROS 스택으로 검증한다.

모든 결과는 FAKE 검증이며 실물 통과가 아니다. 시나리오마다 스택을 새로 켜고 끈다.
사용법: run_dynamic_extra.py [시나리오 ID ...]
"""

from __future__ import annotations

import json  # 결과를 저장한다.
from pathlib import Path  # 경로를 다룬다.
import subprocess  # ROS 명령을 실행한다.
import sys  # 인자와 종료 코드를 다룬다.
import tempfile  # 시나리오별 DB 폴더를 만든다.
import time  # 전이 대기와 지연 측정에 쓴다.
import traceback  # 실패 원인을 남긴다.

import run_dynamic_s01_s17 as base  # 환경·HTTP·WebSocket 헬퍼를 재사용한다.

LOGS = Path.home() / ('trace-ai/qa/logs/dynamic_extra')
SOURCE = 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && '


class Stack:
    """시나리오 하나의 launch + Gateway를 켜고 끄는 문맥이다."""

    # 입력: 이름, launch 인자, 관제 파라미터 덮어쓰기, 켜기 전 DB 준비 함수.
    def __init__(self, name, scenario='not_found', monitor=True, overrides=None, seed=None, domain=93):
        self.name, self.scenario, self.monitor = name, scenario, monitor
        self.overrides, self.seed, self.domain = overrides or {}, seed, domain
        self.port = 13110

    def __enter__(self):
        self.tmp = tempfile.TemporaryDirectory(prefix=f'trace_{self.name}_')
        root = Path(self.tmp.name)
        self.env = base.make_env(self.domain, root)
        self.db = self.env['TRACE_PATROL_DB']
        if self.seed:
            self.seed(self.db)
        params = ''
        if self.overrides:  # 원본 설정 사본에 값만 바꿔 쓴다.
            import yaml
            config = yaml.safe_load((base.REPO / 'ros2_ws/src/trace_bringup/config/trace_params.yaml').read_text())
            config['trace_coordinator_node']['ros__parameters'].update(self.overrides)
            (root / 'params.yaml').write_text(yaml.safe_dump(config, allow_unicode=True))
            params = f'params_file:={root / "params.yaml"} '
        LOGS.mkdir(parents=True, exist_ok=True)
        self.logs = [(LOGS / f'{self.name}_{kind}.log').open('w') for kind in ('launch', 'gateway')]
        launch = (SOURCE + 'exec ros2 launch trace_bringup central_system.launch.py use_coordinator:=true '
                  f'use_health_monitor:={str(self.monitor).lower()} use_fake_navigation:=true '
                  f'use_fake_perception:=true scenario:={self.scenario} patrol_db_path:={self.db} {params}')
        gateway = ('source /opt/ros/jazzy/setup.bash && source ../../install/setup.bash && '
                   f'exec python3 -m uvicorn backend.main:app --host 127.0.0.1 --port {self.port}')
        self.procs = [
            subprocess.Popen(['bash', '-c', cmd], cwd=cwd, env=self.env, stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
            for cmd, cwd, log in (
                (launch, base.REPO, self.logs[0]),
                (gateway, base.REPO / 'ros2_ws/src/trace_ui', self.logs[1]),
            )
        ]
        self.url = f'http://127.0.0.1:{self.port}'
        deadline = time.monotonic() + 25.0
        while True:
            try:
                if base.http_json('GET', f'{self.url}/api/zones')[0] == 200:
                    break
            except Exception:  # noqa: BLE001
                pass
            if time.monotonic() > deadline:
                self.__exit__()
                raise RuntimeError('Gateway 기동 실패')
            time.sleep(0.4)
        account = {'role': 'admin', 'login_id': 'qa_admin', 'password': 'qa_password_123'}
        base.http_json('POST', f'{self.url}/api/signup', {**account, 'code': 'TEST_ADMIN_CODE_2027'})
        self.token = base.http_json('POST', f'{self.url}/api/login', account)[1]['token']
        return self

    def __exit__(self, *exc):
        for proc in reversed(self.procs):
            base.stop_proc(proc)
        for log in self.logs:
            log.close()
        self.tmp.cleanup()
        time.sleep(2.0)  # 다음 스택의 중복 서버 검사에 이전 노드가 잡히지 않게 한다.

    # 기능: ROS 명령을 이 스택의 환경에서 실행하고 표준 출력을 돌려준다.
    def ros(self, command, timeout=25.0):
        done = subprocess.run(['bash', '-c', SOURCE + command], cwd=base.REPO, env=self.env,
                              capture_output=True, text=True, timeout=timeout)
        return done.stdout + done.stderr

    def param(self, node, name, value):
        out = self.ros(f'ros2 param set {node} {name} "{value}"')
        assert 'successful' in out, f'param set 실패: {node} {name}: {out}'

    def ready(self):
        return self.wait(lambda m: m['fc_stage'] == 'FC-01'
                         and '기다립니다' in m['status_message'], 30, 'READY')

    def wait(self, predicate, timeout, what):
        return base.wait_ws(self.port, self.token,
                            lambda f: bool(f.get('mission')) and predicate(f['mission']), timeout, what)['mission']

    def mission(self):
        return base.read_ws_frame(self.port, self.token)['mission']

    # 기능: UI 경로 계산을 거치지 않고 지정 구역만 신고한다(ISS-B01 우회).
    def submit(self, zones, item='bag', color='black'):
        listed = ', '.join(f"'{z}'" for z in zones)
        out = self.ros('ros2 service call /ui/submit_request trace_interfaces/srv/SubmitLostItem '
                       f'"{{report_id: \'{self.name}\', item_type: \'{item}\', color: \'{color}\', '
                       f'selected_zones: [{listed}], user_wait_pose: {{header: {{frame_id: map}}, '
                       'pose: {position: {x: -0.66, y: -0.583}, orientation: {w: 1.0}}}}"')
        assert 'accepted=True' in out, f'신고 거절: {out[-400:]}'
        return out.split("mission_id='")[1].split("'")[0]

    def decide(self, mission, accept):
        candidate = mission['pending_candidate']['candidate_id']
        return base.http_json('POST', f'{self.url}/api/candidates/{candidate}/decision',
                              {'mission_id': mission['mission_id'], 'accept': accept})[1]

    def control(self, mission_id, command):
        return base.http_json('POST', f'{self.url}/api/missions/{mission_id}/control',
                              {'command': command, 'reason': self.name}, token=self.token)[1]

    def pending(self, timeout=25):
        return self.wait(lambda m: m['has_pending_candidate'], timeout, 'candidate')

    def idle(self, timeout=45):
        return self.wait(lambda m: m['mission_id'] == '' and m['fc_stage'] == 'FC-01', timeout, 'IDLE')

    def arrive(self):
        mission = self.pending()
        assert self.decide(mission, True)['processed']
        self.wait(lambda m: m['waiting_departure_confirm'], 30, 'departure confirm')
        assert base.http_json('POST', f'{self.url}/api/missions/{mission["mission_id"]}/departure',
                              {'confirmed': True})[1]['started']
        self.wait(lambda m: m['mission_result'] == 1, 40, 'arrived')


def s03():
    with Stack('S03', 'robot1_finds') as s:
        s.ready()
        mid = s.submit(['zone_a', 'zone_b', 'zone_c'])
        assert s.decide(s.pending(), False)['processed']
        after = s.wait(lambda m: not m['has_pending_candidate'], 10, 'rejected')
        seen = []
        for _ in range(20):  # 검출 지연(5초)을 넘겨 같은 후보가 다시 뜨지 않는지 본다.
            mission = s.mission()
            seen.append(mission['has_pending_candidate'])
            time.sleep(0.5)
        assert not any(seen), '거절 후보가 다시 알림됨'
        return {'mission_id': mid, 'after_reject': after['fc_stage'], 'realerts': 0}


def s04():
    with Stack('S04') as s:
        s.ready()
        for robot in base_robots:
            s.param(f'/{robot}/fake_perception_node', 'item_zone', 'zone_b')
            s.param(f'/{robot}/fake_perception_node', 'detect_after_sec', 1.0)
            s.param(f'/{robot}/fake_perception_node', 'has_item', 'true')
        s.submit(['zone_a'])
        expanded = s.wait(lambda m: m['fc_stage'] == 'FC-05' or m['has_pending_candidate'], 30, 'FC-05')
        found = s.pending(30)
        assert found['pending_candidate'].get('zone_id') == 'zone_b', found['pending_candidate']
        return {'first_seen_stage': expanded['fc_stage'], 'candidate_zone': 'zone_b'}


def s05():
    with Stack('S05') as s:
        s.ready()
        mid = s.submit(['zone_a'])
        done = s.wait(lambda m: m['mission_result'] == 2, 60, 'not found')
        staff = {'role': 'staff', 'login_id': 'qa_staff', 'password': 'qa_password_123'}
        base.http_json('POST', f'{s.url}/api/signup', {**staff, 'code': 'TEST_STAFF_CODE_2027'})
        staff_token = base.http_json('POST', f'{s.url}/api/login', staff)[1]['token']
        unresolved = base.http_json('GET', f'{s.url}/api/unresolved', token=staff_token)
        assert s.control(mid, 'FINISH')['success']
        s.idle()
        assert mid in json.dumps(unresolved[1]), f'미해결 기록 없음: {unresolved}'
        return {'stage': done['fc_stage'], 'status': done['status_message']}


def s06():
    with Stack('S06', 'robot1_blocked') as s:
        s.ready()
        s.submit(['zone_a', 'zone_b'])
        blocked = s.wait(lambda m: m['mission_result'] == 3, 30, 'blocked')
        assert blocked['fc_stage'] != 'FC-05', '길 막힘에 확대 탐색함'
        s.idle(90)  # 관제 07: 도크 앞 순차 복귀 뒤 자동 대기
        return {'blocked_status': blocked['status_message'], 'auto_idle': True}


def s07():
    with Stack('S07', 'robot1_finds') as s:
        s.ready()
        s.param('/robot2/fake_navigation_node', 'reject_stop', 'true')
        mid = s.submit(['zone_a', 'zone_b', 'zone_c'])
        s.decide(s.pending(), True)
        failed = s.wait(lambda m: '정지' in m['status_message'] and '실패' in m['status_message'], 30, 'stop failed')
        assert not failed['waiting_departure_confirm'], '정지 실패인데 안내 진행'
        s.param('/robot2/fake_navigation_node', 'reject_stop', 'false')
        abort = s.control(mid, 'ABORT')
        time.sleep(3.0)
        finish = s.control(mid, 'FINISH')
        s.idle(90)
        return {'status': failed['status_message'], 'abort': abort, 'finish': finish}


# 기능: 장애를 넣어 정지 지연을 재고, 안정화 전 거절과 복구 후 재개를 확인한다.
def fault_and_resume(name, node, param, bad, good, monitor=True):
    with Stack(name, monitor=monitor) as s:
        s.ready()
        mid = s.submit(['zone_a', 'zone_b', 'zone_c'])
        s.param('/robot1/fake_navigation_node', 'travel_sec', 60.0)  # 장애 중 경로가 끝나지 않게 한다.
        s.param('/robot2/fake_navigation_node', 'travel_sec', 60.0)
        started = time.monotonic()
        s.param(node, param, bad)
        paused = s.wait(lambda m: m['fc_stage'] == 'FC-09', 15, 'PAUSED_FAULT')
        seen_sec = round(time.monotonic() - started, 2)  # CLI·WS 지연을 포함한 상한값이다.
        early = s.control(mid, 'RESUME')
        assert not early['success'], f'장애 중 재개 허용: {early}'
        s.param(node, param, good)
        time.sleep(7.0)
        resume = s.control(mid, 'RESUME')
        assert resume['success'], f'재개 거절: {resume}'
        after = s.wait(lambda m: m['fc_stage'] in ('FC-04', 'FC-05'), 10, 'resumed')
        return {'paused': paused['status_message'], 'observed_within_sec': seen_sec,
                'early_resume': early['message'], 'resumed_stage': after['fc_stage'], 'monitor': monitor}


def s08():
    return fault_and_resume('S08', '/robot1/fake_perception_node', 'error_code', 'ERR_CAMERA_LOST', "''")


def s09():
    return fault_and_resume('S09', '/robot1/fake_navigation_node', 'publish_pose', 'false', 'true')


def s16():  # Monitor CRITICAL 판정(위치 추정 해제) -> 정지 -> OK 안정화 후 재개
    result = fault_and_resume('S16', '/robot2/fake_navigation_node', 'is_localized', 'false', 'true')
    return result


# 기능: 과거 관측 한 건을 DB에 심는다(시험용 합성 좌표).
def seed_record(db):
    code = ('from trace_storage import PatrolStore;'
            f'PatrolStore({db!r}).record_observation("qa-seed","black bag","zone_a",-2.0,3.5,0.9,"robot2")')
    subprocess.run(['bash', '-c', SOURCE + f"python3 -c '{code.replace(chr(39), chr(34))}'"],
                   cwd=base.REPO, check=True)


def s10():
    out = {}
    with Stack('S10A', seed=seed_record) as s:
        s.ready()
        for robot in base_robots:
            s.param(f'/{robot}/fake_perception_node', 'detect_after_sec', 1.0)
            s.param(f'/{robot}/fake_perception_node', 'has_item', 'true')
        mid = s.submit(['zone_a'])
        first = s.wait(lambda m: m['fc_stage'] == 'FC-03' or m['has_pending_candidate'], 20, 'spot')
        s.arrive()
        assert s.control(mid, 'FINISH')['success']
        s.idle()
        out['A'] = {'first_stage': first['fc_stage'], 'arrived': True}
    with Stack('S10B', seed=seed_record, overrides={'spot_verify_observe_sec': 2.0}) as s:
        s.ready()
        s.submit(['zone_a'])
        first = s.wait(lambda m: m['fc_stage'] == 'FC-03', 20, 'spot')
        after = s.wait(lambda m: m['fc_stage'] in ('FC-04', 'FC-05'), 60, 'fallback')
        out['B'] = {'first_stage': first['fc_stage'], 'fallback_stage': after['fc_stage']}
    return out


def patrol_rows(db):
    import sqlite3
    with sqlite3.connect(db) as database:
        return database.execute('SELECT COUNT(*) FROM observations').fetchone()[0]


# 기능: 관제가 알려 준 두 로봇 위치와 도크 앞 설정 좌표의 거리(m)를 구한다.
def dock_errors(mission):
    import math
    import yaml
    zones = yaml.safe_load((base.REPO / 'ros2_ws/src/trace_bringup/config/zones.yaml').read_text())
    docks = {item['robot_ns']: item['pose'] for item in zones['dock_approach_poses']}
    errors = {}
    for robot in base_robots:
        x, y = docks[robot]['x'], docks[robot]['y']
        position = mission[f'{robot}_pose']['pose']['position']
        errors[robot] = round(math.hypot(position['x'] - x, position['y'] - y), 3)
    return errors


# 기능: 미션을 시작해 로봇을 도크에서 떨어뜨린 뒤 중단·종료해 복귀를 시작시킨다.
def leave_dock_and_finish(s, travel_sec):
    mid = s.submit(['zone_a', 'zone_b', 'zone_c'])
    time.sleep(3.0)
    assert s.control(mid, 'ABORT')['success']
    time.sleep(3.0)
    away = dock_errors(s.mission())
    assert max(away.values()) > 0.3, f'도크에서 벗어나지 않음: {away}'
    for robot in base_robots:
        s.param(f'/{robot}/fake_navigation_node', 'travel_sec', travel_sec)
    assert s.control(mid, 'FINISH')['success']
    s.idle(60)
    return mid, away


def s11():
    with Stack('S11') as s:
        s.ready()
        _, away = leave_dock_and_finish(s, 2.0)
        final = s.wait(lambda m: max(dock_errors(m).values()) < 0.1, 60, 'at dock')
        return {'distance_from_dock_before_m': away, 'distance_after_m': dock_errors(final),
                'tolerance_m_test_value': 0.1}


def s12():
    with Stack('S12') as s:
        s.ready()
        old, _ = leave_dock_and_finish(s, 30.0)  # 복귀가 끝나기 전에 신고하도록 느리게 이동한다.
        during = dock_errors(s.mission())
        assert max(during.values()) > 0.1, f'이미 복귀 완료: {during}'
        new = s.submit(['zone_a', 'zone_b'])
        search = s.wait(lambda m: m['mission_id'] == new and m['fc_stage'] == 'FC-04'
                        and m['robot1_role'] == 2 and m['robot2_role'] == 2, 40, 'search')
        time.sleep(5.0)
        still = s.mission()
        assert still['mission_id'] == new and still['fc_stage'] == 'FC-04', still
        return {'old': old, 'new': new, 'distance_during_return_m': during, 'stage': search['fc_stage']}


def s13():
    with Stack('S13', overrides={'patrol_interval_sec': 15.0}) as s:
        s.ready()
        for robot in base_robots:
            node = f'/{robot}/fake_perception_node'
            s.param(node, 'detect_after_sec', 0.5)
            s.param(node, 'emit_patrol_detection', 'true')
            s.param(node, 'has_item', 'true')
        patrol = s.wait(lambda m: m['fc_stage'] == 'FC-02', 45, 'patrol')
        popup = patrol['has_pending_candidate']
        s.wait(lambda m: m['fc_stage'] == 'FC-01', 60, 'patrol end')
        rows = patrol_rows(s.db)
        assert rows >= 1 and not popup, f'rows={rows} popup={popup}'
        return {'observations': rows, 'popup': popup, 'interval_sec_test_value': 15.0}


def s14():
    with Stack('S14', overrides={'patrol_interval_sec': 15.0}) as s:
        for robot in base_robots:
            s.param(f'/{robot}/fake_navigation_node', 'travel_sec', 20.0)
        s.wait(lambda m: m['fc_stage'] == 'FC-02', 45, 'patrol')
        mid = s.submit(['zone_a', 'zone_b'])
        search = s.wait(lambda m: m['mission_id'] == mid and m['fc_stage'] == 'FC-04', 40, 'search')
        time.sleep(4.0)
        still = s.mission()
        assert still['mission_id'] == mid and still['fc_stage'] == 'FC-04', still
        return {'mission_id': mid, 'stage': search['fc_stage']}


def s15():
    with Stack('S15', 'robot1_finds', monitor=False) as s:
        s.ready()
        info = s.ros('ros2 topic info /system/health_status')
        check = s.ros('python3 tools/integration/preflight.py --mode fake --monitor off --check-graph '
                      '--json ~/trace-ai/qa/preflight_live_graph_off.json && echo PF_OK', 40)
        mid = s.submit(['zone_a', 'zone_b', 'zone_c'])
        s.arrive()
        assert s.control(mid, 'FINISH')['success']
        s.idle()
        assert 'Publisher count: 0' in info, info
        assert 'PF_OK' in check, check[-800:]
        mission = {'health_publishers': 0, 'preflight_monitor_off': 'PASS', 'mission': 'PASS'}
    mission['camera_fault'] = fault_and_resume(
        'S15F', '/robot1/fake_perception_node', 'error_code', 'ERR_CAMERA_LOST', "''", monitor=False)
    return mission


def s17():
    out = {}
    with Stack('S17C') as s:  # A(재개)는 S08/S09, B(장애 중 종료)는 기존 스크립트가 확인한다.
        s.ready()
        mid = s.submit(['zone_a', 'zone_b'])
        assert s.control(mid, 'ABORT')['success']
        time.sleep(3.0)
        assert s.control(mid, 'FINISH')['success']
        s.idle(90)
        out['C_abort_finish_resubmit'] = s.submit(['zone_a'])
    with Stack('S17D', 'robot1_blocked') as s:
        s.ready()
        s.param('/robot1/fake_navigation_node', 'block_return_dock', 'true')
        s.param('/robot2/fake_navigation_node', 'block_return_dock', 'true')
        mid = s.submit(['zone_a', 'zone_b'])
        s.wait(lambda m: m['mission_result'] == 3, 30, 'blocked')
        time.sleep(8.0)
        stuck = s.mission()
        finish = s.control(mid, 'FINISH')
        after = s.idle(30)
        out['D_blocked_admin_finish'] = {'status_before': stuck['status_message'], 'finish': finish,
                                         'idle_stage': after['fc_stage']}
    return out


base_robots = ('robot1', 'robot2')
SCENARIOS = {f'S{n:02d}': globals()[f's{n:02d}'] for n in (3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17)}


def main(argv):
    result_path = LOGS / 'results.json'
    results = json.loads(result_path.read_text()) if result_path.exists() else {}
    for name in argv or SCENARIOS:
        started = time.monotonic()
        try:
            entry = {'status': 'PASS', 'detail': SCENARIOS[name]()}
        except Exception as exc:  # noqa: BLE001
            entry = {'status': 'FAIL', 'error': str(exc)[:1500], 'trace': traceback.format_exc()[-1500:]}
        entry['elapsed_sec'] = round(time.monotonic() - started, 1)
        previous = results.get(name)
        if previous:  # 재실행해도 이전 시도 기록을 남긴다.
            entry['previous_attempts'] = previous.pop('previous_attempts', []) + [previous]
        results[name] = entry
        LOGS.mkdir(parents=True, exist_ok=True)
        result_path.write_text(json.dumps(results, ensure_ascii=False, indent=2))
        print(name, entry['status'], entry.get('error', '')[:300], flush=True)
    return int(any(results[n]['status'] != 'PASS' for n in argv or SCENARIOS))


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
