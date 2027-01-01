#!/usr/bin/env python3
"""UI 코드(main 병합본 또는 최신 UI 브랜치)를 HEAD의 관제·가짜 노드에 연결해 계약을 확인한다(FAKE).

사용법: uicompat.py OUT_DIR LABEL UI_REPO_ROOT
UI_REPO_ROOT는 ros2_ws/src/trace_ui와 trace_bringup이 있는 폴더다. 저장소 밖 사본을 써도 된다.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback
import urllib.error
import urllib.request

from stack import Stack, violations
from std_msgs.msg import String

OUT, LABEL, ROOT = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]).resolve()
PORT = 13117
URL = f'http://127.0.0.1:{PORT}'


# 기능: Gateway HTTP 요청을 보내고 상태 코드와 본문을 돌려준다.
def http(method, path, payload=None, token=''):
    headers = {'Content-Type': 'application/json'}
    if token:
        headers['Authorization'] = f'Bearer {token}'
    data = None if payload is None else json.dumps(payload).encode()
    try:
        with urllib.request.urlopen(urllib.request.Request(URL + path, data, headers, method=method), timeout=10) as r:
            body = r.read()
            return r.status, json.loads(body) if body[:1] in (b'{', b'[') else {'bytes': len(body)}
    except urllib.error.HTTPError as err:
        return err.code, {'error': err.read().decode(errors='replace')[:300]}


# 기능: UI를 띄워 신고부터 종료까지 확인한다.
def main():
    checks = []

    # 기능: 연동 항목의 판정을 추가한다.
    def add(cid, cond, ok, **ev):
        checks.append({'id': cid, 'condition': cond, 'pass': ok, 'evidence': ev})
        print(cid, ok, json.dumps(ev, ensure_ascii=False)[:300], flush=True)

    stack, proc, error = Stack(OUT, LABEL, domain=89), None, ''
    try:
        with stack as s:
            orders = []
            s.node.create_subscription(String, '/ui/zone_order', lambda m: orders.append(m.data), 10)
            env = dict(os.environ, ROS_MODE='real', TRACE_PATROL_DB=s.db,
                       TRACE_UI_DATA=str(Path(s.tmp.name) / 'ui'), TRACE_ADMIN_DB=str(Path(s.tmp.name) / 'admin.sqlite3'),
                       TRACE_ADMIN_SIGNUP_CODE='TEST_ADMIN_CODE', TRACE_SIGNUP_CODE='TEST_STAFF_CODE')
            log = (OUT / f'{LABEL}.gateway.log').open('w')
            proc = subprocess.Popen([sys.executable, '-m', 'uvicorn', 'backend.main:app', '--host', '127.0.0.1',
                                     '--port', str(PORT)], cwd=ROOT / 'ros2_ws/src/trace_ui', env=env,
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 30
            while True:
                try:
                    if http('GET', '/api/zones')[0] == 200:
                        break
                except OSError:
                    pass
                assert time.monotonic() < deadline and proc.poll() is None, 'Gateway 기동 실패'
                s.spin(0.3)
            account = {'role': 'admin', 'login_id': 'qa_admin', 'password': 'qa_password'}
            http('POST', '/api/signup', {**account, 'code': 'TEST_ADMIN_CODE'})
            token = http('POST', '/api/login', account)[1]['token']
            s.ready()
            s.spin(3.0)  # Gateway의 서비스 발견을 기다린다.

            # 기능: HTTP로 분실물을 신고한다.
            def submit(item, color, features, zones):
                return http('POST', '/api/missions', {
                    'item_type': item, 'color': color, 'features': features, 'selected_zones': zones,
                    'selected_points': [], 'user_wait_zone_id': 'wait_desk', 'locale': 'ko'})

            # 1) 한국어 신고 → 관제 → 비전 검색어, 탐색 순서
            s.item('robot1', 'zone_a', 1.5)
            t0 = time.monotonic()
            code, body = submit('가방', '검은색', '지퍼 있음', ['zone_a'])
            s.spin(1.0)
            add('UI-1', 'HTTP 신고 접수와 관제 수락', code == 200 and bool(body.get('accepted')), status=code,
                body={k: body.get(k) for k in ('accepted', 'message', 'mission_id', 'error')})
            prompts = sorted({tuple(e['prompts']) for e in s.since(t0, 'perc_mode') if e['prompts']})
            ascii_only = bool(prompts) and all(p.isascii() for group in prompts for p in group)
            add('UI-2', '비전 검색어(text_prompts)가 영문', ascii_only, prompts=prompts)
            assigned = [(e['robot'], sorted(set(e['zones']))) for e in s.since(t0, 'nav_goal') if e['task'] == 1]
            add('UI-3', '고객이 고른 zone_a만 먼저 탐색(확대 탐색 구분)', {z for _, zs in assigned for z in zs} == {'zone_a'},
                goals=assigned)
            add('UI-4', '/ui/zone_order 발행 내용', None, orders=orders)
            # 2) 후보 거절 → 수락 → 출발 → 도착 → 종료를 HTTP로
            s.wait(lambda m: m.has_pending_candidate, 40, '후보')
            mid, cid = s.ui.mission_id, s.ui.pending_candidate.candidate_id
            code, body = http('POST', f'/api/candidates/{cid}/decision', {'mission_id': mid, 'accept': True})
            add('UI-5', 'HTTP 후보 수락', code == 200 and bool(body.get('processed')), status=code, body=body)
            s.wait(lambda m: m.waiting_departure_confirm, 30, '출발 확인')
            code, body = http('POST', f'/api/missions/{mid}/departure', {'confirmed': True})
            add('UI-6', 'HTTP 출발 확인', code == 200 and bool(body.get('started')), status=code, body=body)
            s.wait(lambda m: m.mission_result == 1, 40, '도착')
            code, body = http('POST', f'/api/missions/{mid}/control', {'command': 'FINISH'}, token)
            add('UI-7', 'HTTP 종료', code == 200 and bool(body.get('success')), status=code, body=body)
            s.idle(90)
            # 3) 미발견 → 연락처 저장
            s.item('robot1', None)
            code, body = submit('지갑', '', '', ['zone_a', 'zone_b', 'zone_c'])
            assert code == 200 and body.get('accepted'), body
            mid = body['mission_id']
            s.wait(lambda m: m.mission_result == 2, 90, '미발견')
            s.spin(0.5)
            code, body = http('POST', f'/api/missions/{mid}/contact', {'phone': '+821012345678'})
            add('S05-web', '미발견 뒤 연락처(합성 번호) 저장', code == 200, status=code, body=body)
            http('POST', f'/api/missions/{mid}/control', {'command': 'FINISH'}, token)
            s.idle(90)
            # 4) 관리자 화면 자료
            code, body = http('GET', '/api/robots/robot1/camera', token=token)
            add('UI-8', '관리자 카메라 API(가짜 스택에는 카메라 토픽 없음)', None, status=code)
            code, body = http('GET', '/api/robot-logs', token=token)
            add('UI-9', '로봇별 작업 기록 API', None, status=code, sample=str(body)[:300])
            page = (ROOT / 'ros2_ws/src/trace_ui/frontend/src/pages/AdminView.js').read_text()
            line = next(x.strip() for x in page.splitlines() if 'FINISH:' in x and 'usable' in x)
            add('S17-D', '길 막힘 미션에서 관리자 종료 버튼 활성(코드 확인)', 'outcome !== "BLOCKED"' not in line, code_line=line)
            s.spin(1.0)
            found = violations(s.read_events())
            add('INV', '관제 불변식 위반 0', not found, violations=found)
    except Exception:  # noqa: BLE001
        error = traceback.format_exc()
        print(error, flush=True)
    finally:
        if proc and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(5)
    (OUT / f'{LABEL}.json').write_text(json.dumps(
        {'scenario': LABEL, 'checks': checks, 'error': error, 'shutdown': getattr(stack, 'shutdown', None)},
        ensure_ascii=False, indent=1, default=str))


main()
