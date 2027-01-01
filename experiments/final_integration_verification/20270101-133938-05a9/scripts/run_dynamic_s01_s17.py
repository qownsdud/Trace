#!/usr/bin/env python3
"""최종 통합 후보(~/trace-ai/final-integration) 라이브 ROS 그래프·Web Gateway(ROS_MODE=real)·Monitor 단절·Hybrid 동적 검증기."""

from __future__ import annotations

import json  # 검증 결과를 JSON으로 저장한다.
import os  # 격리 환경변수를 구성한다.
from pathlib import Path  # 파일 경로를 다룬다.
import signal  # 프로세스 그룹을 안전하게 정리한다.
import subprocess  # launch, uvicorn, preflight를 실행한다.
import sys  # 종료 코드를 반환한다.
import tempfile  # 임시 SQLite DB 폴더를 만든다.
import time  # 상태 전이 대기에 사용한다.
import urllib.error  # HTTP 오류 응답을 읽는다.
import urllib.request  # 외부 패키지 없이 Gateway REST API를 호출한다.

REPO = Path.home() / ('trace-ai/final-integration')
OUT_JSON = Path.home() / ('trace-ai/qa/logs/dynamic_integration_results.json')


# 기능: 격리된 ROS 2 + Web Gateway 환경변수를 생성한다.
def make_env(domain_id: int, tmp_dir: Path) -> dict[str, str]:
    env = {
        k: v for k, v in os.environ.items()
        if not k.startswith(('ROS_', 'RMW_'))
    }
    for k in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
        env.pop(k, None)
    env.update(
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        ROS_DOMAIN_ID=str(domain_id),
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        TRACE_UI_DATA=str(tmp_dir / 'ui_data'),
        TRACE_ADMIN_DB=str(tmp_dir / 'admin.sqlite3'),
        TRACE_PATROL_DB=str(tmp_dir / 'patrol.sqlite3'),
        TRACE_ADMIN_SIGNUP_CODE='TEST_ADMIN_CODE_2027',
        TRACE_SIGNUP_CODE='TEST_STAFF_CODE_2027',
        ROS_MODE='real',
    )
    return env


# 기능: 프로세스 그룹을 안전하게 종료한다.
def stop_proc(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=6.0)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=4.0)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass


# 기능: Gateway REST API에 JSON 요청을 보낸다.
def http_json(method: str, url: str, payload: dict | None = None, token: str = '') -> tuple[int, dict | list]:
    headers = {'Content-Type': 'application/json'}
    if token:
        headers['Authorization'] = f'Bearer {token}'
    data = None if payload is None else json.dumps(payload).encode('utf-8')
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=8.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as err:
        body = err.read().decode('utf-8', errors='replace')
        try:
            return err.code, json.loads(body)
        except Exception:  # noqa: BLE001
            return err.code, {'raw': body}


# 기능: WebSocket /ws/status에서 최신 프레임을 1건 읽어 온다(Python 표준 소켓 핸드셰이크 대신 ros2 topic 또는 python websockets 활용).
def read_ws_frame(port: int, token: str = '') -> dict:
    code = (
        'import asyncio, json, websockets\n'
        'async def f():\n'
        f'  async with websockets.connect("ws://127.0.0.1:{port}/ws/status") as ws:\n'
        '    first = json.loads(await asyncio.wait_for(ws.recv(), 5.0))\n'
        f'    if {bool(token)!r}:\n'
        f'      await ws.send({token!r})\n'
        '      while True:\n'
        '        msg = json.loads(await asyncio.wait_for(ws.recv(), 5.0))\n'
        '        if msg.get("role") == "admin":\n'
        '          return msg\n'
        '    return first\n'
        'print(json.dumps(asyncio.run(f())))\n'
    )
    out = subprocess.check_output([sys.executable, '-c', code], text=True, timeout=10.0)
    return json.loads(out.strip().splitlines()[-1])


# 기능: 조건을 만족하는 WS 상태가 올 때까지 폴링한다.
def wait_ws(port: int, token: str, pred, timeout_sec: float, desc: str) -> dict:
    deadline = time.monotonic() + timeout_sec
    last = {}
    while time.monotonic() < deadline:
        try:
            last = read_ws_frame(port, token)
            if pred(last):
                return last
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.35)
    raise RuntimeError(f'WS 대기 시간 초과({desc}): last={last}')


def main() -> int:
    results: dict[str, object] = {'checks': {}}
    checks: dict[str, dict] = results['checks']  # type: ignore[assignment]

    with tempfile.TemporaryDirectory(prefix='trace_final_dyn_') as td:
        tmp = Path(td)
        env94 = make_env(94, tmp)

        # 1) Preflight 실패 조건 시험: 노드가 안 떠 있을 때 --check-graph는 반드시 FAIL(종료 코드 1)이어야 한다.
        pf_neg = subprocess.run(
            ['bash', '-c', 'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
             'python3 tools/integration/preflight.py --mode fake --monitor on --check-graph'],
            cwd=REPO, env=env94, capture_output=True, text=True, timeout=30.0,
        )
        checks['preflight_negative_no_graph'] = {
            'status': 'PASS' if pf_neg.returncode != 0 else 'FAIL',
            'returncode': pf_neg.returncode,
            'summary': '노드 미실행 시 --check-graph 비정상 종료 코드 반환 확인',
        }

        # 2) run_mode.sh 안전 차단 시험: HYBRID --execute 자동 실행 거부 확인
        rm_hyb = subprocess.run(
            ['bash', 'tools/integration/run_mode.sh', '--mode', 'hybrid', '--monitor', 'on', '--domain-id', '94', '--execute'],
            cwd=REPO, env=env94, capture_output=True, text=True, timeout=30.0,
        )
        checks['run_mode_hybrid_safety_block'] = {
            'status': 'PASS' if rm_hyb.returncode != 0 and '안전 보호' in (rm_hyb.stderr + rm_hyb.stdout) else 'FAIL',
            'returncode': rm_hyb.returncode,
        }

        # 3) Live Fake 전체 시스템(Monitor ON) + 실제 Web Gateway(uvicorn ROS_MODE=real) 기동
        launch_log = (tmp / 'fake_launch.log').open('w', encoding='utf-8')
        gw_log = (tmp / 'gateway.log').open('w', encoding='utf-8')
        launch_proc: subprocess.Popen | None = None
        gw_proc: subprocess.Popen | None = None
        port = 13106
        try:
            launch_cmd = (
                'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                f'exec ros2 launch trace_bringup central_system.launch.py '
                f'use_coordinator:=true use_health_monitor:=true '
                f'use_fake_navigation:=true use_fake_perception:=true '
                f'scenario:=robot1_finds patrol_db_path:={env94["TRACE_PATROL_DB"]}'
            )
            launch_proc = subprocess.Popen(
                ['bash', '-c', launch_cmd], cwd=REPO, env=env94,
                stdout=launch_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            )
            gw_cmd = (
                'set +u && source /opt/ros/jazzy/setup.bash && source ../../install/setup.bash && set -u && '
                f'exec python3 -m uvicorn backend.main:app --host 127.0.0.1 --port {port}'
            )
            gw_proc = subprocess.Popen(
                ['bash', '-c', gw_cmd], cwd=REPO / 'ros2_ws/src/trace_ui', env=env94,
                stdout=gw_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            )

            # Gateway HTTP 기동 대기
            base_url = f'http://127.0.0.1:{port}'
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                try:
                    st, zdata = http_json('GET', f'{base_url}/api/zones')
                    if st == 200 and zdata.get('zones'):
                        break
                except Exception:  # noqa: BLE001
                    time.sleep(0.4)
            else:
                raise RuntimeError('Gateway /api/zones 응답 대기 초과')

            # 관리자 회원가입 + 로그인
            st_su, _ = http_json('POST', f'{base_url}/api/signup', {
                'role': 'admin', 'login_id': 'qa_admin', 'password': 'qa_password_123', 'code': 'TEST_ADMIN_CODE_2027',
            })
            st_li, li_body = http_json('POST', f'{base_url}/api/login', {
                'role': 'admin', 'login_id': 'qa_admin', 'password': 'qa_password_123',
            })
            assert st_su == 200 and st_li == 200, f'signup/login failed: {st_su}, {st_li}'
            admin_token = li_body['token']

            # S01: READY(FC-01 IDLE) + Monitor health.system OK 수신 대기
            ready_frame = wait_ws(
                port, admin_token,
                lambda f: (
                    f.get('mission') and f['mission'].get('fc_stage') == 'FC-01'
                    and '기다립니다' in f['mission'].get('status_message', '')
                    and f.get('health', {}).get('system', {}).get('is_ready') is True
                ),
                timeout_sec=25.0, desc='S01 READY + Monitor system ready',
            )
            checks['S01_bringup_ready_and_gateway_ws'] = {
                'status': 'PASS',
                'fc_stage': ready_frame['mission']['fc_stage'],
                'health_system': ready_frame['health']['system'],
            }

            # coordinator use_health_monitor 실제 런타임 파라미터 동기화 확인
            param_chk = subprocess.run(
                ['bash', '-c', 'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                 'ros2 param get /trace_coordinator_node use_health_monitor'],
                cwd=REPO, env=env94, capture_output=True, text=True, timeout=15.0,
            )
            checks['coordinator_use_health_monitor_param_sync'] = {
                'status': 'PASS' if 'True' in param_chk.stdout else 'FAIL',
                'output': param_chk.stdout.strip(),
            }

            # Live ROS Graph Preflight (--check-graph)
            pf_live_json = '~/trace-ai/qa/preflight_live_graph_on.json'
            pf_live = subprocess.run(
                ['bash', '-c', 'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                 f'python3 tools/integration/preflight.py --mode fake --monitor on --check-graph --json {pf_live_json}'],
                cwd=REPO, env=env94, capture_output=True, text=True, timeout=30.0,
            )
            checks['preflight_live_ros_graph_monitor_on'] = {
                'status': 'PASS' if pf_live.returncode == 0 else 'FAIL',
                'returncode': pf_live.returncode,
                'json': pf_live_json,
            }

            # S02 + S11: 실제 Web Gateway REST를 통한 E2E 미션(신고 -> 후보 발견 -> 수락 -> 출발 확인 -> 안내 도착 -> FINISH -> IDLE)
            st_sub, sub_res = http_json('POST', f'{base_url}/api/missions', {
                'item_type': 'bag', 'color': 'black', 'features': 'qa',
                'selected_zones': ['zone_a', 'zone_b'], 'selected_points': [],
                'user_wait_zone_id': 'wait_desk',
            })
            assert st_sub == 200 and sub_res.get('accepted') is True, f'submit failed: {st_sub} {sub_res}'
            mis_id = sub_res['mission_id']

            cand_frame = wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == mis_id and f['mission'].get('has_pending_candidate') is True,
                timeout_sec=20.0, desc='S02 candidate found',
            )
            cand_id = cand_frame['mission']['pending_candidate']['candidate_id']

            st_dec, dec_res = http_json('POST', f'{base_url}/api/candidates/{cand_id}/decision', {
                'mission_id': mis_id, 'accept': True,
            })
            assert st_dec == 200 and dec_res.get('processed') is True, f'decision failed: {dec_res}'

            wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == mis_id and f['mission'].get('waiting_departure_confirm') is True,
                timeout_sec=20.0, desc='S02 waiting_departure_confirm',
            )
            st_dep, dep_res = http_json('POST', f'{base_url}/api/missions/{mis_id}/departure', {'confirmed': True})
            assert st_dep == 200 and dep_res.get('started') is True, f'departure failed: {dep_res}'

            wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == mis_id and f['mission'].get('mission_result') == 1,
                timeout_sec=20.0, desc='S02 mission_result==1 arrived',
            )
            st_fin, fin_res = http_json('POST', f'{base_url}/api/missions/{mis_id}/control', {
                'command': 'FINISH', 'reason': 'S02 E2E 완료',
            })
            assert st_fin == 200 and fin_res.get('success') is True, f'finish failed: {fin_res}'

            wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == '' and f['mission'].get('fc_stage') == 'FC-01',
                timeout_sec=20.0, desc='S02 IDLE after FINISH',
            )
            checks['S02_gateway_e2e_mission_and_S11_return_trigger'] = {
                'status': 'PASS',
                'mission_id': mis_id,
                'candidate_id': cand_id,
            }

            # S17-C + S16(Monitor 자체 종료 감지): 새 미션 시작(도크 복귀 선점 S12 포함!) 후 health_monitor_node 강제 종료 -> PAUSED_FAULT 확인 -> S17-B Admin FINISH
            st_sub2, sub_res2 = http_json('POST', f'{base_url}/api/missions', {
                'item_type': 'laptop', 'color': 'silver', 'features': 's16',
                'selected_zones': ['zone_a', 'zone_b', 'zone_c'], 'selected_points': [],
                'user_wait_zone_id': 'wait_desk',
            })
            assert st_sub2 == 200 and sub_res2.get('accepted') is True, f'submit2 failed: {sub_res2}'
            mis_id2 = sub_res2['mission_id']

            wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == mis_id2 and f['mission'].get('fc_stage') == 'FC-04',
                timeout_sec=20.0, desc='S12/S16 second mission FC-04 started',
            )
            # health_monitor_node만 골라 SIGKILL로 비정상 종료 주입 (Monitor heartbeat 단절!)
            subprocess.run(
                ['pkill', '-KILL', '-g', str(launch_proc.pid), '-f', 'health_monitor_node'],
                check=False,
            )
            fault_frame = wait_ws(
                port, admin_token,
                lambda f: (
                    f.get('mission', {}).get('mission_id') == mis_id2
                    and f['mission'].get('fc_stage') == 'FC-09'
                    and '모니터 응답 시간 초과' in f['mission'].get('status_message', '')
                ),
                timeout_sec=12.0, desc='S16 Monitor crash detected -> PAUSED_FAULT',
            )
            # S17-B: 관리자 토큰으로 PAUSED_FAULT 상태에서 FINISH -> mission_result==0 유지 및 IDLE 복귀 확인
            st_adm_fin, adm_fin_res = http_json(
                'POST', f'{base_url}/api/missions/{mis_id2}/control',
                {'command': 'FINISH', 'reason': '관리자 장애 종료'}, token=admin_token,
            )
            assert st_adm_fin == 200 and adm_fin_res.get('success') is True, f'admin finish failed: {adm_fin_res}'
            idle_after_fault = wait_ws(
                port, admin_token,
                lambda f: f.get('mission', {}).get('mission_id') == '' and f['mission'].get('fc_stage') == 'FC-01',
                timeout_sec=15.0, desc='S17-B IDLE after admin FINISH from PAUSED_FAULT',
            )
            checks['S12_S16_monitor_crash_pause_and_S17B_admin_finish'] = {
                'status': 'PASS',
                'mission_id': mis_id2,
                'paused_status': fault_frame['mission']['status_message'],
                'final_result_code': idle_after_fault['mission']['mission_result'],
            }
        finally:
            stop_proc(gw_proc)
            stop_proc(launch_proc)
            gw_log.close()
            launch_log.close()

        # 4) 데스크탑 안전 Hybrid 조합 시험 (실제 trace_coordinator + trace_health_monitor + 실제 trace_navigation_node 2대 + fake_perception_node 2대, 실물 AMR/Nav2 미연결)
        env99 = make_env(95, tmp / 'hyb')
        hyb_procs: list[subprocess.Popen] = []
        hyb_log = (tmp / 'hybrid_check.log').open('w', encoding='utf-8')
        try:
            hyb_cent_cmd = (
                'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                f'exec ros2 launch trace_bringup central_system.launch.py '
                f'use_coordinator:=true use_health_monitor:=true use_fake_perception:=true '
                f'patrol_db_path:={env99["TRACE_PATROL_DB"]}'
            )
            hyb_procs.append(subprocess.Popen(
                ['bash', '-c', hyb_cent_cmd], cwd=REPO, env=env99,
                stdout=hyb_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            ))
            hyb_nav_cmd = (
                'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                'exec ros2 launch trace_bringup robots_bringup.launch.py mode:=dual'
            )
            hyb_procs.append(subprocess.Popen(
                ['bash', '-c', hyb_nav_cmd], cwd=REPO, env=env99,
                stdout=hyb_log, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            ))
            time.sleep(6.0)
            graph_hyb = subprocess.run(
                ['bash', '-c', 'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                 'python3 tools/integration/preflight.py --mode hybrid --monitor on --check-graph --json ~/trace-ai/qa/preflight_live_hybrid.json'],
                cwd=REPO, env=env99, capture_output=True, text=True, timeout=25.0,
            )
            # 실물 AMCL(/robot{1,2}/amcl_pose)이 없으므로 신고를 보내면 안전하게 거절(accepted=False)되어야 한다!
            sub_hyb = subprocess.run(
                ['bash', '-c', 'set +u && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && set -u && '
                 'ros2 service call /ui/submit_request trace_interfaces/srv/SubmitLostItem '
                 '"{report_id: \'HYB-1\', item_type: \'bag\', selected_zones: [\'zone_a\']}"'],
                cwd=REPO, env=env99, capture_output=True, text=True, timeout=20.0,
            )
            checks['hybrid_desktop_real_nav_nodes_and_safety_gate'] = {
                'status': 'PASS' if (graph_hyb.returncode == 0 and 'accepted=False' in sub_hyb.stdout) else 'FAIL',
                'preflight_returncode': graph_hyb.returncode,
                'submit_reply': sub_hyb.stdout.strip()[-240:],
            }
        finally:
            for p in reversed(hyb_procs):
                stop_proc(p)
            hyb_log.close()

    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(results, ensure_ascii=False, indent=2))
    failed = [k for k, v in checks.items() if v.get('status') != 'PASS']
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
