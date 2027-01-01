#!/usr/bin/env python3
"""원본 파일의 시각과 실행 조건을 raw/environment.json에 모은다. 원본 사본을 정리하기 전에 실행한다."""

import json
from datetime import datetime
from pathlib import Path
import platform
import subprocess

BASE = Path(__file__).resolve().parents[1]
S = 'experiments/additional_validation/scripts'
SEQ = f'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && flock -w 30 -x ~/trace-ai/night.lock'
PLAN = {  # 폴더: (도메인, 명령, 장애 주입, 판정 기준)
    'scenarios_run1': (88, f'{S}/scenarios.py <OUT>', '가짜 노드 파라미터, SIGSTOP, 드라이버 발행', 'scenarios.py의 조건별 식'),
    'scenarios_run2': (88, f'{S}/scenarios.py <OUT> s10_spot', 'robot1 재검출 끔', '같음'),
    'scenarios_run3': (88, f'{S}/scenarios.py <OUT> s10_spot race_submit_patrol_detection race_accept_fault', '같음', '같음'),
    'scenarios_run4': (88, f'{S}/scenarios.py <OUT> s10_spot fault_before_accept freeze_*', '같음', '같음'),
    'endurance_run1': (88, f'{S}/endurance.py <OUT> 30', 'robot2 위치 발행 중지, robot1 길 막힘', '미션 종료와 IDLE 복귀, 재개는 복귀 4초 뒤 1회'),
    'endurance_run2': (88, f'{S}/endurance.py <OUT> 30', '같음', '재개는 0.5초마다 재요청, 최대 15초'),
    'uicompat': (89, f'{S}/uicompat.py <OUT> ui_main|ui_branch_dddf449 <UI_ROOT>', '없음(합성 신고)', 'uicompat.py'),
    'uicompat_run2': (89, '같음', '없음', '같음(연락처를 E.164 형식으로 수정)'),
    'shutdown': ('90, 91', f'{S}/shutdown.py <OUT>', '상태별 SIGINT·SIGINT 2회·SIGTERM', '신호 뒤 10초(launch는 25초) 안에 종료'),
    'p2': (88, f'{S}/p2.py <OUT> hangdump sensitivity, 이어서 overhead', 'robot1 위치·비전 상태 발행 중지', '측정만(합격 기준 없음)'),
}


# 기능: git 명령의 출력을 돌려준다.
def git(*args):
    return subprocess.run(['git', *args], cwd=BASE, capture_output=True, text=True, check=True).stdout.strip()


runs = {}
for name, (domain, command, fault, rule) in PLAN.items():
    times = [p.stat().st_mtime for p in (BASE / 'raw' / name).rglob('*') if p.is_file()]
    runs[name] = {'first_file': datetime.fromtimestamp(min(times)).isoformat(timespec='seconds'),
                  'last_file': datetime.fromtimestamp(max(times)).isoformat(timespec='seconds'),
                  'ros_domain_id': domain, 'command': f'{SEQ} python3 {command}', 'fault': fault, 'criteria': rule}
info = {
    'git_head_at_test': git('rev-parse', 'HEAD'), 'product_code_sha': '55f5df64 (이후 ros2_ws 변경은 README 1줄)',
    'origin_main': git('rev-parse', 'origin/main'), 'ui_branch': git('rev-parse', 'origin/test-trace-mock-verification'),
    'os': platform.platform(), 'cpu': 'Intel Core i5-9400F (6 core)', 'ram_gib': 31, 'ros': 'Jazzy, rmw_fastrtps_cpp',
    'network': 'ROS_LOCALHOST_ONLY=1', 'mode': 'FAKE (실물 로봇·카메라·Nav2 없음)',
    'instrumentation': 'scripts/traced_node.py가 원본 함수를 감싸 사건을 기록. 제품 코드는 바꾸지 않음',
    'runs': runs,
}
(BASE / 'raw/environment.json').write_text(json.dumps(info, ensure_ascii=False, indent=1))
