"""Nav2 프로그램별 CPU 사용량을 1초마다 CSV에 적는다. 100%는 CPU 코어 1개를 모두 쓴 것이다.

실행: python3 cpu_log.py <저장할 CSV>   (record_run.sh가 자동으로 실행한다)
"""
import csv
import os
import sys
import time

import psutil

# 기록할 Nav2 프로그램 이름(리눅스가 15자까지만 보여 주므로 앞부분으로 비교한다)
NAMES = ('controller_server', 'planner_server', 'smoother_server', 'bt_navigator',
         'velocity_smoother', 'collision_monitor', 'behavior_server', 'amcl')
# 가상 시험을 여러 개 동시에 돌릴 때 자기 것만 고르기 위해 통신 번호를 비교한다
DOMAIN = os.environ.get('ROS_DOMAIN_ID', '0')


def find():
    """이름과 통신 번호가 맞는 프로그램을 {번호: (이름, 프로세스)}로 반환한다."""
    found = {}
    for proc in psutil.process_iter(['name']):
        name = next((n for n in NAMES if proc.info['name'] and n.startswith(proc.info['name'])), None)
        try:
            if name and proc.environ().get('ROS_DOMAIN_ID', '0') == DOMAIN:
                proc.cpu_percent()                       # 첫 값은 기준점이라 버린다
                found[proc.pid] = (name, proc)
        except psutil.Error:                             # 확인하는 사이 종료된 프로그램은 건너뛴다
            continue
    return found


with open(sys.argv[1], 'w', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(('time', *NAMES))
    procs = {}
    while True:
        procs = procs or find()                          # Nav2가 늦게 켜져도 찾을 때까지 다시 본다
        time.sleep(1.0)
        row = dict.fromkeys(NAMES, '')
        for pid, (name, proc) in list(procs.items()):
            try:
                row[name] = proc.cpu_percent()
            except psutil.Error:
                procs.pop(pid)                           # 꺼진 프로그램은 목록에서 뺀다
        writer.writerow((f'{time.time():.2f}', *row.values()))
        file.flush()                                     # 갑자기 꺼져도 앞부분은 남긴다
