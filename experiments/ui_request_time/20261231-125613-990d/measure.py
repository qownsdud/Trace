"""UIG-Q01: 실제 관제 노드와 가짜 로봇을 연결한 Gateway의 응답 시간을 잰다. 실제 로봇이 켜진 통신망에서는 실행하지 않는다.
실행: README.md의 순서로 관제와 Gateway를 켠 뒤 python <이 파일> <포트> <stop|find> <횟수> <최대 시간(초)>"""
import csv
import json
from pathlib import Path
import statistics
import sys
import time

import httpx
from websockets.sync.client import connect

port, kind, count, limit = int(sys.argv[1]), sys.argv[2], int(sys.argv[3]), float(sys.argv[4])
client = httpx.Client(base_url=f"http://127.0.0.1:{port}", timeout=10)
token = client.post("/api/login", json={"role": "admin", "login_id": "tester", "password": "test-pw"}).json()["token"]
rows, begin = [], time.monotonic()
link = connect(f"ws://127.0.0.1:{port}/ws/status")
link.send(token)


def wait_for(check, seconds=25):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        mission = json.loads(link.recv(timeout=5)).get("mission")
        if mission and check(mission):
            return mission
    raise TimeoutError(mission and mission["status_message"])


def send(name, path, body, key):
    start = time.perf_counter()
    response = client.post(path, json=body, headers={"Authorization": f"Bearer {token}"})
    elapsed = (time.perf_counter() - start) * 1000
    answer = response.json()
    rows.append([name, response.status_code, answer.get(key) is True, round(elapsed, 2)])
    return answer


def control(mission, command):
    send({"ABORT": "중단", "FINISH": "종료"}[command], f"/api/missions/{mission}/control",
         {"command": command, "reason": "시험"}, "success")


wait_for(lambda value: value["fc_stage"] == "FC-01" and not value["mission_id"])
time.sleep(3)  # 두 로봇의 위치와 비전 신호가 관제에 모두 도착할 때까지 기다린다.
for number in range(count):
    if time.monotonic() - begin > limit:
        break
    answer = send("신고", "/api/missions", {"item_type": "가방", "color": "검정", "features": f"시험 {number}",
                  "selected_zones": ["zone_a", "zone_b"], "user_wait_zone_id": "wait_desk"}, "accepted")
    name = answer.get("mission_id")
    if not answer.get("accepted"):
        print("접수되지 않음", answer)
        break
    if kind == "find":
        mission = wait_for(lambda value: value["pending_candidate"])
        send("후보 응답", f"/api/candidates/{mission['pending_candidate']['candidate_id']}/decision",
             {"mission_id": name, "accept": True}, "processed")
        wait_for(lambda value: value["waiting_departure_confirm"])
        send("출발 확인", f"/api/missions/{name}/departure", {"confirmed": True}, "started")
        wait_for(lambda value: value["mission_result"] == 1)
    else:
        wait_for(lambda value: value["mission_id"] == name)
        control(name, "ABORT")
        wait_for(lambda value: value["mission_result"] == 3)
    control(name, "FINISH")
    wait_for(lambda value: not value["mission_id"])
with open(Path(__file__).with_name(f"requests_{kind}.csv"), "w", newline="", encoding="utf-8") as file:
    csv.writer(file).writerows([["종류", "HTTP", "성공", "응답_ms"], *rows])
for name in dict.fromkeys(row[0] for row in rows):
    part = [row for row in rows if row[0] == name]
    times = sorted(row[3] for row in part)
    print(f"| {name} | {sum(row[1] == 200 and row[2] for row in part)}/{len(part)}회 | {statistics.mean(times):.1f} | "
          f"{times[-(-95 * len(times) // 100) - 1]:.1f} | {times[-1]:.1f} |")
