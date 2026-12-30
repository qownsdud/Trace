"""UIG-Q01: 신고, 후보 응답, 출발 확인의 성공 횟수와 응답 시간을 잰다. 가상 관제만 사용한다.
실행: 저장소 최상위에서 ros2_ws/src/trace_ui/.venv/bin/python <이 파일> [미션 수]"""
import csv
import os
from pathlib import Path
import socket
import statistics
import sys
import tempfile
import threading
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "ros2_ws/src/trace_ui"))
folder = tempfile.mkdtemp(prefix="uig_q01_")
os.environ.update(ROS_MODE="mock", TRACE_UI_DATA=folder, TRACE_ADMIN_DB=f"{folder}/admin.sqlite3",
                  TRACE_PATROL_DB=f"{folder}/patrol.sqlite3", TRACE_FAKE_STEP="0.05")
import httpx  # noqa: E402
import uvicorn  # noqa: E402
from backend import fixture  # noqa: E402
from backend.main import app  # noqa: E402

fixture.INTERVAL = 0.02  # 가상 관제가 다음 단계로 넘어가는 대기만 줄인다. 요청 처리 코드는 그대로다.
count = int(sys.argv[1]) if len(sys.argv) > 1 else 30
listener = socket.socket()
listener.bind(("127.0.0.1", 0))
server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
threading.Thread(target=server.run, kwargs={"sockets": [listener]}, daemon=True).start()
while not server.started:
    time.sleep(0.05)
client = httpx.Client(base_url=f"http://127.0.0.1:{listener.getsockname()[1]}", timeout=10)
rows = []


def send(kind, path, body, key):
    start = time.perf_counter()
    response = client.post(path, json=body)
    elapsed = (time.perf_counter() - start) * 1000
    answer = response.json()
    rows.append([kind, response.status_code, answer.get(key) is True, round(elapsed, 2)])
    return answer


def wait_for(check):
    limit = time.monotonic() + 5
    while time.monotonic() < limit:
        mission = app.state.status.mission
        if check(mission):
            return mission
        time.sleep(0.005)
    raise TimeoutError(mission["status_message"])


for number in range(count):
    answer = send("신고", "/api/missions", {"item_type": "가방", "color": "검정", "features": f"시험 {number}",
                  "selected_zones": ["zone_a", "zone_b"], "user_wait_zone_id": "wait_desk"}, "accepted")
    name = answer["mission_id"]
    mission = wait_for(lambda value: value["pending_candidate"])
    send("후보 응답", f"/api/candidates/{mission['pending_candidate']['candidate_id']}/decision",
         {"mission_id": name, "accept": True}, "processed")
    wait_for(lambda value: value["waiting_departure_confirm"])
    send("출발 확인", f"/api/missions/{name}/departure", {"confirmed": True}, "started")
    wait_for(lambda value: value["outcome"] == "ARRIVED")
    client.post(f"/api/missions/{name}/control", json={"command": "FINISH", "reason": "시험"}).raise_for_status()

with open(HERE / "requests.csv", "w", newline="", encoding="utf-8") as file:
    csv.writer(file).writerows([["종류", "HTTP", "성공", "응답_ms"], *rows])
for kind in ("신고", "후보 응답", "출발 확인"):
    part = [row for row in rows if row[0] == kind]
    times = sorted(row[3] for row in part)
    p95 = times[-(-95 * len(times) // 100) - 1]  # 최근접 순위 방식
    print(f"| {kind} | {sum(row[1] == 200 and row[2] for row in part)}/{len(part)}회 | "
          f"{statistics.mean(times):.1f} | {p95:.1f} | {times[-1]:.1f} |")
server.should_exit = True
