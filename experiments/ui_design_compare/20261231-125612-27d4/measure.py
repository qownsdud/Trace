"""UIG-Q03: 화면과 Gateway에서 고른 방법을 다른 방법과 비교한다. 지도와 단어장은 실제 파일, 상태 값은 합성이다.
실행: 저장소 최상위에서 ros2_ws/src/trace_ui/.venv/bin/python <이 파일>"""
import asyncio
import csv
import hashlib
from itertools import permutations
import json
from math import hypot
import os
from pathlib import Path
import re
import socket
import statistics
import subprocess
import sys
import tempfile
import threading
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/trace_ui"))
folder = tempfile.mkdtemp(prefix="uig_q03_")
os.environ.update(ROS_MODE="mock", TRACE_UI_DATA=folder, TRACE_ADMIN_DB=f"{folder}/admin.sqlite3",
                  TRACE_PATROL_DB=f"{folder}/patrol.sqlite3")
import httpx  # noqa: E402
from PIL import Image  # noqa: E402
import uvicorn  # noqa: E402
import websockets  # noqa: E402
import yaml  # noqa: E402
from backend import main, robots, route  # noqa: E402
from backend.contract import BRINGUP, load_zones  # noqa: E402
from backend.words import LANGUAGES, WORD_FILE, clean  # noqa: E402
from trace_storage import PatrolStore  # noqa: E402

rows = []


def add(topic, option, name, value, unit):
    rows.append([topic, option, name, value, unit])
    print(f"{topic} | {option} | {name} | {value} {unit}")


def timed(work, count):
    times = []
    for _ in range(count):
        start = time.perf_counter()
        work()
        times.append((time.perf_counter() - start) * 1000)
    times.sort()
    return round(statistics.median(times), 3), round(times[-(-95 * count // 100) - 1], 3)


# 1. 구역 순서: 고객 순서 15가지(1~3곳)마다 남은 구역을 붙이는 방법을 비교한다.
zones = load_zones()["zones"]
metadata = yaml.safe_load((BRINGUP / "maps/map.yaml").read_text())
image = Image.open(BRINGUP / "maps" / metadata["image"])
planner = route.RoutePlanner(zones, image, metadata)
names = planner.zones


def nearest(visited):
    order, rest = list(visited), [name for name in names if name not in visited]
    while rest:
        order.append(min(rest, key=lambda name: planner.legs[order[-1], name][0]))
        rest.remove(order[-1])
    return order


methods = {"전수 비교(선택)": lambda visited: planner.plan(visited)["sequence"], "가까운 구역부터": nearest,
           "이름순(A, B, C)": lambda visited: [*visited, *[name for name in names if name not in visited]],
           "고객 순서 무시, 전체 최단": lambda visited: min(map(list, permutations(names)), key=planner.distance)}
cases = [list(case) for size in (1, 2, 3) for case in permutations(names, size)]
for method, order in methods.items():
    total = [planner.distance(order(case)) for case in cases]
    add("구역 순서", method, "평균 이동거리(15가지)", round(statistics.mean(total), 2), "m")
    for case in cases[:3]:
        add("구역 순서", method, f"{case[0]}만 고른 경우", round(planner.distance(order(case)), 2), "m")
add("구역 순서", "전수 비교(선택)", "계산 시간 중앙값 / P95", " / ".join(map(str, timed(lambda: planner.plan(["zone_a"]), 200))), "ms")
for count in (3, 5, 7, 8, 9):
    legs = {(a, b): abs(a - b) + 1.0 for a in range(count) for b in range(count)}
    work = lambda: min(permutations(range(count)), key=lambda order: sum(map(legs.get, zip(order, order[1:]))))  # noqa: E731
    add("구역 순서", f"전수 비교, 남은 구역 {count}곳(합성)", "계산 시간", timed(work, 3)[0], "ms")

# 2. 벽 여유: 값마다 길이 이어지는지와 거리를 본다.
for clearance in (0.0, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35):
    route.CLEARANCE = clearance
    try:
        value = round(route.RoutePlanner(zones, image, metadata).plan(["zone_a"])["distance_m"], 2)
    except (ValueError, KeyError):
        value = "길 없음"
    add("벽 여유", f"{clearance} m", "A만 고른 경우 이동거리", value, "m")
route.CLEARANCE = 0.2
points = [(zone["zone_id"], point) for zone in zones for point in [*zone["search_waypoints"], zone["safe_arrival_pose"]]]
right = sum(route.zone_at(zones, point["x"], point["y"]) == name for name, point in points)
add("구역 판정", "직사각형 범위(선택)", "등록 지점이 제 구역에 들어감", f"{right}/{len(points)}", "개")

# 3. 관리자 지도 경로 점: 원래 경로와 줄인 경로의 크기와 어긋남.
cells = [cell for a, b in zip(["zone_b"], ["zone_c"]) for cell in planner.legs[a, b][1]]
line = [(point["x"], point["y"]) for point in map(planner.point, cells)]


def gap(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    along = max(0, min(1, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / ((dx * dx + dy * dy) or 1)))
    return hypot(point[0] - a[0] - along * dx, point[1] - a[1] - along * dy)


for limit in (10_000, 80, 40, 20):
    robots.MAX_POINTS = limit
    kept = [(point["x"], point["y"]) for point in robots.shorten(line)["points"]]
    worst = max(min(gap(point, a, b) for a, b in zip(kept, kept[1:])) for point in line)
    add("경로 점 수", f"최대 {limit}개", "남은 점 / 크기 / 최대 어긋남",
        f"{len(kept)} / {len(json.dumps(robots.shorten(line)))} / {worst:.3f}", "개 / 바이트 / m")
robots.MAX_POINTS = 80

# 4. 비밀번호 해시 비용.
for power in (12, 13, 14, 15, 16):
    work = lambda: hashlib.scrypt(b"test-pw", salt=b"0" * 16, n=2 ** power, r=8, p=1, maxmem=2 ** 28)  # noqa: E731
    middle, p95 = timed(work, 30)
    add("비밀번호 해시", f"scrypt n=2^{power}", "1회 시간 중앙값 / P95 / 메모리", f"{middle} / {p95} / {2 ** power * 1024 // 2 ** 20}", "ms / ms / MiB")

# 5. 순찰 DB 조회 시간: 물품 수를 늘린다. 서로 1 m씩 떨어뜨려 다른 물품으로 저장되게 한다.
import sqlite3  # noqa: E402
from uuid import uuid4  # noqa: E402
for count in (100, 1000, 10000):
    path = Path(folder) / f"size{count}.sqlite3"
    store = PatrolStore(path)
    store.record_observation("first", "wallet", "zone_a", -5.0, 0.0, 0.9, "robot1")
    with sqlite3.connect(path) as database:
        columns = [row[1] for row in database.execute("PRAGMA table_info(observations)")]
        base = dict(zip(columns, database.execute("SELECT * FROM observations").fetchone()))
        database.executemany(f"INSERT INTO observations VALUES ({','.join('?' * len(columns))})",
                             [list({**base, "observation_id": uuid4().hex, "x": float(number)}.values()) for number in range(count - 1)])
    add("순찰 DB", f"SQLite, 물품 {count}개", "목록 조회 중앙값 / P95", " / ".join(map(str, timed(store.find_observations, 30))), "ms")
    number = iter(range(10 ** 6))
    write = lambda: store.record_observation(uuid4().hex, "wallet", "zone_a", next(number) % 50 + 0.1, 0.0, 0.9, "robot1")  # noqa: E731
    add("순찰 DB", f"SQLite, 물품 {count}개", "관측 저장 중앙값 / P95", " / ".join(map(str, timed(write, 30))), "ms")


# 6. 상태 전달: 같은 상태 변화를 WebSocket과 주기 조회로 함께 받아 비교한다.
@main.app.get("/measure/status")
def read_status():
    return main.app.state.status.payload()


async def transport():
    app = main.app
    listener = socket.socket()
    listener.bind(("127.0.0.1", 0))
    url = f"127.0.0.1:{listener.getsockname()[1]}"
    server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
    task = asyncio.create_task(server.serve(sockets=[listener]))
    while not server.started:
        await asyncio.sleep(0.05)

    # 7. 단어장: 비전 물품 75종의 한국어 표시와, 여섯 언어의 모든 말이 제 물품을 찾는지 본다.
    words = app.state.words
    with WORD_FILE.open(encoding="utf-8-sig", newline="") as file:
        table = list(csv.DictReader(file))
    vision = (HERE / "vision_classes.txt").read_text().split()
    seed = subprocess.run(["git", "show", "1a8759f:ros2_ws/src/trace_ui/backend/seed.sql"], cwd=ROOT,
                          capture_output=True, text=True, check=True).stdout
    old = {clean(name) for name in re.findall(r"class_(?:translations|synonyms) VALUES \('\w+','en','([^']*)'\)", seed)}
    old |= {clean(name) for name in re.findall(r"item_classes VALUES \('\w+','([^']*)'", seed)}
    add("물품 이름", "처음 단어장(21종)", "비전 물품 중 한국어로 바꿀 수 있는 수", f"{sum(clean(key) in old for key in vision)}/{len(vision)}", "종")
    add("물품 이름", "넓힌 단어장(선택)", "비전 물품 중 한국어로 바꾼 수", f"{sum(words.name(key) != key for key in vision)}/{len(vision)}", "종")
    for language in LANGUAGES:
        spoken = [(name, row["class_key"]) for row in table for name in row[language].split("/")]
        hit = sum(words.find(name, language) == [key] for name, key in spoken)
        add("물품 이름", "넓힌 단어장(선택)", f"{language} 말이 제 물품으로 바뀜", f"{hit}/{len(spoken)}", "개")
        for name, key in spoken:
            if words.find(name, language) != [key]:
                print("   다름", language, name, key, words.find(name, language))
    add("물품 이름", "넓힌 단어장(선택)", "신고 1건 변환 중앙값 / P95", " / ".join(map(str, timed(lambda: words.to_korean("negro mochila", "es"), 1000))), "ms")

    status = app.state.status
    app.state.bridge.task.cancel()
    base, sent, seen = dict(status.mission), {}, {}
    methods = {"WebSocket(선택)": None, "0.2초마다 조회": 0.2, "1초마다 조회": 1.0}
    traffic = {name: [0, 0] for name in methods}
    done = asyncio.Event()

    def got(name, text):
        traffic[name][0] += 1
        traffic[name][1] += len(text.encode())
        message = json.loads(text)["mission"]["status_message"]
        seen.setdefault((name, message), time.perf_counter())

    async def push(name):
        async with websockets.connect(f"ws://{url}/ws/status") as link:
            async for text in link:
                got(name, text)

    async def poll(name, period):
        async with httpx.AsyncClient() as client:
            due = time.perf_counter()
            while not done.is_set():
                got(name, (await client.get(f"http://{url}/measure/status")).text)
                due += period
                await asyncio.sleep(max(0, due - time.perf_counter()))

    tasks = [asyncio.create_task(push(name) if period is None else poll(name, period)) for name, period in methods.items()]
    await asyncio.sleep(1)
    begin = time.perf_counter()
    before = {name: list(value) for name, value in traffic.items()}
    for number in range(30):
        text = f"비교 {number}"
        sent[text] = time.perf_counter()
        status.on_mission({**base, "mission_id": "uig-q03", "fc_stage": "FC-04", "status_message": text})
        await asyncio.sleep(1.13 if number % 2 else 1.27)  # 1초 조회와 같은 박자로 맞지 않게 한다.
    length = time.perf_counter() - begin
    done.set()
    await asyncio.sleep(0.3)
    for name in methods:
        delay = sorted((seen[name, text] - at) * 1000 for text, at in sent.items() if (name, text) in seen)
        add("상태 전달", name, "받은 변화", f"{len(delay)}/30", "회")
        add("상태 전달", name, "지연 평균 / P95 / 최대", f"{statistics.mean(delay):.1f} / {delay[-(-95 * len(delay) // 100) - 1]:.1f} / {delay[-1]:.1f}", "ms")
        add("상태 전달", name, "분당 응답 수 / 크기", f"{(traffic[name][0] - before[name][0]) / length * 60:.0f} / {(traffic[name][1] - before[name][1]) / length * 60 / 1000:.1f}", "회 / kB")
    size = len(json.dumps(status.payload("admin"), ensure_ascii=False).encode())
    for period in (1 / 15, 0.5, 1.0):
        add("관리자 갱신", f"{period:.3f}초마다", "초당 전송량(1명, 상태 1건 크기로 계산)", round(size / period / 1000, 1), "kB/s")
    for item in tasks:
        item.cancel()
    server.should_exit = True
    await task


asyncio.run(transport())
with open(HERE / "compare.csv", "w", newline="", encoding="utf-8") as file:
    csv.writer(file).writerows([["항목", "방법", "지표", "값", "단위"], *rows])
