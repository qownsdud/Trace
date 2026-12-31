"""UIG-Q02: 상태가 직원 화면에 보이는 시간과, 끊긴 뒤 현재 상태로 돌아오는 시간을 잰다. 합성 상태만 사용한다.
실행: 저장소 최상위에서 ros2_ws/src/trace_ui/.venv/bin/python <이 파일> [반영 횟수] [복원 횟수] [끊는 시간(초)]"""
import asyncio
import csv
import os
from pathlib import Path
import shutil
import socket
import statistics
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "ros2_ws/src/trace_ui"))
folder = tempfile.mkdtemp(prefix="uig_q02_")
os.environ.update(ROS_MODE="mock", TRACE_UI_DATA=folder, TRACE_ADMIN_DB=f"{folder}/admin.sqlite3",
                  TRACE_PATROL_DB=f"{folder}/patrol.sqlite3")
from playwright.async_api import async_playwright  # noqa: E402
import uvicorn  # noqa: E402
from backend.accounts import AccountStore  # noqa: E402
from backend.main import app  # noqa: E402

CHANGES, CUTS, CUT_SEC = [int(sys.argv[i]) if len(sys.argv) > i else value for i, value in ((1, 30), (2, 10), (3, 5))]
# 문구가 화면에 그려진 시각을 같은 PC의 시계로 남긴다.
WATCH = """() => { window.shown = {}; const node = document.getElementById('message');
new MutationObserver(() => { const text = node.textContent;
  requestAnimationFrame(() => { window.shown[text] ??= Date.now(); }); })
  .observe(node, {childList: true, characterData: true, subtree: true}); }"""


def summary(name, values, total):
    values = sorted(values)
    p95 = values[-(-95 * len(values) // 100) - 1]
    print(f"| {name} | {len(values)}/{total}회 | {statistics.mean(values):.0f} | {p95:.0f} | {values[-1]:.0f} |")


async def main():
    listener = socket.socket()
    listener.bind(("127.0.0.1", 0))
    port = listener.getsockname()[1]
    server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
    task = asyncio.create_task(server.serve(sockets=[listener]))
    while not server.started:
        await asyncio.sleep(0.05)
    AccountStore(Path(os.environ["TRACE_ADMIN_DB"])).add("staff", "tester", "test-pw")
    status = app.state.status
    app.state.bridge.task.cancel()  # 가상 관제의 주기 발행을 멈추고 시험 상태만 보낸다.
    base = dict(status.mission)

    def publish(text):
        sent = time.time() * 1000
        status.on_mission({**base, "mission_id": "uig-q02", "fc_stage": "FC-04", "status_message": text})
        return sent

    # 브라우저와 Gateway 사이의 연결만 끊기 위한 중계기다.
    writers, link = set(), {"open": True}

    async def pipe(reader, writer):
        try:
            while data := await reader.read(65536):
                writer.write(data)
                await writer.drain()
        except OSError:
            pass
        finally:
            writer.close()

    async def relay(reader, writer):
        if not link["open"]:
            writer.transport.abort()
            return
        upstream_reader, upstream = await asyncio.open_connection("127.0.0.1", port)
        writers.update((writer, upstream))
        await asyncio.gather(pipe(reader, upstream), pipe(upstream_reader, writer))
        writers.difference_update((writer, upstream))

    proxy = await asyncio.start_server(relay, "127.0.0.1", 0)
    rows = []
    async with async_playwright() as playwright:
        browser = await playwright.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"))
        print("브라우저:", browser.version)
        page = await browser.new_page()
        await page.goto(f"http://127.0.0.1:{proxy.sockets[0].getsockname()[1]}/staff")
        await page.get_by_label("아이디").fill("tester")
        await page.get_by_label("비밀번호").fill("test-pw")
        await page.get_by_role("button", name="로그인").click()
        await page.wait_for_function("document.getElementById('connection').dataset.open === 'true'")
        await page.evaluate(WATCH)

        async def shown(text, timeout):
            handle = await page.wait_for_function("text => window.shown[text]", arg=text, timeout=timeout)
            return await handle.json_value()

        for number in range(CHANGES):
            text = f"반영 시험 {number}"
            sent = publish(text)
            rows.append(["반영", number, round(await shown(text, 5000) - sent, 1)])
            await asyncio.sleep(0.2)
        for number in range(CUTS):
            link["open"] = False
            for writer in list(writers):
                writer.transport.abort()
            await page.wait_for_function("document.getElementById('connection').dataset.open === 'false'")
            publish(f"중간 상태 {number}")
            text = f"복원 시험 {number}"
            publish(text)
            await asyncio.sleep(CUT_SEC + 0.12 * number)  # 재연결 주기와 겹치는 시점을 바꾼다.
            opened = time.time() * 1000
            link["open"] = True
            rows.append(["복원", number, round(await shown(text, 15000) - opened, 1)])
            await asyncio.sleep(0.2)
        await browser.close()
    with open(HERE / "status.csv", "w", newline="", encoding="utf-8") as file:
        csv.writer(file).writerows([["구분", "회차", "걸린_ms"], *rows])
    for kind, total in (("반영", CHANGES), ("복원", CUTS)):
        summary(kind, [row[2] for row in rows if row[0] == kind], total)
    proxy.close()
    server.should_exit = True
    await task


asyncio.run(main())
