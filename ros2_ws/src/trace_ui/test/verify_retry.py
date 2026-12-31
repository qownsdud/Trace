"""길 막힘 뒤 이용객의 다시 찾기·그만 찾기와 물건 확인 불가 알림을 브라우저로 확인한다. TRACE_FAKE_BLOCKED=4, TRACE_FAKE_GUARD=1 서버가 필요하다."""

import argparse
import asyncio
import json
from pathlib import Path

from playwright.async_api import async_playwright, expect

from verify_views import WAIT, browser_path, report, sign_in


async def verify(base, folder):
    if folder:
        folder.mkdir(parents=True, exist_ok=True)
    async with async_playwright() as play:
        browser = await play.chromium.launch(executable_path=browser_path())
        try:
            errors, sent, posted = [], [], []
            contexts = [await browser.new_context(viewport={"width": 1280, "height": 900}) for _ in range(4)]
            user, other, staff, admin = [await context.new_page() for context in contexts]
            for page, path in ((user, "/"), (other, "/"), (staff, "/staff"), (admin, "/admin")):
                page.on("pageerror", lambda error: errors.append(str(error)))
                await page.goto(base + path)
                if path in ("/staff", "/admin"):
                    await sign_in(page)
                await expect(page.locator("#connection")).to_have_text("실시간 연결")
            user.on("request", lambda request: sent.append(request.post_data_json["command"])
                    if request.url.endswith("/control") else None)

            user.on("request", lambda request: posted.append(request.post_data_json)
                    if request.url.endswith("/api/missions") else None)

            # Monitor가 없으면 "정상"이 아니라 "정보 없음"으로 표시한다. 상태 메시지에서 health를 비워 재현한다.
            def without_monitor(socket):
                server = socket.connect_to_server()
                server.on_message(lambda text: socket.send(json.dumps({**json.loads(text), "health": {}})))

            alone = await contexts[3].new_page()
            await alone.route_web_socket("**/ws/status", without_monitor)
            await alone.goto(base + "/admin")
            await sign_in(alone)
            await expect(alone.locator("#robots")).to_contain_text("장애 감시정보 없음")
            await expect(alone.locator("#system")).to_contain_text("정보 없음")
            await expect(alone.locator("#robots")).not_to_contain_text("정상")
            await expect(alone.locator("#observations tr")).to_have_count(3)
            await alone.close()
            print("PASS Monitor가 없을 때 정보 없음 표시와 목록 조회")

            async def finished(count):
                await expect(user.locator("#retry-count")).to_have_text(f"남은 횟수 {count}번", timeout=WAIT)
                # 관제는 명령을 받지 않고도 대기로 돌아간다.
                await expect(admin.locator("#mission")).to_have_text("진행 중인 미션 없음", timeout=WAIT)
                await expect(user.locator("#retry")).to_be_visible()

            await report(user, "길 막힘")
            await expect(user.locator("#message")).to_contain_text("돌아가고 있습니다", timeout=WAIT)
            await expect(user.locator("#retry")).to_be_hidden()
            await finished(3)
            await expect(other.locator("#retry")).to_be_hidden()
            await expect(staff.locator("#unresolved")).to_contain_text("길 막힘")
            # 관제 상태가 비워진 뒤 새로고침해도 답할 때까지 질문이 남는다.
            await user.reload()
            await finished(3)
            if folder:
                await user.screenshot(path=folder / "8_user_retry.png", full_page=True)
            print("PASS 자동 대기 전환 뒤에도 요청한 이용객에게만 질문 표시")

            await user.locator("#retry-search").dblclick()
            await expect(user.locator("#retry")).to_be_hidden()
            await finished(2)
            assert len(posted) == 2 and posted[0] == posted[1], posted
            await expect(staff.locator("#unresolved tr")).to_have_count(1)
            print("PASS 다시 찾기는 같은 입력값의 새 신고 1회")

            await user.get_by_role("button", name="그만 찾기").click()
            await expect(user.locator("#report")).to_be_visible()
            await expect(user.locator("#submit")).to_be_enabled()
            await expect(staff.locator("#unresolved")).to_contain_text("길 막힘")
            assert sent == [], sent
            print("PASS 그만 찾기는 제어 명령 없이 처음 화면으로 이동")

            # 같은 물건을 다시 신고해 제한을 넘기면 연락처 팝업이 나온다.
            await report(user, "길 막힘")
            await finished(1)
            await user.get_by_role("button", name="다시 찾기").click()
            await expect(user.locator("#contact")).to_be_visible(timeout=WAIT)
            await expect(user.locator("#retry")).to_be_hidden()
            await expect(user.locator("#contact")).to_contain_text("직원에게 문의")
            await expect(admin.locator("#mission")).to_have_text("진행 중인 미션 없음", timeout=WAIT)
            await expect(user.locator("#contact")).to_be_visible()
            if folder:
                await user.screenshot(path=folder / "15_user_retry_limit.png", full_page=True)
            await user.locator("#phone").press_sequentially("01000000001")
            await user.get_by_role("button", name="연락처 남기기").click()
            await expect(user.locator("#reply")).to_contain_text("연락처를 저장했습니다")
            await expect(staff.locator("#unresolved")).to_contain_text("+82 10-0000-0001")
            print("PASS 횟수 초과 시 다시 찾기 차단, 미션이 끝난 뒤 연락처 저장")

            # 막힘이 끝난 뒤의 신고에서 현장 물품 미확인 알림이 켜졌다가 꺼진다.
            await report(user, "알림 확인")
            await user.get_by_role("button", name="맞아요").click(timeout=WAIT)
            await expect(user.locator("#guard")).to_be_visible(timeout=WAIT)
            await expect(admin.locator("#guard")).to_be_visible()
            await expect(other.locator("#guard")).to_be_hidden()
            if folder:
                await user.screenshot(path=folder / "16_user_guard.png", full_page=True)
            await user.get_by_role("button", name="출발 확인").click(timeout=WAIT)
            await expect(user.locator("#guard")).to_be_hidden()
            await user.get_by_role("button", name="물건이 없어요").click(timeout=WAIT)
            await expect(user.locator("#submit")).to_be_enabled()
            assert sent == ["ABORT", "FINISH"] and not errors, (sent, errors)
            print("PASS 물건 확인 불가 알림 켜짐·꺼짐, 안내 계속, 물건 없음 처리")
        finally:
            await browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--screenshots", type=Path)
    options = parser.parse_args()
    asyncio.run(verify(options.base.rstrip("/"), options.screenshots))
