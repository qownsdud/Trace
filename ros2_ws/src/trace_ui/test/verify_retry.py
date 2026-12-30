"""길 막힘 뒤 이용객의 다시 찾기·그만 찾기를 브라우저로 확인한다. TRACE_FAKE_BLOCKED=1 서버가 필요하다."""

import argparse
import asyncio
from pathlib import Path

from playwright.async_api import async_playwright, expect

from verify_views import WAIT, browser_path, report, sign_in


async def verify(base, folder):
    if folder:
        folder.mkdir(parents=True, exist_ok=True)
    async with async_playwright() as play:
        browser = await play.chromium.launch(executable_path=browser_path())
        try:
            errors, sent = [], []
            contexts = [await browser.new_context(viewport={"width": 1280, "height": 900}) for _ in range(3)]
            user, other, staff = [await context.new_page() for context in contexts]
            for page, path in ((user, "/"), (other, "/"), (staff, "/staff")):
                page.on("pageerror", lambda error: errors.append(str(error)))
                await page.goto(base + path)
                if path == "/staff":
                    await sign_in(page)
                await expect(page.locator("#connection")).to_have_text("실시간 연결")
            user.on("request", lambda request: sent.append(request.post_data_json["command"])
                    if request.url.endswith("/control") else None)

            await report(user, "길 막힘")
            await expect(user.locator("#message")).to_contain_text("돌아가고 있습니다", timeout=WAIT)
            await expect(user.locator("#retry")).to_be_hidden()
            await expect(user.locator("#retry")).to_be_visible(timeout=WAIT)
            await expect(user.locator("#message")).to_contain_text("다시 찾아보시겠습니까?")
            await expect(staff.locator("#stage")).to_have_text("FC-09")
            await expect(other.locator("#retry")).to_be_hidden()
            if folder:
                await user.screenshot(path=folder / "8_user_retry.png", full_page=True)
            print("PASS 로봇이 돌아온 뒤 요청한 이용객에게만 질문 표시")

            await user.locator("#retry-search").dblclick()
            await expect(user.locator("#retry")).to_be_hidden()
            await expect(user.locator("#candidate")).to_be_visible(timeout=WAIT)
            assert sent == ["RESUME"], sent
            print("PASS 다시 찾기로 탐색 재개, 두 번 눌러도 요청 1회")

            await user.get_by_role("button", name="맞아요").click()
            await user.get_by_role("button", name="출발 확인").click(timeout=WAIT)
            await expect(user.locator("#retry")).to_be_visible(timeout=WAIT)
            await user.get_by_role("button", name="다시 찾기").click()
            await expect(user.locator("#message")).to_have_text("안내를 완료했습니다.", timeout=WAIT)
            await user.get_by_role("button", name="물건이 없어요").click()
            await expect(staff.locator("#unresolved")).to_contain_text("길 막힘")
            print("PASS 안내 중 막히면 안내 단계로 재개, 물건이 없으면 미해결로 저장")

            await expect(user.locator("#submit")).to_be_enabled()
            await report(user, "그만 찾기 확인")
            await expect(user.locator("#retry")).to_be_visible(timeout=WAIT)
            # 확인 창에서 취소하면 명령을 보내지 않는다.
            count = len(sent)
            user.once("dialog", lambda dialog: asyncio.ensure_future(dialog.dismiss()))
            await user.get_by_role("button", name="그만 찾기").click()
            await expect(user.locator("#retry")).to_be_visible()
            assert len(sent) == count
            user.once("dialog", lambda dialog: asyncio.ensure_future(dialog.accept()))
            await user.get_by_role("button", name="그만 찾기").click()
            await expect(user.locator("#message")).to_have_text("요청이 종료되었습니다.")
            await expect(staff.locator("#unresolved")).to_contain_text("그만 찾기 확인")
            assert sent[-1] == "ABORT" and not errors, (sent, errors)
            print("PASS 그만 찾기 확인 창, 종료, 미해결 요청 저장")
        finally:
            await browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--screenshots", type=Path)
    options = parser.parse_args()
    asyncio.run(verify(options.base.rstrip("/"), options.screenshots))
