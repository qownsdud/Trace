"""검증용 고객·직원 화면에서 실제 브라우저 조작으로 Gateway를 확인한다."""

import argparse
import asyncio
import os
import shutil

from playwright.async_api import async_playwright, expect


# 별도의 브라우저 세션에서 직원 제어가 고객 화면까지 전달되는지 확인한다.
async def verify(base, screenshot, fault):
    async with async_playwright() as play:
        browser = await play.chromium.launch(
            executable_path=os.environ.get("TRACE_CHROMIUM") or shutil.which("google-chrome"),
            args=["--disable-dev-shm-usage"],
            chromium_sandbox=False,
        )
        try:
            context = await browser.new_context(viewport={"width": 1280, "height": 930})
            user = await context.new_page()
            staff = await context.new_page()
            errors = []
            for page in (user, staff):
                page.on("pageerror", lambda error: errors.append(str(error)))
                await page.goto(base + "/verify")
                await expect(page.locator("#connection")).to_have_text("실시간 연결")
            await staff.get_by_role("button", name="직원 화면").click()
            for title in ("직원 로그인", "관리자 로그인"):
                await expect(staff.locator("dialog.login h2")).to_have_text(title)
                await staff.get_by_label("아이디").fill("tester")
                await staff.get_by_label("비밀번호").fill("test-pw")
                await staff.get_by_role("button", name="로그인").click()
            await expect(staff.locator("#robots .marker")).to_have_count(2, timeout=10000)
            await expect(user.locator("#robots .marker")).to_have_count(0)
            await user.get_by_label("탐색 구역 A").check()
            # 정적인 화면 크기와 무관하게 지도 안쪽을 선택한다.
            image = user.locator("#map-image")
            bounds = await image.bounding_box()
            await image.click(position={"x": bounds["width"] * .70, "y": bounds["height"] * .424})
            await expect(user.locator("#path-note")).to_have_text("경로점 1개")
            await user.get_by_role("button", name="탐색 요청", exact=True).click()
            if fault:
                await expect(staff.locator("#health")).to_contain_text("ERR_COMM_LOST", timeout=10000)
                await expect(staff.locator("#message")).to_contain_text("통신이 회복됐습니다", timeout=10000)
                await staff.get_by_role("button", name="재개", exact=True).click()
            await expect(user.locator("#candidate")).to_be_visible(timeout=10000)
            await expect(user.locator("#photo")).to_be_visible()
            await user.wait_for_function("document.querySelector('#photo').naturalWidth > 0")
            await user.get_by_role("button", name="맞아요", exact=True).click()
            await expect(user.locator("#departure")).to_be_visible(timeout=10000)
            if screenshot:
                await user.screenshot(path=screenshot, full_page=True)
            await user.get_by_role("button", name="출발 확인", exact=True).click()
            await expect(staff.locator("#message")).to_have_text("안내를 완료했습니다.", timeout=10000)
            await staff.get_by_role("button", name="종료", exact=True).click()
            await expect(user.locator("#stage")).to_have_text("FC-01")
            await expect(staff.locator("#reports")).to_contain_text("가방")
            await user.set_viewport_size({"width": 390, "height": 844})
            assert await user.evaluate("document.documentElement.scrollWidth === innerWidth")
            assert not errors, errors
            print("PASS two browser sessions, map, candidate JPEG, control round trip, SQLite and narrow layout")
        finally:
            await browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--screenshot")
    parser.add_argument("--fault", action="store_true")
    options = parser.parse_args()
    asyncio.run(verify(options.base, options.screenshot, options.fault))
