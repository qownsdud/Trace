"""이용객 화면의 6개 언어와 외국어 신고를 브라우저로 확인한다. 장애 없는 새 Mock 서버가 필요하다."""

import argparse
import asyncio
from pathlib import Path
import re

from playwright.async_api import async_playwright, expect

from verify_views import WAIT, browser_path, sign_in

HANGUL = re.compile("[가-힣]+")
LANGUAGES = ("ko", "en", "zh", "ja", "fr", "es")


# 화면에 보이는 글자와 안내 글에 남은 한국어를 찾는다. 언어 버튼의 이름은 뺀다.
async def korean_left(page):
    text = await page.evaluate("""() => {
      const words = [document.title];
      for (const node of document.querySelectorAll("body *")) {
        if (node.closest("#languages, datalist, script")) continue;
        for (const child of node.childNodes) if (child.nodeType === 3) words.push(child.textContent);
        for (const name of ["placeholder", "alt", "aria-label", "title"]) words.push(node.getAttribute(name) || "");
      }
      return words.join("\\n");
    }""")
    return HANGUL.findall(text)


async def verify(base, folder):
    if folder:
        folder.mkdir(parents=True, exist_ok=True)
    async with async_playwright() as play:
        browser = await play.chromium.launch(executable_path=browser_path())
        try:
            errors, posted = [], []
            contexts = [await browser.new_context(viewport={"width": 430, "height": 932}) for _ in range(2)]
            user, staff = [await context.new_page() for context in contexts]
            for page in (user, staff):
                page.on("pageerror", lambda error: errors.append(str(error)))
            user.on("request", lambda request: posted.append(request.post_data_json)
                    if request.url.endswith("/api/missions") else None)
            await staff.goto(base + "/staff")
            await sign_in(staff)
            await user.goto(base)
            await expect(user.locator("#connection")).to_have_text("실시간 연결")
            await expect(user.locator("#languages button")).to_have_count(6)

            # 모든 언어에서 한국어가 남지 않고, 글자가 길어도 화면 밖으로 나가지 않아야 한다.
            for code in LANGUAGES:
                await user.locator(f'#languages button[lang="{code}"]').click()
                await expect(user.locator("html")).to_have_attribute("lang", code)
                await expect(user.locator("#item-words option")).not_to_have_count(0)
                left = await korean_left(user)
                assert bool(left) is (code == "ko"), (code, left)
                assert await user.evaluate("document.documentElement.scrollWidth <= innerWidth"), code
                if folder:
                    await user.screenshot(path=folder / f"20_language_{code}.png", full_page=True)
            print("PASS 6개 언어 전환, 남은 한국어 없음")

            # 적던 내용은 언어를 바꿔도 남고, 고른 언어는 새로고침해도 남는다.
            await user.locator("#item").fill("mochila")
            await user.locator("#color").fill("negro")
            await user.locator("#zones input").first.check()
            await user.get_by_role("button", name="English").click()
            await expect(user.locator("#item")).to_have_value("mochila")
            await expect(user.locator("#points")).to_have_text("Order: A")
            await user.get_by_role("button", name="Español").click()
            await user.locator("#submit").click()
            await expect(user.locator("#receipt")).to_contain_text("TR-")
            await expect(user.locator("#reply")).to_have_text("La búsqueda ha comenzado.")
            assert posted[0]["locale"] == "es" and posted[0]["item_type"] == "mochila"
            await user.reload()
            await expect(user.locator("html")).to_have_attribute("lang", "es")
            await expect(staff.locator("#reports")).to_contain_text("negro mochila (검정 백팩)")
            print("PASS 스페인어 신고를 직원 화면에 한국어와 함께 표시")

            # 끝날 때까지 화면마다 한국어가 남지 않아야 한다.
            for name in ("candidate", "departure", "arrived"):
                await expect(user.locator(f"#{name}")).to_be_visible(timeout=WAIT)
                if name == "candidate":
                    await expect(user.locator("#candidate-name")).to_have_text("Bolsa (negro)")
                assert not await korean_left(user), (name, await korean_left(user))
                if folder:
                    await user.screenshot(path=folder / f"21_spanish_{name}.png", full_page=True)
                await user.locator(f"#{name} button.primary").click()
            await expect(user.locator("#reply")).to_contain_text("Gracias")
            print("PASS 스페인어로 후보 확인부터 안내 완료까지 진행")

            # 단어장에 없는 물건은 직원에게 보여 달라고 알리고, 못 찾으면 연락처 팝업도 같은 언어로 나온다.
            await user.get_by_role("button", name="English").click()
            await user.locator("#item").fill("gizmo")
            await user.locator("#zones input").first.check()
            await expect(user.locator("#submit")).to_be_enabled(timeout=WAIT)
            await user.locator("#submit").click()
            await expect(user.locator("#reply")).to_contain_text("could not translate")
            await expect(user.locator("#contact")).to_be_visible(timeout=WAIT * 2)
            assert not await korean_left(user), await korean_left(user)
            await expect(user.locator("#dial option").first).to_have_text("+82 South Korea")
            await user.locator("#phone").fill("12")
            await user.locator("#save-contact").click()
            assert await user.locator("#phone").evaluate("node => node.validationMessage") == "Please check the phone number."
            await user.locator("#phone").fill("01000000001")
            if folder:
                await user.screenshot(path=folder / "22_english_contact.png")
            await user.locator("#save-contact").click()
            await expect(user.locator("#reply")).to_contain_text("Your number is saved")
            print("PASS 모르는 물건 안내와 영어 연락처 팝업")
            assert not errors, errors
        finally:
            await browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--screenshots", type=Path)
    options = parser.parse_args()
    asyncio.run(verify(options.base.rstrip("/"), options.screenshots))
