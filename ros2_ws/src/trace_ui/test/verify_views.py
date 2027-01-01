"""이용객 화면과 직원 화면을 실제 브라우저로 조작해 확인한다. 장애 1회를 켠 새 Mock 서버가 필요하다."""

import argparse
import asyncio
import os
from pathlib import Path
import shutil
import sys

from playwright.async_api import async_playwright, expect

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from backend.contract import PHOTO  # noqa: E402

# 시험 서버와 같은 값
SIGNUP_CODE = os.environ.get("TRACE_SIGNUP_CODE", "")
ADMIN_CODE = os.environ.get("TRACE_ADMIN_SIGNUP_CODE", "")
WAIT = 15000  # 상태 전환을 기다리는 최대 시간(ms)


# 설치된 Chrome을 먼저 쓰고, 없으면 Playwright의 Chromium을 쓴다.
def browser_path():
    return (os.environ.get("TRACE_CHROMIUM") or shutil.which("google-chrome")
            or shutil.which("chromium") or None)


# 직원 화면의 로그인 팝업을 통과한다.
async def sign_in(page, password="test-pw"):
    await page.get_by_label("아이디").fill("tester")
    await page.get_by_label("비밀번호").fill(password)
    await page.get_by_role("button", name="로그인").click()


# 신고 폼을 채우고 제출한다.
async def report(page, features):
    await page.get_by_label("물건 종류").fill("가방")
    await page.get_by_label("색상 (선택)").fill("검정")
    await page.get_by_label("특징 (선택)").fill(features)
    await page.get_by_label("탐색 구역 A").check()
    await page.get_by_role("button", name="분실물 찾기", exact=True).click()
    await expect(page.locator("#receipt")).to_contain_text("TR-")


async def verify(base, folder):
    if folder:
        folder.mkdir(parents=True, exist_ok=True)

    # 확인 근거로 남길 화면을 저장한다.
    async def shot(page, name):
        if folder:
            await page.screenshot(path=folder / f"{name}.png", full_page=True)

    async with async_playwright() as play:
        browser = await play.chromium.launch(executable_path=browser_path())
        try:
            errors = []
            # 이용객 두 명, 직원, 관리자는 저장 정보가 섞이지 않게 따로 연다.
            contexts = [await browser.new_context(viewport={"width": 1280, "height": 900}) for _ in range(4)]
            user, other, staff, admin = [await context.new_page() for context in contexts]
            for page, path in ((user, "/"), (other, "/"), (staff, "/staff"), (admin, "/admin")):
                page.on("pageerror", lambda error: errors.append(str(error)))
                await page.goto(base + path)
                if path == "/staff":
                    dialog = page.locator("dialog.login")
                    await expect(dialog).to_be_visible()
                    await shot(page, "10_staff_login")
                    # Esc, 바깥 누르기, 틀린 비밀번호, 새로고침으로는 넘어갈 수 없다.
                    for _ in range(3):
                        await page.keyboard.press("Escape")
                    await page.mouse.click(5, 5)
                    await expect(dialog).to_be_visible()
                    await sign_in(page, "wrong")
                    await expect(dialog).to_contain_text("맞지 않습니다")
                    await page.reload()
                    await expect(dialog).to_be_visible()
                    await expect(page.locator("#items tr")).to_have_count(0)
                    # 회원가입: 비밀번호 불일치, 틀린 코드, 있는 아이디는 거절하고 성공하면 로그인으로 돌아온다.
                    await page.get_by_role("button", name="회원가입").click()
                    for name, confirm, code, message in (
                            ("new-staff", "other", SIGNUP_CODE, "확인이 다릅니다"),
                            ("new-staff", "new-pw", "000000", "인증코드가 맞지 않습니다"),
                            ("tester", "new-pw", SIGNUP_CODE, "이미 사용 중"),
                            ("new-staff", "new-pw", SIGNUP_CODE, "가입했습니다")):
                        await page.get_by_label("아이디").fill(name)
                        await page.get_by_label("비밀번호", exact=True).fill("new-pw")
                        await page.get_by_label("비밀번호 확인").fill(confirm)
                        await page.get_by_label("인증코드", exact=True).fill(code)
                        if code == "000000":
                            await shot(page, "11_staff_signup")
                        await page.get_by_role("button", name="가입하기").click()
                        await expect(dialog).to_contain_text(message)
                    await expect(page.get_by_label("아이디")).to_have_value("new-staff")
                    await page.get_by_label("비밀번호").fill("new-pw")
                    await page.get_by_role("button", name="로그인").click()
                    await expect(dialog).to_have_count(0)
                    print("PASS 회원가입 후 새 계정으로 로그인")
                    print("PASS 로그인 팝업이 성공할 때까지 유지")
                elif path == "/admin":
                    dialog = page.locator("dialog.login")
                    # 직원 계정과 직원 인증코드로는 관리자가 될 수 없다.
                    await page.get_by_label("아이디").fill("new-staff")
                    await page.get_by_label("비밀번호").fill("new-pw")
                    await page.get_by_role("button", name="로그인").click()
                    await expect(dialog).to_contain_text("맞지 않습니다")
                    await page.get_by_role("button", name="회원가입").click()
                    for code, message in ((SIGNUP_CODE, "인증코드가 맞지 않습니다"), (ADMIN_CODE, "가입했습니다")):
                        await page.get_by_label("아이디").fill("new-admin")
                        await page.get_by_label("비밀번호", exact=True).fill("new-pw")
                        await page.get_by_label("비밀번호 확인").fill("new-pw")
                        await page.get_by_label("인증코드", exact=True).fill(code)
                        await page.get_by_role("button", name="가입하기").click()
                        await expect(dialog).to_contain_text(message)
                    await sign_in(page)
                    await expect(dialog).to_have_count(0)
                    print("PASS 직원 계정·코드로 관리자 화면 접근 거절")
                await expect(page.locator("#connection")).to_have_text("실시간 연결")
                # 로봇 위치는 관리자에게만 보여 준다.
                await expect(page.locator(".zone-name")).to_have_count(3)
                await expect(page.locator(".marker.bot")).to_have_count(2 if path == "/admin" else 0)
            # 처음에는 두 로봇이 도크에 있다.
            await expect(admin.locator("#robots").get_by_text("Docked (도킹됨)")).to_have_count(2)
            # 직원 화면에는 로봇 상태와 제어가, 관리자 화면에는 신고와 연락처가 없어야 한다.
            for name in ("#robots", "#controls", "#route", "#reason"):
                await expect(staff.locator(name)).to_have_count(0)
            for name in ("#items", "#item-form", "#unresolved", "#reports"):
                await expect(admin.locator(name)).to_have_count(0)
            print("PASS 세 화면 연결, 직원과 관리자 기능 분리")

            await expect(staff.locator("#items tr")).to_have_count(3)
            await expect(staff.locator(".marker.item")).to_have_count(3)
            await staff.locator("#words").fill("wallet")
            await expect(staff.locator("#items tr")).to_have_count(1)
            await staff.locator("#words").fill("")
            await expect(staff.locator("#items tr")).to_have_count(3)
            await expect(admin.locator("#controls button:enabled")).to_have_count(0)
            await expect(admin.locator("#observations tr")).to_have_count(3)
            await admin.locator("#words").fill("laptop")
            await expect(admin.locator("#observations tr")).to_have_count(1)
            await admin.locator("#words").fill("")
            print("PASS 유실물 현황과 순찰 관측 검색")

            # 관리자가 직원용 인증코드를 바꾸면 이전 코드로는 가입할 수 없다.
            note = admin.locator("#code-reply")
            # 현재 코드가 틀리면 바꾸지 않고 팝업으로 알린다.
            await admin.locator("#code-current").fill("wrong-code")
            await admin.locator("#code-new").fill("changed-1")
            await admin.locator("#code-confirm").fill("changed-1")
            await admin.locator("#code-save").click()
            await expect(admin.locator("#code-wrong")).to_be_visible()
            await expect(admin.locator("#code-wrong")).to_contain_text("틀렸습니다")
            await shot(admin, "19_admin_wrong_code")
            await admin.locator("#code-wrong button").click()
            await expect(admin.locator("#code-wrong")).to_be_hidden()
            await expect(admin.locator("#code-current")).to_have_value("")
            for code, again, message in (("changed-1", "changed-2", "확인이 다릅니다"), (ADMIN_CODE, ADMIN_CODE, "서로 달라야"),
                                         ("changed-1", "changed-1", "직원 인증코드를 바꿨습니다")):
                await admin.locator("#code-current").fill(SIGNUP_CODE)
                await admin.locator("#code-new").fill(code)
                await admin.locator("#code-confirm").fill(again)
                await admin.locator("#code-save").click()
                await expect(note).to_contain_text(message)
            await expect(admin.locator("#code-new")).to_have_value("")
            joiner = await contexts[1].new_page()
            await joiner.goto(base + "/staff")
            await joiner.get_by_role("button", name="회원가입").click()
            for code, message in ((SIGNUP_CODE, "인증코드가 맞지 않습니다"), ("changed-1", "가입했습니다")):
                await joiner.get_by_label("아이디").fill("late-staff")
                await joiner.get_by_label("비밀번호", exact=True).fill("new-pw")
                await joiner.get_by_label("비밀번호 확인").fill("new-pw")
                await joiner.get_by_label("인증코드", exact=True).fill(code)
                await joiner.get_by_role("button", name="가입하기").click()
                await expect(joiner.locator("dialog.login")).to_contain_text(message)
            await joiner.close()
            print("PASS 관리자 화면에서 인증코드 변경, 현재 코드가 틀리면 팝업, 이전 코드 거절")

            await user.get_by_label("물건 종류").fill("123")
            await user.get_by_label("탐색 구역 A").check()
            await user.locator("#submit").click()
            await expect(user.locator("#reply")).to_contain_text("글자로")
            await user.get_by_label("탐색 구역 A").uncheck()
            await user.get_by_label("물건 종류").fill("가방")
            await user.locator("#submit").click()
            await expect(user.locator("#reply")).to_contain_text("구역이나 지도 지점")
            # map 좌표(m)에 해당하는 지도 그림의 위치를 누른다.
            info = await user.evaluate("fetch('/api/map').then((response) => response.json())")

            async def press(x, y):
                box = await user.locator("#map img").bounding_box()
                # 가로로 돌린 지도라 화면의 오른쪽이 map의 +y, 아래쪽이 +x이다.
                left = (y - info["origin"][1]) / info["resolution"] / info["height"]
                down = (x - info["origin"][0]) / info["resolution"] / info["width"]
                await user.locator("#map img").click(position={"x": box["width"] * left, "y": box["height"] * down})

            # 구역 A 안을 눌러 지점을 고르고 다시 지운다.
            await press(-1.42, 3.16)
            await expect(user.locator(".marker.point")).to_have_count(1)
            await user.get_by_role("button", name="선택 지우기").click()
            await expect(user.locator(".marker.point")).to_have_count(0)
            await expect(user.get_by_label("탐색 구역 A")).not_to_be_checked()
            print("PASS 입력 검증과 지도 지점 선택")

            # B 방 안(-0.7, 4.0)을 누르면 구역 B가 선택되고, C를 빼면 그 구역의 지점도 사라진다.
            await press(-0.70, 4.00)
            await expect(user.get_by_label("탐색 구역 B")).to_be_checked()
            await press(-2.15, -1.17)
            await expect(user.locator("#points")).to_contain_text("B → C · 고른 지점 2곳")
            await user.get_by_label("탐색 구역 C").uncheck()
            await expect(user.locator(".marker.point")).to_have_count(1)
            await user.get_by_role("button", name="선택 지우기").click()
            # 가운데 광장(-1.4, 1.1)은 고를 수 없고 구역 D도 없다.
            await expect(user.locator("#zones input")).to_have_count(3)
            await press(-1.40, 1.10)
            await expect(user.locator(".marker.point")).to_have_count(0)
            await expect(user.locator("#zones input:checked")).to_have_count(0)
            # A를 누른 뒤 B를 체크하면 A → B 순서가 된다.
            await press(-1.42, 3.16)
            await user.get_by_label("탐색 구역 B").check()
            await expect(user.locator("#points")).to_contain_text("방문 순서: A → B")
            await shot(user, "1_user_report")
            print("PASS 좌표의 구역 판정과 방문 순서")

            await report(user, "흰 키링")
            await expect(admin.locator("#stage")).to_have_text("FC-09", timeout=WAIT)
            await expect(admin.locator("#robots")).to_contain_text("ERR_COMM_LOST")
            await expect(admin.locator("#route")).to_have_text("(A, B, C)")
            await expect(admin.locator("#route-info")).to_contain_text("고객 방문 순서 A → B")
            await expect(admin.locator(".marker.stop")).to_have_text(["1", "2", "3"])
            await expect(admin.locator(".marker.stop.added")).to_have_count(1)
            await expect(admin.locator("polyline.route")).to_have_count(1)
            await expect(admin.locator("#route-order")).to_contain_text('{"zone_a":1,"zone_b":2,"zone_c":3}')
            await expect(staff.locator("#stage")).to_have_text("로봇 점검 중")
            # 로봇별 작업 기록에 오류가 나오고 다른 로봇의 기록과 섞이지 않는다.
            await expect(admin.locator("#log1 li.error").filter(has_text="ERR_COMM_LOST")).to_have_count(1)
            await expect(admin.locator("#log1")).to_contain_text("임무: 탐색")
            await expect(admin.locator("#log1")).to_contain_text("도크에서 나옴")
            await expect(admin.locator("#robots")).not_to_contain_text("Docked")
            await expect(admin.locator("#log1")).to_contain_text("(으)로 이동")
            await expect(admin.locator("#log2")).not_to_contain_text("ERR_COMM_LOST")
            # 지도는 가로로 놓이고, 로봇 표시와 기록 칸이 지도와 화면 안에 있다.
            box = await admin.locator("#map").bounding_box()
            assert box["width"] > 1.5 * box["height"], box
            # 로봇 표시는 0.5초마다 다시 그려지므로 한 번에 모아서 잰다.
            spots = await admin.locator(".marker.bot, .marker.stop, .zone-name").evaluate_all(
                "nodes => nodes.map((node) => { const {x, y, width, height} = node.getBoundingClientRect(); "
                "const map = document.getElementById('map').getBoundingClientRect(); "
                "return [(x + width / 2 - map.x) / map.width, (y + height / 2 - map.y) / map.height]; })")
            assert len(spots) >= 7 and all(0 <= value <= 1 for spot in spots for value in spot), spots
            print("PASS 가로 지도와 로봇별 작업 기록")
            await admin.reload()
            await expect(admin.locator("dialog.login")).to_be_visible()
            await sign_in(admin)
            await expect(admin.locator("#route")).to_have_text("(A, B, C)")
            print("PASS 관리자 지도에 탐색 순서 표시, 새로고침 후 유지")
            await shot(admin, "2_admin_fault")
            await admin.get_by_role("button", name="재개").click()
            await expect(admin.locator("#reply")).to_contain_text("사용할 수 없는 명령")
            await expect(admin.locator("#message")).to_contain_text("회복", timeout=WAIT)
            await admin.get_by_role("button", name="재개").click()
            await expect(admin.locator("#reply")).to_contain_text("처리했습니다")
            print("PASS 오류 표시, 회복 전 재개 거절, 회복 후 재개")
            # 재개하면 로봇이 다시 움직이고 지도에 로봇별 경로와 목적지가 나온다.
            await expect(admin.locator("polyline.plan.r1")).to_have_count(1)
            await expect(admin.locator(".marker.goal.r1")).to_have_count(1)
            await expect(admin.locator("#robots .r1")).to_contain_text("(으)로 이동")
            await expect(admin.locator("#robots .r1")).to_contain_text("목적지까지")
            await expect(admin.locator(".marker.bot.heading")).to_have_count(2)
            await shot(admin, "18_admin_plan")
            print("PASS 로봇별 주행, 구역, 경로 계획 표시")

            await expect(user.locator("#candidate")).to_be_visible(timeout=WAIT)
            await user.wait_for_function("document.querySelector('#photo').naturalWidth > 0")
            await shot(user, "3_user_candidate")
            await expect(admin.locator("polyline.plan")).to_have_count(0)
            await expect(admin.locator("#robots .r1")).to_contain_text("주행 명령 없음")
            await expect(other.locator("#message")).to_contain_text("다른 요청을 처리")
            await expect(other.locator("#candidate")).to_be_hidden()
            await expect(other.locator("#submit")).to_be_disabled()
            # 새로고침해도 진행 중인 요청과 후보가 돌아온다.
            await user.reload()
            await expect(user.locator("#candidate")).to_be_visible(timeout=WAIT)
            print("PASS 후보 사진, 다른 이용객에게 숨김, 새로고침 후 복원")
            # 카메라는 관리자가 켰을 때만 받는다.
            await expect(admin.locator("#robots .r2")).to_contain_text("위치 수신 중")
            await expect(admin.locator("#robots .r2")).to_contain_text("현재 구역")
            await expect(admin.locator("#cameras")).to_be_hidden()
            asked = []
            admin.on("request", lambda request: asked.append(request.url) if "/camera" in request.url else None)
            await admin.get_by_role("button", name="카메라 보기").click()
            for number in (1, 2):
                await admin.wait_for_function(f"document.querySelector('#camera{number}').naturalWidth > 0")
            first = await admin.locator("#camera1").get_attribute("src")
            await expect(admin.locator("#camera1")).not_to_have_attribute("src", first)
            await shot(admin, "19_admin_camera")
            await admin.get_by_role("button", name="카메라 끄기").click()
            await expect(admin.locator("#cameras")).to_be_hidden()
            await admin.wait_for_timeout(600)
            count = len(asked)
            await admin.wait_for_timeout(1000)
            assert count == len(asked), "카메라를 끈 뒤에도 요청이 계속됨"
            await expect(staff.locator("#cameras")).to_have_count(0)
            print("PASS 로봇 카메라 켜기·갱신·끄기, 직원 화면에는 없음")

            # 진행 중에 처음 화면으로 가면 새로고침해도 유지되고, 요청을 다시 열 수 있다.
            await user.get_by_role("button", name="처음 화면으로").click()
            for _ in range(2):
                await expect(user.locator("#report")).to_be_visible()
                await expect(user.locator("#candidate")).to_be_hidden()
                await expect(user.locator("#submit")).to_be_disabled()
                await expect(user.locator("#message")).to_contain_text("내 요청: 후보 사진을")
                await user.reload()
            await shot(user, "9_user_home")
            await user.get_by_role("button", name="진행 중인 내 요청 보기").click()
            await expect(user.locator("#candidate")).to_be_visible()
            print("PASS 처음 화면으로 이동, 새로고침 유지, 내 요청 다시 열기")

            sent = []
            user.on("request", lambda request: sent.append(request.url) if "/decision" in request.url else None)
            await user.locator("#reject").dblclick()
            await expect(user.locator("#candidate")).to_be_hidden()
            await expect(user.locator("#candidate")).to_be_visible(timeout=WAIT)
            assert len(sent) == 1, sent
            print("PASS 거절 후 다음 후보, 두 번 눌러도 요청 1회")

            await user.get_by_role("button", name="맞아요").click()
            await expect(user.locator("#departure")).to_be_visible(timeout=WAIT)
            await expect(admin.locator("#robots .r1")).to_contain_text("안내")
            await expect(admin.locator("#robots .r2")).to_contain_text("현장 관찰")
            await shot(user, "4_user_departure")
            await user.get_by_role("button", name="출발 확인").click()
            await expect(user.locator("#message")).to_have_text("안내를 완료했습니다.", timeout=WAIT)
            await shot(user, "5_user_arrived")
            # 거절한 가방(구역 A)과 찾은 가방(구역 B)이 모두 DB에 있다가 찾은 것만 지워진다.
            await expect(staff.locator("#items tr")).to_have_count(4)
            await expect(user.locator("#home")).to_be_hidden()
            await user.get_by_role("button", name="물건을 찾았어요").click()
            await expect(user.locator("#report")).to_be_visible()
            await expect(user.locator("#submit")).to_be_enabled()
            await expect(user.locator("#reopen")).to_be_hidden()
            await expect(staff.locator("#items tr")).to_have_count(3)
            print("PASS 역할 표시, 출발 확인, 안내 완료, 찾은 물품 DB 삭제, 바로 새 신고 가능")

            await report(user, "미발견 확인")
            await expect(admin.locator("#stage")).to_have_text("FC-09", timeout=WAIT)
            await expect(admin.locator("#message")).to_contain_text("회복", timeout=WAIT)
            await admin.get_by_role("button", name="재개").click()
            for _ in range(2):
                await expect(user.locator("#candidate")).to_be_visible(timeout=WAIT)
                await user.get_by_role("button", name="아니요").click()
                await expect(user.locator("#candidate")).to_be_hidden()
            await expect(user.locator("#message")).to_contain_text("찾지 못했습니다", timeout=WAIT)
            await expect(staff.locator("#ending")).to_be_visible()
            await expect(staff.locator("#unresolved")).to_contain_text("미발견 확인")
            # 연락처 팝업: Esc와 새로고침에도 남아 있고, 숫자만 입력해도 -가 붙는다.
            popup, phone, dial = user.locator("#contact"), user.locator("#phone"), user.locator("#dial")
            for _ in range(2):
                await user.keyboard.press("Escape")
            await expect(popup).to_be_visible()
            await user.reload()
            await expect(popup).to_be_visible()
            await expect(other.locator("#contact")).to_be_hidden()
            for typed, shown in (("01012345678", "010-1234-5678"), ("0212345678", "02-1234-5678"),
                                 ("0311234567", "031-123-4567")):
                await phone.fill("")
                await phone.press_sequentially(typed)
                await expect(phone).to_have_value(shown)
            await dial.select_option("1")
            await phone.fill("")
            await phone.press_sequentially("2125551234")
            await expect(phone).to_have_value("212-555-1234")
            # 국제번호를 붙여 넣으면 국가번호가 바뀐다.
            await phone.fill("+819012345678")
            await expect(dial).to_have_value("81")
            await dial.select_option("82")
            await expect(phone).to_have_value("")
            # 자릿수가 모자라면 저장하지 않는다.
            await phone.press_sequentially("0101234")
            await user.get_by_role("button", name="연락처 남기기").click()
            await expect(popup).to_be_visible()
            # 번호 중간을 고쳐도 커서가 끝으로 튀지 않는다.
            await phone.fill("01012345678")
            await phone.evaluate("node => node.setSelectionRange(5, 5)")
            await phone.press("Backspace")
            await phone.press("9")
            await expect(phone).to_have_value("010-9234-5678")
            await shot(user, "12_user_contact")
            await user.get_by_role("button", name="연락처 남기기").click()
            await expect(popup).to_be_hidden()
            await expect(user.locator("#reply")).to_contain_text("연락처를 저장했습니다")
            await expect(staff.locator("#unresolved")).to_contain_text("+82 10-9234-5678")
            await expect(staff.locator("#reports")).to_contain_text("+82 10-9234-5678")
            print("PASS 미발견 연락처 팝업, 자동 형식, 국가번호, 직원 화면 표시")
            await expect(user.locator("#submit")).to_be_enabled()
            await expect(admin.locator("#mission")).to_have_text("진행 중인 미션 없음")
            await expect(admin.locator("#route")).to_have_text("진행 중인 탐색 없음")
            await expect(admin.locator(".marker.stop")).to_have_count(0)
            await expect(staff.locator("#unresolved")).to_contain_text("미발견 확인")
            await shot(staff, "6_staff_unresolved")
            print("PASS 미발견 안내와 종료 후 미해결 요청 유지")

            # 연락처를 남기지 않고 마칠 수도 있다. 휴대폰 너비에서도 팝업이 화면 안에 들어온다.
            await user.get_by_label("물건 종류").fill("우산")
            await user.get_by_label("탐색 구역 A").check()
            await user.locator("#submit").click()
            await expect(admin.locator("#message")).to_contain_text("회복", timeout=WAIT)
            await admin.get_by_role("button", name="재개").click()
            await expect(admin.locator("#message")).to_contain_text("찾지 못했습니다", timeout=WAIT)
            await expect(popup).to_be_visible()
            await expect(phone).to_have_value("")
            await user.set_viewport_size({"width": 390, "height": 844})
            await shot(user, "13_user_contact_mobile")
            assert await popup.evaluate("node => node.scrollWidth <= node.clientWidth"), "팝업 가로 넘침"
            await user.set_viewport_size({"width": 1280, "height": 900})
            await user.get_by_role("button", name="남기지 않고 마치기").click()
            await expect(popup).to_be_hidden()
            await expect(staff.locator("#unresolved tr", has_text="우산")).to_contain_text("미입력")
            print("PASS 연락처 없이 마치기")

            await report(user, "중단 확인")
            admin.once("dialog", lambda dialog: asyncio.ensure_future(dialog.accept()))
            await admin.get_by_role("button", name="중단").click()
            await expect(staff.locator("#unresolved")).to_contain_text("중단 확인")
            await expect(admin.get_by_role("button", name="중단")).to_be_disabled()
            await admin.get_by_role("button", name="종료").click()
            await expect(admin.locator("#mission")).to_have_text("진행 중인 미션 없음")
            await expect(user.locator("#message")).to_have_text("요청이 종료되었습니다.")

            # 습득물 등록: 사진과 함께 저장되고 로봇 발견 물품과 구분된다.
            before = await staff.locator("#items tr").count()
            for label, value in (("물품 설명", "시험용 우산"), ("발견 장소", "2번 출구"), ("담당 소속", "안내팀"),
                                 ("수령 장소", "유실물관리소"), ("발견 시각", "2026-12-29T10:30")):
                await staff.get_by_label(label).fill(value)
            await staff.get_by_label("사진 (선택)").set_input_files(PHOTO)
            await staff.get_by_role("button", name="습득물 등록").click()
            await expect(staff.locator("#item-reply")).to_have_text("습득물을 등록했습니다.")
            await expect(staff.locator("#items tr")).to_have_count(before + 1)
            await staff.locator("#source").select_option("STAFF")
            row = staff.locator("#items tr")
            await expect(row).to_have_count(1)
            await expect(row).to_contain_text("직원 등록")
            await expect(row).to_contain_text("유실물관리소에서 수령")
            await staff.wait_for_function("document.querySelector('#items img').naturalWidth > 0")
            await staff.locator("#source").select_option("")
            await shot(staff, "14_staff_items")
            print("PASS 습득물 등록, 사진, 직원 등록과 로봇 발견 구분")
            print("PASS 관리자 중단")

            # 이용객이 결과에 답하지 않고 떠나면 직원이 요청을 마친다.
            await user.get_by_role("button", name="처음 화면으로").click()
            await user.get_by_label("물건 종류").fill("우산")
            await user.get_by_label("탐색 구역 A").check()
            await user.locator("#submit").click()
            await expect(staff.locator("#ending")).to_be_hidden()
            await expect(admin.locator("#message")).to_contain_text("회복", timeout=WAIT)
            await admin.get_by_role("button", name="재개").click()
            await expect(staff.locator("#ending")).to_be_visible(timeout=WAIT)
            await shot(staff, "17_staff_ending")
            staff.once("dialog", lambda dialog: asyncio.ensure_future(dialog.accept()))
            await staff.get_by_role("button", name="요청 마치기").click()
            await expect(staff.locator("#stage")).to_have_text("대기")
            await expect(user.locator("#contact")).to_be_hidden()
            print("PASS 직원의 요청 마치기")

            for page in (user, staff, admin):
                await page.set_viewport_size({"width": 390, "height": 844})
                assert await page.evaluate("document.documentElement.scrollWidth <= innerWidth"), "가로 넘침"
            await shot(user, "7_user_mobile")
            assert not errors, errors
            print("PASS 휴대폰 너비와 스크립트 오류 없음")
        finally:
            await browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--screenshots", type=Path)
    options = parser.parse_args()
    asyncio.run(verify(options.base.rstrip("/"), options.screenshots))
