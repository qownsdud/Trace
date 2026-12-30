// 관리자 로그인 팝업. 로그인에 성공할 때까지 닫히지 않고, 성공하면 임시 표를 돌려준다.
// 표를 브라우저에 저장하지 않으므로 화면을 열거나 새로고침할 때마다 다시 나타난다.
export function login() {
  const sheet = document.createElement("link");
  sheet.rel = "stylesheet";
  sheet.href = "/static/api/login.css";
  document.head.append(sheet);
  const dialog = document.createElement("dialog");
  dialog.className = "login";
  dialog.setAttribute("aria-labelledby", "login-title");
  // 최신 Chrome에서 Esc를 여러 번 눌러도 닫히지 않게 한다.
  dialog.setAttribute("closedby", "none");
  dialog.innerHTML = `<form autocomplete="off">
    <h2 id="login-title">관리자 로그인</h2>
    <p>직원 화면은 로그인한 뒤 사용할 수 있습니다.</p>
    <label for="login-id">아이디</label><input id="login-id" maxlength="50" autocomplete="off" required autofocus>
    <label for="login-password">비밀번호</label><input id="login-password" type="password" maxlength="128" autocomplete="off" required>
    <p class="login-error" role="alert"></p>
    <button>로그인</button>
    <a href="/">이용객 화면으로</a>
  </form>`;
  document.body.append(dialog);
  const [name, password] = dialog.querySelectorAll("input");
  const button = dialog.querySelector("button");
  const error = dialog.querySelector(".login-error");
  let token = "";
  return new Promise((resolve) => {
    dialog.addEventListener("cancel", (event) => event.preventDefault());
    // closedby를 모르는 브라우저에서 닫히더라도 바로 다시 연다.
    dialog.addEventListener("close", () => {
      if (!token) return dialog.showModal();
      dialog.remove();
      resolve(token);
    });
    dialog.querySelector("form").addEventListener("submit", async (event) => {
      event.preventDefault();
      if (button.disabled) return;
      button.disabled = true;
      error.textContent = "";
      try {
        const response = await fetch("/api/login", {method: "POST", headers: {"Content-Type": "application/json"},
          body: JSON.stringify({login_id: name.value, password: password.value})});
        const data = await response.json().catch(() => ({}));
        if (response.ok) {
          token = data.token;
          return dialog.close();
        }
        error.textContent = typeof data.detail === "string" ? data.detail : "입력한 내용을 확인해 주세요.";
      } catch {
        error.textContent = "서버에 연결할 수 없습니다. 잠시 후 다시 시도해 주세요.";
      } finally {
        button.disabled = false;
      }
      password.value = "";
      password.focus();
    });
    dialog.showModal();
  });
}
