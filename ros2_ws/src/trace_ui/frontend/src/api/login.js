// 직원·관리자 로그인·회원가입 팝업. 로그인에 성공할 때까지 닫히지 않고, 성공하면 임시 표를 돌려준다.
// 표를 브라우저에 저장하지 않으므로 화면을 열거나 새로고침할 때마다 다시 나타난다.
const NAMES = {staff: "직원", admin: "관리자"};
const loginForm = (name) => `<form autocomplete="off">
  <h2 id="login-title">${name} 로그인</h2>
  <p>${name} 화면은 로그인한 뒤 사용할 수 있습니다.</p>
  <label for="login-id">아이디</label><input id="login-id" name="login_id" maxlength="50" autocomplete="off" required>
  <label for="login-password">비밀번호</label><input id="login-password" name="password" type="password" maxlength="128" autocomplete="off" required>
  <p class="login-message" role="alert"></p>
  <button>로그인</button>
  <button type="button" class="switch-form">회원가입</button>
</form>`;
const signupForm = (name) => `<form autocomplete="off">
  <h2 id="login-title">${name} 회원가입</h2>
  <p>${name} 인증코드를 아는 사람만 가입할 수 있습니다.</p>
  <label for="login-id">아이디</label><input id="login-id" name="login_id" maxlength="50" pattern="\\S+" title="띄어쓰기 없이 입력해 주세요." autocomplete="off" required>
  <label for="login-password">비밀번호</label><input id="login-password" name="password" type="password" maxlength="128" autocomplete="new-password" required>
  <label for="login-confirm">비밀번호 확인</label><input id="login-confirm" name="confirm" type="password" maxlength="128" autocomplete="new-password" required>
  <label for="login-code">인증코드</label><input id="login-code" name="code" type="password" inputmode="numeric" maxlength="50" autocomplete="off" required>
  <p class="login-message" role="alert"></p>
  <button>가입하기</button>
  <button type="button" class="switch-form">로그인으로 돌아가기</button>
</form>`;

// 서버에 보내고, 실패하면 팝업에 보여 줄 문장으로 오류를 던진다.
async function post(path, body) {
  let response;
  try {
    response = await fetch(path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
  } catch {
    throw new Error("서버에 연결할 수 없습니다. 잠시 후 다시 시도해 주세요.");
  }
  const data = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(typeof data.detail === "string" ? data.detail : "입력한 내용을 확인해 주세요.");
  return data;
}

// role은 "staff"(공항 직원) 또는 "admin"(로봇 관리자)이다.
export function login(role) {
  const sheet = document.createElement("link");
  sheet.rel = "stylesheet";
  sheet.href = "/static/api/login.css";
  document.head.append(sheet);
  const dialog = document.createElement("dialog");
  dialog.className = "login";
  dialog.setAttribute("aria-labelledby", "login-title");
  // 최신 Chrome에서 Esc를 여러 번 눌러도 닫히지 않게 한다.
  dialog.setAttribute("closedby", "none");
  document.body.append(dialog);
  let token = "";

  // 같은 팝업 안에서 로그인과 회원가입 입력 칸을 바꾼다.
  function show(signup, id = "", message = "") {
    dialog.innerHTML = signup ? signupForm(NAMES[role]) : loginForm(NAMES[role]);
    const form = dialog.querySelector("form");
    const fields = form.elements;
    const button = form.querySelector("button");
    const note = form.querySelector(".login-message");
    // 결과 문구를 보여 준다. 성공은 초록색, 실패는 붉은색이다.
    const tell = (text, ok = false) => { note.textContent = text; note.dataset.ok = ok; };
    fields.login_id.value = id;
    tell(message, true);
    form.querySelector(".switch-form").onclick = () => show(!signup);
    form.onsubmit = async (event) => {
      event.preventDefault();
      if (button.disabled) return;
      const [loginId, password] = [fields.login_id.value, fields.password.value];
      if (signup && password !== fields.confirm.value) {
        tell("비밀번호와 비밀번호 확인이 다릅니다.");
        return fields.confirm.select();
      }
      button.disabled = true;
      tell("");
      try {
        if (signup) {
          await post("/api/signup", {role, login_id: loginId, password, code: fields.code.value});
          if (form.isConnected) show(false, loginId, "가입했습니다. 비밀번호를 입력해 로그인해 주세요.");
        } else {
          const data = await post("/api/login", {role, login_id: loginId, password});
          // 기다리는 동안 회원가입으로 넘어갔으면 로그인하지 않는다.
          if (!form.isConnected) return;
          token = data.token;
          dialog.close();
        }
      } catch (error) {
        tell(error.message);
        if (!signup) {
          fields.password.value = "";
          fields.password.focus();
        }
      } finally {
        button.disabled = false;
      }
    };
    if (dialog.open) (id ? fields.password : fields.login_id).focus();
  }

  return new Promise((resolve) => {
    dialog.addEventListener("cancel", (event) => event.preventDefault());
    // closedby를 모르는 브라우저에서 닫히더라도 바로 다시 연다.
    dialog.addEventListener("close", () => {
      if (!token) return dialog.showModal();
      dialog.remove();
      resolve(token);
    });
    show(false);
    dialog.showModal();
  });
}
