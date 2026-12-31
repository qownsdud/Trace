// 로봇 관리자(유지보수) 화면. 제어 명령의 최종 판단은 관제가 하고 화면은 결과를 표시한다.
import {api, byId, cameraFrame, connectStatus, createMap, fill, knownArea, make, reply, robotMarkers, ROLES, SEVERITIES, setToken, shortName, shortTime,
  showConnection, thumbnail} from "/static/api/gateway.js";
import {login} from "/static/api/login.js";

const zoneNames = new Map();
let setMarkers = () => {};
let setRoute = () => {};
let setPlans = () => {};
const ROBOTS = [1, 2];
// 번호의 뜻은 SetPerceptionMode.srv의 MODE_*와 같다.
const MODES = ["쉬는 중", "순찰", "순찰·재탐색", "탐색", "현장 재확인", "현장 관찰"];
let routeKey = null; // 지도에 그려 둔 순서의 미션 ID
let connected = false;
let busy = false;
let mission = null;
let logCount = -1;  // 화면에 보여 준 작업 기록의 번호
let lastKey = "";   // 목록을 다시 읽을 때를 정하는 미션 ID와 단계
let query = 0;      // 늦게 도착한 이전 검색 결과를 버리기 위한 번호

// 순찰 관측은 검색 조건에 맞는 것만 읽고 지도에도 같은 물품을 표시한다.
async function loadObservations() {
  const current = ++query;
  const search = new URLSearchParams({words: byId("words").value});
  if (byId("zone").value) search.set("zone_id", byId("zone").value);
  const rows = await api(`/api/observations?${search}`);
  if (current !== query) return;
  fill("observations", rows.map((row) => [thumbnail(row.image_uri, row.name), row.name === row.label ? row.label : `${row.name} (${row.label})`,
    zoneNames.get(row.zone_id) || row.zone_id, `${row.x.toFixed(2)}, ${row.y.toFixed(2)}`,
    shortTime(row.last_seen_at), `${row.seen_count}회`, row.robot_id]), "조건에 맞는 관측 기록이 없습니다.", 1);
  setMarkers("item", rows.map((row) => ({position: row, text: ""})));
}

// Gateway가 관제에 보낸 탐색 순서를 글자와 지도에 표시한다.
function renderRoute(route) {
  if (routeKey === (route?.mission_id || "")) return;
  routeKey = route?.mission_id || "";
  const names = (ids) => ids.map((id) => shortName(zoneNames.get(id) || id));
  byId("route").textContent = route ? `(${names(route.sequence).join(", ")})` : "진행 중인 탐색 없음";
  const added = route ? names(route.sequence.slice(route.visited.length)) : [];
  byId("route-info").textContent = !route ? "" : `고객 방문 순서 ${names(route.visited).join(" → ")}`
    + (added.length ? ` · 이어서 찾을 구역 ${added.join(" → ")} (${route.compared}가지 순서 비교)` : "")
    + ` · 예상 이동거리 ${route.distance_m.toFixed(1)} m`;
  byId("route-order").textContent = route?.order ? `AMR로 보낸 값 ${JSON.stringify(route.order)}` : "";
  setRoute(route);
}

// 로봇별 작업 기록을 최근 것부터 보여 준다. 오류는 붉은색으로 구분한다.
const clock = (value) => new Date(value).toTimeString().slice(0, 8);
async function loadLogs() {
  const logs = await api("/api/robot-logs");
  for (const number of ROBOTS) {
    const rows = logs[`robot${number}`];
    byId(`log${number}`).replaceChildren(...rows.map((row) => {
      const line = make("li", "", row.level);
      line.append(make("time", clock(row.at)), make("span", row.text));
      return line;
    }));
    if (!rows.length) byId(`log${number}`).append(make("li", "아직 받은 기록이 없습니다."));
    const errors = rows.filter((row) => row.level === "error").length;
    byId(`log${number}-errors`).textContent = `오류 ${errors}건`;
    byId(`log${number}-errors`).className = `chip ${errors ? "bad" : "good"}`;
  }
}

// 지금 단계에서 쓸 수 있는 명령만 누를 수 있게 한다. 마지막 판단은 관제가 한다.
function renderButtons() {
  const ended = Boolean(mission?.mission_result);
  const stopped = !ended && mission?.fc_stage === "FC-09";
  // 길 막힘으로 끝난 미션은 관제가 스스로 대기로 돌아간다.
  const usable = {RESUME: stopped, ABORT: !ended, FINISH: (ended && mission.outcome !== "BLOCKED") || stopped};
  for (const button of byId("controls").children)
    button.disabled = !connected || busy || !mission?.mission_id || !usable[button.dataset.command];
}

// 로봇 한 대의 임무, 구역, 경로, 비전, 건강 상태를 카드로 만든다.
// 토픽마다 따로 오므로 받지 못한 항목은 "정보 없음"으로 두고 다른 항목은 그대로 보여 준다.
function robotCard(number, frame) {
  const card = make("div", "", `robot r${number}`);
  const robot = frame.robots[`robot${number}`] || {};
  const {pose, nav, plan, vision, docked} = robot;
  const health = frame.health[`robot${number}`];
  const zone = (id) => zoneNames.get(id) || id;
  const list = make("dl");
  const row = (name, value, error = false) => list.append(make("dt", name), make("dd", value, error ? "error" : ""));

  const head = make("div", "", "robot-head");
  const lost = robot.last_seen_sec !== null && robot.last_seen_sec !== undefined;
  head.append(make("b", `로봇 ${number}`), make("span", docked ? "도킹됨" : pose ? "위치 수신 중" : lost ? "연결 끊김" : "위치 정보 없음",
    `chip ${docked || pose ? "good" : lost ? "bad" : ""}`));
  card.append(head);

  row("임무", ROLES[frame.mission?.[`robot${number}_role`]] || "정보 없음");
  row("주행", !nav ? "정보 없음" : !nav.active ? "정지 (주행 명령 없음)" : !nav.total ? "주행 중"
    : `${zone(nav.zone_id) || "지정 위치"}(으)로 이동 · 지점 ${nav.index + 1}/${nav.total} · 완료 ${Math.round(100 * (nav.progress ?? 0))}%`);
  // 도킹 중에는 위치가 오지 않을 수 있어 구역 대신 Docked로 표시한다.
  row("현재 구역", docked ? "Docked (도킹됨)" : pose ? zone(pose.zone_id) || "광장 (탐색 구역 밖)" : lost ? `${robot.after_undock ? "도크에서 나온 뒤 " : ""}${Math.round(robot.last_seen_sec)}초${robot.after_undock ? "째" : " 전부터"} 위치 없음` : "정보 없음", !docked && !pose && lost);
  // 로봇이 직접 보낸 위치가 없으면 관제가 보낸 위치라도 보여 준다.
  const known = frame.mission?.[`robot${number}_pose`];
  const relayed = known?.header.frame_id ? known.pose.position : null;
  row("좌표", pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m · ${Math.round(pose.yaw * 180 / Math.PI)}°`
    : relayed ? `${relayed.x.toFixed(2)}, ${relayed.y.toFixed(2)} m (관제가 보낸 값)` : "정보 없음");
  row("경로 계획", plan ? `목적지까지 ${plan.distance_m.toFixed(1)} m` : "잡힌 경로 없음");
  if (pose) row("위치 추정", `${pose.is_localized ? "확인됨" : "위치를 찾는 중"} · 오차 분산 ${pose.covariance ?? "없음"}`, !pose.is_localized);
  row("비전", !vision ? "정보 없음" : [MODES[vision.mode] || `모드 ${vision.mode}`, vision.error_code,
    vision.frame_age_sec === null ? "카메라 화면 없음" : `카메라 ${vision.frame_age_sec.toFixed(1)}초 전`].filter(Boolean).join(" · "),
    Boolean(vision?.error_code));
  // Monitor는 선택 항목이라 상태를 받지 못한 경우와 오류를 구분한다.
  row("장애 감시", !health ? "정보 없음" : [SEVERITIES[health.severity], health.error_code,
    health.severity ? health.message : ""].filter(Boolean).join(" · "), Boolean(health?.severity));
  card.append(list);
  if (nav?.active && nav.total) {
    const bar = make("progress");
    bar.max = 1;
    bar.value = nav.progress ?? 0;
    bar.title = `경로 진행률 ${Math.round(100 * bar.value)}%`;
    bar.ariaLabel = bar.title;
    card.append(bar);
  }
  return card;
}

// 관리자가 켠 동안만 카메라를 받는다. 앞 화면을 받은 뒤 다음을 요청하므로 느린 연결에서도 밀리지 않는다.
let watching = 0; // 켤 때마다 바뀌는 번호. 0이면 꺼짐이다.
let watches = 0;
async function watchCamera(number, turn) {
  const image = byId(`camera${number}`);
  const note = byId(`camera${number}-note`);
  while (watching === turn) {
    // 다른 탭을 보고 있으면 요청을 쉬어 서버가 구독을 끊게 한다.
    if (!document.hidden) {
      let blob = null;
      let text;
      try {
        const frame = await cameraFrame(`robot${number}`);
        blob = frame.blob;
        text = blob ? "" : `화면을 기다리는 중입니다. (${frame.topic})`;
      } catch {
        text = "카메라 화면을 받지 못했습니다. 다시 시도합니다.";
      }
      if (watching !== turn) return;
      const old = image.src;
      // 끊긴 화면을 지금 화면으로 착각하지 않게 새 화면이 없으면 숨긴다.
      image.hidden = !blob;
      if (blob) image.src = URL.createObjectURL(blob);
      else image.removeAttribute("src");
      if (old) URL.revokeObjectURL(old);
      note.textContent = text;
    }
    await new Promise((done) => setTimeout(done, 400));
  }
}

byId("camera-toggle").onclick = () => {
  watching = watching ? 0 : ++watches;
  byId("camera-toggle").textContent = watching ? "카메라 끄기" : "카메라 보기";
  byId("cameras").hidden = !watching;
  for (const number of ROBOTS) {
    const image = byId(`camera${number}`);
    if (watching) watchCamera(number, watching);
    else {
      if (image.src) URL.revokeObjectURL(image.src);
      image.removeAttribute("src");
      image.hidden = true;
    }
  }
};

// 관제 상태와 건강 상태를 그대로 표시한다.
function render(frame) {
  mission = frame.mission;
  byId("stage").textContent = mission?.fc_stage || "대기";
  byId("message").textContent = mission?.status_message || "관제 상태를 기다리고 있습니다.";
  byId("mission").textContent = mission?.mission_id ? `미션 ${mission.mission_id}` : "진행 중인 미션 없음";
  byId("status").dataset.alert = mission?.fc_stage === "FC-09";
  byId("robots").replaceChildren(...ROBOTS.map((number) => robotCard(number, frame)));
  const system = frame.health.system;
  byId("system").textContent = system ? `시스템: ${[SEVERITIES[system.severity], system.error_code].filter(Boolean).join(" · ")}` : "시스템: 정보 없음 (Monitor를 켜지 않았을 수 있습니다)";
  byId("guard").hidden = !(mission?.mission_id && mission.guard_missing);
  setMarkers("bot", robotMarkers(mission, frame.robots));
  setPlans(ROBOTS.flatMap((number) => {
    const plan = frame.robots[`robot${number}`]?.plan;
    return plan ? [{points: plan.points, style: `r${number}`}] : [];
  }));
  renderRoute(frame.route);
  renderButtons();
  if (frame.log_count !== logCount) {
    logCount = frame.log_count;
    loadLogs().catch(() => { logCount = -1; });
  }
  // 단계가 바뀔 때만 목록을 다시 읽는다.
  const key = `${mission?.mission_id}/${mission?.fc_stage}/${mission?.mission_result}`;
  if (key !== lastKey) {
    lastKey = key;
    loadObservations().catch((error) => reply(error.message, true));
  }
}

byId("controls").onclick = async (event) => {
  const command = event.target.dataset.command;
  if (!command || busy || !mission?.mission_id) return;
  if (command === "ABORT" && !confirm("진행 중인 미션을 중단할까요?")) return;
  busy = true;
  renderButtons();
  try {
    const result = await api(`/api/missions/${encodeURIComponent(mission.mission_id)}/control`,
      {command, reason: byId("reason").value});
    reply(result.message, !result.success);
    if (result.success) byId("reason").value = "";
  } catch (error) {
    reply(error.message, true);
  } finally {
    busy = false;
    renderButtons();
  }
};
byId("words").oninput = byId("zone").onchange = () => loadObservations().catch((error) => reply(error.message, true));

// 회원가입 인증코드를 바꾼다. 현재 코드가 맞는지는 서버가 확인한다. 정한 코드가 없으면 칸을 보여 주되 잠근다.
let signupOpen = {};
function showCodeState() {
  const open = signupOpen[byId("code-role").value];
  byId("code-current").disabled = !open;
  byId("code-current").placeholder = open ? "" : "정한 코드가 없어 입력하지 않아도 됩니다";
  byId("code-state").textContent = open ? "지금 회원가입을 받고 있습니다."
    : "인증코드가 없어 회원가입이 막혀 있습니다. 새로 정하면 열리고, 다음부터는 현재 인증코드를 입력해야 바꿀 수 있습니다.";
}
byId("code-role").onchange = () => { byId("code-reply").textContent = byId("code-current").value = ""; showCodeState(); };
byId("code-form").onsubmit = async (event) => {
  event.preventDefault();
  const button = byId("code-save");
  if (button.disabled) return;
  const tell = (text, error) => { byId("code-reply").textContent = text; byId("code-reply").dataset.error = error; };
  const [role, code] = [byId("code-role").value, byId("code-new").value];
  if (code !== byId("code-confirm").value) return tell("새 인증코드와 확인이 다릅니다.", true);
  const name = role === "staff" ? "직원" : "관리자";
  button.disabled = true;
  try {
    signupOpen = await api("/api/signup-code", {role, current: byId("code-current").value, code});
    byId("code-current").value = byId("code-new").value = byId("code-confirm").value = "";
    showCodeState();
    tell(`${name} 인증코드를 바꿨습니다. 다음 가입부터 새 코드를 씁니다.`, false);
  } catch (error) {
    tell(error.message, true);
    // 403은 현재 인증코드가 틀렸다는 뜻이다. 놓치지 않게 팝업으로 알린다.
    if (error.status === 403) {
      byId("code-wrong-text").textContent = `입력한 현재 ${name} 인증코드가 틀렸습니다. 다시 확인해 주세요.`;
      byId("code-current").value = "";
      byId("code-wrong").showModal();
    }
  } finally {
    button.disabled = false;
  }
};

byId("code-wrong").onclose = () => byId("code-current").focus();

async function start() {
  // 로그인에 성공하기 전에는 아무 데이터도 요청하지 않는다.
  setToken(await login("admin"));
  const [settings, info, codes] = await Promise.all([api("/api/zones"), api("/api/map"), api("/api/signup-code")]);
  signupOpen = codes;
  showCodeState();
  for (const zone of settings.zones) {
    zoneNames.set(zone.zone_id, zone.name);
    byId("zone").add(new Option(zone.name, zone.zone_id));
  }
  ({setMarkers, setRoute, setPlans} = createMap(byId("map"), info, settings.zones, null, await knownArea(info)));
  connectStatus(render, (open) => {
    connected = open;
    // 다시 연결되면 끊긴 동안 바뀐 목록도 새로 읽는다.
    if (!open) {
      lastKey = "";
      logCount = -1;
    }
    showConnection(open);
    renderButtons();
  });
}

// 뒤로 가기로 이전 화면이 그대로 복원되면 다시 로그인하게 한다.
addEventListener("pageshow", (event) => { if (event.persisted) location.reload(); });
start().catch((error) => reply(error.message, true));
