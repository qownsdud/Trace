// 이용객 화면. 단계 판단은 하지 않고 관제가 보낸 상태만 표시한다. 안내 문구는 보여 주기만 하고 판단에 쓰지 않는다.
// 화면 글자는 고른 언어로 보여 주고, 관제가 보내는 한국어 문구는 한국어 화면에서만 그대로 쓴다.
import {api, byId, connectStatus, createMap, make, reply, shortName} from "/static/api/gateway.js";
import {LANGUAGES, language, setLanguage, t, translatePage} from "/static/api/messages.js";
import {internationalNumber, setupPhone} from "/static/api/phone.js";

const MAX_RETRIES = 3;    // 다시 찾기 허용 횟수. 실제 판단은 Gateway의 can_retry를 따른다.
const LIMIT = 50;         // 신고 DB의 설명 길이 제한과 같다.
const points = [];        // 지도에서 고른 지점(map 좌표, m)과 그 구역
let visits = [];          // 방문한 순서대로 고른 구역 ID
let zones = [];           // 구역 이름과 좌표 범위
const answered = new Set(); // 이미 응답이 처리된 후보 ID
let setMarkers = () => {};
let relabelPhone = () => {};
let ready = false;        // 구역과 지도를 받았는지
let connected = false;
let busy = false;
let mission = null;
// 새로고침해도 이 탭에서 낸 요청을 이어서 보여 준다.
let mine = JSON.parse(sessionStorage.getItem("trace.request") || "null");

const description = () => ["color", "item", "features"].map((id) => byId(id).value.trim()).filter(Boolean).join(" ");
// 요청 화면을 보는 중인지. 처음 화면으로 돌아가도 진행 중인 요청은 남겨 둔다.
const viewing = () => Boolean(mine && !mine.home);
const active = () => Boolean(mine && mission && mission.mission_id === mine.id);
// 내 요청의 결과. 미션이 끝나 관제 상태가 비워져도 답을 마칠 때까지 저장해 둔다.
const outcome = () => mine?.result?.outcome || "";
// 길 막힘으로 끝난 미션은 관제가 자동으로 대기로 돌아가므로 새 신고를 막지 않는다.
const occupied = () => Boolean(mission?.mission_id) && mission.outcome !== "BLOCKED";

function saveMine(value) {
  mine = value;
  if (value) sessionStorage.setItem("trace.request", JSON.stringify(value));
  else sessionStorage.removeItem("trace.request");
}

// 구역 이름은 A, B처럼 짧은 이름을 넣어 만들고, 한국어는 설정의 이름을 그대로 쓴다.
const zoneName = (zone) => language === "ko" ? zone.name : t("zone", {name: shortName(zone.name)});

// 관제의 한국어 문구 대신 보여 줄 다른 언어의 진행 문구이다. 값은 상태 번호로만 고른다.
function progressText() {
  if (language === "ko") return mission.status_message;
  if (!mission.mission_id) return t("statusReady");
  const done = {COMPLETED: "statusArrived", NOT_FOUND: "statusNotFound", STOPPED: "statusStopped", BLOCKED: "statusBlocked"}[mission.outcome];
  if (done) return t(done);
  if (mission.has_pending_candidate) return t("statusCandidate");
  if (mission.waiting_departure_confirm) return t("departTitle");
  if (mission.fc_stage === "FC-09") return t("statusFault");
  if (mission.fc_stage === "FC-07") return t(mine?.departed ? "statusGuide" : "statusComing");
  return t("statusSearch");
}

// 서버의 한국어 응답 대신 보여 줄 문구를 고른다. 한국어 화면에는 서버가 준 이유를 그대로 보여 준다.
const answer = (message, accepted, key) => language === "ko" ? message : t(accepted ? key : "refused");
function explain(error) {
  if (language === "ko" || error.status === undefined) return error.message;
  const reason = t({0: "noServer", 504: "timeout"}[error.status] || "refused");
  return error.receipt ? `${reason} ${t("reportSaved", {number: error.receipt})}` : reason;
}

// datetime-local 입력에 맞는 이 PC의 현재 시각이다.
function localNow() {
  const now = new Date();
  return new Date(now - now.getTimezoneOffset() * 60000).toISOString().slice(0, 16);
}

// 누른 좌표가 들어 있는 구역을 찾는다. 신고할 때 Gateway가 같은 범위로 다시 확인한다.
const zoneAt = ({x, y}) => zones.find((zone) => zone.area.some(([left, bottom, right, top]) =>
  left <= x && x < right && bottom <= y && y < top));

function clearVisits() {
  points.length = 0;
  visits = [];
}

// 지도 지점, 구역 선택, 방문 순서를 함께 맞춘다.
function showPoints() {
  for (const box of document.querySelectorAll("#zones input")) {
    const order = visits.indexOf(box.value) + 1;
    box.checked = order > 0;
    box.parentElement.dataset.order = order || "";
  }
  setMarkers("point", points.map((position, index) => ({position, text: index + 1})));
  byId("points").textContent = viewing() ? "" : visits.length
    ? t("visited", {zones: visits.map((id) => shortName(zones.find((zone) => zone.zone_id === id).name)).join(" → ")})
      + (points.length ? t("pointCount", {count: points.length}) : "") : t("mapHint");
  byId("clear").hidden = viewing();
  byId("clear").disabled = !visits.length;
}

// 받은 상태에 맞춰 보여 줄 칸과 누를 수 있는 버튼을 정한다.
function render() {
  const arrived = active() && outcome() === "COMPLETED";
  const blocked = outcome() === "BLOCKED";
  const canRetry = blocked && mine.result.can_retry;
  const asking = Boolean(mine?.result?.can_leave_contact);
  // 답이 필요한 결과가 나오면 처음 화면에 있어도 요청 화면을 연다.
  if (mine?.home && (arrived || canRetry || asking)) saveMine({...mine, home: false});
  // 처음 화면에 있는 동안 내 요청이 끝나면 저장해 둔 정보를 지운다.
  if (mine?.home && mission && !active()) saveMine(null);
  const other = !active() && occupied();
  const ended = Boolean(mine && mission && !active());
  // 다른 이용객의 요청은 문구나 사진을 보여 주지 않는다.
  byId("stage").textContent = !mission ? t("connecting") : other ? t("waiting") : ended ? t("ended") : mission.fc_stage;
  byId("message").textContent = !mission ? t("noStatus")
    : ended && blocked ? (language === "ko" ? mine.result.status_message : t("statusBlocked"))
    : ended ? t("requestEnded")
    : other ? t("occupied")
    : active() && mine.home ? t("myRequest", {text: progressText()}) : progressText();
  byId("connection").textContent = t(connected ? "online" : "offline");
  byId("connection").dataset.open = connected;
  byId("status").dataset.alert = !other && (blocked || (!ended && mission?.fc_stage === "FC-09"));
  byId("guard").hidden = !(active() && mission.guard_missing);

  byId("report").hidden = viewing();
  byId("progress").hidden = !viewing();
  byId("reopen").hidden = !mine?.home;
  if (viewing()) {
    byId("request").textContent = mine.text;
    byId("receipt").textContent = t("receipt", {number: mine.receipt});
    // 답해야 끝나는 질문이 있으면 나가는 버튼을 숨긴다.
    byId("home").hidden = arrived || canRetry || asking;
  }

  // 응답할 칸은 내 요청 화면에서만 보여 준다.
  const open = active() && viewing();
  const candidate = open && mission.has_pending_candidate ? mission.pending_candidate : null;
  const visible = candidate && !answered.has(candidate.candidate_id);
  byId("candidate").hidden = !visible;
  if (visible) {
    const photo = byId("photo");
    if (candidate.image_uri && photo.getAttribute("src") !== candidate.image_uri) photo.src = candidate.image_uri;
    photo.hidden = !candidate.image_uri;
    byId("photo-missing").hidden = Boolean(candidate.image_uri);
    const zone = zones.find((zone) => zone.zone_id === candidate.zone_id);
    // 비전은 영문 이름을 주므로 고른 언어의 이름으로 보여 준다.
    byId("candidate-name").textContent = candidate.names[language];
    byId("candidate-info").textContent = t("foundAt", {zone: zone ? zoneName(zone) : candidate.zone_id});
  }
  byId("arrived").hidden = !(viewing() && arrived);
  byId("departure").hidden = !(open && mission.waiting_departure_confirm);

  // 다시 찾을 수 있는지는 Gateway가 관제의 횟수로 알려 준다.
  byId("retry").hidden = !canRetry;
  if (canRetry) byId("retry-count").textContent = t("retryLeft", {count: MAX_RETRIES - mine.result.blocked_retry_count});

  // 찾지 못했거나 더는 다시 찾을 수 없으면 연락처 팝업을 열고, 답하면 닫는다.
  const dialog = byId("contact");
  byId("contact-title").textContent = t(blocked ? "blockedTitle" : "contactTitle");
  byId("contact-text").textContent = t(blocked ? "blockedText" : "contactText");
  if (asking && !dialog.open) {
    byId("contact-form").reset();
    byId("dial").onchange();
    byId("contact-reply").textContent = "";
    dialog.showModal();
  } else if (!asking && dialog.open) dialog.close();

  const allowed = connected && !busy;
  byId("submit").disabled = !allowed || !ready || occupied();
  for (const id of ["accept", "reject", "depart", "retry-search", "give-up", "received", "missing", "home", "save-contact", "skip-contact"]) byId(id).disabled = !allowed;
}

// 처리 중에는 버튼을 잠가 같은 요청이 두 번 가지 않게 한다.
async function send(path, body, done) {
  if (busy || !connected) return;
  busy = true;
  render();
  try {
    await done(await api(path, body));
  } catch (error) {
    reply(explain(error), true);
  } finally {
    busy = false;
    render();
  }
}

function countText() {
  const length = description().length;
  byId("count").textContent = t("count", {length, limit: LIMIT});
  byId("features").setCustomValidity(length > LIMIT ? t("tooLong", {limit: LIMIT}) : "");
}

byId("report").addEventListener("submit", (event) => {
  event.preventDefault();
  const lostAt = new Date(byId("lost-at").value);
  if (!/\p{L}/u.test(byId("item").value)) return reply(t("needItem"), true);
  if (!visits.length) return reply(t("needZone"), true);
  if (lostAt > new Date()) return reply(t("futureTime"), true);
  submitReport({
    item_type: byId("item").value, color: byId("color").value.trim(), features: byId("features").value.trim(),
    selected_zones: visits, selected_points: points, user_wait_zone_id: byId("wait").value,
    lost_at: lostAt.toISOString(), locale: language,
  }, description());
});

// 신고를 보낸다. 다시 찾을 때 같은 내용을 쓰도록 입력값도 이 탭에 남긴다.
function submitReport(request, text) {
  send("/api/missions", request, (result) => {
    // 물건 이름을 영문 클래스명으로 바꾸지 못했으면 로봇이 못 찾을 수 있으므로 직원에게 보여 주게 한다.
    const unknown = result.accepted && !result.translated;
    reply(unknown ? t("notTranslated") : answer(result.message, result.accepted, "submitted"), !result.accepted || unknown);
    if (!result.accepted) return;
    saveMine({id: result.mission_id, receipt: result.receipt_no, text, request});
    // 다음 상태가 오기 전에 종료된 것으로 보이지 않게 새 상태를 기다린다.
    if (mission?.mission_id !== result.mission_id) mission = null;
    clearVisits();
    showPoints();
  });
}

for (const id of ["accept", "reject"]) byId(id).onclick = () => {
  const candidate = mission?.pending_candidate;
  if (!candidate) return;
  send(`/api/candidates/${encodeURIComponent(candidate.candidate_id)}/decision`,
    {mission_id: mine.id, accept: id === "accept"}, (result) => {
      if (result.processed) answered.add(candidate.candidate_id);
      reply(answer(result.message, result.processed, id === "accept" ? "accepted" : "rejected"), !result.processed);
    });
};
byId("depart").onclick = () => send(`/api/missions/${encodeURIComponent(mine.id)}/departure`, {confirmed: true},
  (result) => {
    if (result.started) saveMine({...mine, departed: true});
    reply(answer(result.message, result.started, "departed"), !result.started);
  });
// 길 막힘으로 이미 끝난 미션이므로 다시 찾기는 새 신고로 보내고, 그만 찾기는 화면만 옮긴다.
byId("retry-search").onclick = () => submitReport(mine.request, mine.text);
byId("give-up").onclick = () => goHome(false, t("gaveUp"));
// 신고 폼을 비우고 처음 화면을 보여 준다. keep이 true이면 진행 중인 요청을 다시 열 수 있다.
function goHome(keep, message = "") {
  saveMine(keep ? {...mine, home: true} : null);
  byId("report").reset();
  clearVisits();
  byId("lost-at").value = localNow();
  countText();
  reply(message);
  showPoints();
  render();
}
// 미션을 끝내고 바로 처음 화면으로 돌아간다. 이미 끝난 미션이면 화면만 옮긴다.
function finish(reason, message) {
  if (!active() || outcome() === "BLOCKED") return goHome(false, message);
  send(`/api/missions/${encodeURIComponent(mine.id)}/control`, {command: "FINISH", reason}, (result) => {
    if (result.success) goHome(false, message);
    else reply(answer(result.message, false), true);
  });
}
byId("home").onclick = () => goHome(!mission || (active() && outcome() !== "STOPPED"));
// 연락처를 저장한 뒤 미션을 끝낸다. 저장에 실패하면 팝업을 유지해 다시 입력할 수 있게 한다.
async function leaveContact() {
  if (busy || !connected) return;
  busy = true;
  render();
  byId("contact-reply").textContent = "";
  const path = `/api/missions/${encodeURIComponent(mine.id)}`;
  try {
    await api(`${path}/contact`, {phone: internationalNumber(byId("phone").value, byId("dial").value)});
    if (active() && outcome() === "NOT_FOUND") {
      const result = await api(`${path}/control`, {command: "FINISH", reason: "이용객이 연락처를 남김"});
      if (!result.success && active()) throw new Error(answer(result.message, false));
    }
    goHome(false, t("saved"));
  } catch (error) {
    byId("contact-reply").textContent = error.status === 422 ? t("phoneCheck") : explain(error);
  } finally {
    busy = false;
    render();
  }
}
byId("contact-form").onsubmit = (event) => { event.preventDefault(); leaveContact(); };
byId("skip-contact").onclick = () => finish("이용객이 미발견 결과 확인", t("finished"));
byId("contact").addEventListener("cancel", (event) => event.preventDefault());
byId("received").onclick = () => finish("이용객이 물건을 찾음", t("thanks"));
// 중단으로 미해결 요청을 남긴 뒤, 다음 신고를 받을 수 있게 종료까지 보낸다.
byId("missing").onclick = () => send(`/api/missions/${encodeURIComponent(mine.id)}/control`,
  {command: "ABORT", reason: "도착했지만 물건이 없음"}, async (result) => {
    if (!result.success) return reply(answer(result.message, false), true);
    await api(`/api/missions/${encodeURIComponent(mine.id)}/control`, {command: "FINISH", reason: "이용객이 결과 확인"});
    goHome(false, t("leftToStaff"));
  });
byId("reopen").onclick = () => {
  saveMine({...mine, home: false});
  clearVisits();
  reply("");
  showPoints();
  render();
};
byId("clear").onclick = () => { clearVisits(); showPoints(); };
for (const id of ["item", "color", "features"]) byId(id).addEventListener("input", countText);
// 내용을 고치기 시작하면 이전 오류 문구를 지운다.
byId("report").addEventListener("input", () => reply(""));

// 빈칸과 전화번호 형식 오류도 브라우저 언어가 아니라 고른 언어로 알린다.
for (const id of ["item", "lost-at", "phone"]) {
  byId(id).addEventListener("invalid", (event) => {
    const {valueMissing, patternMismatch} = event.target.validity;
    if (valueMissing || patternMismatch) event.target.setCustomValidity(t(valueMissing ? "required" : "phoneCheck"));
  });
  byId(id).addEventListener("input", (event) => event.target.setCustomValidity(""));
}

// 고른 언어로 화면 전체를 다시 쓴다. 적던 내용과 고른 구역은 그대로 둔다.
async function applyLanguage() {
  translatePage();
  relabelPhone();
  for (const button of byId("languages").children) button.setAttribute("aria-pressed", button.lang === language);
  for (const box of document.querySelectorAll("#zones input")) {
    box.nextSibling.textContent = zoneName(zones.find((zone) => zone.zone_id === box.value));
  }
  for (const option of byId("wait").options) option.text = language !== "ko" && option.value === "wait_desk" ? t("wait_desk") : option.dataset.name;
  for (const id of ["item", "lost-at", "phone"]) byId(id).setCustomValidity("");
  countText();
  showPoints();
  render();
  // 입력 칸에 이 언어의 물건과 색상 이름을 제안한다. 받지 못해도 직접 적을 수 있다.
  const chosen = language;
  const words = await api(`/api/words?locale=${chosen}`).catch(() => ({items: [], colors: []}));
  if (chosen !== language) return;
  byId("item-words").replaceChildren(...words.items.map((name) => new Option(name)));
  byId("color-words").replaceChildren(...words.colors.map((name) => new Option(name)));
}
for (const [code, name] of LANGUAGES) {
  const button = Object.assign(make("button", name), {type: "button", lang: code});
  button.onclick = () => {
    setLanguage(code);
    reply("");
    applyLanguage();
  };
  byId("languages").append(button);
}

async function start() {
  relabelPhone = setupPhone(byId("dial"), byId("phone"));
  applyLanguage();
  byId("lost-at").value = localNow();
  const [settings, info] = await Promise.all([api("/api/zones"), api("/api/map")]);
  zones = settings.zones;
  for (const zone of zones) {
    const label = document.createElement("label");
    const box = Object.assign(document.createElement("input"), {type: "checkbox", value: zone.zone_id});
    // 구역을 빼면 그 구역에서 고른 지점도 함께 지운다.
    box.onchange = () => {
      visits = visits.filter((id) => id !== box.value);
      if (box.checked) visits.push(box.value);
      else points.splice(0, points.length, ...points.filter((point) => point.zone !== box.value));
      showPoints();
    };
    label.append(box, zone.name);
    byId("zones").append(label);
  }
  for (const wait of settings.user_wait_zones) {
    const option = new Option(wait.name, wait.zone_id);
    option.dataset.name = wait.name;
    byId("wait").add(option);
  }
  ({setMarkers} = createMap(byId("map"), info, settings.zones, (point) => {
    // 요청을 낸 뒤에는 지점을 바꿀 수 없다. 100은 Gateway의 입력 제한이다.
    if (viewing() || points.length >= 100) return;
    const zone = zoneAt(point);
    if (!zone) return reply(t("outside"), true);
    reply("");
    points.push({...point, zone: zone.zone_id});
    if (!visits.includes(zone.zone_id)) visits.push(zone.zone_id);
    showPoints();
  }));
  ready = true;
  byId("map").querySelector("img").dataset.label = "map";
  applyLanguage();
  connectStatus((frame) => {
    mission = frame.mission;
    // 다른 이용객이 이어서 신고해도 내 결과가 사라지지 않게 남긴다.
    if (mine && frame.result?.mission_id === mine.id) saveMine({...mine, result: frame.result});
    render();
  },
    (open) => { connected = open; render(); });
}

start().catch((error) => reply(explain(error), true));
