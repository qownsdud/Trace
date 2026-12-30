// 이용객 화면. 단계 판단은 하지 않고 관제가 보낸 상태만 표시한다.
import {api, byId, connectStatus, createMap, reply, shortName, showConnection} from "/static/api/gateway.js";
import {internationalNumber, setupPhone} from "/static/api/phone.js";

const LIMIT = 50;         // 신고 DB의 설명 길이 제한과 같다.
const points = [];        // 지도에서 고른 지점(map 좌표, m)과 그 구역
let visits = [];          // 방문한 순서대로 고른 구역 ID
let zones = [];           // 구역 이름과 좌표 범위
const answered = new Set(); // 이미 응답이 처리된 후보 ID
let setMarkers = () => {};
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

function saveMine(value) {
  mine = value;
  if (value) sessionStorage.setItem("trace.request", JSON.stringify(value));
  else sessionStorage.removeItem("trace.request");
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
    ? `방문 순서: ${visits.map((id) => shortName(zones.find((zone) => zone.zone_id === id).name)).join(" → ")}`
      + (points.length ? ` · 고른 지점 ${points.length}곳` : "") : "지도를 눌러 지점을 고를 수 있습니다.";
  byId("clear").hidden = viewing();
  byId("clear").disabled = !visits.length;
}

// 받은 상태에 맞춰 보여 줄 칸과 누를 수 있는 버튼을 정한다.
function render() {
  // 안내가 끝나거나 찾지 못하면 처음 화면에 있어도 요청 화면을 열어 답을 받는다.
  if (mine?.home && active() && mission.outcome) saveMine({...mine, home: false});
  // 처음 화면에 있는 동안 내 요청이 끝나면 저장해 둔 정보를 지운다.
  if (mine?.home && mission && !active()) saveMine(null);
  const other = !active() && Boolean(mission?.mission_id);
  const ended = Boolean(mine && mission && !active());
  // 다른 이용객의 요청은 문구나 사진을 보여 주지 않는다.
  byId("stage").textContent = !mission ? "연결 중" : other ? "대기" : mission.fc_stage;
  byId("message").textContent = !mission ? "탐색 상태를 기다리고 있습니다."
    : ended ? "요청이 종료되었습니다."
    : other ? "다른 요청을 처리하고 있습니다. 잠시 후 다시 신고해 주세요."
    : active() && mine.home ? `내 요청: ${mission.status_message}` : mission.status_message;
  byId("status").dataset.alert = !other && mission?.fc_stage === "FC-09";

  byId("report").hidden = viewing();
  byId("progress").hidden = !viewing();
  byId("reopen").hidden = !mine?.home;
  if (viewing()) {
    byId("request").textContent = mine.text;
    byId("receipt").textContent = `접수번호 ${mine.receipt}`;
    // 도착한 뒤에는 물건을 찾았는지 답해야 미션이 끝나므로 나가는 버튼을 숨긴다.
    byId("home").hidden = active() && mission.outcome === "ARRIVED";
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
    const zone = document.querySelector(`#zones input[value="${CSS.escape(candidate.zone_id)}"]`);
    byId("candidate-info").textContent = `${zone?.dataset.name || candidate.zone_id}에서 발견했습니다.`;
  }
  byId("arrived").hidden = !(open && mission.outcome === "ARRIVED");
  byId("departure").hidden = !(open && mission.waiting_departure_confirm);

  // 이용객이 답할 수 있는 정지인지는 Gateway가 알려 준다.
  byId("retry").hidden = !(open && mission.can_retry);

  // 찾지 못하면 연락처 팝업을 열고, 요청이 끝나면 닫는다.
  const dialog = byId("contact");
  const asking = Boolean(open && mission.outcome === "NOT_FOUND");
  if (asking && !dialog.open) {
    byId("contact-form").reset();
    byId("dial").onchange();
    byId("contact-reply").textContent = "";
    dialog.showModal();
  } else if (!asking && dialog.open) dialog.close();

  const allowed = connected && !busy;
  byId("submit").disabled = !allowed || !ready || Boolean(mission?.mission_id);
  for (const id of ["accept", "reject", "depart", "retry-search", "give-up", "received", "missing", "home", "save-contact", "skip-contact"]) byId(id).disabled = !allowed;
}

// 처리 중에는 버튼을 잠가 같은 요청이 두 번 가지 않게 한다.
async function send(path, body, done) {
  if (busy || !connected) return;
  busy = true;
  render();
  try {
    done(await api(path, body));
  } catch (error) {
    reply(error.message, true);
  } finally {
    busy = false;
    render();
  }
}

function countText() {
  const length = description().length;
  byId("count").textContent = `${length} / ${LIMIT}자`;
  byId("features").setCustomValidity(length > LIMIT ? `종류, 색상, 특징을 합쳐 ${LIMIT}자 이내로 적어 주세요.` : "");
}

byId("report").addEventListener("submit", (event) => {
  event.preventDefault();
  const lostAt = new Date(byId("lost-at").value);
  if (!/\p{L}/u.test(byId("item").value)) return reply("물건 종류를 글자로 적어 주세요.", true);
  if (!visits.length) return reply("방문한 구역이나 지도 지점을 골라 주세요.", true);
  if (lostAt > new Date()) return reply("잃어버린 시각은 현재보다 늦을 수 없습니다.", true);
  const text = description();
  send("/api/missions", {
    item_type: byId("item").value, color: byId("color").value.trim(), features: byId("features").value.trim(),
    selected_zones: visits, selected_points: points, user_wait_zone_id: byId("wait").value,
    lost_at: lostAt.toISOString(),
  }, (result) => {
    reply(result.message, !result.accepted);
    if (!result.accepted) return;
    saveMine({id: result.mission_id, receipt: result.receipt_no, text});
    // 다음 상태가 오기 전에 종료된 것으로 보이지 않게 새 상태를 기다린다.
    if (mission?.mission_id !== result.mission_id) mission = null;
    clearVisits();
    showPoints();
  });
});

for (const id of ["accept", "reject"]) byId(id).onclick = () => {
  const candidate = mission?.pending_candidate;
  if (!candidate) return;
  send(`/api/candidates/${encodeURIComponent(candidate.candidate_id)}/decision`,
    {mission_id: mine.id, accept: id === "accept"}, (result) => {
      if (result.processed) answered.add(candidate.candidate_id);
      reply(result.message, !result.processed);
    });
};
byId("depart").onclick = () => send(`/api/missions/${encodeURIComponent(mine.id)}/departure`, {confirmed: true},
  (result) => reply(result.message, !result.started));
// 다시 찾기는 재개, 그만 찾기는 중단 명령으로 보낸다.
function answerRetry(command, reason) {
  send(`/api/missions/${encodeURIComponent(mine.id)}/control`, {command, reason},
    (result) => reply(result.message, !result.success));
}
byId("retry-search").onclick = () => answerRetry("RESUME", "이용객이 다시 찾기 선택");
byId("give-up").onclick = () => {
  if (confirm("찾기를 그만할까요?")) answerRetry("ABORT", "이용객이 그만 찾기 선택");
};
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
// 미션을 끝내고 바로 처음 화면으로 돌아간다.
function finish(command, reason, message) {
  send(`/api/missions/${encodeURIComponent(mine.id)}/control`, {command, reason}, (result) => {
    if (result.success) goHome(false, message);
    else reply(result.message, true);
  });
}
byId("home").onclick = () => goHome(!mission || active());
// 연락처를 저장한 뒤 미션을 끝낸다. 저장에 실패하면 팝업을 유지해 다시 입력할 수 있게 한다.
async function leaveContact() {
  if (busy || !connected) return;
  busy = true;
  render();
  byId("contact-reply").textContent = "";
  const path = `/api/missions/${encodeURIComponent(mine.id)}`;
  try {
    await api(`${path}/contact`, {phone: internationalNumber(byId("phone").value, byId("dial").value)});
    const result = await api(`${path}/control`, {command: "FINISH", reason: "이용객이 연락처를 남김"});
    if (!result.success && active()) throw new Error(result.message);
    goHome(false, "연락처를 저장했습니다. 물건을 찾으면 직원이 연락드리겠습니다.");
  } catch (error) {
    byId("contact-reply").textContent = error.message;
  } finally {
    busy = false;
    render();
  }
}
byId("contact-form").onsubmit = (event) => { event.preventDefault(); leaveContact(); };
byId("skip-contact").onclick = () => finish("FINISH", "이용객이 미발견 결과 확인", "요청을 마쳤습니다.");
byId("contact").addEventListener("cancel", (event) => event.preventDefault());
byId("received").onclick = () => finish("FINISH", "이용객이 물건을 찾음", "확인했습니다. 다른 물건도 신고할 수 있습니다.");
byId("missing").onclick = () => finish("ABORT", "도착했지만 물건이 없음", "직원이 확인할 수 있게 요청을 남겼습니다.");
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

async function start() {
  setupPhone(byId("dial"), byId("phone"));
  byId("lost-at").value = localNow();
  countText();
  const [settings, info] = await Promise.all([api("/api/zones"), api("/api/map")]);
  zones = settings.zones;
  for (const zone of zones) {
    const label = document.createElement("label");
    const box = Object.assign(document.createElement("input"), {type: "checkbox", value: zone.zone_id});
    box.dataset.name = zone.name;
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
  for (const wait of settings.user_wait_zones) byId("wait").add(new Option(wait.name, wait.zone_id));
  ({setMarkers} = createMap(byId("map"), info, settings.zones, (point) => {
    // 요청을 낸 뒤에는 지점을 바꿀 수 없다. 100은 Gateway의 입력 제한이다.
    if (viewing() || points.length >= 100) return;
    const zone = zoneAt(point);
    if (!zone) return reply("탐색 구역 밖입니다. 지도 안쪽을 눌러 주세요.", true);
    reply("");
    points.push({...point, zone: zone.zone_id});
    if (!visits.includes(zone.zone_id)) visits.push(zone.zone_id);
    showPoints();
  }));
  ready = true;
  showPoints();
  connectStatus((frame) => { mission = frame.mission; render(); },
    (open) => { connected = open; showConnection(open); render(); });
}

start().catch((error) => reply(error.message, true));
