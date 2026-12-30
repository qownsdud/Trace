// 직원 화면. 재개·중단·종료 가능 여부는 관제가 판단하고 화면은 결과를 표시한다.
import {api, byId, connectStatus, createMap, make, reply, robotMarkers, ROLES, SEVERITIES, setToken, shortName, showConnection, staffPhoto}
  from "/static/api/gateway.js";
import {showPhone} from "/static/api/phone.js";
import {login} from "/static/api/login.js";

const zoneNames = new Map();
let setMarkers = () => {};
let setRoute = () => {};
let routeKey = null; // 지도에 그려 둔 순서의 미션 ID
let connected = false;
let busy = false;
let mission = null;
let lastKey = "";   // 목록을 다시 읽을 때를 정하는 미션 ID와 단계
let query = 0;      // 늦게 도착한 이전 검색 결과를 버리기 위한 번호

const time = (value) => new Date(value).toLocaleString("ko-KR", {month: "numeric", day: "numeric", hour: "2-digit", minute: "2-digit"});
const zoneText = (ids) => ids.map((id) => zoneNames.get(id) || id).join(", ") || "지도 선택 지점";

const phoneText = (phone) => phone ? showPhone(phone) : "미입력";

// 한 표의 내용을 바꾼다. 값은 글자 또는 만들어 둔 요소이다.
function fill(id, rows, empty) {
  const body = byId(id);
  body.replaceChildren();
  for (const values of rows) {
    const row = body.insertRow();
    for (const value of values) row.insertCell().append(value);
    row.cells[id === "items" ? 1 : 0].className = "long";
  }
  if (!rows.length) {
    const cell = body.insertRow().insertCell();
    cell.colSpan = 10;
    cell.textContent = empty;
  }
}

// 직원 등록과 로봇 발견 물품을 함께 읽고, 좌표가 있는 로봇 발견 물품은 지도에도 표시한다.
async function loadItems() {
  const current = ++query;
  const search = new URLSearchParams({words: byId("words").value});
  if (byId("source").value) search.set("source", byId("source").value);
  const items = await api(`/api/items?${search}`);
  if (current !== query) return;
  fill("items", items.map((item) => {
    let photo = "없음";
    if (item.photo_uri) {
      photo = make("img");
      const image = photo;
      staffPhoto(item.photo_uri).then((url) => { image.src = url; }).catch(() => {});
      photo.alt = item.description;
    }
    const staff = item.source === "STAFF";
    const detail = staff ? `${item.staff_team} · ${item.pickup_place}에서 수령` : item.x === undefined ? ""
      : `${item.robot_id} · ${item.seen_count}회 관측 · ${item.x.toFixed(2)}, ${item.y.toFixed(2)} m`;
    return [photo, item.description, staff ? "직원 등록" : "로봇 발견", item.found_place, time(item.found_at), detail];
  }), "조건에 맞는 물품이 없습니다.");
  setMarkers("item", items.filter((item) => item.x !== undefined).map((item) => ({position: item, text: ""})));
}

async function loadRequests() {
  const [waiting, reports] = await Promise.all([api("/api/unresolved"), api("/api/reports")]);
  fill("unresolved", waiting.map((item) => [
    [item.color, item.item_type, item.features].filter(Boolean).join(" "), zoneText(item.selected_zones),
    item.reason === "NOT_FOUND" ? "미발견" : "중단", time(item.created_at), `${item.retry_count}회`, phoneText(item.phone),
  ]), "미해결 요청이 없습니다.");
  fill("reports", reports.map((item) => [item.query_text, item.lost_place, time(item.lost_at),
    item.receipt_no.slice(0, 11), item.mission_id ? item.mission_id.slice(0, 8) : "미연결", phoneText(item.phone)]), "접수된 신고가 없습니다.");
}

const refresh = () => Promise.all([loadItems(), loadRequests()]).catch((error) => reply(error.message, true));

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
  setRoute(route);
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

// 관제 상태와 건강 상태를 그대로 표시한다.
function render(frame) {
  mission = frame.mission;
  byId("stage").textContent = mission?.fc_stage || "대기";
  byId("message").textContent = mission?.status_message || "관제 상태를 기다리고 있습니다.";
  byId("mission").textContent = mission?.mission_id ? `미션 ${mission.mission_id}` : "진행 중인 미션 없음";
  byId("status").dataset.alert = mission?.fc_stage === "FC-09";
  byId("robots").replaceChildren(...[1, 2].map((number) => {
    const card = make("div", "", `robot r${number}`);
    const pose = mission?.[`robot${number}_pose`];
    const health = frame.health[`robot${number}`];
    const at = pose?.header.frame_id ? `${pose.pose.position.x.toFixed(2)}, ${pose.pose.position.y.toFixed(2)} m` : "수신 대기";
    card.append(make("b", `로봇 ${number}`), make("p", `역할: ${ROLES[mission?.[`robot${number}_role`]] || "수신 대기"}`),
      make("p", `위치: ${at}`));
    // Monitor는 선택 항목이라 상태를 받지 못한 경우와 오류를 구분한다.
    if (!health) card.append(make("p", "상태: 정보 없음"));
    else card.append(make("p", `상태: ${[SEVERITIES[health.severity], health.error_code, health.severity ? health.message : ""].filter(Boolean).join(" · ")}`,
      health.severity ? "error" : ""));
    return card;
  }));
  const system = frame.health.system;
  byId("system").textContent = system ? `시스템: ${[SEVERITIES[system.severity], system.error_code].filter(Boolean).join(" · ")}` : "시스템: 정보 없음 (Monitor를 켜지 않았을 수 있습니다)";
  byId("guard").hidden = !(mission?.mission_id && mission.guard_missing);
  setMarkers("bot", robotMarkers(mission));
  renderRoute(frame.route);
  renderButtons();
  // 단계가 바뀔 때만 목록을 다시 읽는다.
  const key = `${mission?.mission_id}/${mission?.fc_stage}/${mission?.mission_result}/${frame.contacts}`;
  if (key !== lastKey) {
    lastKey = key;
    refresh();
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
byId("words").oninput = byId("source").onchange = () => loadItems().catch((error) => reply(error.message, true));

// 고른 사진 파일을 JSON에 넣을 수 있는 base64 글자로 바꾼다.
const readPhoto = (file) => new Promise((resolve, reject) => {
  const reader = new FileReader();
  reader.onload = () => resolve(reader.result.split(",")[1] || "");
  reader.onerror = () => reject(new Error("사진을 읽지 못했습니다."));
  reader.readAsDataURL(file);
});

byId("item-form").onsubmit = async (event) => {
  event.preventDefault();
  const show = (text, error) => { byId("item-reply").textContent = text; byId("item-reply").dataset.error = error; };
  const [file] = byId("item-photo").files;
  const found = new Date(byId("item-time").value);
  if (file?.size > 5_000_000) return show("사진은 5 MB 이하로 올려 주세요.", true);
  if (found > new Date()) return show("발견 시각은 현재보다 늦을 수 없습니다.", true);
  byId("item-save").disabled = true;
  try {
    await api("/api/items", {
      description: byId("item-description").value, found_place: byId("item-place").value, found_at: found.toISOString(),
      staff_team: byId("item-team").value, pickup_place: byId("item-pickup").value, photo: file ? await readPhoto(file) : "",
    });
    byId("item-form").reset();
    show("습득물을 등록했습니다.", false);
    await loadItems();
  } catch (error) {
    show(error.message, true);
  } finally {
    byId("item-save").disabled = false;
  }
};

async function start() {
  // 로그인에 성공하기 전에는 아무 데이터도 요청하지 않는다.
  setToken(await login());
  const [settings, info] = await Promise.all([api("/api/zones"), api("/api/map")]);
  for (const zone of settings.zones) {
    zoneNames.set(zone.zone_id, zone.name);
  }
  ({setMarkers, setRoute} = createMap(byId("map"), info, settings.zones));
  connectStatus(render, (open) => {
    connected = open;
    // 다시 연결되면 끊긴 동안 바뀐 목록도 새로 읽는다.
    if (!open) lastKey = "";
    showConnection(open);
    renderButtons();
  });
}

// 뒤로 가기로 이전 화면이 그대로 복원되면 다시 로그인하게 한다.
addEventListener("pageshow", (event) => { if (event.persisted) location.reload(); });
start().catch((error) => reply(error.message, true));
