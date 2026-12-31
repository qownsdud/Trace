// 로봇 관리자(유지보수) 화면. 제어 명령의 최종 판단은 관제가 하고 화면은 결과를 표시한다.
import {api, byId, connectStatus, createMap, fill, make, reply, robotMarkers, ROLES, SEVERITIES, setToken, shortName, shortTime,
  showConnection, thumbnail} from "/static/api/gateway.js";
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

// 순찰 관측은 검색 조건에 맞는 것만 읽고 지도에도 같은 물품을 표시한다.
async function loadObservations() {
  const current = ++query;
  const search = new URLSearchParams({words: byId("words").value});
  if (byId("zone").value) search.set("zone_id", byId("zone").value);
  const rows = await api(`/api/observations?${search}`);
  if (current !== query) return;
  fill("observations", rows.map((row) => [thumbnail(row.image_uri, row.label), row.label,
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

async function start() {
  // 로그인에 성공하기 전에는 아무 데이터도 요청하지 않는다.
  setToken(await login("admin"));
  const [settings, info] = await Promise.all([api("/api/zones"), api("/api/map")]);
  for (const zone of settings.zones) {
    zoneNames.set(zone.zone_id, zone.name);
    byId("zone").add(new Option(zone.name, zone.zone_id));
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
