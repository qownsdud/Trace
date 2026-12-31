// 공항 직원 화면. 습득물과 신고를 다루며, 로봇 상태와 제어는 관리자 화면(AdminView.js)에 있다.
import {api, byId, connectStatus, createMap, fill, make, reply, setToken, shortTime, showConnection, thumbnail} from "/static/api/gateway.js";
import {showPhone} from "/static/api/phone.js";
import {login} from "/static/api/login.js";

const zoneNames = new Map();
let setMarkers = () => {};
let connected = false;
let busy = false;
let mission = null;
let lastKey = "";   // 목록을 다시 읽을 때를 정하는 값
let query = 0;      // 늦게 도착한 이전 검색 결과를 버리기 위한 번호

const zoneText = (ids) => ids.map((id) => zoneNames.get(id) || id).join(", ") || "지도 선택 지점";
const phoneText = (phone) => phone ? showPhone(phone) : "미입력";

// 신고와 종류·색상이 맞는 보관 물품을 세 개까지 보여 준다. 같은 물건인지는 직원이 확인한다.
function similarText(items) {
  if (!items.length) return "없음";
  const list = make("ul", "", "similar");
  list.append(...items.slice(0, 3).map((item) => make("li", `${item.description} · ${item.pickup_place}`)));
  if (items.length > 3) list.append(make("li", `외 ${items.length - 3}개`));
  return list;
}

// 직원 등록과 로봇 발견 물품을 함께 읽고, 좌표가 있는 로봇 발견 물품은 지도에도 표시한다.
async function loadItems() {
  const current = ++query;
  const search = new URLSearchParams({words: byId("words").value});
  if (byId("source").value) search.set("source", byId("source").value);
  const items = await api(`/api/items?${search}`);
  if (current !== query) return;
  fill("items", items.map((item) => {
    const staff = item.source === "STAFF";
    return [thumbnail(item.photo_uri, item.description), item.description, staff ? "직원 등록" : "로봇 발견",
            item.found_place, shortTime(item.found_at),
            staff ? `${item.staff_team} · ${item.pickup_place}에서 수령` : "현장 확인 필요"];
  }), "조건에 맞는 물품이 없습니다.", 1);
  setMarkers("item", items.filter((item) => item.x !== undefined).map((item) => ({position: item, text: ""})));
}

async function loadRequests() {
  const [waiting, reports] = await Promise.all([api("/api/unresolved"), api("/api/reports")]);
  fill("unresolved", waiting.map((item) => [
    [item.name, item.features].filter(Boolean).join(" "), zoneText(item.selected_zones),
    item.reason === "NOT_FOUND" ? "미발견" : "중단", shortTime(item.created_at), `${item.retry_count}회`, phoneText(item.phone),
  ]), "미해결 요청이 없습니다.");
  // 외국어 신고는 한국어 물품명을 함께 보여 준다.
  fill("reports", reports.map((item) => [item.query_ko ? `${item.query_text} (${item.query_ko})` : item.query_text, similarText(item.similar), item.lost_place, shortTime(item.lost_at),
    item.receipt_no.slice(0, 11), phoneText(item.phone)]), "접수된 신고가 없습니다.");
}

const refresh = () => Promise.all([loadItems(), loadRequests()]).catch((error) => reply(error.message, true));

function renderButtons() {
  // 결과가 나와 이용객의 답만 남은 요청만 마칠 수 있다.
  byId("ending").hidden = !(mission?.mission_id && ["COMPLETED", "NOT_FOUND"].includes(mission.outcome));
  byId("finish").disabled = !connected || busy;
}

function render(frame) {
  mission = frame.mission;
  const stopped = mission?.fc_stage === "FC-09" && !mission.mission_result;
  byId("stage").textContent = !mission ? "연결 중" : stopped ? "로봇 점검 중" : mission.mission_id ? "진행 중" : "대기";
  byId("message").textContent = mission?.status_message || "관제 상태를 기다리고 있습니다.";
  byId("status").dataset.alert = stopped;
  renderButtons();
  // 단계가 바뀌거나 신고·연락처가 저장됐을 때만 목록을 다시 읽는다.
  const key = `${mission?.mission_id}/${mission?.fc_stage}/${mission?.mission_result}/${frame.changes}`;
  if (key !== lastKey) {
    lastKey = key;
    refresh();
  }
}

byId("finish").onclick = async () => {
  if (busy || !mission?.mission_id || !confirm(mission.outcome === "COMPLETED"
    ? "이용객이 떠난 것을 확인했나요? 물건을 찾아간 것으로 처리하고 유실물 현황에서 지웁니다."
    : "이용객이 떠난 것을 확인했나요? 미해결 요청으로 남기고 마칩니다.")) return;
  busy = true;
  renderButtons();
  try {
    const result = await api(`/api/missions/${encodeURIComponent(mission.mission_id)}/control`,
      {command: "FINISH", reason: "이용객이 답하지 않아 직원이 요청을 마침"});
    reply(result.message, !result.success);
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
    await refresh();   // 새 물품과 맞는 신고도 다시 찾는다.
  } catch (error) {
    show(error.message, true);
  } finally {
    byId("item-save").disabled = false;
  }
};

async function start() {
  // 로그인에 성공하기 전에는 아무 데이터도 요청하지 않는다.
  setToken(await login("staff"));
  const [settings, info] = await Promise.all([api("/api/zones"), api("/api/map")]);
  for (const zone of settings.zones) zoneNames.set(zone.zone_id, zone.name);
  ({setMarkers} = createMap(byId("map"), info, settings.zones));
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
