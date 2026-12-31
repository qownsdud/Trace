"use strict";

const element = (id) => document.getElementById(id);
const roles = ["대기", "순찰", "탐색", "현장 관찰", "안내"];
const severityLabels = ["정상", "경고", "중대 장애", "상태 미수신"];
const form = element("report-form");
const points = [];
let map;
let current = null;
let connected = false;
let busy = false;
let token = "";      // 관리자 표. 직원 화면을 열 때 로그인해 받는다
let staffToken = ""; // 신고 목록을 읽을 직원 표
let socket;

// 명령 응답과 관제 상태는 별도로 표시한다.
function reply(message, error = false) {
  element("reply").textContent = message;
  element("reply").dataset.error = error;
}

// 브라우저는 현재 서버의 REST와 WebSocket으로만 접근한다.
async function api(path, body, key = token) {
  const auth = key ? {Authorization: "Bearer " + key} : {};
  const options = body === undefined ? {headers: auth} : {
    method: "POST",
    headers: {"Content-Type": "application/json", ...auth},
    body: JSON.stringify(body),
  };
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok) {
    const detail = typeof data.detail === "string" ? data.detail : "요청 항목을 확인해 주세요.";
    throw new Error([detail, data.receipt_no].filter(Boolean).join(" · "));
  }
  return data;
}

// 중복 클릭을 막고 서비스의 응답을 표시한다.
async function send(path, body) {
  if (!connected || busy) return;
  busy = true;
  refreshButtons();
  try {
    const result = await api(path, body);
    const success = result.accepted ?? result.processed ?? result.started ?? result.success;
    reply([result.message, result.receipt_no].filter(Boolean).join(" · "), !success);
    if (!element("staff").hidden) await showReports();
  } catch (error) {
    reply(error.message, true);
  } finally {
    busy = false;
    refreshButtons();
  }
}

// 이미지 y축 방향과 map.yaml의 원점·회전을 반영한다.
function worldToPixel(position) {
  const [ox, oy, yaw] = map.origin;
  const dx = position.x - ox;
  const dy = position.y - oy;
  return [
    (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / map.resolution,
    map.height - (Math.cos(yaw) * dy - Math.sin(yaw) * dx) / map.resolution,
  ];
}

// 화면에서 선택한 점을 ROS의 map 좌표로 변환한다.
function pixelToWorld(x, y) {
  const [ox, oy, yaw] = map.origin;
  const mx = x * map.resolution;
  const my = (map.height - y) * map.resolution;
  return {
    x: ox + Math.cos(yaw) * mx - Math.sin(yaw) * my,
    y: oy + Math.sin(yaw) * mx + Math.cos(yaw) * my,
    z: 0,
  };
}

// 관제 위치와 사용자가 선택한 경로점에 같은 좌표 변환을 사용한다.
function marker(position, label, extraClass = "") {
  const [x, y] = worldToPixel(position);
  const point = document.createElement("span");
  point.className = ["marker", extraClass].join(" ");
  point.textContent = label;
  point.style.left = (100 * x / map.width) + "%";
  point.style.top = (100 * y / map.height) + "%";
  return point;
}

function refreshPath() {
  element("points").replaceChildren(...points.map((point, index) => marker(point, index + 1, "path")));
  element("path-note").textContent = points.length ? "경로점 " + points.length + "개" : "지도 위를 눌러 경로점을 추가할 수 있습니다.";
  element("clear-path").disabled = points.length === 0;
}

// 현재 관제 연결과 활성 미션 여부에 맞춰 버튼을 갱신한다.
function refreshButtons() {
  const commandAllowed = connected && !busy && !!current?.mission_id;
  element("submit").disabled = !connected || busy || !map;
  for (const id of ["accept", "reject", "depart"]) element(id).disabled = !commandAllowed;
  for (const button of element("controls").querySelectorAll("button")) button.disabled = !commandAllowed;
}

// 후보와 출발 상태는 Coordinator가 전달한 필드로 표시한다.
function render(frame) {
  current = frame.mission;
  element("mode").textContent = frame.transport === "mock" ? "독립 Mock" : "ROS2 DDS";
  element("stage").textContent = current?.fc_stage || "관제 상태 수신 대기";
  element("message").textContent = current?.status_message || "관제 토픽을 기다립니다.";
  element("mission-id").textContent = current?.mission_id || "";
  const candidate = current?.has_pending_candidate ? current.pending_candidate : null;
  element("candidate").hidden = !candidate;
  if (candidate) {
    const photo = element("photo");
    photo.hidden = !candidate.image_uri;
    if (candidate.image_uri && photo.getAttribute("src") !== candidate.image_uri) photo.src = candidate.image_uri;
    element("candidate-name").textContent = [candidate.label, candidate.robot_id, candidate.zone_id].join(" · ");
  }
  element("departure").hidden = !current?.waiting_departure_confirm;

  const positions = [];
  const lines = [];
  for (const number of [1, 2]) {
    const name = "robot" + number;
    const location = current?.[name + "_pose"]?.pose?.position;
    const health = frame.health[name];
    const line = document.createElement("p");
    const coordinates = location ? location.x.toFixed(2) + ", " + location.y.toFixed(2) + " m" : "위치 수신 대기";
    line.textContent = [name, roles[current?.[name + "_role"]] || "역할 수신 대기", coordinates, severityLabels[health?.severity] || "상태 수신 대기", health?.error_code].filter(Boolean).join(" · ");
    lines.push(line);
    if (location && map) positions.push(marker(location, "R" + number, number === 2 ? "r2" : ""));
  }
  element("robots").replaceChildren(...positions);
  element("robot-list").replaceChildren(...lines);
  const system = frame.health.system;
  element("health").textContent = system ? "시스템 · " + (severityLabels[system.severity] || "상태 수신 대기") + (system.error_code ? " · " + system.error_code : "") : "시스템 상태 수신 대기";
  element("health").dataset.error = system?.severity === 1 || system?.severity === 2;
  refreshButtons();
}

// 재연결 직후 Gateway가 최신 스냅샷을 보낸다.
function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  socket = new WebSocket(protocol + "//" + location.host + "/ws/status");
  socket.onopen = () => {
    connected = true;
    if (token) socket.send(token);
    element("connection").textContent = "실시간 연결";
    element("connection").dataset.open = true;
    refreshButtons();
  };
  socket.onmessage = (event) => {
    const frame = JSON.parse(event.data);
    if (frame.type === "status") render(frame);
    else location.reload();
  };
  socket.onclose = () => {
    connected = false;
    current = null;
    element("connection").textContent = "재연결 중";
    element("connection").dataset.open = false;
    refreshButtons();
    setTimeout(connect, 1200);
  };
}

// 직원 화면에서 DB에 저장된 신고를 다시 조회한다.
async function showReports() {
  const reports = await api("/api/reports", undefined, staffToken);
  element("reports").replaceChildren(...reports.map((report) => {
    const line = document.createElement("li");
    line.textContent = [report.query_text, report.lost_place, report.receipt_no, report.mission_id || "미션 미연결"].join(" · ");
    return line;
  }));
}

function setView(staff) {
  element("user").hidden = staff;
  element("staff").hidden = !staff;
  element("show-user").setAttribute("aria-pressed", !staff);
  element("show-staff").setAttribute("aria-pressed", staff);
  if (staff) showReports().catch((error) => reply(error.message, true));
}

form.addEventListener("submit", (event) => {
  event.preventDefault();
  const fields = new FormData(form);
  send("/api/missions", {
    item_type: fields.get("item_type"), color: fields.get("color"), features: fields.get("features"),
    selected_zones: fields.getAll("zones"), selected_points: points,
    user_wait_zone_id: fields.get("user_wait_zone_id"),
  });
});
for (const id of ["accept", "reject"]) element(id).onclick = () => {
  const candidate = current?.pending_candidate;
  if (candidate) send("/api/candidates/" + encodeURIComponent(candidate.candidate_id) + "/decision", {
    mission_id: current.mission_id, accept: id === "accept",
  });
};
element("depart").onclick = () => {
  if (current?.waiting_departure_confirm) send("/api/missions/" + encodeURIComponent(current.mission_id) + "/departure", {confirmed: true});
};
element("controls").onclick = (event) => {
  const command = event.target.dataset.command;
  if (command && current?.mission_id) send("/api/missions/" + encodeURIComponent(current.mission_id) + "/control", {command, reason: element("reason").value});
};
element("show-user").onclick = () => setView(false);
// 직원 기능은 이 화면에서도 로그인해야 쓸 수 있다.
element("show-staff").onclick = async () => {
  if (!token) {
    // 이 검증 화면은 직원과 관리자 기능을 한곳에 모아 두어 두 번 로그인한다.
    const {login} = await import("/static/api/login.js");
    staffToken = await login("staff");
    token = await login("admin");
    if (connected) socket.send(token);
  }
  setView(true);
};
element("clear-path").onclick = () => { points.length = 0; refreshPath(); };
element("map-image").onclick = (event) => {
  if (!map || element("user").hidden || points.length >= 100) return;
  const bounds = event.currentTarget.getBoundingClientRect();
  points.push(pixelToWorld((event.clientX - bounds.left) * map.width / bounds.width,
                           (event.clientY - bounds.top) * map.height / bounds.height));
  refreshPath();
};

// 구역과 지도는 Gateway가 제공하는 설정으로 초기화한다.
async function init() {
  const [zones, metadata] = await Promise.all([api("/api/zones"), api("/api/map")]);
  map = metadata;
  element("map-image").parentElement.style.setProperty("--map-aspect", map.width / map.height);
  element("map-image").src = map.image_url;
  for (const zone of zones.zones) {
    const label = document.createElement("label");
    const checkbox = document.createElement("input");
    checkbox.type = "checkbox";
    checkbox.name = "zones";
    checkbox.value = zone.zone_id;
    label.append(checkbox, zone.name);
    element("zones").append(label);
  }
  for (const wait of zones.user_wait_zones) element("wait").add(new Option(wait.name, wait.zone_id));
  connect();
}

init().catch((error) => reply(error.message, true));
