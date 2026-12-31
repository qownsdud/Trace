// 이용객·직원·관리자 화면이 함께 쓰는 Gateway 통신과 지도 표시.

export const byId = (id) => document.getElementById(id);
// 번호의 뜻은 MissionUiState.msg의 ROLE_*, SystemHealth.msg의 SEVERITY_*와 같다.
export const ROLES = ["대기", "순찰", "탐색", "현장 관찰", "안내"];
export const SEVERITIES = ["정상", "경고", "중대 장애", "상태 미수신"];

// 로그인한 직원이나 관리자의 임시 표. 이 변수에만 두므로 새로고침하면 사라진다.
let token = "";
export const setToken = (value) => { token = value; };
const headers = (extra) => token ? {...extra, Authorization: `Bearer ${token}`} : extra;

// 로그인 시간이 끝났거나 서버가 다시 켜졌으면 화면을 새로 열어 로그인부터 다시 한다.
function checkLogin(denied) {
  if (token && denied) location.reload();
}

// 로그인해야 볼 수 있는 사진을 받아 img에 넣을 주소로 바꾼다. 같은 사진은 한 번만 받는다.
const photos = new Map();
export function staffPhoto(uri) {
  if (!photos.has(uri)) photos.set(uri, fetch(uri, {headers: headers({})}).then(async (response) =>
    response.ok ? URL.createObjectURL(await response.blob()) : ""));
  return photos.get(uri);
}

// 로봇 카메라의 최근 화면을 받는다. 아직 화면이 없으면 blob이 null이다.
export async function cameraFrame(robot) {
  const response = await fetch(`/api/robots/${robot}/camera`, {headers: headers({})});
  checkLogin(response.status === 401);
  if (!response.ok) throw new Error("카메라 화면을 받지 못했습니다.");
  return {blob: response.status === 204 ? null : await response.blob(), topic: response.headers.get("X-Camera-Topic")};
}

// REST 요청을 보내고 실패하면 화면에 보여 줄 문장으로 오류를 던진다.
export async function api(path, body) {
  const options = body === undefined ? {headers: headers({})} : {
    method: "POST", headers: headers({"Content-Type": "application/json"}), body: JSON.stringify(body),
  };
  let response;
  try {
    response = await fetch(path, options);
  } catch {
    throw Object.assign(new Error("서버에 연결할 수 없습니다. 잠시 후 다시 시도해 주세요."), {status: 0});
  }
  const data = await response.json().catch(() => ({}));
  checkLogin(response.status === 401);
  if (!response.ok) {
    // 입력 형식 오류는 배열로 오므로 공통 안내로 바꾼다.
    const detail = typeof data.detail === "string" ? data.detail : "입력한 내용을 확인해 주세요.";
    // 이용객 화면이 고른 언어로 바꿔 말할 수 있게 응답 번호와 접수번호도 넘긴다.
    throw Object.assign(new Error(data.receipt_no ? `${detail} 신고는 저장됐습니다. (${data.receipt_no})` : detail),
      {status: response.status, receipt: data.receipt_no});
  }
  return data;
}

// 상태 WebSocket을 연결하고 끊기면 다시 연결한다. 서버는 연결 직후 최신 상태를 보낸다.
export function connectStatus(onFrame, onConnection) {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const socket = new WebSocket(`${protocol}//${location.host}/ws/status`);
  socket.onopen = () => {
    if (token) socket.send(token);
    onConnection(true);
  };
  let role = "";
  socket.onmessage = (event) => {
    const frame = JSON.parse(event.data);
    checkLogin(frame.type === "login_required" || (role && !frame.role));
    role = frame.role;
    // 직원·관리자 화면은 로그인이 확인된 상태만 표시한다.
    if (frame.type === "status" && (role || !token)) onFrame(frame);
  };
  socket.onclose = () => {
    onConnection(false);
    setTimeout(() => connectStatus(onFrame, onConnection), 1200);
  };
}

// 연결 표시를 두 화면에서 같은 문구로 보여 준다.
export function showConnection(open) {
  byId("connection").textContent = open ? "실시간 연결" : "다시 연결 중";
  byId("connection").dataset.open = open;
}

// 처리 결과를 알린다. error가 true이면 붉은색으로 표시한다.
export function reply(message, error = false) {
  byId("reply").textContent = message;
  byId("reply").dataset.error = error;
}

// 태그와 글자로 요소를 만든다. 서버 값이 HTML로 해석되지 않도록 textContent만 쓴다.
export function make(tag, text = "", className = "") {
  const node = document.createElement(tag);
  node.textContent = text;
  node.className = className;
  return node;
}

// 지도에서 로봇이 확인한 부분만 남긴 칸 범위를 찾는다. 회색(205)은 아직 모르는 곳이다.
export async function knownArea(info) {
  const image = make("img");
  image.src = info.image_url;
  await image.decode();
  const canvas = make("canvas");
  [canvas.width, canvas.height] = [info.width, info.height];
  const context = canvas.getContext("2d");
  context.drawImage(image, 0, 0);
  const cells = context.getImageData(0, 0, info.width, info.height).data;
  let [left, top, right, bottom] = [info.width, info.height, 0, 0];
  for (let y = 0; y < info.height; y++) for (let x = 0; x < info.width; x++) {
    if (Math.abs(cells[4 * (y * info.width + x)] - 205) <= 1) continue;
    [left, top, right, bottom] = [Math.min(left, x), Math.min(top, y), Math.max(right, x + 1), Math.max(bottom, y + 1)];
  }
  if (right <= left) return {x: 0, y: 0, width: info.width, height: info.height};
  // 벽이 테두리에 붙지 않게 사방 2칸을 남긴다.
  [left, top, right, bottom] = [Math.max(left - 2, 0), Math.max(top - 2, 0), Math.min(right + 2, info.width), Math.min(bottom + 2, info.height)];
  return {x: left, y: top, width: right - left, height: bottom - top};
}

// 지도 이미지와 표시를 그린다. 원점·해상도·회전은 서버가 준 map.yaml 값을 쓴다.
// view를 주면 그 칸 범위만 왼쪽으로 90도 돌려 가로로 넓게 보여 준다. 가로 지도에서는 위치를 고르지 않는다.
export function createMap(container, info, zones, onPick, view) {
  const [originX, originY, yaw] = info.origin;
  const image = make("img");
  image.src = info.image_url;
  image.alt = "탐색 지도";
  container.style.setProperty("--ratio", view ? view.height / view.width : info.width / info.height);
  container.append(image);
  if (view) {
    container.classList.add("turned");
    image.style.width = `${100 * info.width / view.height}%`;
    image.style.left = `${-100 * view.y / view.height}%`;
    image.style.top = `${100 * (view.x + view.width) / view.width}%`;
  }

  // map 좌표(m)를 이미지의 칸 위치로 바꾼다. 이미지의 y축은 아래로 증가한다.
  function pixel(position) {
    const dx = position.x - originX;
    const dy = position.y - originY;
    const column = (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / info.resolution;
    const row = info.height - (Math.cos(yaw) * dy - Math.sin(yaw) * dx) / info.resolution;
    return view ? [row - view.y, view.x + view.width - column] : [column, row];
  }

  const [wide, high] = view ? [view.height, view.width] : [info.width, info.height];
  function place(node, position) {
    const [column, row] = pixel(position);
    node.style.left = `${100 * column / wide}%`;
    node.style.top = `${100 * row / high}%`;
  }

  // 구역 범위와 경로 선은 지도와 같은 칸 단위의 SVG에 그린다.
  const svg = (name) => document.createElementNS("http://www.w3.org/2000/svg", name);
  const drawing = svg("svg");
  drawing.setAttribute("viewBox", `0 0 ${wide} ${high}`);
  container.append(drawing);
  function draw(shape, positions, style) {
    const node = svg(shape);
    node.setAttribute("points", positions.map((position) => pixel(position).join(",")).join(" "));
    node.setAttribute("class", style);
    drawing.append(node);
  }
  zones.forEach((zone, index) => zone.area.forEach(([left, bottom, right, top]) => draw("polygon",
    [{x: left, y: bottom}, {x: right, y: bottom}, {x: right, y: top}, {x: left, y: top}], `area area${index % 4}`)));

  // 구역 이름은 첫 번째와 마지막 웨이포인트의 가운데에 둔다.
  for (const zone of zones) {
    const [first, last] = [zone.search_waypoints[0], zone.search_waypoints.at(-1)];
    const label = make("span", shortName(zone.name), "zone-name");
    place(label, {x: (first.x + last.x) / 2, y: (first.y + last.y) / 2});
    container.append(label);
  }

  // 누른 위치를 map 좌표로 되돌려 전달한다.
  if (onPick) {
    container.classList.add("pickable");
    image.onclick = (event) => {
      const box = image.getBoundingClientRect();
      const mx = (event.clientX - box.left) / box.width * info.width * info.resolution;
      const my = (1 - (event.clientY - box.top) / box.height) * info.height * info.resolution;
      onPick({x: originX + Math.cos(yaw) * mx - Math.sin(yaw) * my,
              y: originY + Math.sin(yaw) * mx + Math.cos(yaw) * my, z: 0});
    };
  }

  // 같은 종류의 표시를 새 목록으로 바꾼다. 목록의 값은 {position, text}이다.
  function setMarkers(kind, markers) {
    container.querySelectorAll(`.${kind}`).forEach((node) => node.remove());
    for (const marker of markers) {
      const node = make("span", marker.text, `marker ${kind} ${marker.style || ""}`);
      place(node, marker.position);
      // 방향을 아는 로봇은 보는 쪽에 화살표를 붙인다. 화면의 각도는 시계 방향이라 부호를 바꾼다.
      if (marker.yaw !== undefined) {
        node.classList.add("heading");
        node.style.setProperty("--turn", `${yaw - marker.yaw - (view ? Math.PI / 2 : 0)}rad`);
      }
      container.append(node);
    }
  }

  // 로봇별 Nav2 경로와 목적지를 바꾼다. 목록의 값은 {points, style}이다.
  function setPlans(plans) {
    drawing.querySelectorAll(".plan").forEach((node) => node.remove());
    for (const plan of plans) draw("polyline", plan.points, `plan ${plan.style}`);
    setMarkers("goal", plans.map((plan) => ({position: plan.points.at(-1), text: "", style: plan.style})));
  }

  // 탐색 순서의 선과 번호를 바꾼다. route가 없으면 지운다.
  function setRoute(route) {
    drawing.querySelectorAll(".route").forEach((node) => node.remove());
    if (route) draw("polyline", route.path, "route");
    setMarkers("stop", (route?.sequence || []).map((id, index) => ({
      position: zones.find((zone) => zone.zone_id === id).search_waypoints[0], text: index + 1,
      style: route.visited.includes(id) ? "" : "added"})));
  }
  return {setMarkers, setRoute, setPlans};
}

// 구역 이름에서 A, B처럼 짧은 이름만 남긴다.
export const shortName = (name) => name.replace("탐색 구역 ", "");

// 로봇이 직접 보낸 위치를 먼저 쓰고, 없으면 관제가 보낸 위치를 지도 표시로 바꾼다.
export function robotMarkers(mission, robots) {
  return [1, 2].flatMap((number) => {
    const live = robots[`robot${number}`]?.pose;
    if (live) return [{position: live, yaw: live.yaw, text: `R${number}`, style: `r${number}`}];
    const pose = mission?.[`robot${number}_pose`];
    // 아직 위치를 받지 못한 PoseStamped는 frame_id가 비어 있다.
    return pose?.header.frame_id ? [{position: pose.pose.position, text: `R${number}`, style: `r${number}`}] : [];
  });
}

export const shortTime = (value) => new Date(value).toLocaleString("ko-KR",
  {month: "numeric", day: "numeric", hour: "2-digit", minute: "2-digit"});

// 목록에 넣을 작은 사진을 만든다. 사진이 없으면 글자를 돌려준다.
export function thumbnail(uri, name) {
  if (!uri) return "없음";
  const image = make("img");
  image.alt = name;
  staffPhoto(uri).then((url) => { image.src = url; }).catch(() => {});
  return image;
}

// 한 표의 내용을 바꾼다. 값은 글자 또는 만들어 둔 요소이고, wide는 줄을 바꿔 넓게 쓸 칸의 순서이다.
export function fill(id, rows, empty, wide = 0) {
  const body = byId(id);
  body.replaceChildren();
  for (const values of rows) {
    const row = body.insertRow();
    for (const value of values) row.insertCell().append(value);
    row.cells[wide].className = "long";
  }
  if (!rows.length) {
    const cell = body.insertRow().insertCell();
    cell.colSpan = 10;
    cell.textContent = empty;
  }
}
