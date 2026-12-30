// 이용객·직원 화면이 함께 쓰는 Gateway 통신과 지도 표시.

export const byId = (id) => document.getElementById(id);
// 번호의 뜻은 MissionUiState.msg의 ROLE_*, SystemHealth.msg의 SEVERITY_*와 같다.
export const ROLES = ["대기", "순찰", "탐색", "현장 관찰", "안내"];
export const SEVERITIES = ["정상", "경고", "중대 장애", "상태 미수신"];

// REST 요청을 보내고 실패하면 화면에 보여 줄 문장으로 오류를 던진다.
export async function api(path, body) {
  const options = body === undefined ? {} : {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body),
  };
  let response;
  try {
    response = await fetch(path, options);
  } catch {
    throw new Error("서버에 연결할 수 없습니다. 잠시 후 다시 시도해 주세요.");
  }
  const data = await response.json().catch(() => ({}));
  if (!response.ok) {
    // 입력 형식 오류는 배열로 오므로 공통 안내로 바꾼다.
    const detail = typeof data.detail === "string" ? data.detail : "입력한 내용을 확인해 주세요.";
    throw new Error(data.receipt_no ? `${detail} 신고는 저장됐습니다. (${data.receipt_no})` : detail);
  }
  return data;
}

// 상태 WebSocket을 연결하고 끊기면 다시 연결한다. 서버는 연결 직후 최신 상태를 보낸다.
export function connectStatus(onFrame, onConnection) {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const socket = new WebSocket(`${protocol}//${location.host}/ws/status`);
  socket.onopen = () => onConnection(true);
  socket.onmessage = (event) => onFrame(JSON.parse(event.data));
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

// 지도 이미지와 표시를 그린다. 원점·해상도·회전은 서버가 준 map.yaml 값을 쓴다.
export function createMap(container, info, zones, onPick) {
  const [originX, originY, yaw] = info.origin;
  const image = make("img");
  image.src = info.image_url;
  image.alt = "탐색 지도";
  container.style.setProperty("--ratio", info.width / info.height);
  container.append(image);

  // map 좌표(m)를 이미지 비율(%)로 바꾼다. 이미지의 y축은 아래로 증가한다.
  function place(node, position) {
    const dx = position.x - originX;
    const dy = position.y - originY;
    const column = (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / info.resolution;
    const row = info.height - (Math.cos(yaw) * dy - Math.sin(yaw) * dx) / info.resolution;
    node.style.left = `${100 * column / info.width}%`;
    node.style.top = `${100 * row / info.height}%`;
  }

  // 구역 이름은 첫 번째와 마지막 웨이포인트의 가운데에 둔다.
  for (const zone of zones) {
    const [first, last] = [zone.search_waypoints[0], zone.search_waypoints.at(-1)];
    const label = make("span", zone.name.replace("탐색 구역 ", ""), "zone-name");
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
  return function setMarkers(kind, markers) {
    container.querySelectorAll(`.${kind}`).forEach((node) => node.remove());
    for (const marker of markers) {
      const node = make("span", marker.text, `marker ${kind} ${marker.style || ""}`);
      place(node, marker.position);
      container.append(node);
    }
  };
}

// 미션 상태에서 위치를 받은 로봇만 지도 표시로 바꾼다.
export function robotMarkers(mission) {
  return [1, 2].flatMap((number) => {
    const pose = mission?.[`robot${number}_pose`];
    // 아직 위치를 받지 못한 PoseStamped는 frame_id가 비어 있다.
    return pose?.header.frame_id ? [{position: pose.pose.position, text: `R${number}`, style: `r${number}`}] : [];
  });
}
