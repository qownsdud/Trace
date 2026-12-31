"""팀 Coordinator를 기다리는 동안 사용할 독립 검증용 가상 시나리오."""

import asyncio
import io
from math import atan2, hypot
import os
from time import monotonic, strftime
from uuid import uuid4

from PIL import Image, ImageDraw

from .contract import (ABORTED, COMMANDS, COMPLETED, MAX_BLOCKED_RETRIES, NOT_FOUND, PHOTO, header, load_zones,
                       pose_stamped)
from .robots import ROBOTS, shorten
from .route import zone_at


# 검증 중의 짧은 대기 시간과 위치는 모두 합성값이다.
INTERVAL = 0.25
# 단계 사이의 대기 시간(초). 눈으로 볼 때는 TRACE_FAKE_STEP으로 늘린다.
STEP_DELAY = float(os.environ.get("TRACE_FAKE_STEP", "1.0"))
# 가상 후보를 모두 거절하면 미발견으로 끝낸다. 실제 종료 조건은 Coordinator가 정한다.
MAX_CANDIDATES = 2
# 가상 순찰에서 본 물품: 영문 이름, 구역 순서, 웨이포인트 순서, x 오차(m), 사진 폴더, 로봇.
# 마지막 줄은 첫 물품을 다른 로봇이 다시 본 경우라서 새로 등록되지 않고 갱신된다.
# 신고한 물건 이름에 들어 있으면 같은 종류로 본다: 단어 목록, 영문 물품명, 사진 폴더.
# 여기에 없는 물건은 가상으로 발견할 수 없어 미발견으로 끝난다.
KINDS = [
    (("가방", "백팩", "배낭", "bag"), "black bag", "black_bag"),
    (("지갑", "wallet"), "brown wallet", "wallet"),
    (("노트북", "laptop"), "laptop", "laptop"),
    (("텀블러", "tumbler"), "tumbler", "tumbler"),
]
PATROL = [
    ("black bag", 0, 1, 0.0, "black_bag", "robot1"),
    ("brown wallet", 1, 1, 0.0, "wallet", "robot2"),
    ("laptop", 2, 1, 0.0, "laptop", "robot1"),
    ("black bag", 0, 1, 0.1, "black_bag", "robot2"),
]


# 사진 폴더에서 대표 사진 한 장을 고른다.
def photo_file(photo):
    return sorted((PHOTO.parents[2] / photo / "1m").glob("*.jpg"))[0]


# 화면이 바뀌는지 볼 수 있게 현재 시각을 적은 가상 카메라 화면을 만든다.
def fake_camera(robot):
    with Image.open(photo_file("black_bag" if robot == "robot1" else "laptop")) as image:
        frame = image.convert("RGB")
    frame.thumbnail((640, 480))
    draw = ImageDraw.Draw(frame)
    draw.rectangle((0, 0, 250, 26), fill="black")
    draw.text((8, 4), f"MOCK {robot} {strftime('%H:%M:%S')}", fill="white", font_size=16)
    output = io.BytesIO()
    frame.save(output, "JPEG", quality=70)
    return output.getvalue()


# 순찰 결과를 관측 DB에 남긴다. 좌표는 zones.yaml 위치를 빌린 합성값이다.
# store가 None이면 화면에 쓸 사진만 준비한다.
def record_patrol(store, snapshots):
    zones = load_zones()["zones"]
    folder = snapshots / "patrol"
    folder.mkdir(parents=True, exist_ok=True)
    # 사진 파일 이름을 물품마다 고정해 서버를 다시 켜도 사진이 쌓이지 않게 한다.
    for _, _, photo in KINDS:
        (folder / f"{photo}.jpg").write_bytes(photo_file(photo).read_bytes())
    for label, zone, point, offset, photo, robot in PATROL if store else []:
        event_id = uuid4().hex
        position = zones[zone]["search_waypoints"][point]
        store.record_observation(event_id, label, zones[zone]["zone_id"], position["x"] + offset,
                                 position["y"], 0.8, robot, image_uri=f"/snapshots/patrol/{photo}.jpg")


# 두 로봇, 두 번째 후보, 출발 확인, 장애 복구, 길 막힘, 현장 물품 미확인을 재현한다.
class CoordinatorFixture:
    # store를 주면 Coordinator 대신 관측 물품과 미해결 요청을 기록한다.
    # simulate_blocked는 길 막힘을 재현할 미션 수다.
    def __init__(self, simulate_fault=False, store=None, simulate_blocked=0, simulate_guard=False,
                 planner=None):
        self.simulate_fault = simulate_fault
        self.simulate_blocked = simulate_blocked
        self.simulate_guard = simulate_guard
        self.block_phase = "search"  # 길이 막히는 단계. "escort"로 바꾸면 안내 중에 막힌다.
        # 길 막힘으로 끝난 직전 미션과 [다시 찾기] 횟수다. 미션이 끝나도 남긴다.
        self.blocked_mission = None
        self.retries = 0
        self.store = store
        settings = load_zones()
        self.zones = settings["zones"]
        self.docks = [dock["pose"] for dock in settings["dock_approach_poses"]]
        self.wait_pose = settings["user_wait_zones"][0]["pose"]
        # 로봇은 도킹 전 위치에서 시작한다. 미션이 끝나도 되돌리지 않으므로 reset()에 넣지 않는다.
        self.places = [{"x": dock["x"], "y": dock["y"]} for dock in self.docks]
        self.moved_at = monotonic()
        # planner가 있으면 벽을 피한 길로, 없으면 직선으로 움직인다.
        self.planner = planner
        self.headings = [dock["yaw"] for dock in self.docks]
        self.tracks = [None, None]  # 로봇별 (목적지, 남은 경로)
        self.reset()

    # 활성 미션을 비우고 준비 상태를 발행한다.
    def reset(self):
        self.mission_id = ""
        self.phase = "ready"
        self.due = 0.0
        self.attempt = 0
        self.candidate = None
        self.kind = None
        self.plan = None
        self.offered = []
        self.observation_id = None
        self.request = None
        self.finder = 0
        self.had_fault = False
        self.fault_recovered = False

    # 시뮬레이션 시간을 한 단계 진행한다.
    def advance(self):
        if self.due == 0 or monotonic() < self.due:
            return
        # 단계를 바꾸기 전에 목적지 도착을 먼저 반영한다.
        self.positions()
        self.due = 0.0
        if self.phase == "search":
            if self.simulate_fault and not self.had_fault:
                self.phase = "fault"
                self.had_fault = True
                self.due = monotonic() + 2 * STEP_DELAY
                return
            if self.block():
                return
            if self.plan is None:
                self.give_up()
                return
            plan = self.plan
            self.attempt += 1
            self.finder = plan["finder"]
            self.offered.append(plan["zone_id"])
            candidate_id = uuid4().hex
            # 탐색에서 본 물품도 관측 DB에 등록하거나 갱신한다. 찾아가면 이 기록을 지운다.
            if self.store:
                self.observation_id, _ = self.store.record_observation(
                    candidate_id, plan["label"], plan["zone_id"], plan["x"], plan["y"], 0.82,
                    f"robot{self.finder}", image_uri=f"/snapshots/patrol/{plan['photo']}.jpg")
            self.candidate = {
                "header": header("map"),
                "robot_id": f"robot{self.finder}",
                "mission_id": self.mission_id,
                "candidate_id": candidate_id,
                "mode": 3,
                "label": plan["label"],
                "confidence": 0.82,
                "object_pose": {"x": plan["x"], "y": plan["y"], "z": 0.0},
                "zone_id": plan["zone_id"],
                "snapshot_jpeg": {"header": header(), "format": "jpeg", "data": list(photo_file(plan["photo"]).read_bytes())},
            }
            self.phase = "candidate"
        elif self.phase == "pickup":
            self.phase = "departure"
        elif self.phase == "fault":
            self.fault_recovered = True
        elif self.phase == "returning":
            # 도킹 전 위치에 돌아오면 실패로 기록하고, 잠시 뒤 직원 조작 없이 대기로 돌아간다.
            self.phase = "blocked"
            self.keep_unresolved("ABORTED")
            self.blocked_mission = (self.mission_id, self.request_key(self.request))
            self.due = monotonic() + STEP_DELAY
        elif self.phase == "blocked":
            self.reset()
        elif self.phase == "escort" and not self.block():
            self.phase = "arrived"

    # 정한 미션 수만큼 길 막힘을 재현한다. 막혔으면 True를 돌려준다.
    def block(self):
        if not self.simulate_blocked or self.phase != self.block_phase:
            return False
        self.simulate_blocked -= 1
        self.phase = "returning"
        self.due = monotonic() + STEP_DELAY
        return True

    # 요청에 담긴 순서대로 구역을 돌려준다. 요청에 없는 구역은 뒤에 둔다.
    def ordered_zones(self):
        order = list(self.request["selected_zones"])
        return sorted(self.zones, key=lambda zone: order.index(zone["zone_id"])
                      if zone["zone_id"] in order else len(order))

    # 다음에 보여 줄 물품을 정한다. DB에 있는 물품을 먼저, 없으면 아직 안 본 구역에서 새로 발견한다.
    # 둘 다 Gateway가 보낸 구역 순서를 따른다. 색상 비교는 재현하지 않는다.
    def plan_next(self):
        self.plan = None
        if self.kind is None or self.attempt >= MAX_CANDIDATES:
            return
        _, label, photo = self.kind
        order = [zone["zone_id"] for zone in self.ordered_zones()]
        rows = self.store.find_observations(label) if self.store else []
        rows.sort(key=lambda row: order.index(row["zone_id"]) if row["zone_id"] in order else len(order))
        for row in rows:
            if row["zone_id"] not in self.offered:
                self.plan = {"label": label, "photo": photo, "zone_id": row["zone_id"], "x": row["x"], "y": row["y"]}
                break
        else:
            zone = next(zone for zone in self.ordered_zones() if zone["zone_id"] not in self.offered)
            place = zone["search_waypoints"][1]
            self.plan = {"label": label, "photo": photo, "zone_id": zone["zone_id"], "x": place["x"], "y": place["y"]}
        # 구역 B는 로봇 2, 나머지는 로봇 1이 맡는다.
        self.plan["finder"] = 2 if self.plan["zone_id"] == self.zones[1]["zone_id"] else 1

    # 보여 줄 후보가 없으면 미해결로 남기고 종료 확인을 기다린다.
    def give_up(self):
        self.phase = "not_found"
        self.keep_unresolved("NOT_FOUND")

    # 찾지 못한 요청은 미션이 끝난 뒤에도 남긴다.
    def keep_unresolved(self, reason):
        if self.store and self.request:
            self.store.add_unresolved(self.mission_id, self.request["item_type"], reason,
                                      self.request["color"], self.request["features"],
                                      self.request["selected_zones"])

    # [임시] 가상 관제에서만 쓴다. 같은 이용객인지 구분하는 방법은 관제와 정해야 하므로 같은 물건 설명으로 대신한다.
    @staticmethod
    def request_key(request):
        return tuple(request[name] for name in ("item_type", "color", "features"))

    # 실제 ROS 서비스와 동일한 요청·응답 모양을 사용하는 검증용 처리다.
    def submit(self, request):
        if self.mission_id and self.phase != "blocked":
            return {"accepted": False, "mission_id": "", "message": "이미 진행 중인 미션이 있습니다."}
        self.reset()
        if not request["report_id"]:
            return {"accepted": False, "mission_id": "", "message": "신고 ID가 없습니다."}
        again = self.blocked_mission is not None and self.blocked_mission[1] == self.request_key(request)
        self.retries = self.retries + 1 if again else 0
        if again and self.store:
            # 새 미션이 이어받으므로 이전 요청이 목록에 두 번 남지 않게 닫는다.
            self.store.resolve(self.blocked_mission[0])
        self.blocked_mission = None
        self.mission_id = uuid4().hex
        self.request = request
        name = request["item_type"].lower()
        self.kind = next((kind for kind in KINDS if any(word in name for word in kind[0])), None)
        self.plan_next()
        self.phase = "search"
        self.due = monotonic() + STEP_DELAY
        return {"accepted": True, "mission_id": self.mission_id, "message": "검증 미션을 접수했습니다."}

    # 같은 미션의 현재 후보만 처리한다.
    def decision(self, request):
        if (self.phase != "candidate" or request["mission_id"] != self.mission_id
                or request["candidate_id"] != self.candidate["candidate_id"]):
            return {"processed": False, "message": "처리됐거나 만료된 후보입니다."}
        self.candidate = None
        if not request["accept"] and self.attempt >= MAX_CANDIDATES:
            self.give_up()
        else:
            self.phase = "pickup" if request["accept"] else "search"
            if not request["accept"]:
                # 거절한 물품은 다른 사람의 것일 수 있으므로 DB에 남긴다.
                self.observation_id = None
                self.plan_next()
            self.due = monotonic() + STEP_DELAY
        return {"processed": True, "message": "후보 확인을 반영했습니다."}

    # GUIDE 대기 상태에서 올바른 미션의 출발 확인을 받는다.
    def departure(self, request):
        if (self.phase != "departure" or request["mission_id"] != self.mission_id
                or not request["confirmed"]):
            return {"started": False, "message": "출발 확인을 기다리는 미션을 확인해 주세요."}
        self.phase = "escort"
        self.due = monotonic() + STEP_DELAY
        return {"started": True, "message": "안내를 시작합니다."}

    # 직원 명령의 상태 변경은 이 가상 Coordinator 안에서 수행한다.
    def control(self, request):
        if not self.mission_id or request["mission_id"] != self.mission_id:
            return {"success": False, "message": "활성 미션이 다릅니다."}
        command = request["command"]
        if command == COMMANDS["RESUME"] and self.phase == "fault" and self.fault_recovered:
            self.phase = "search"
            self.due = monotonic() + STEP_DELAY
        elif command == COMMANDS["ABORT"] and self.phase not in {"blocked", "aborted"}:
            # 도착했는데 물건이 없었던 경우도 여기로 온다. 물품 기록은 남기고 종료 명령을 기다린다.
            self.keep_unresolved("ABORTED")
            self.phase = "aborted"
            self.due = 0.0
            self.candidate = None
        elif command == COMMANDS["FINISH"] and self.phase in {"arrived", "not_found", "aborted", "fault"}:
            if self.phase == "fault":
                self.keep_unresolved("ABORTED")
            # 안내를 마친 뒤의 정상 종료는 주인이 찾아간 것으로 보고 기록을 지운다.
            if self.phase == "arrived" and self.store and self.observation_id:
                self.store.remove_observation(self.observation_id)
            self.reset()
        else:
            return {"success": False, "message": "현재 상태에서 사용할 수 없는 명령입니다."}
        return {"success": True, "message": "제어 명령을 처리했습니다."}

    # 이번 단계에서 두 로봇이 향할 곳을 정한다. None이면 지금 자리에 머문다.
    def targets(self):
        if self.phase == "search":
            # 다음에 발견할 로봇은 물품 앞으로, 다른 로봇은 순서상 다음 구역의 입구로 간다.
            skip = [*self.offered, self.plan["zone_id"]] if self.plan else self.offered
            entrances = [zone["search_waypoints"][0] for zone in self.ordered_zones() if zone["zone_id"] not in skip]
            if self.plan:
                entrances.insert(self.plan["finder"] - 1, self.plan)
            return (entrances + [None, None])[:2]
        if self.phase == "returning":
            return self.docks
        result = [None, None]
        if self.phase in {"pickup", "escort"}:
            # 발견한 로봇은 현장에 남고 다른 로봇만 대기 지점과 도착 지점으로 간다.
            result[2 - self.finder] = (self.wait_pose if self.phase == "pickup"
                                       else next(zone["safe_arrival_pose"] for zone in self.zones
                                                 if zone["zone_id"] == self.plan["zone_id"]))
        return result

    # 목적지가 바뀌면 지금 위치에서 새 경로를 만든다. 돌려주는 목록은 앞으로 지날 점이다.
    def track(self, index, target):
        key = (target["x"], target["y"])
        if self.tracks[index] is None or self.tracks[index][0] != key:
            path = [key]
            if self.planner:
                try:
                    start = self.planner.cell(self.places[index])
                    cells = self.planner.search(start, {"goal": self.planner.cell(target)})["goal"][1]
                    path = [(point["x"], point["y"]) for point in map(self.planner.point, cells[1:-1])] + [key]
                except ValueError:
                    pass  # 벽에 너무 가까운 지점이면 직선으로 간다.
            self.tracks[index] = (key, path)
        return self.tracks[index][1]

    # 직전 위치에서 목적지까지 단계가 끝나는 시각에 맞춰 옮긴다. 실제 주행 경로가 아니다.
    def positions(self):
        now = monotonic()
        elapsed, self.moved_at = now - self.moved_at, now
        remaining = max(self.due - now, 0.0)
        ratio = elapsed / (elapsed + remaining) if elapsed > 0 else 0.0
        for index, (position, target) in enumerate(zip(self.places, self.targets())):
            if target is None:
                self.tracks[index] = None
                continue
            path = self.track(index, target)
            lengths = [hypot(b[0] - a[0], b[1] - a[1])
                       for a, b in zip([(position["x"], position["y"]), *path], path)]
            left = sum(lengths) * ratio
            # 지난 점은 지우고, 마지막 토막에서는 남은 만큼만 간다.
            while path and left > 0:
                length = lengths.pop(0)
                dx, dy = path[0][0] - position["x"], path[0][1] - position["y"]
                part = min(left / length, 1.0) if length else 1.0
                if length:
                    self.headings[index] = atan2(dy, dx)
                position["x"] += dx * part
                position["y"] += dy * part
                left -= length
                if part < 1.0 or len(path) == 1:
                    break
                path.pop(0)
            if ratio == 1.0:
                position["x"], position["y"] = target["x"], target["y"]
        return [dict(position) for position in self.places]

    # MissionUiState.msg의 필드만 사용해 현재 화면 상태를 만든다.
    def mission(self):
        stage, message = {
            "ready": ("FC-01", "탐색 요청을 기다립니다."),
            "search": ("FC-04", "두 로봇이 구역을 나누어 탐색 중입니다."),
            "candidate": ("FC-06", "후보 사진을 확인해 주세요."),
            "pickup": ("FC-07", "안내 로봇이 대기 지점으로 이동 중입니다."),
            "departure": ("FC-07", "안내 로봇이 도착했습니다. 출발을 확인해 주세요."),
            "escort": ("FC-07", "안내 중입니다."),
            "arrived": ("FC-07", "안내를 완료했습니다."),
            "not_found": ("FC-08", "물품을 찾지 못했습니다. 요청을 남겨 두고 다음 순찰에서 다시 찾겠습니다."),
            "returning": ("FC-09", "경로가 막혀 로봇이 대기 위치로 돌아가고 있습니다."),
            "blocked": ("FC-09", "경로가 막혀 대기 위치로 복귀했습니다. 다시 찾아보시겠습니까?"
                        if self.retries < MAX_BLOCKED_RETRIES else
                        "경로 차단이 반복되어 탐색을 중단합니다. 전화번호를 남기거나 직원에게 문의해 주세요."),
            "aborted": ("FC-09", "미션을 중단했습니다. 직원의 종료 확인을 기다립니다."),
            "fault": ("FC-09", "가상 통신 장애로 정지했습니다. 담당자 확인을 기다립니다."),
        }[self.phase]
        if self.phase == "fault" and self.fault_recovered:
            message = "가상 통신이 회복됐습니다. 관리자 화면에서 재개할 수 있습니다."
        roles = self.roles()
        # 검증용 표시 위치이며 실제 주행 목표로 사용되지 않는다.
        first, second = self.positions()
        return {
            "header": header(),
            "mission_id": self.mission_id,
            "fc_stage": stage,
            "robot1_role": roles[0],
            "robot2_role": roles[1],
            "robot1_pose": pose_stamped(first),
            "robot2_pose": pose_stamped(second),
            "has_pending_candidate": self.phase == "candidate",
            "pending_candidate": self.candidate or {},
            "waiting_departure_confirm": self.phase == "departure",
            # 안내 로봇이 이용객에게 가는 동안 현장 로봇이 물건을 놓쳤다가, 도착할 때 다시 확인한다.
            "guard_missing": self.simulate_guard and self.phase == "pickup",
            "mission_result": {"arrived": COMPLETED, "not_found": NOT_FOUND, "blocked": ABORTED,
                               "aborted": ABORTED}.get(self.phase, 0),
            "blocked_retry_count": self.retries,
            "status_message": message,
        }

    # 로봇별 위치, 주행 진행, 경로, 비전 상태를 (로봇, 종류, 값)으로 돌려준다.
    # 가상 통신 장애가 난 로봇 1은 아무것도 보내지 않아 화면에서 끊김을 확인할 수 있다.
    def telemetry(self):
        places, targets = self.positions(), self.targets()
        roles = self.roles()
        for index, robot in enumerate(ROBOTS):
            if index == 0 and self.phase == "fault" and not self.fault_recovered:
                continue
            place, target = places[index], targets[index]
            yield robot, "pose", {**place, "yaw": self.headings[index], "zone_id": zone_at(self.zones, **place) or "",
                                  "is_localized": True, "covariance": 0.02}
            moving = target is not None and self.due > 0
            # 도크 앞 대기 위치에 서 있으면 도킹한 것으로 본다. 실제 로봇은 본체의 접점으로 안다.
            dock = self.docks[index]
            yield robot, "dock", not moving and hypot(place["x"] - dock["x"], place["y"] - dock["y"]) < 0.05
            goal = moving and zone_at(self.zones, target["x"], target["y"]) or ""
            yield robot, "nav", ({"active": True, "index": 0, "total": 1, "zone_id": goal, "progress": 0.0}
                                 if moving else {"active": False})
            plan = shorten([(place["x"], place["y"]), *self.track(index, target)]) if moving else None
            if plan:
                yield robot, "plan", plan
            # 비전 모드 번호는 SetPerceptionMode.srv와 같다: 0 쉬기, 3 탐색, 5 지키기.
            yield robot, "vision", {"mode": {2: 3, 3: 5}.get(roles[index], 0), "error_code": "", "frame_age_sec": 0.1}

    # 단계에 맞는 두 로봇의 역할 번호(MissionUiState.msg의 ROLE_*)다.
    def roles(self):
        if self.phase in {"search", "candidate"}:
            return [2, 2]
        if self.phase in {"pickup", "departure", "escort"}:
            return [3, 4] if self.finder == 1 else [4, 3]
        return [0, 0]

    # 시스템 합산 건강과 로봇별 건강을 별도 메시지로 반환한다.
    def health(self):
        for robot_id in ("", "robot1", "robot2"):
            fault = self.phase == "fault" and not self.fault_recovered and robot_id in ("", "robot1")
            yield {
                "header": header(),
                "robot_id": robot_id,
                "is_ready": not fault,
                "severity": 2 if fault else 0,
                "fault_module": "comm" if fault else "",
                "error_code": "ERR_COMM_LOST" if fault else "",
                "fault_since": {"sec": 0, "nanosec": 0},
                "last_seen_sec": 0.0 if robot_id else -1.0,
                "recoverable": fault,
                "message": "가상 통신 장애" if fault else "정상",
            }


# ROS 미설치 환경에서 같은 계약을 앱 내부의 가상 관제로 연결한다.
class MockBridge:
    def __init__(self, mission_sink, health_sink, simulate_fault, store=None, simulate_blocked=0,
                 simulate_guard=False, robot_sink=None, planner=None):
        self.fixture = CoordinatorFixture(simulate_fault, store, simulate_blocked, simulate_guard, planner)
        self.robot_sink = robot_sink
        self.mission_sink = mission_sink
        self.health_sink = health_sink
        self.task = None

    # 첫 상태를 즉시 전달하고 주기 발행을 시작한다.
    async def start(self):
        self.publish()
        self.task = asyncio.create_task(self.run())

    # 서비스 응답과 최신 상태를 독립적으로 전달한다.
    # 실제 모드에서 AMR로 발행하는 탐색 순서를 기억만 한다.
    def send_order(self, order):
        self.order = order

    async def call(self, service, request):
        result = getattr(self.fixture, service)(request)
        self.publish()
        return result

    # 합성 시계와 현재 스냅샷을 주기적으로 갱신한다.
    async def run(self):
        while True:
            await asyncio.sleep(INTERVAL)
            self.fixture.advance()
            self.publish()

    # 하나의 미션 상태와 세 종류의 건강 상태를 전달한다.
    def publish(self):
        self.mission_sink(self.fixture.mission())
        for health in self.fixture.health():
            self.health_sink(health)
        for robot, kind, value in self.fixture.telemetry():
            self.robot_sink(robot, kind, value)

    # 카메라 대신 시험 사진에 로봇 이름과 시각을 적어 보낸다.
    def camera(self, robot):
        return {"data": fake_camera(robot), "media_type": "image/jpeg", "age": 0.0}

    # 앱 종료 시 주기 발행 태스크를 정리한다.
    async def close(self):
        self.task.cancel()
        await asyncio.gather(self.task, return_exceptions=True)
