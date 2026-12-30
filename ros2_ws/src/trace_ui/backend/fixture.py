"""팀 Coordinator를 기다리는 동안 사용할 독립 검증용 가상 시나리오."""

import asyncio
import os
from time import monotonic
from uuid import uuid4

from .contract import COMMANDS, PHOTO, RETRY_QUESTION, header, load_zones, pose_stamped


# 검증 중의 짧은 대기 시간과 위치는 모두 합성값이다.
INTERVAL = 0.25
# 단계 사이의 대기 시간(초). 눈으로 볼 때는 TRACE_FAKE_STEP으로 늘린다.
STEP_DELAY = float(os.environ.get("TRACE_FAKE_STEP", "1.0"))
# 가상 후보를 모두 거절하면 미발견으로 끝낸다. 실제 종료 조건은 Coordinator가 정한다.
MAX_CANDIDATES = 2
# 가상 순찰에서 본 물품: 영문 이름, 구역 순서, 웨이포인트 순서, x 오차(m), 사진 폴더, 로봇.
# 마지막 줄은 첫 물품을 다른 로봇이 다시 본 경우라서 새로 등록되지 않고 갱신된다.
PATROL = [
    ("black bag", 0, 1, 0.0, "black_bag", "robot1"),
    ("brown wallet", 1, 1, 0.0, "wallet", "robot2"),
    ("laptop", 2, 1, 0.0, "laptop", "robot1"),
    ("black bag", 0, 1, 0.1, "black_bag", "robot2"),
]


# 순찰 결과를 관측 DB에 남긴다. 좌표는 zones.yaml 위치를 빌린 합성값이다.
def record_patrol(store, snapshots):
    zones = load_zones()["zones"]
    folder = snapshots / "patrol"
    folder.mkdir(parents=True, exist_ok=True)
    for label, zone, point, offset, photo, robot in PATROL:
        event_id = uuid4().hex
        source = sorted((PHOTO.parents[2] / photo / "1m").glob("*.jpg"))[0]
        position = zones[zone]["search_waypoints"][point]
        # 사진 파일 이름을 물품마다 고정해 서버를 다시 켜도 사진이 쌓이지 않게 한다.
        (folder / f"{photo}.jpg").write_bytes(source.read_bytes())
        store.record_observation(event_id, label, zones[zone]["zone_id"], position["x"] + offset,
                                 position["y"], 0.8, robot, image_uri=f"/snapshots/patrol/{photo}.jpg")


# 두 로봇, 두 번째 후보, 출발 확인, 장애 복구를 재현한다.
class CoordinatorFixture:
    # store를 주면 Coordinator 대신 미해결 요청을 기록한다.
    def __init__(self, simulate_fault=False, store=None, simulate_blocked=False):
        self.simulate_fault = simulate_fault
        self.simulate_blocked = simulate_blocked
        self.store = store
        settings = load_zones()
        self.zones = settings["zones"]
        self.docks = [dock["pose"] for dock in settings["dock_approach_poses"]]
        self.wait_pose = settings["user_wait_zones"][0]["pose"]
        # 로봇은 도킹 전 위치에서 시작한다. 미션이 끝나도 되돌리지 않으므로 reset()에 넣지 않는다.
        self.places = [{"x": dock["x"], "y": dock["y"]} for dock in self.docks]
        self.moved_at = monotonic()
        self.photo = list(PHOTO.read_bytes())
        self.reset()

    # 활성 미션을 비우고 준비 상태를 발행한다.
    def reset(self):
        self.mission_id = ""
        self.phase = "ready"
        self.due = 0.0
        self.attempt = 0
        self.candidate = None
        self.label = ""
        self.request = None
        self.finder = 0
        self.had_fault = False
        self.fault_recovered = False
        # 이미 길 막힘을 재현한 단계와, 재개할 때 돌아갈 직전 단계다.
        self.blocked_phases = set()
        self.previous = ""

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
            self.attempt += 1
            self.finder = 1 if self.attempt % 2 else 2
            # 로봇 1은 첫 구역, 로봇 2는 두 번째 구역에서 발견한 것으로 둔다.
            zone = self.zones[self.finder - 1]
            place = zone["search_waypoints"][1]
            self.candidate = {
                "header": header("map"),
                "robot_id": f"robot{self.finder}",
                "mission_id": self.mission_id,
                "candidate_id": uuid4().hex,
                "mode": 3,
                "label": self.label,
                "confidence": 0.82,
                "object_pose": {"x": place["x"], "y": place["y"], "z": 0.0},
                "zone_id": zone["zone_id"],
                "snapshot_jpeg": {"header": header(), "format": "jpeg", "data": self.photo},
            }
            self.phase = "candidate"
        elif self.phase == "pickup":
            self.phase = "departure"
        elif self.phase == "fault":
            self.fault_recovered = True
        elif self.phase == "returning":
            # 도킹 전 위치에 돌아온 뒤에 다시 찾을지 묻는다.
            self.phase = "blocked"
        elif self.phase == "escort" and not self.block():
            self.phase = "arrived"

    # 탐색과 안내에서 길 막힘을 한 번씩 재현한다. 막혔으면 True를 돌려준다.
    def block(self):
        if not self.simulate_blocked or self.phase in self.blocked_phases:
            return False
        self.blocked_phases.add(self.phase)
        self.previous = self.phase
        self.phase = "returning"
        self.due = monotonic() + STEP_DELAY
        return True

    # 찾지 못한 요청은 미션이 끝난 뒤에도 남긴다.
    def keep_unresolved(self, reason):
        if self.store and self.request:
            self.store.add_unresolved(self.mission_id, self.request["item_type"], reason,
                                      self.request["color"], self.request["features"],
                                      self.request["selected_zones"])

    # 실제 ROS 서비스와 동일한 요청·응답 모양을 사용하는 검증용 처리다.
    def submit(self, request):
        if self.mission_id:
            return {"accepted": False, "mission_id": "", "message": "이미 진행 중인 미션이 있습니다."}
        self.reset()
        self.mission_id = uuid4().hex
        self.label = request["item_type"]
        self.request = request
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
            # 더 보여 줄 후보가 없으면 미해결로 남기고 직원의 종료를 기다린다.
            self.phase = "not_found"
            self.keep_unresolved("NOT_FOUND")
        else:
            self.phase = "pickup" if request["accept"] else "search"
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
        elif command == COMMANDS["RESUME"] and self.phase == "blocked":
            # 처음부터 하지 않고 막히기 직전 단계로 돌아간다.
            self.phase = self.previous
            self.due = monotonic() + STEP_DELAY
        elif command == COMMANDS["ABORT"]:
            # 이미 안내를 마친 물품은 미해결로 남기지 않는다.
            if self.phase != "arrived":
                self.keep_unresolved("ABORTED")
            self.reset()
        elif command == COMMANDS["FINISH"] and self.phase in {"arrived", "not_found"}:
            self.reset()
        else:
            return {"success": False, "message": "현재 상태에서 사용할 수 없는 명령입니다."}
        return {"success": True, "message": "제어 명령을 처리했습니다."}

    # 이번 단계에서 두 로봇이 향할 곳을 정한다. None이면 지금 자리에 머문다.
    def targets(self):
        if self.phase == "search":
            # 다음에 발견할 로봇은 방 안쪽으로, 다른 로봇은 자기 방 입구로 간다.
            finder = self.attempt % 2
            return [self.zones[index]["search_waypoints"][1 if index == finder else 0] for index in range(2)]
        if self.phase == "returning":
            return self.docks
        result = [None, None]
        if self.phase in {"pickup", "escort"}:
            # 발견한 로봇은 현장에 남고 다른 로봇만 대기 지점과 도착 지점으로 간다.
            result[2 - self.finder] = (self.wait_pose if self.phase == "pickup"
                                       else self.zones[self.finder - 1]["safe_arrival_pose"])
        return result

    # 직전 위치에서 목적지까지 단계가 끝나는 시각에 맞춰 직선으로 옮긴다. 실제 주행 경로가 아니다.
    def positions(self):
        now = monotonic()
        elapsed, self.moved_at = now - self.moved_at, now
        remaining = max(self.due - now, 0.0)
        ratio = elapsed / (elapsed + remaining) if elapsed > 0 else 0.0
        for position, target in zip(self.places, self.targets()):
            if target is not None:
                for axis in ("x", "y"):
                    position[axis] += (target[axis] - position[axis]) * ratio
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
            "blocked": ("FC-09", f"경로가 막혀 대기 위치로 복귀했습니다. {RETRY_QUESTION}"),
            "fault": ("FC-09", "가상 통신 장애로 정지했습니다. 담당자 확인을 기다립니다."),
        }[self.phase]
        if self.phase == "fault" and self.fault_recovered:
            message = "가상 통신이 회복됐습니다. 직원 화면에서 재개할 수 있습니다."
        roles = [0, 0]
        if self.phase in {"search", "candidate"}:
            roles = [2, 2]
        elif self.phase in {"pickup", "departure", "escort"}:
            roles = [3, 4] if self.finder == 1 else [4, 3]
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
            "status_message": message,
        }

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
    def __init__(self, mission_sink, health_sink, simulate_fault, store=None, simulate_blocked=False):
        self.fixture = CoordinatorFixture(simulate_fault, store, simulate_blocked)
        self.mission_sink = mission_sink
        self.health_sink = health_sink
        self.task = None

    # 첫 상태를 즉시 전달하고 주기 발행을 시작한다.
    async def start(self):
        self.publish()
        self.task = asyncio.create_task(self.run())

    # 서비스 응답과 최신 상태를 독립적으로 전달한다.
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

    # 앱 종료 시 주기 발행 태스크를 정리한다.
    async def close(self):
        self.task.cancel()
        await asyncio.gather(self.task, return_exceptions=True)
