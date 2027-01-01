"""로봇별 작업 현황과 오류가 바뀐 때를 기록해 관리자 화면에 보여 준다. 메모리에만 두고 로봇에 명령하지 않는다."""

from collections import deque
from datetime import datetime, timezone

from .robots import ROBOTS

# 로봇마다 남기는 최근 기록 수이다. 오래 켜 두어도 메모리가 늘지 않게 정한 값이다.
LIMIT = 200
# 번호의 뜻은 MissionUiState.msg의 ROLE_*, SetPerceptionMode.srv의 MODE_*, SystemHealth.msg의 SEVERITY_*와 같다.
ROLES = ("대기", "순찰", "탐색", "현장 관찰", "안내")
MODES = ("쉬는 중", "순찰", "순찰·재탐색", "탐색", "현장 재확인", "현장 관찰")
SEVERITIES = (("정상", "good"), ("경고", "warn"), ("중대 장애", "error"), ("상태 미수신", "warn"))
# 끝난 주행의 결과 번호(action_msgs/GoalStatus)이다.
RESULTS = {4: ("목적지 도착", "good"), 5: ("주행 취소", "warn"), 6: ("주행 실패", "error")}


def name_of(names, index):
    return names[index] if 0 <= index < len(names) else f"번호 {index}"


# 같은 상태가 계속 오므로 이전 값과 달라진 항목만 남긴다.
class RobotLog:
    def __init__(self, zones):
        self.zones = {zone["zone_id"]: zone["name"] for zone in zones}
        self.last = {robot: {} for robot in ROBOTS}
        self.rows = {robot: deque(maxlen=LIMIT) for robot in ROBOTS}
        self.count = 0   # 지금까지 남긴 수. 화면이 기록을 다시 읽을 때를 알려 준다.

    # 값을 모르면(None) 이전 값을 유지한다. 신호가 끊긴 것은 "signal" 항목으로 따로 남긴다.
    def changed(self, robot, name, value):
        before = self.last[robot].get(name)
        if value is None or value == before:
            return False
        self.last[robot][name] = value
        return True

    def add(self, robot, level, text):
        self.rows[robot].appendleft({"at": datetime.now(timezone.utc).isoformat(), "level": level, "text": text})
        self.count += 1

    # 관제 상태, 로봇 상태, 장애 감시 값을 이전과 비교한다.
    def update(self, mission, robots, health):
        for robot in ROBOTS:
            if mission:
                self.mission(robot, mission)
            self.robot(robot, robots[robot])
            if robot in health:
                self.health(robot, health[robot])

    def mission(self, robot, mission):
        stage = mission["fc_stage"]
        if self.changed(robot, "stage", (mission["mission_id"], stage)) and mission["mission_id"]:
            level = {"FC-08": "warn", "FC-09": "error"}.get(stage, "info")
            self.add(robot, level, f"미션 {stage} · {mission['status_message']}")
        role = mission[f"{robot}_role"]
        if self.changed(robot, "role", role):
            self.add(robot, "info", f"임무: {name_of(ROLES, role)}")

    def robot(self, robot, state):
        pose, nav, vision, docked = state["pose"], state["nav"], state["vision"], state["docked"]
        met = "docked" in self.last[robot]
        if self.changed(robot, "docked", docked) and (docked or met):
            self.add(robot, "good" if docked else "info", "도킹됨" if docked else "도크에서 나옴")
        first = "signal" not in self.last[robot]
        # 도킹하면 센서가 꺼져 위치가 멈출 수 있으므로 오류로 남기지 않는다. 도크에서 나온 뒤에도 없으면 경고한다.
        before = self.last[robot].get("signal")
        if self.changed(robot, "signal", "on" if pose else None if first else "docked" if docked else "off"):
            level, text = (("good", "위치 신호 수신 시작" if first else "위치 신호 회복") if pose
                           else ("info", "위치 신호 없음 (도킹 중)") if docked
                           else ("warn", "도크에서 나왔지만 위치 신호 없음") if before == "docked"
                           else ("error", "위치 신호 끊김 (3초 넘게 받지 못함)"))
            self.add(robot, level, text)
        found = "localized" in self.last[robot]
        if pose and self.changed(robot, "localized", pose["is_localized"]) and (found or not pose["is_localized"]):
            self.add(robot, "good" if pose["is_localized"] else "warn", "위치 확인됨" if pose["is_localized"] else "지도에서 위치를 찾는 중")
        if nav:
            self.drive(robot, nav)
        if vision:
            if self.changed(robot, "mode", vision["mode"]):
                self.add(robot, "info", f"비전: {name_of(MODES, vision['mode'])}")
            known = "vision_error" in self.last[robot]
            if self.changed(robot, "vision_error", vision["error_code"]) and (known or vision["error_code"]):
                self.add(robot, "error" if vision["error_code"] else "good",
                         f"비전 오류 {vision['error_code']}" if vision["error_code"] else "비전 오류 해제")

    # 주행을 시작하거나 다음 지점으로 갈 때와 끝났을 때를 남긴다.
    def drive(self, robot, nav):
        before = self.last[robot].get("nav")
        now = (nav["active"], nav.get("zone_id"), nav.get("index"), nav.get("total"))
        if not self.changed(robot, "nav", now):
            return
        if nav["active"]:
            place = self.zones.get(nav.get("zone_id"), nav.get("zone_id")) or "지정 위치"
            step = f" · 지점 {nav['index'] + 1}/{nav['total']}" if nav.get("total") else ""
            self.add(robot, "info", f"주행: {place}(으)로 이동{step}")
        elif before and before[0]:
            text, level = RESULTS.get(nav.get("result"), ("주행 종료", "info"))
            self.add(robot, level, text)

    def health(self, robot, health):
        severity, code = health["severity"], health["error_code"]
        known = "health" in self.last[robot]
        if self.changed(robot, "health", (severity, code)) and (known or severity):
            name, level = SEVERITIES[severity] if severity < len(SEVERITIES) else (f"번호 {severity}", "warn")
            self.add(robot, level, " · ".join(filter(None, (f"장애 감시: {name}", code, health["message"] if severity else ""))))
