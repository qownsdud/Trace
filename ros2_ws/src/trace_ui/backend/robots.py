"""로봇별 최신 상태를 모아 관리자 화면에 보낼 모양으로 바꾼다. 받은 값을 저장하거나 로봇에 명령하지 않는다."""

from math import atan2, hypot, isfinite
from time import monotonic

from .route import zone_at

ROBOTS = ("robot1", "robot2")
# 이 시간(초) 동안 새 값이 없으면 끊긴 것으로 본다. trace_params.yaml의 heartbeat_timeout_sec와 같은 임시값이다.
TIMEOUT = 3.0
# 도킹 여부는 위치보다 드물게 올 수 있어 더 오래 믿는다. 실물 주기를 재기 전의 임시값이다.
DOCK_TIMEOUT = 10.0
# 화면에 보낼 경로 점의 최대 개수. Nav2 경로는 지도 한 칸마다 점이 있어 그대로 보내기에는 많다.
MAX_POINTS = 80


# JSON에 넣을 수 없는 NaN과 무한대는 값이 없는 것으로 바꾼다.
def number(value, digits=3):
    return round(float(value), digits) if isfinite(value) else None


# 지도 위 방향(rad)만 쿼터니언에서 꺼낸다.
def yaw_of(x, y, z, w):
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# 경로 전체 길이를 잰 뒤 화면에 그릴 만큼만 점을 남긴다. 시작점과 목적지는 항상 남긴다.
def shorten(points):
    points = [(float(x), float(y)) for x, y in points if isfinite(x) and isfinite(y)]
    if len(points) < 2:
        return None
    distance = sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
    step = -(-(len(points) - 1) // (MAX_POINTS - 1))
    kept = [*points[:-1:step], points[-1]]
    return {"points": [{"x": round(x, 3), "y": round(y, 3)} for x, y in kept], "distance_m": round(distance, 2)}


# 토픽마다 마지막 값과 받은 시각을 기억한다. PC마다 시계가 다를 수 있어 메시지 시각 대신 받은 시각을 쓴다.
class Robots:
    def __init__(self, zones):
        self.zones = zones
        self.values = {robot: {} for robot in ROBOTS}

    # kind는 pose, nav, plan, vision, dock 중 하나다.
    def put(self, robot, kind, value):
        self.values[robot][kind] = (value, monotonic())

    # 오래된 값은 지금 상태처럼 보이지 않게 None으로 돌려준다.
    def fresh(self, robot, kind, timeout=TIMEOUT):
        value, at = self.values[robot].get(kind, (None, 0.0))
        return value if monotonic() - at <= timeout else None

    def one(self, robot):
        pose = self.fresh(robot, "pose")
        seen = self.values[robot].get("pose")
        # 주행 상태는 바뀔 때만 오므로 시각으로 거르지 않는다. 같은 노드가 보내는 위치가 끊기면 믿지 않는다.
        nav = self.values[robot].get("nav", (None, 0.0))[0] if pose else None
        plan = self.fresh(robot, "plan")
        # 관제의 경로 확인(ValidatePath)도 Nav2가 plan으로 발행한다. 주행 중이 아니면 그리지 않는다.
        if nav and not nav["active"]:
            plan = None
        if pose:
            # RobotPose는 구역 지점에서 1.2 m를 넘으면 빈 값을 보내므로 지도 범위로 채운다.
            pose = {**pose, "zone_id": pose["zone_id"] or zone_at(self.zones, pose["x"], pose["y"])}
        return {"pose": pose, "last_seen_sec": round(monotonic() - seen[1], 1) if seen else None,
                "nav": nav, "plan": plan, "vision": self.fresh(robot, "vision"),
                # 도킹 중에는 위치가 오지 않아도 정상이다. 모르면 None이다.
                "docked": self.fresh(robot, "dock", DOCK_TIMEOUT)}

    def payload(self):
        return {robot: self.one(robot) for robot in ROBOTS}
