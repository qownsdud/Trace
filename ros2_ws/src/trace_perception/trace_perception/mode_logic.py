"""모드마다 '찾은 물품으로 무엇을 할지' 정한다. ROS와 모델을 쓰지 않아 노트북에서 바로 시험할 수 있다.

갈래 세 개는 모양이 같다.
    names          : 이 모드에서 찾을 물품 이름
    handle(items)  : 찾은 물품을 받아 Decision을 돌려줌
"""
from dataclasses import dataclass, field
from math import hypot


@dataclass
class Item:
    """영상 한 장에서 찾은 물품 하나."""

    label: str  # 물품 이름
    confidence: float  # 모델 점수(0~1)
    bbox: tuple  # 영상에서의 상자 (x1, y1, x2, y2)
    map_xyz: tuple | None = None  # 지도 좌표(m). 구하지 못했으면 None


@dataclass
class Decision:
    """이 영상으로 할 일."""

    reports: list = field(default_factory=list)  # 관제로 보낼 물품
    missing_sec: float | None = None  # 값이 있으면 '안 보임' 알림을 보냄
    finished: bool = False  # True면 쉬기로 바꿈


def is_near(item, point, radius):
    """물품이 지도 위 한 점에서 radius(m) 안에 있는지 본다. 높이는 보지 않는다."""
    return hypot(item.map_xyz[0] - point[0], item.map_xyz[1] - point[1]) <= radius


class PatrolBranch:
    """모드 1. 목록의 물품을 찾는 대로 보낸다. 이미 보낸 물품은 다시 보내지 않는다."""

    def __init__(self, names, radius):
        self.names = list(names)
        self.radius = radius
        self.sent = []  # 보낸 (이름, 지도 좌표). 순찰을 새로 시작하면 비워진다

    def handle(self, items, stamp_sec):
        reports = []
        for item in items:
            if item.map_xyz is None:
                continue
            if any(name == item.label and is_near(item, point, self.radius) for name, point in self.sent):
                continue
            self.sent.append((item.label, item.map_xyz))
            reports.append(item)
        return Decision(reports=reports)


class RequestBranch:
    """모드 3 탐색, 4 현장 재확인. 요청한 물품 하나를 보내고 끝낸다."""

    def __init__(self, names, radius, rejected=(), target=None):
        self.names = list(names)
        self.radius = radius
        self.rejected = list(rejected)  # 이용객이 '아니요'라고 한 위치
        self.target = target  # 현장 재확인일 때만 있는 위치

    def handle(self, items, stamp_sec):
        candidates = [
            item for item in items
            if item.map_xyz is not None
            and (self.target is None or is_near(item, self.target, self.radius))
            and not any(is_near(item, point, self.radius) for point in self.rejected)
        ]
        if not candidates:
            return Decision()
        # 여러 개면 점수가 가장 높은 것 하나만 보낸다.
        best = max(candidates, key=lambda item: item.confidence)
        return Decision(reports=[best], finished=True)


class GuardBranch:
    """모드 5. 물품이 제자리에 보이는지 지켜보고, 오래 안 보이면 한 번 알린다."""

    def __init__(self, names, target, radius, missing_limit_sec, max_gap_sec):
        self.names = list(names)
        self.target = target
        self.radius = radius
        self.missing_limit_sec = missing_limit_sec
        self.max_gap_sec = max_gap_sec  # 영상 간격이 이보다 길면 끊긴 것으로 보고 세지 않는다
        self.missing_sec = 0.0  # 안 보인 시간
        self.last_stamp = None  # 앞 영상의 촬영 시각
        self.alerted = False

    def handle(self, items, stamp_sec):
        gap = 0.0 if self.last_stamp is None else stamp_sec - self.last_stamp
        self.last_stamp = stamp_sec
        if any(item.map_xyz is not None and is_near(item, self.target, self.radius) for item in items):
            self.missing_sec = 0.0
            return Decision()
        # 물품은 보였는데 좌표를 못 구한 영상은 '안 보임'으로 세지 않는다.
        if any(item.map_xyz is None for item in items):
            return Decision()
        if 0.0 < gap <= self.max_gap_sec:
            self.missing_sec += gap
        if self.missing_sec > self.missing_limit_sec and not self.alerted:
            self.alerted = True
            return Decision(missing_sec=self.missing_sec)
        return Decision()
