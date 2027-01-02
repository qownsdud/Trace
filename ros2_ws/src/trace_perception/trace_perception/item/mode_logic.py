"""모드마다 '찾은 물품으로 무엇을 할지' 정한다. ROS와 모델을 쓰지 않아 노트북에서 바로 시험할 수 있다.

순서: 찾은 물품(Item 목록) → 지금 모드의 갈래(Branch) → 할 일(Decision)
갈래 세 개는 모양이 같아서, 노드는 지금이 어떤 모드인지 몰라도 똑같이 부르면 된다.
    names                     : 이 모드에서 찾을 물품 이름
    handle(items, stamp_sec)  : 영상 한 장의 결과를 받아 Decision을 돌려준다. 시각은 지키기만 쓴다
"""
from collections import deque
from dataclasses import dataclass, field
from math import hypot


@dataclass
class Item:
    """영상 한 장에서 찾은 물품 하나."""

    label: str  # 물품 이름
    confidence: float  # 모델 점수(0~1)
    bbox: tuple  # 영상에서의 상자 (x1, y1, x2, y2)
    map_xyz: tuple | None = None  # 지도 좌표(m). 구하지 못했으면 None
    distance_m: float | None = None  # 카메라에서 물품까지 직선거리(m)
    depth_m: float | None = None  # 카메라 정면 방향의 깊이 Z(m). 검증 기록에만 쓴다
    # 물품이 차지하는 픽셀(True/False 배열). YOLOE만 알려 주고, 순찰의 거르기에만 쓴다
    mask: object = field(default=None, compare=False, repr=False)


@dataclass
class Decision:
    """영상 한 장을 보고 정한 할 일. 아무 값도 안 넣으면 '할 일 없음'이다."""

    reports: list = field(default_factory=list)  # 관제로 보낼 물품
    missing_sec: float | None = None  # 값이 있으면 '안 보임' 알림을 보낸다
    found_again: bool = False  # True면 '다시 보임' 알림을 보낸다
    finished: bool = False  # True면 할 일을 마쳤으니 쉬기(0)로 바꾼다


def is_near(item, point, radius):
    """물품이 지도 위 한 점에서 radius(m) 안에 있는지 본다."""
    # x 차이와 y 차이로 직선거리를 구한다. 바닥 위의 위치만 비교하면 되므로 높이(z)는 보지 않는다.
    return hypot(item.map_xyz[0] - point[0], item.map_xyz[1] - point[1]) <= radius


class CandidateFilter:
    """잘못 본 물품을 거른다. 순찰과 탐색이 함께 쓴다.

    지도 안에 있고, 정한 거리 안에 있고, 최근 영상 여러 장에서 같은 이름으로 같은 자리에 나온 물품만 인정한다.
    잘못 본 것은 한두 장에만 잠깐 나오는 일이 많기 때문이다.
    """

    def __init__(self, hits, window, radius, min_distance, max_distance, in_map=lambda point: True):
        """hits: 필요한 장수(3), window: 돌아볼 장수(5), radius: 같은 자리로 볼 거리(m), min/max: 거리 범위(m).

        in_map: 좌표를 넣으면 지도 안인지 답하는 함수. 안 주면 모두 안으로 본다.
        """
        self.hits = hits
        self.radius = radius
        self.min_distance = min_distance
        self.max_distance = max_distance
        self.in_map = in_map
        # 최근 영상마다 찾은 물품 목록. 가득 차면 가장 오래된 영상이 저절로 빠진다.
        self.frames = deque(maxlen=window)

    def confirm(self, items):
        """이번 영상의 물품 가운데 인정된 것만 돌려준다."""
        # 지도 좌표를 구했고, 거리가 범위 안이고, 지도 안에 있는 물품만 남긴다.
        usable = [item for item in items
                  if item.map_xyz is not None and self.min_distance <= item.distance_m <= self.max_distance
                  and self.in_map(item.map_xyz)]
        # 아무것도 못 찾은 영상도 넣는다. 그래야 '찾은 5장'이 아니라 '최근 5장'에서 세게 된다.
        self.frames.append(usable)
        return [item for item in usable if self._count(item) >= self.hits]

    def _count(self, item):
        """최근 영상 가운데 이 물품이 나온 영상의 수를 센다."""
        # any를 쓰므로 한 영상에 같은 물품의 상자가 두 개 있어도 한 장으로 센다.
        return sum(any(old.label == item.label and is_near(old, item.map_xyz, self.radius) for old in frame)
                   for frame in self.frames)


class PatrolBranch:
    """모드 1 순찰. 찾은 물품을 모두 보내고 계속 찾는다. 이미 보낸 물품은 다시 보내지 않는다."""

    def __init__(self, names, radius, candidates):
        """names: 찾을 이름, radius: 같은 물품으로 볼 거리(m), candidates: CandidateFilter."""
        self.names = names
        self.radius = radius
        self.candidates = candidates
        self.sent = []  # 이미 보낸 물품. 순찰 명령을 새로 받으면 갈래를 새로 만들므로 저절로 비워진다

    def handle(self, items, stamp_sec):
        """인정된 물품 가운데 처음 보는 것만 보낸다."""
        reports = []
        for item in self.candidates.confirm(items):
            # 이름이 같고 자리도 가까우면 같은 물품으로 보고 건너뛴다.
            if any(old.label == item.label and is_near(item, old.map_xyz, self.radius) for old in self.sent):
                continue
            self.sent.append(item)
            reports.append(item)
        return Decision(reports=reports)


class RequestBranch:
    """모드 3 탐색, 모드 4 현장 재확인. 요청받은 물품을 하나 보내고 끝낸다."""

    def __init__(self, names, radius, candidates, rejected=(), target=None):
        """rejected: 이용객이 '아니요'라고 한 위치들, target: 재확인할 위치(탐색이면 None)."""
        self.names = names
        self.radius = radius
        self.candidates = candidates
        self.rejected = rejected
        self.target = target

    def handle(self, items, stamp_sec):
        """조건에 맞는 물품 가운데 하나를 고른다."""
        found = [
            item for item in self.candidates.confirm(items)
            # 재확인이면 정해 준 위치 근처의 물품만 본다. 탐색이면 위치를 따지지 않는다.
            if (self.target is None or is_near(item, self.target, self.radius))
            # 이미 '아니요'를 받은 위치의 물품은 다시 보내지 않는다.
            and not any(is_near(item, point, self.radius) for point in self.rejected)
        ]
        if not found:
            return Decision()
        # 여러 개면 점수가 가장 높은 것을 보낸다. 이용객에게는 한 번에 하나만 물어보기 때문이다.
        best = max(found, key=lambda item: item.confidence)
        return Decision(reports=[best], finished=True)


class GuardBranch:
    """모드 5 지키기. 물품이 제자리에 있는지 보고, 오래 안 보이면 알린다. 다시 보이면 그것도 알린다.

    물품이 사라진 것을 놓치면 안 되므로 CandidateFilter(5장 중 3장, 거리 조건)는 쓰지 않는다.
    """

    def __init__(self, names, target, radius, missing_limit_sec, max_gap_sec):
        """target: 물품이 있어야 할 위치, missing_limit_sec: 알릴 때까지의 시간, max_gap_sec: 영상 끊김 기준."""
        self.names = names
        self.target = target
        self.radius = radius
        self.missing_limit_sec = missing_limit_sec
        self.max_gap_sec = max_gap_sec
        self.missing_sec = 0.0  # 지금까지 안 보인 시간(초)
        self.last_stamp = None  # 앞 영상을 찍은 시각(초)
        self.alerted = False  # '안 보임'을 이미 알렸는지

    def handle(self, items, stamp_sec):
        """안 보인 시간을 쌓다가 기준을 넘으면 한 번 알린다."""
        # 앞 영상과 이번 영상 사이의 시간. 첫 영상이면 비교할 것이 없어 0이다.
        gap = 0.0 if self.last_stamp is None else stamp_sec - self.last_stamp
        self.last_stamp = stamp_sec
        # 1) 제자리에 보임: 시간을 0으로 되돌린다. 앞에서 '안 보임'을 알렸다면 '다시 보임'을 알린다.
        if any(item.map_xyz is not None and is_near(item, self.target, self.radius) for item in items):
            was_alerted = self.alerted
            self.alerted = False
            self.missing_sec = 0.0
            return Decision(found_again=was_alerted)
        # 2) 물품은 보이는데 좌표를 못 구함: 제자리인지 알 수 없으므로 시간을 더하지 않는다.
        if any(item.map_xyz is None for item in items):
            return Decision()
        # 3) 안 보임: 시간을 더한다. 영상이 오래 끊겼던 동안은 본 적이 없으므로 더하지 않는다.
        if 0.0 < gap <= self.max_gap_sec:
            self.missing_sec += gap
        if self.missing_sec > self.missing_limit_sec and not self.alerted:
            self.alerted = True  # 같은 알림을 계속 보내지 않게 표시해 둔다
            return Decision(missing_sec=self.missing_sec)
        return Decision()
