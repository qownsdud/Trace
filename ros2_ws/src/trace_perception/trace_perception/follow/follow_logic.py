"""안내 중 이용객이 잘 따라오는지 판단한다. ROS와 모델을 쓰지 않아 노트북에서 바로 시험할 수 있다.

Registration      : 출발할 때 이용객 한 명의 특징을 모은다
GuestMemory       : 보이는 사람이 등록한 이용객과 얼마나 닮았는지 잰다
GuestKeeper       : 계속 보이는 이용객은 옷차림이 바뀌어도 이어 보고, 바뀐 모습을 더 배운다
estimate_distance : 상자의 크기나 위치로 거리를 어림한다
FollowWatcher     : 보임, 안 보임, 멀어짐으로 출발(GO), 멈춤(STOP), 알림(ALERT)을 정한다
"""
from dataclasses import dataclass

import numpy as np

GO, STOP, ALERT = 'GO', 'STOP', 'ALERT'
BEST_COUNT = 3  # 등록 사진 중 가장 닮은 몇 장의 평균을 쓸지. 1장이면 우연히 닮은 한 장에 속기 쉽다
MIN_INVERSE = 0.05  # 거리의 역수가 이보다 작으면 20m(1 / 0.05)로 둔다. 0으로 나누는 것을 막는다


@dataclass
class Person:
    """영상 한 장에서 찾은 사람 하나."""

    bbox: tuple  # 영상에서의 상자 (x1, y1, x2, y2)
    confidence: float  # 모델 점수(0~1)
    likeness: float | None = None  # 등록한 이용객과 닮은 정도(최대 1). 비교하지 않았으면 None


def estimate_distance(bbox, image_height, by, slope, offset):
    """사람까지의 거리(m)를 어림한다. 웹캠은 Depth가 없어 상자로 계산한다. 환산값을 안 쟀으면 None.

    by: 'height'는 상자 높이, 'bottom'은 발 위치를 쓴다. slope, offset: follow_calibrate로 잰 값
    """
    if slope == 0.0:
        return None
    pixels = bbox[3] - bbox[1] if by == 'height' else bbox[3]
    # 사람이 두 배 멀어지면 상자는 절반이 된다. 그래서 상자 크기는 거리의 역수(1/m)와 직선 관계다.
    # 영상 크기가 달라도 같은 환산값을 쓰도록 영상 높이로 나눈다.
    inverse = slope * pixels / image_height + offset
    return 1.0 / max(inverse, MIN_INVERSE)


class FollowWatcher:
    """영상마다 이용객이 보였는지를 받아 로봇이 가도 되는지 정한다.

    멈추는 기준(3m)과 다시 가는 기준(2.5m)을 다르게 둔다. 같으면 경계에 선 사람 때문에 멈췄다 갔다를 반복한다.
    """

    def __init__(self, lost_sec, back_sec, alert_sec, blink_sec, far_m, near_m, far_sec):
        """기준값을 받는다. 모두 follow.yaml에 있다."""
        self.lost_sec = lost_sec  # 이보다 오래 안 보이면 멈춘다
        self.back_sec = back_sec  # 멈춘 뒤 이만큼 계속 가까이 보이면 다시 출발한다
        self.alert_sec = alert_sec  # 이보다 오래 안 보이면 알린다
        self.blink_sec = blink_sec  # 이보다 짧게 끊긴 것은 이어진 것으로 본다
        self.far_m = far_m  # 이보다 멀면 멀어진 것으로 본다
        self.near_m = near_m  # 이 안에 있어야 다시 출발한다
        self.far_sec = far_sec  # 이보다 오래 멀리 있으면 멈춘다
        self.state = GO  # 등록할 때 눈앞에 있었으므로 출발해도 되는 상태로 시작한다
        self.last_seen = None  # 마지막으로 보인 때
        self.far_since = None  # 계속 멀리 있기 시작한 때. 멀지 않으면 None
        self.ready_since = None  # 계속 가까이 보이기 시작한 때
        self.last_ready = None  # 마지막으로 가까이 보인 때

    def update(self, seen, distance, now):
        """새 상태를 돌려준다. seen: 이용객이 보였는지, distance: 거리(m, 모르면 None), now: 지금 시각(초)."""
        if self.last_seen is None:
            self.last_seen = now  # 켠 순간부터 안 보인 시간을 센다
        if seen:
            self.last_seen = now
            # 멀어짐: 처음 멀어진 때를 적어 두고, 가까워지면 지운다. 거리를 모르면 멀다고 보지 않는다.
            if distance is None or distance <= self.far_m:
                self.far_since = None
            elif self.far_since is None:
                self.far_since = now
            # 가까이 보임: 잠깐 끊긴 것은 이어서 세고, 오래 끊겼으면 처음부터 다시 센다.
            if distance is None or distance <= self.near_m:
                if self.last_ready is None or now - self.last_ready > self.blink_sec:
                    self.ready_since = now
                self.last_ready = now
                if now - self.ready_since >= self.back_sec:  # 충분히 오래 가까이 있으면 가도 된다
                    self.state = GO
        # 안 보인 시간이 길면 알리고, 그보다 짧거나 멀어진 것이면 멈춘다.
        missing = self.missing_sec(now)
        if missing > self.alert_sec:
            self.state = ALERT
        elif self.state == GO and (missing > self.lost_sec or self._is_far(now)):
            self.state = STOP
        return self.state

    def _is_far(self, now):
        """기준보다 오래 멀리 있었는지 본다. 거리를 한두 번 잘못 잰 것으로 멈추지 않게 시간을 본다."""
        return self.far_since is not None and now - self.far_since > self.far_sec

    def missing_sec(self, now):
        """마지막으로 보인 뒤 지난 시간(초)."""
        return now - self.last_seen


class Registration:
    """이용객 한 명의 특징을 정해진 장수만큼 모은다."""

    def __init__(self, need, timeout_sec):
        """need: 모을 장수, timeout_sec: 첫 영상이 온 뒤 이 시간(초) 안에 못 모으면 실패."""
        self.need = need
        self.timeout_sec = timeout_sec
        self.started = None  # 첫 영상이 온 때. 웹캠이 연결되는 시간은 세지 않는다
        self.features = []  # 지금까지 모은 특징
        self.result = None  # 끝나면 (성공 여부, 설명). 모으는 중이면 None

    def add(self, people_count, feature, now):
        """영상 한 장의 결과를 더한다. feature는 사람이 한 명일 때만 있다."""
        if self.started is None:
            self.started = now
        if people_count > 1:  # 누가 이용객인지 알 수 없으므로 바로 실패로 끝낸다
            self.result = False, '화면에 두 명 이상 있습니다. 이용객 한 명만 서 주세요'
            return
        if people_count == 1:
            self.features.append(feature)
        if len(self.features) >= self.need:
            self.result = True, f'이용객을 등록했습니다({self.need}장)'
        elif now - self.started > self.timeout_sec:
            self.result = False, f'사람이 잘 보이지 않습니다({len(self.features)}/{self.need}장)'


class GuestMemory:
    """등록한 이용객의 특징을 기억한다. 안내가 끝나면 통째로 버린다."""

    def __init__(self, features):
        """features: 등록할 때 모은 특징 여러 장."""
        self.features = np.array(features)

    def likeness(self, feature):
        """등록한 이용객과 닮은 정도를 잰다. 1에 가까울수록 닮았다."""
        # 특징은 모두 길이가 1이라, 두 특징을 곱해서 더하면(@) 그대로 닮은 정도가 된다.
        scores = self.features @ feature
        # 가장 닮은 몇 장만 평균 낸다. 모두 평균 내면 뒷모습이 앞모습 사진과도 비교돼 점수가 떨어진다.
        return float(np.sort(scores)[-BEST_COUNT:].mean())


def overlap(a, b):
    """두 상자가 겹친 정도. 똑같으면 1, 안 겹치면 0."""
    width = min(a[2], b[2]) - max(a[0], b[0])  # 겹친 부분의 가로
    height = min(a[3], b[3]) - max(a[1], b[1])  # 겹친 부분의 세로
    if width <= 0 or height <= 0:
        return 0.0
    both = width * height
    # 겹친 넓이를 두 상자가 차지하는 전체 넓이로 나눈다.
    return both / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - both)


class GuestKeeper:
    """화면에 혼자 계속 이어져 보이면 닮지 않아도 같은 이용객으로 보고, 바뀐 모습을 더 배운다.

    안내 중 겉옷을 벗으면 닮은 정도만으로는 못 알아보기 때문에 넣었다.
    다른 사람을 배우면 그 사람을 따라가게 되므로 조건을 좁게 둔다.
    두 명 이상 보이거나, 끊기거나, 화면 옆 끝에 닿으면 이어 보기를 멈추고 닮은 정도로만 판단한다.
    """

    EDGE = 0.02  # 화면 너비의 2%. 이보다 옆 끝에 가까우면 나가는 사람과 들어오는 사람이 바뀔 수 있다
    LOWER = 0.1  # 닮은 정도가 기준 + 0.1보다 낮아졌을 때만 배운다. 그대로인 모습은 배울 필요가 없다

    def __init__(self, memory, limit, gap_sec, min_overlap, sure_count, learn_after_sec, learn_every_sec, learn_max):
        """기준값을 받는다. 모두 follow.yaml에 있다."""
        self.memory = memory
        self.first = memory.features  # 처음 등록한 특징. 안내가 끝날 때까지 지우지 않는다
        self.limit = limit  # 이보다 닮으면 이용객
        self.gap_sec = gap_sec  # 이보다 오래 끊기면 이어 보지 않는다
        self.min_overlap = min_overlap  # 앞 상자와 이만큼은 겹쳐야 같은 사람으로 이어 본다
        self.sure_count = sure_count  # 먼저 이만큼 닮은 것으로 확인돼야 닮지 않은 장을 이어 본다
        self.learn_after_sec = learn_after_sec  # 혼자 이만큼 이어져야 배우기 시작한다
        self.learn_every_sec = learn_every_sec  # 배우는 간격
        self.learn_max = learn_max  # 더 배울 수 있는 장수
        self.learned = []  # 안내 중에 더 배운 특징
        self.bbox = None  # 이어 보고 있는 상자. 이어 보지 않으면 None
        self.looks = 0  # 이어 보는 동안 닮은 것으로 확인된 장수
        self.seen = self.since = self.last_learn = None  # 마지막으로 본 때, 이어 보기 시작한 때, 마지막으로 배운 때

    def keep(self, people, features, width, now):
        """닮은 사람이 없을 때 이어 볼 이용객을 돌려준다. 없으면 None. likeness는 미리 채워져 있어야 한다."""
        if not people:  # 잠깐 놓친 것일 수 있다. 오래 끊겼는지는 다음에 보일 때 확인한다
            return None
        person = people[0]
        look = max(p.likeness for p in people) >= self.limit
        edge = width * self.EDGE
        alone = len(people) == 1 and person.bbox[0] > edge and person.bbox[2] < width - edge
        linked = (alone and self.bbox is not None and now - self.seen <= self.gap_sec
                  and overlap(person.bbox, self.bbox) >= self.min_overlap)
        # 우연히 한 장만 닮게 나온 다른 사람을 이어 보지 않도록, 충분히 확인된 뒤에만 닮지 않은 장을 인정한다.
        sure = linked and self.looks >= self.sure_count
        if not alone or not (look or sure):  # 다른 사람이 보이거나 확실하지 않으면 그만둔다
            self.bbox = None
            return None
        if not linked:  # 새로 이어 보기 시작한다
            self.since, self.looks = now, 0
        self.looks += look
        self.bbox, self.seen = person.bbox, now
        self._learn(person.likeness, features[0], now)
        return person

    def _learn(self, likeness, feature, now):
        """모습이 달라졌을 때만 지금 모습을 더한다. 가득 차면 먼저 배운 것부터 버린다."""
        if likeness >= self.limit + self.LOWER or self.looks < self.sure_count:
            return
        if now - self.since < self.learn_after_sec:
            return
        if self.last_learn is not None and now - self.last_learn < self.learn_every_sec:
            return
        self.last_learn = now
        self.learned = (self.learned + [feature])[-self.learn_max:]
        self.memory.features = np.concatenate([self.first, np.array(self.learned)])
