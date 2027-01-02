"""갈래의 판단만 시험한다. 로봇, GPU, ROS가 필요 없다."""
from types import SimpleNamespace as Fake

from trace_perception.item.map_area import MapArea
from trace_perception.item.mode_logic import CandidateFilter, GuardBranch, Item, PatrolBranch, RequestBranch


def item(x, y, label='bag', score=0.9, distance=1.5):
    """시험용 물품 하나를 만든다."""
    return Item(label, score, (0, 0, 10, 10), (x, y, 0.0), distance)


def one_frame():
    """한 장만 보여도 인정한다. 5장 중 3장과 상관없는 판단을 시험할 때 쓴다."""
    return CandidateFilter(1, 1, 0.6, 0.7, 2.5)


def test_three_of_five_ignores_short_mistakes():
    """최근 5장 중 3장이 되어야 보내고, 띄엄띄엄 보인 것은 보내지 않는다."""
    branch = RequestBranch(['bag'], 0.6, CandidateFilter(3, 5, 0.6, 0.7, 2.5))
    seen = [item(1, 1)]
    frames = [seen, [], [], seen, [], seen, seen]  # 7번째에서야 최근 5장 중 3장이 된다
    assert [len(branch.handle(frame, t).reports) for t, frame in enumerate(frames)] == [0, 0, 0, 0, 0, 0, 1]


def test_candidates_need_same_name_and_place():
    """이름이나 자리가 다르면 같은 물품으로 세지 않는다."""
    candidates = CandidateFilter(3, 5, 0.6, 0.7, 2.5)
    no_position = Item('bag', 0.9, (0, 0, 10, 10), None)
    for found in (item(1, 1), item(1, 1, 'laptop'), item(3, 1), no_position, item(1.2, 1)):
        assert candidates.confirm([found]) == []
    # 한 장에 같은 물품 상자가 두 개여도 한 장으로 센다
    candidates = CandidateFilter(2, 5, 0.6, 0.7, 2.5)
    assert candidates.confirm([item(1, 1), item(1.1, 1)]) == []


def test_distance_limits_include_both_ends():
    """0.7m와 2.5m는 인정하고 그 밖은 뺀다."""
    distances = [0.6, 0.7, 1.5, 2.5, 2.6]
    passed = [d for d in distances if one_frame().confirm([item(1, 1, distance=d)])]
    assert passed == [0.7, 1.5, 2.5]


def test_guard_does_not_use_distance_limits():
    """지키기에서는 0.5m처럼 가까워도 보이는 것으로 본다."""
    branch = guard()
    alerts = [t for t in range(12) if branch.handle([item(1, 1, distance=0.5)], t).missing_sec is not None]
    assert alerts == []


def test_patrol_sends_same_item_once():
    """순찰은 같은 물품을 한 번만 보낸다."""
    branch = PatrolBranch(['bag'], 0.6, one_frame())
    assert len(branch.handle([item(1, 1)], 0).reports) == 1
    assert branch.handle([item(1.3, 1)], 1).reports == []  # 30cm 옆은 같은 물품
    assert len(branch.handle([item(2, 1)], 2).reports) == 1  # 1m 옆은 다른 물품
    assert len(branch.handle([item(1, 1, 'laptop')], 3).reports) == 1  # 이름이 다르면 다른 물품


def test_search_sends_best_one_and_finishes():
    """탐색은 점수가 가장 높은 하나만 보내고 끝낸다."""
    decision = RequestBranch(['bag'], 0.6, one_frame()).handle([item(1, 1, score=0.5), item(3, 1, score=0.8)], 0)
    assert decision.finished and [i.confidence for i in decision.reports] == [0.8]


def test_search_skips_rejected_and_unlocated():
    """'아니요'를 받은 위치와 좌표를 못 구한 물품은 보내지 않는다."""
    branch = RequestBranch(['bag'], 0.6, one_frame(), rejected=[(1, 1)])
    no_position = Item('bag', 0.9, (0, 0, 10, 10), None)
    decision = branch.handle([item(1.5, 1), no_position], 0)
    assert decision.reports == [] and not decision.finished


def test_spot_verify_needs_target_position():
    """재확인은 정해 준 위치 근처의 물품만 보낸다."""
    branch = RequestBranch(['bag'], 0.6, one_frame(), target=(5, 5))
    assert branch.handle([item(1, 1)], 0).reports == []
    assert len(branch.handle([item(5.2, 5)], 1).reports) == 1


def guard():
    """(1, 1)에 있는 가방을 지키는 갈래를 만든다."""
    return GuardBranch(['bag'], (1, 1), 0.5, 5.0, 3.0)


def test_guard_alerts_once_after_five_seconds():
    """5초 넘게 안 보이면 한 번만 알린다."""
    branch = guard()
    alerts = [t for t in range(12) if branch.handle([], t).missing_sec is not None]
    assert alerts == [6]  # 5초를 '넘은' 첫 영상에서 한 번


def test_guard_resets_when_seen_and_ignores_camera_gap():
    """다시 보이면 0초부터 세고, 영상이 끊긴 동안은 세지 않는다."""
    branch = guard()
    for t in range(5):
        branch.handle([], t)
    branch.handle([item(1.2, 1)], 5)
    assert branch.missing_sec == 0
    branch.handle([], 6)
    branch.handle([], 60)  # 54초 동안 영상이 끊김
    assert branch.missing_sec == 1


def test_guard_counts_item_moved_away_as_missing():
    """물품이 다른 곳으로 옮겨지면 안 보이는 것으로 센다."""
    branch = guard()
    alerts = [t for t in range(8) if branch.handle([item(3, 1)], t).missing_sec is not None]
    assert alerts == [6]


def test_guard_tells_when_seen_again_and_alerts_twice():
    """다시 보이면 알리고, 또 사라지면 또 알린다."""
    branch, seen = guard(), [item(1, 1)]
    scene = [[]] * 8 + [seen] * 3 + [[]] * 8
    told = [(t, 'missing' if d.missing_sec is not None else 'again') for t, frame in enumerate(scene)
            if (d := branch.handle(frame, t)).missing_sec is not None or d.found_again]
    assert told == [(6, 'missing'), (8, 'again'), (16, 'missing')]


def small_map():
    """벽으로 둘러싸인 1m x 1m 방. 방 안쪽은 (0.3, 0.3)부터 (1.3, 1.3)까지이고, 벽 밖은 모르는 곳이다."""
    size = 16  # 한 칸 0.1m
    cells = [[-1] * size for _ in range(size)]
    for row in range(2, 14):
        for column in range(2, 14):
            cells[row][column] = 100 if row in (2, 13) or column in (2, 13) else 0
    cells[0][0] = 0  # 벽 밖에 점처럼 찍힌 바닥
    origin = Fake(position=Fake(x=0.0, y=0.0))
    return Fake(info=Fake(height=size, width=size, resolution=0.1, origin=origin), data=sum(cells, []))


def test_items_outside_map_are_ignored():
    """지도 안의 물품은 남기고 벽 너머와 지도 바깥의 물품은 뺀다."""
    area = MapArea(0.15)
    candidates = CandidateFilter(1, 1, 0.6, 0.7, 2.5, area.contains)
    assert candidates.confirm([item(5, 5)])  # 지도를 받기 전에는 거르지 않는다
    area.set_map(small_map())
    assert candidates.confirm([item(0.8, 0.8)])  # 방 한가운데
    assert candidates.confirm([item(1.35, 0.8)])  # 벽에 붙여 둔 물건. 위치가 벽 위로 5cm 틀림
    for x, y in ((1.55, 0.8), (0.05, 0.05), (5, 5), (-1, 0.8)):
        assert candidates.confirm([item(x, y)]) == []
