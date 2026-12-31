"""갈래의 판단만 시험한다. 로봇, GPU, ROS가 필요 없다."""
from trace_perception.mode_logic import GuardBranch, Item, PatrolBranch, RequestBranch


def item(x, y, label='bag', score=0.9):
    return Item(label, score, (0, 0, 10, 10), (x, y, 0.0))


def test_patrol_sends_same_item_once():
    branch = PatrolBranch(['bag'], 0.6)
    assert len(branch.handle([item(1, 1)], 0).reports) == 1
    assert branch.handle([item(1.3, 1)], 1).reports == []  # 30cm 옆은 같은 물품
    assert len(branch.handle([item(2, 1)], 2).reports) == 1  # 1m 옆은 다른 물품
    assert len(branch.handle([item(1, 1, 'laptop')], 3).reports) == 1  # 이름이 다르면 다른 물품


def test_search_sends_best_one_and_finishes():
    decision = RequestBranch(['bag'], 0.6).handle([item(1, 1, score=0.5), item(3, 1, score=0.8)], 0)
    assert decision.finished and [i.confidence for i in decision.reports] == [0.8]


def test_search_skips_rejected_and_unlocated():
    branch = RequestBranch(['bag'], 0.6, rejected=[(1, 1)])
    no_position = Item('bag', 0.9, (0, 0, 10, 10), None)
    decision = branch.handle([item(1.5, 1), no_position], 0)
    assert decision.reports == [] and not decision.finished


def test_spot_verify_needs_target_position():
    branch = RequestBranch(['bag'], 0.6, target=(5, 5))
    assert branch.handle([item(1, 1)], 0).reports == []
    assert len(branch.handle([item(5.2, 5)], 1).reports) == 1


def guard():
    return GuardBranch(['bag'], (1, 1), 0.5, 5.0, 3.0)


def test_guard_alerts_once_after_five_seconds():
    branch = guard()
    alerts = [t for t in range(12) if branch.handle([], t).missing_sec is not None]
    assert alerts == [6]  # 5초를 '넘은' 첫 영상에서 한 번


def test_guard_resets_when_seen_and_ignores_camera_gap():
    branch = guard()
    for t in range(5):
        branch.handle([], t)
    branch.handle([item(1.2, 1)], 5)
    assert branch.missing_sec == 0
    branch.handle([], 6)
    branch.handle([], 60)  # 54초 동안 영상이 끊김
    assert branch.missing_sec == 1


def test_guard_counts_item_moved_away_as_missing():
    branch = guard()
    alerts = [t for t in range(8) if branch.handle([item(3, 1)], t).missing_sec is not None]
    assert alerts == [6]
