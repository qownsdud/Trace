"""안내 중 이용객 확인의 판단만 시험한다. 로봇, 웹캠, 모델이 필요 없다."""
import numpy as np
from trace_perception.follow.follow_calibrate import fit
from trace_perception.follow.follow_logic import (estimate_distance, FollowWatcher, GuestKeeper, GuestMemory,
                                                  Person, Registration)

HZ = 5


def changes(scene):
    """(초, 보임, 거리) 목록을 1초에 5장으로 흘려보내고, 상태가 바뀐 (시각, 상태)만 모은다."""
    watcher = FollowWatcher(lost_sec=3.0, back_sec=1.0, alert_sec=30.0, blink_sec=0.5,
                            far_m=3.0, near_m=2.5, far_sec=1.0)
    frames = [(seen, distance) for seconds, seen, distance in scene for _ in range(round(seconds * HZ))]
    state, found = 'GO', []
    for index, (seen, distance) in enumerate(frames):
        new = watcher.update(seen, distance, index / HZ)
        if new != state:
            found.append((index / HZ, new))
            state = new
    return found


def test_short_absence_does_not_stop():
    """잠깐 안 보이는 것으로는 멈추지 않는다."""
    assert changes([(5, True, 2.0), (2, False, None), (5, True, 2.0)]) == []


def test_lost_guest_stops_then_goes_again():
    """오래 안 보이면 멈추고, 돌아오면 다시 간다."""
    (stop, first), (go, second) = changes([(5, True, 2.0), (5, False, None), (5, True, 2.0)])
    assert (first, second) == ('STOP', 'GO')
    assert 7.8 < stop <= 8.2 and 11.0 <= go <= 11.2  # 4.8초에 마지막으로 보임, 10초에 돌아옴


def test_long_absence_alerts():
    """아주 오래 안 보이면 알린다."""
    found = changes([(2, True, 2.0), (35, False, None), (3, True, 2.0)])
    assert [state for _, state in found] == ['STOP', 'ALERT', 'GO']


def test_far_guest_stops_and_must_come_near():
    """멀어지면 멈추고, 충분히 가까이 와야 다시 간다."""
    (stop, first), (go, second) = changes([(5, True, 2.0), (5, True, 3.5), (5, True, 2.8), (5, True, 2.0)])
    assert (first, second) == ('STOP', 'GO')
    assert 6.0 < stop <= 6.4 and 16.0 <= go <= 16.2  # 2.8m에서는 아직 출발하지 않는다


def test_one_or_two_wrong_distances_are_ignored():
    """거리를 한두 번 잘못 잰 것으로는 멈추지 않는다."""
    assert changes([(5, True, 2.0), (0.4, True, 9.0), (5, True, 2.0), (0.4, True, 9.0), (5, True, 2.0)]) == []


def test_unknown_distance_uses_only_visibility():
    """거리를 모르면 보이는지만 보고 판단한다."""
    assert changes([(10, True, None)]) == []


def test_brief_glimpse_does_not_restart():
    """잠깐 스친 것으로는 다시 출발하지 않는다."""
    assert changes([(2, True, 2.0), (5, False, None), (0.4, True, 2.0), (5, False, None)])[-1][1] == 'STOP'


def test_registration_needs_exactly_one_person():
    """등록은 한 명만 보일 때 성공한다."""
    ok = Registration(need=3, timeout_sec=10)
    for now in range(3):
        ok.add(1, np.ones(2), now)
    assert ok.result[0] and len(ok.features) == 3
    two = Registration(need=3, timeout_sec=10)
    two.add(2, None, 0)
    assert two.result[0] is False
    nobody = Registration(need=3, timeout_sec=10)
    nobody.add(0, None, 5)  # 첫 영상이 온 5초부터 센다
    nobody.add(0, None, 15)
    assert nobody.result is None
    nobody.add(0, None, 15.1)
    assert nobody.result[0] is False


def test_likeness_uses_best_views_not_the_mixed_average():
    """닮은 정도는 가장 닮은 몇 장으로 잰다."""
    front, back = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    memory = GuestMemory([front] * 5 + [back] * 5)
    assert memory.likeness(back) > 0.99  # 평균과 비교했다면 약 0.71


def test_distance_from_calibration():
    """환산값을 구해 거리를 되돌리면 실제와 맞는다."""
    slope, offset, error = fit([0.9, 0.45, 0.3], [1.0, 2.0, 3.0])
    assert error < 0.01
    assert abs(estimate_distance((0, 100, 50, 324), 480, 'height', slope, offset) - 0.9 * 480 / 224) < 0.02
    assert estimate_distance((0, 100, 50, 324), 480, 'height', 0.0, 0.0) is None


def angle(degree):
    """닮은 정도가 정해진 특징을 만든다. 0도는 등록한 모습, 85도는 전혀 다른 모습이다."""
    return np.array([np.cos(np.radians(degree)), np.sin(np.radians(degree))])


def watch(keeper, start, count, looks):
    """사람마다 (왼쪽 위치, 각도)를 받아 여러 장을 보여 주고, 이용객으로 본 장수와 끝난 때를 돌려준다."""
    found = 0
    for index in range(count):
        people = [Person((x, 50, x + 150, 450), 0.9) for x, _ in looks]
        features = [angle(degree) for _, degree in looks]
        for person, feature in zip(people, features):
            person.likeness = keeper.memory.likeness(feature)
        kept = keeper.keep(people, features, 640, start + index * 0.2)
        found += kept is not None or any(person.likeness >= keeper.limit for person in people)
    return found, start + count * 0.2


def make_keeper():
    """0도 모습으로 등록하고 3초 동안 본 상태를 만든다."""
    keeper = GuestKeeper(GuestMemory([angle(0)] * 10), 0.45, 0.5, 0.3, 5, 2.0, 1.0, 10)
    return keeper, watch(keeper, 0.0, 15, [(200, 0)])[1]


def test_keeper_follows_clothes_change_and_remembers():
    """보이는 동안 옷이 바뀌어도 이어 보고, 나갔다 들어와도 새 모습을 알아본다."""
    keeper, now = make_keeper()
    found, now = watch(keeper, now, 25, [(200, 85)])
    assert found == 25
    assert keeper.memory.likeness(angle(85)) >= 0.45
    assert watch(keeper, now + 5.0, 5, [(200, 85)])[0] == 5


def test_keeper_does_not_take_another_person():
    """나간 뒤 들어온 사람, 함께 있다 남은 사람, 화면 끝에서 바뀐 사람을 이용객으로 보지 않는다."""
    keeper, now = make_keeper()
    assert watch(keeper, now + 5.0, 20, [(200, 85)])[0] == 0
    keeper, now = make_keeper()
    now = watch(keeper, now, 5, [(200, 0), (260, 85)])[1]
    assert watch(keeper, now, 20, [(230, 85)])[0] == 0
    keeper, now = make_keeper()
    now = watch(keeper, now, 3, [(485, 0)])[1]
    assert watch(keeper, now, 20, [(480, 85)])[0] == 0
    assert keeper.learned == []


def test_one_lucky_frame_does_not_start_keeping():
    """다른 사람이 우연히 한 장만 닮게 나와도 이어 보거나 배우지 않는다."""
    keeper, now = make_keeper()
    now = watch(keeper, now + 5.0, 1, [(200, 60)])[1]
    assert watch(keeper, now, 40, [(200, 85)])[0] == 0
    assert keeper.learned == []
