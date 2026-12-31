# 고정된 시험 시계와 입력 수치로 거리·좌표 안정화의 유효성 및 이력 수명을 확인한다.
from math import dist

import pytest

from stabilization import MeasurementStabilizer


def observe(stabilizer, stamp, *, x=2., robot="robot1", item="box"):
    return stabilizer.update(robot, item, capture_stamp_ns=stamp, distance_m=x,
                             map_xyz_m=(x, -x, .5))


def test_moving_median_preserves_raw_values_and_reduces_map_error():
    # 합성 자료의 극단값을 원본에서 확인할 수 있고 안정화 좌표의 오차는 줄어드는지 비교한다.
    stabilizer = MeasurementStabilizer(clock=lambda: 0.)
    reference = (2., -2., .5)
    values = (2., 2.1, 1.9, 2., 1000.)
    results = [observe(stabilizer, i, x=x) for i, x in enumerate(values, 1)]
    assert [result.status for result in results] == ["warming_up"] * 2 + ["stable"] * 3
    assert results[1].stable_map_xyz_m is None
    assert not results[1].has_min_samples
    last = results[-1]
    assert last.has_min_samples
    assert last.valid_samples == 5
    assert last.raw_distance_m == 1000.
    assert last.raw_map_xyz_m == (1000., -1000., .5)
    assert last.stable_distance_m == 2.
    assert last.stable_map_xyz_m == reference
    ready = results[2:]
    assert sum(dist(result.stable_map_xyz_m, reference) for result in ready) < sum(
        dist(result.raw_map_xyz_m, reference) for result in ready
    )


def test_full_window_switches_after_three_valid_observations_at_new_position():
    # 5개 창이 찼을 때 새 위치 측정 3개가 들어온 뒤 대표값이 이동하는지 확인한다.
    stabilizer = MeasurementStabilizer(clock=lambda: 0.)
    for stamp in range(1, 6):
        observe(stabilizer, stamp)
    moved = [observe(stabilizer, stamp, x=8.) for stamp in range(6, 10)]
    assert [result.valid_samples for result in moved] == [5] * 4
    assert [result.stable_distance_m for result in moved] == [2., 2., 8., 8.]
    assert [result.stable_map_xyz_m[0] for result in moved] == [2., 2., 8., 8.]


@pytest.mark.parametrize(("distance", "point"), [
    (None, None), (2., None), (float("nan"), (2., -2., .5)),
    (0., (2., -2., .5)), (2., (float("inf"), -2., .5)), (2., (2., -2.)),
])
def test_failed_observations_do_not_enter_history_or_yield_stabilized_output(distance, point):
    # 깊이 또는 Map 실패를 무시해 이전 이력은 지키고 이번 결과는 안정화하지 않는지 확인한다.
    import json
    from dataclasses import asdict

    stabilizer = MeasurementStabilizer(window_size=3, min_samples=2, clock=lambda: 0.)
    observe(stabilizer, 1)
    observe(stabilizer, 2)
    failed = stabilizer.update("robot1", "box", capture_stamp_ns=3, distance_m=distance,
                               map_xyz_m=point)
    assert failed.status == "invalid_measurement"
    assert failed.has_min_samples
    assert failed.valid_samples == 2
    assert failed.stable_distance_m is None
    assert failed.stable_map_xyz_m is None
    json.dumps(asdict(failed), allow_nan=False)  # 실패 응답의 원본 필드에도 NaN·Inf를 남기지 않는다.
    recovered = observe(stabilizer, 4, x=8.)
    assert recovered.valid_samples == 3
    assert recovered.stable_distance_m == 2.


def test_duplicate_and_out_of_order_depth_stamps_do_not_enter_history():
    # 중복 및 역순 촬영 시각이 유효 프레임 수를 늘리지 않는지 검증한다.
    stabilizer = MeasurementStabilizer(clock=lambda: 0.)
    observe(stabilizer, 2)
    for stamp in (2, 1):
        stale = observe(stabilizer, stamp, x=1000.)
        assert stale.status == "stale_measurement"
        assert stale.valid_samples == 1
        assert stale.stable_distance_m is None
    assert observe(stabilizer, 0).status == "invalid_measurement"
    assert observe(stabilizer, 3).valid_samples == 2


def test_histories_are_isolated_by_both_robot_and_object():
    # 같은 이름의 물품이나 로봇이 서로 다른 이력을 갖고 결과가 섞이지 않는지 확인한다.
    stabilizer = MeasurementStabilizer(window_size=3, min_samples=2, clock=lambda: 0.)
    cases = [("robot1", "box", 2.), ("robot1", "bag", 4.), ("robot2", "box", 8.)]
    for robot, item, x in cases:
        assert observe(stabilizer, 1, robot=robot, item=item, x=x).valid_samples == 1
    for robot, item, x in cases:
        result = observe(stabilizer, 2, robot=robot, item=item, x=x)
        assert result.valid_samples == 2
        assert result.stable_map_xyz_m == (x, -x, .5)


def test_expiration_and_scoped_and_global_reset():
    # 가상의 시간 경과로 만료를 재현하고 개별 초기화와 전체 초기화를 모두 확인한다.
    now = 0.
    stabilizer = MeasurementStabilizer(window_size=3, min_samples=2, max_age_s=2., clock=lambda: now)
    observe(stabilizer, 1)
    now = 1.
    assert observe(stabilizer, 2).status == "stable"
    now = 2.
    assert observe(stabilizer, 3).valid_samples == 2
    now = 4.
    assert observe(stabilizer, 4).status == "warming_up"
    observe(stabilizer, 1, item="bag")
    observe(stabilizer, 1, robot="robot2")

    stabilizer.reset(robot_id="robot1", object_id="box")
    assert observe(stabilizer, 1).valid_samples == 1
    assert observe(stabilizer, 2, item="bag").valid_samples == 2
    assert observe(stabilizer, 2, robot="robot2").valid_samples == 2

    stabilizer.reset()
    assert observe(stabilizer, 1, robot="robot2").valid_samples == 1


@pytest.mark.parametrize("options", [
    {"window_size": 0}, {"window_size": 2, "min_samples": 3},
    {"min_samples": True}, {"max_age_s": 0}, {"max_age_s": float("inf")},
])
def test_invalid_window_settings(options):
    # 표본 수가 맞지 않거나 만료 시간에 의미 없는 값을 넣으면 거부하는지 확인한다.
    with pytest.raises(ValueError):
        MeasurementStabilizer(**options)


# 유한한 큰 표본 두 개를 평균 낼 때도 안정화 출력은 표준 JSON으로 직렬화할 수 있어야 한다.
def test_large_finite_samples_do_not_overflow_even_median():
    import json
    from dataclasses import asdict

    stabilizer = MeasurementStabilizer(min_samples=2, clock=lambda: 0.)
    for stamp in (1, 2):
        result = stabilizer.update(
            "robot1", "box", capture_stamp_ns=stamp, distance_m=1e308,
            map_xyz_m=(1e308, -1e308, 0.),
        )
    assert result.stable_distance_m == 1e308
    assert result.stable_map_xyz_m == (1e308, -1e308, 0.)
    json.dumps(asdict(result), allow_nan=False)
