"""시간이 다시 일치해도 역행 차단이 해제되지 않는지 독립 시계로 확인한다."""

from types import SimpleNamespace

import pytest

from trace_storage.safety_clock import SafetyClock


def test_unobserved_rewind_detected_by_steady_delta(tmp_path):
    """두 콜백 사이에 역행해 숫자는 증가했지만 실제 진행이 부족한 경우를 검사한다."""
    state = tmp_path / 'clock.sqlite3'
    steady = SimpleNamespace(now=1_000_000_000)
    guard = SafetyClock(state, steady_ns=lambda: steady.now)
    assert guard.observe(100_000_000_000)
    steady.now += 500_000_000  # 단조 시각은 500 ms, ROS 시각은 100 ms만 증가
    assert not guard.observe(100_100_000_000)
    reopened = SafetyClock(state, steady_ns=lambda: steady.now)
    assert not reopened.observe(100_500_000_000)  # 원래 오프셋을 되찾아도 미확인 구간은 남는다.


def test_continuous_clock_survives_process_restart(tmp_path):
    """시각 변화가 없는 재시작은 신선한 관측을 계속 검증한다."""
    state = tmp_path / 'clock.sqlite3'
    guard = SafetyClock(state, steady_ns=lambda: 1_000_000_000)
    assert guard.observe(100_000_000_000)
    reopened = SafetyClock(state, steady_ns=lambda: 2_000_000_000)
    assert reopened.observe(101_000_000_000)


@pytest.mark.parametrize('started', [False, True])
def test_invalid_origin_is_latched(started):
    """초기 미설정 상태나 유효 구간 뒤 원점 복귀를 자동으로 정상화하지 않는다."""
    guard = SafetyClock(steady_ns=lambda: 1_000_000_000)
    if started:
        assert guard.observe(100_000_000_000)
    assert not guard.observe(0)
    assert not guard.observe(100_020_000_000)
