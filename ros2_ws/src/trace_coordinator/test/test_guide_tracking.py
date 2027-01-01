"""ROS 없는 GUIDE 입력 계약 시험. 액션 및 정지는 별도 FAKE 통합 시험 범위다."""

from dataclasses import replace

from trace_coordinator.guide_tracking import GuideTracking, TrackingSample


# 촬영·추론 시각이 같은 결정적 합성 영상이다.
def sample(seq, stamp, **changes):
    return replace(
        TrackingSample('session', seq, stamp, stamp, stamp, True, True, True,
                       True, 'person', True, True),
        **changes,
    )


# 짧은 가림에서 대기하고, 지속 유실 뒤 동일 대상과 새 프레임에서만 안정화한다.
def test_loss_and_reacquisition():
    tracking = GuideTracking(1, 0.5, 0.5, 3)
    assert tracking.authorize(9.5, 9.5)
    assert tracking.accept(sample(1, 10), 10, 10)
    assert tracking.accept(sample(2, 10.6), 10.6, 10.6)
    assert tracking.ready(10.6, 10.6)
    tracking.subject = 'person'
    tracking.accept(sample(3, 11, visible=False), 11, 11)
    assert not tracking.should_pause(11.2, 11.2)
    assert tracking.should_pause(11.6, 11.6)
    tracking.accept(sample(4, 11.7, subject='other'), 11.7, 11.7)
    assert not tracking.ready(11.7, 11.7)
    tracking.accept(sample(5, 12, same_subject=False), 12, 12)
    assert not tracking.ready(12, 12)
    tracking.accept(sample(6, 12.1), 12.1, 12.1)
    assert not tracking.ready(12.7, 12.7)  # 한 프레임을 오래 보존해도 안정화 불가
    tracking.accept(sample(7, 12.8), 12.8, 12.8)
    assert tracking.ready(12.8, 12.8)


# 장기 유실 이후 새 입력이 들어와도 미션 재개 차단을 유지한다.
def test_long_loss_requires_intervention():
    tracking = GuideTracking(1, 0.5, 0.5, 3)
    assert tracking.authorize(9.5, 9.5)
    tracking.accept(sample(1, 10, visible=False), 10, 10)
    tracking.accept(sample(2, 13.1, visible=False), 13.1, 13.1)
    tracking.latch_long_loss(13.1)
    tracking.accept(sample(3, 13.2), 13.2, 13.2)
    tracking.accept(sample(4, 13.9), 13.9, 13.9)
    assert not tracking.ready(13.9, 13.9)
    tracking.reset()
    assert tracking.sample is None and not tracking.failure and not tracking.subject


# 중복, 역순, 다른 세션, 과거 프레임의 재사용이 수신 만료를 지우지 않는다.
def test_order_and_freshness():
    tracking = GuideTracking(1, 0.5, 0.5, 3)
    assert tracking.authorize(9.5, 9.5)
    assert tracking.accept(sample(4, 10), 10, 10)
    for invalid in (sample(4, 10.4), sample(3, 10.4), sample(5, 10.4, session='old'),
                    sample(6, 8), sample(7, 12)):
        assert not tracking.accept(invalid, 10.5, 10.5)
    assert tracking.holds(11.1, 11.1) == ['추적 상태 수신 중단']
    assert tracking.accept(sample(8, 11.2, capture=8), 11.2, 11.2)
    assert tracking.should_pause(11.2, 11.2)


# 스트림·추론·유실은 별개의 판정이다.
def test_stream_and_inference_hold_without_loss_grace():
    tracking = GuideTracking(1, 0.5, 0.5, 3)
    assert tracking.authorize(9.5, 9.5)
    tracking.accept(sample(1, 10, stream_ok=False), 10, 10)
    assert tracking.holds(10, 10) == ['후방 카메라·스트림 장애']
    assert tracking.should_pause(10, 10)
    tracking.accept(sample(2, 10.1, inference_ok=False), 10.1, 10.1)
    assert tracking.holds(10.1, 10.1) == ['후방 추론 장애']

# 앞선 추적 및 인증 이후에 재전송된 과거 프레임으로는 출발할 수 없다.
def test_authorization_precedes_subject_acquisition():
    tracking = GuideTracking(1, 0.5, 0.5, 3)
    assert not tracking.accept(sample(1, 10), 10, 10)
    assert not tracking.authorize(8, 10)
    assert tracking.authorize(10, 10)
    assert not tracking.authorize(10.1, 10.1)
    assert tracking.accept(sample(2, 10.2, capture=9.9), 10.2, 10.2)
    assert not tracking.ready(10.2, 10.2)
    tracking.reset()
    assert tracking.authorized_at is None
    assert not tracking.accept(sample(3, 10.4), 10.4, 10.4)
