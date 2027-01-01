"""GUIDE 한 미션의 입력 순서, 대상 동일성, 이동 보류를 판정한다."""

from dataclasses import dataclass


# ROS 없이 시험할 수 있는 추적 입력이다. 시각은 관제와 동기화된 ROS 초다.
@dataclass(frozen=True)
class TrackingSample:
    session: str
    sequence: int
    stamp: float
    capture: float
    inference: float
    active: bool
    stream_ok: bool
    inference_ok: bool
    selected: bool
    subject: str
    visible: bool
    same_subject: bool


# 관제 잠금 안에서만 접근한다. 단조 시간으로 보류 및 재획득 지속시간을 계산한다.
class GuideTracking:
    def __init__(self, freshness, loss_delay, stable_delay, long_loss):
        self.freshness = freshness
        self.loss_delay = loss_delay
        self.stable_delay = stable_delay
        self.long_loss = long_loss
        self.reset()

    # 종료와 다음 미션 사이에 추적 세션 및 응답 상태를 초기화한다.
    def reset(self):
        self.authorized_at = None
        self.sample = None
        self.received = None
        self.subject = ''
        self.loss_since = None
        self.good_since = None
        self.good_capture = None
        self.paused = False
        self.pause_ack = None
        self.failure = ''

    # 현재 출발 대기의 첫 인증 성공 시각만 기록한다.
    def authorize(self, stamp, now):
        if self.authorized_at is not None or not 0 <= now - stamp <= self.freshness:
            return False
        self.authorized_at = stamp
        return True

    # 현재 세션의 신선하고 순서가 증가한 상태만 채택한다.
    # 건강 오류도 유효한 상태이며, 프레임 시각 검사는 이동 허가에서 별도로 한다.
    def accept(self, sample, now, ros_now):
        if (
            self.authorized_at is None or sample.stamp <= self.authorized_at
            or not sample.session or not 0 <= ros_now - sample.stamp <= self.freshness
        ):
            return False
        if self.sample is not None and (
            sample.session != self.sample.session
            or sample.sequence <= self.sample.sequence
            or sample.stamp <= self.sample.stamp
        ):
            return False
        if self.sample is not None and self.sample.subject != sample.subject:
            self.good_since = None  # 최초 지정 후보가 바뀌면 안정화 시간도 새로 잰다.
        self.sample = sample
        self.received = now
        self.holds(now, ros_now)
        return True

    # 후방 상태의 장애 및 대상 상태를 판정한다. 기존 관제 장애는 호출자가 함께 검사한다.
    def holds(self, now, ros_now):
        sample = self.sample
        issues = []
        if sample is None or now - self.received > self.freshness:
            issues.append('추적 상태 수신 중단')
        elif not 0 <= ros_now - sample.stamp <= self.freshness:
            issues.append('추적 상태 시각 만료')
        elif not sample.active or not sample.stream_ok:
            issues.append('후방 카메라·스트림 장애')
        elif not sample.inference_ok:
            issues.append('후방 추론 장애')
        elif not self.authorized_at < sample.capture <= sample.inference <= sample.stamp or (
            ros_now - sample.capture > self.freshness
        ):
            issues.append('후방 영상 시각 만료')

        if issues:
            self.good_since = None
            return issues

        # 토큰이 같아도 Vision의 명시적인 동일성 확인을 요구한다.
        visible = (
            sample.selected and bool(sample.subject) and sample.visible and sample.same_subject
            and (not self.subject or sample.subject == self.subject)
        )
        if not visible:
            self.good_since = None
            if self.loss_since is None:
                self.loss_since = now
            return ['안내 이용객 유실']

        if self.good_since is None:
            self.good_since = now
            self.good_capture = sample.capture
        self.loss_since = None
        return []

    # 초기 출발과 정지 후 재개에서 신선한 연속 추적을 요구한다.
    def ready(self, now, ros_now):
        return (
            not self.failure and not self.holds(now, ros_now)
            and now - self.good_since >= self.stable_delay
            and self.sample.capture - self.good_capture >= self.stable_delay
        )

    # 순간 미검출만 유예한다. 상태·카메라·추론 장애는 즉시 보류한다.
    def should_pause(self, now, ros_now):
        issues = self.holds(now, ros_now)
        if issues == ['안내 이용객 유실']:
            return now - self.loss_since >= self.loss_delay
        return bool(issues)

    # 장기 유실은 관리자 확인 전까지 해제하지 않는 보류로 확정한다.
    def latch_long_loss(self, now):
        if self.loss_since is not None and now - self.loss_since >= self.long_loss:
            self.failure = '장기 이용객 유실. 안내를 중단하고 다시 요청해 주세요.'
