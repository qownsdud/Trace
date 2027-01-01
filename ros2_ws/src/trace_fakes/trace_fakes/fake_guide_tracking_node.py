"""카메라·모델 없이 제안된 GUIDE 추적 계약으로 상태를 발행한다."""

from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from trace_interfaces.msg import GuideKioskAuthorized, GuideTrackingStatus, MissionUiState

from trace_fakes.common import run_node


# 관제 상태에 맞춰 한 GUIDE 세션만 발행한다. 주행·물품 감지 명령은 보내지 않는다.
class FakeGuideTrackingNode(Node):
    def __init__(self, **kwargs):
        super().__init__('fake_guide_tracking_node', **kwargs)
        self.declare_parameter('mode', 'tracked')
        self.declare_parameter('override_mission_id', '')
        self.follow = None
        self.authorized = False
        self.sequence = 0
        self.previous = None
        self.outputs = {
            robot: self.create_publisher(GuideTrackingStatus, f'/{robot}/guide_tracking/status', 5)
            for robot in ('robot1', 'robot2')
        }
        self.create_subscription(
            MissionUiState, '/mission/ui_state', self.on_mission,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            GuideKioskAuthorized, '/ui/guide_kiosk_authorized', self.on_authorization, 5,
        )
        self.create_timer(0.1, self.publish_status)

    # 픽업 도착 때 시작하고, 현재 미션에서 같은 GUIDE 역할을 맡는 동안 유지한다.
    def on_mission(self, msg):
        guide = next((robot for robot in self.outputs
                      if getattr(msg, f'{robot}_role') == MissionUiState.ROLE_GUIDE), '')
        key = (msg.mission_id, guide)
        if self.follow is not None and (
            self.follow[:2] != key or msg.mission_result != MissionUiState.RESULT_NONE
        ):
            self.follow = None
            self.authorized = False
        if self.follow is None and all(key) and msg.waiting_departure_confirm:
            self.follow = (*key, uuid4().hex)
            self.sequence = 0
            self.previous = None

    # 같은 미션의 성공 이벤트를 받은 뒤에만 대상 지정 상태를 합성한다.
    def on_authorization(self, msg):
        if self.follow is not None and msg.mission_id == self.follow[0]:
            self.authorized = True

    # mode로 유실 기간·다른 대상·전송 오류·지연 및 중복을 주입한다.
    def publish_status(self):
        mode = self.get_parameter('mode').value
        if self.follow is None or not self.authorized or mode == 'silent':
            return
        mission, robot, session = self.follow
        if mode == 'duplicate':
            if self.previous is not None:
                self.outputs[robot].publish(self.previous)
            return
        msg = GuideTrackingStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.robot_id = robot
        msg.mission_id = self.get_parameter('override_mission_id').value or mission
        msg.session_id = session
        self.sequence += 1
        msg.sequence = 0 if mode == 'reverse' else self.sequence
        msg.active = True
        msg.stream_ok = mode != 'camera'
        msg.inference_ok = mode != 'inference'
        msg.subject_selected = True
        msg.subject_token = 'other' if mode == 'other' else 'selected'
        msg.subject_visible = mode != 'lost'
        msg.same_subject = mode not in ('lost', 'other')
        msg.capture_stamp = Time(nanoseconds=1).to_msg() if mode == 'stale' else msg.header.stamp
        msg.inference_stamp = msg.header.stamp
        msg.fault_reason = '' if mode == 'tracked' else mode
        self.outputs[robot].publish(msg)
        self.previous = msg


# 기존 가짜 노드 진입점 방식으로 실행한다.
def main(args=None):
    return run_node(FakeGuideTrackingNode, args)
