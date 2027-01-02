"""관제에 이용객 추적 상태를 알린다(GuideTrackingStatus). 관제와 연결해 쓸 때만 켠다(guide:=true).

순서: 관제가 이 로봇을 안내 로봇으로 정함 → 키오스크에서 본인 확인 → 이용객 등록 → 안내가 끝날 때까지 상태를 보냄
GO, STOP이 아니라 '보이는지, 같은 사람인지'만 보낸다. 시간을 재고 로봇을 멈추는 일은 관제가 한다.
"""
import time
from uuid import uuid4

from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from trace_interfaces.msg import GuideKioskAuthorized, GuideTrackingStatus, MissionUiState

SEND_SEC = 0.2  # 관제는 1초 동안 소식이 없으면 로봇을 멈춘다. 몇 번 놓쳐도 되게 1초에 5번 보낸다
SILENT_SEC = 10.0  # 관제가 이만큼 조용하면 꺼진 것으로 보고 이용객 정보를 지운다


class GuideReporter:
    """안내 한 번을 세션 하나로 관리하고, 그동안 상태를 보낸다."""

    def __init__(self, node, robot_id, get_facts, start, stop, group):
        """get_facts: 지금 상태를 사전으로 주는 함수, start: 등록 시작, stop: 이용객 정보 지우기, group: 콜백 묶음."""
        self.node, self.robot_id = node, robot_id
        self.get_facts, self.start, self.stop = get_facts, start, stop
        self.mission = ''  # 지금 안내 중인 임무. 안내가 없으면 빈 글자
        self.session = ''  # 이번 안내의 번호. 안내하는 동안 바뀌면 안 된다
        self.authorized = False  # 키오스크에서 본인 확인이 끝났는지
        self.sequence = 0  # 보낼 때마다 1씩 커진다. 관제가 늦게 온 옛 상태를 버리는 데 쓴다
        self.heard = 0.0  # 관제의 소식을 마지막으로 들은 때
        self.publisher = node.create_publisher(GuideTrackingStatus, 'guide_tracking/status', 5)
        # 관제가 먼저 보낸 마지막 상태도 받도록 보내는 쪽과 같은 설정(TRANSIENT_LOCAL)을 쓴다.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(MissionUiState, '/mission/ui_state', self.on_mission, latched, callback_group=group)
        node.create_subscription(GuideKioskAuthorized, '/ui/guide_kiosk_authorized', self.on_authorized, 5,
                                 callback_group=group)
        node.create_timer(SEND_SEC, self.send, callback_group=group)

    def on_mission(self, message):
        """관제의 임무 상태를 보고 안내를 시작하거나 끝낸다."""
        self.heard = time.monotonic()
        guiding = getattr(message, f'{self.robot_id}_role', None) == MissionUiState.ROLE_GUIDE
        running = message.mission_result == MissionUiState.RESULT_NONE
        # 임무가 바뀌었거나, 끝났거나, 이 로봇이 더는 안내 로봇이 아니면 끝낸다.
        if self.mission and (message.mission_id != self.mission or not guiding or not running):
            self.end('안내가 끝났습니다')
        # 이용객 앞에 도착해 출발 확인을 기다리는 때부터 안내 한 번이 시작된다.
        if not self.mission and message.mission_id and guiding and running and message.waiting_departure_confirm:
            self.mission, self.session = message.mission_id, uuid4().hex
            self.sequence, self.authorized = 0, False
            self.node.get_logger().info(f'안내 준비: 임무 {self.mission}. 키오스크 본인 확인을 기다립니다')

    def on_authorized(self, message):
        """본인 확인이 끝나면 등록을 시작한다. 그 전에 등록하면 지나가던 사람을 등록할 수 있다."""
        if self.mission and message.mission_id == self.mission and not self.authorized:
            self.authorized = True
            self.start()

    def end(self, reason):
        """안내를 끝내고 이용객 정보를 지운다."""
        self.node.get_logger().info(reason)
        self.mission, self.session, self.authorized = '', '', False
        self.stop()

    def send(self):
        """지금 상태를 관제에 보낸다."""
        if self.mission and time.monotonic() - self.heard > SILENT_SEC:
            self.end('관제의 소식이 끊겨 이용객 정보를 지웁니다')
        if not self.authorized:
            return
        facts = self.get_facts()
        self.sequence += 1
        message = GuideTrackingStatus(robot_id=self.robot_id, mission_id=self.mission, session_id=self.session,
                                      sequence=self.sequence, active=True, **facts)
        message.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(message)


def to_stamp(nanoseconds):
    """정수 나노초를 메시지의 시각으로 바꾼다."""
    return Time(nanoseconds=nanoseconds).to_msg()
