"""관제의 이용객 등록·추적 명령을 받고, 추적 상태를 관제에 알린다.

순서: 관제가 등록(6)을 보냄 → 이용객 한 명 등록 → 결과를 알림 → 관제가 추적(7)을 보냄 → 쉬기(0)가 올 때까지 상태를 보냄
관제는 명령을 set_perception_mode 하나로 보낸다. perception_node가 받아서 follow/set_mode로 넘겨준다.
GO, STOP이 아니라 '보이는지, 같은 사람인지'만 보낸다. 시간을 재고 로봇을 멈추는 일은 관제가 한다.
"""
import json
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trace_interfaces.msg import MissionUiState
from trace_interfaces.srv import SetPerceptionMode

from ..common import MODE_REGISTER, MODE_TRACK

SEND_SEC = 0.2  # 관제는 3초 동안 소식이 없으면 로봇을 멈춘다. 몇 번 놓쳐도 되게 1초에 5번 보낸다
SILENT_SEC = 10.0  # 관제가 이만큼 조용하면 꺼진 것으로 보고 이용객 정보를 지운다


class GuideReporter:
    """관제의 명령 하나(mode)와 임무 번호를 기억하고, 그동안 상태를 보낸다."""

    def __init__(self, node, get_facts, start, stop, group):
        """get_facts: 지금 상태를 사전으로 주는 함수, start: 등록 시작, stop: 이용객 정보 지우기, group: 콜백 묶음."""
        self.node = node
        self.get_facts, self.start, self.stop = get_facts, start, stop
        self.mode = SetPerceptionMode.Request.MODE_IDLE  # 쉬기면 아무것도 보내지 않는다
        self.mission = ''  # 어느 임무의 상태인지 관제가 알 수 있게 그대로 돌려준다
        self.heard = None  # 관제의 소식을 마지막으로 들은 때. 들은 적이 없으면 None
        self.publisher = node.create_publisher(String, 'perception/person_track_status', 10)
        node.create_service(SetPerceptionMode, 'follow/set_mode', self.on_mode, callback_group=group)
        # 관제는 이 상태를 1초에 여러 번 보낸다. 내용은 보지 않고 관제가 살아 있는지만 안다.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(MissionUiState, '/mission/ui_state', self.on_coordinator, latched, callback_group=group)
        node.create_timer(SEND_SEC, self.send, callback_group=group)

    def on_coordinator(self, message):
        """관제의 소식을 들은 때를 적는다."""
        self.heard = time.monotonic()

    def on_mode(self, request, response):
        """등록(6)이면 새로 등록하고, 추적(7)이면 상태를 계속 보내고, 다른 모드면 안내를 끝낸다."""
        if request.mode == MODE_REGISTER:
            self.start()
            self.mode, self.mission = request.mode, request.mission_id
        elif request.mode == MODE_TRACK:
            self.mode, self.mission = request.mode, request.mission_id
        elif self.mode != SetPerceptionMode.Request.MODE_IDLE:  # 안내 중이 아니었으면 할 일이 없다
            self.end('안내가 끝나 이용객 정보를 지웁니다')
        response.success = True
        return response

    def end(self, reason):
        """상태 보내기를 멈추고 이용객 정보를 지운다."""
        self.node.get_logger().info(reason)
        self.mode, self.mission = SetPerceptionMode.Request.MODE_IDLE, ''
        self.stop()

    def send(self):
        """지금 상태를 관제에 보낸다."""
        if self.mode == SetPerceptionMode.Request.MODE_IDLE:
            return
        if self.heard is not None and time.monotonic() - self.heard > SILENT_SEC:
            self.end('관제의 소식이 끊겨 이용객 정보를 지웁니다')
            return
        facts = self.get_facts()
        registering = facts.pop('registering')  # 우리끼리만 쓰는 값이라 관제에는 보내지 않는다
        # 등록 중에 잠깐 0명으로 보인 것을 보내면 관제가 바로 실패로 끝낸다. 그래서 결과가 나온 뒤에 보낸다.
        if registering and facts['camera_ok']:
            return
        self.publisher.publish(String(data=json.dumps({'mission_id': self.mission, **facts}, ensure_ascii=False)))
        if self.mode == MODE_REGISTER and not facts['target_locked']:
            # 실패는 한 번만 알린다. 계속 보내면 다시 시도할 때 옛 실패가 새 결과로 읽힐 수 있다.
            self.end(f'이용객 등록 실패를 관제에 알렸습니다: {facts["fault_reason"]}')
