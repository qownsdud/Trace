"""격리된 ROS 도메인에서 Gateway를 검증하는 가상 Coordinator와 Monitor."""

import argparse

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from trace_interfaces.msg import MissionUiState, SystemHealth

from .contract import HEALTH_TOPIC, MISSION_TOPIC, SERVICES, ros_services
from .fixture import CoordinatorFixture, INTERVAL
from .ros_bridge import state_qos


# 기존 IDL의 네 서비스와 상태 두 토픽을 실제 DDS 위에서 제공한다.
class FakeNode(Node):
    def __init__(self, simulate_fault, simulate_blocked=False):
        super().__init__("trace_ui_fake_fixture")
        self.fixture = CoordinatorFixture(simulate_fault, simulate_blocked=simulate_blocked)
        self.mission_publisher = self.create_publisher(MissionUiState, MISSION_TOPIC, state_qos())
        self.health_publisher = self.create_publisher(SystemHealth, HEALTH_TOPIC, state_qos())
        for key, service_class in ros_services().items():
            self.create_service(service_class, SERVICES[key], self.handler(key))
        self.create_timer(INTERVAL, self.publish)

    # 검증용 요청 처리는 fixture와 공유해 Mock/DDS 환경의 결과를 맞춘다.
    def handler(self, key):
        def handle(request, response):
            values = getattr(self.fixture, key)(message_to_ordereddict(request))
            set_message_fields(response, values)
            self.publish(advance=False)
            return response
        return handle

    # 실제 ROS 메시지 타입으로 변환해 상태를 발행한다.
    def publish(self, advance=True):
        if advance:
            self.fixture.advance()
        mission = MissionUiState()
        set_message_fields(mission, self.fixture.mission())
        self.mission_publisher.publish(mission)
        for payload in self.fixture.health():
            health = SystemHealth()
            set_message_fields(health, payload)
            self.health_publisher.publish(health)


# 하드웨어 접근 없이 가상 노드만 실행한다.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fault", action="store_true")
    parser.add_argument("--blocked", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = FakeNode(args.fault, args.blocked)
    node.get_logger().info("TRACE Gateway 검증용 Fake 서비스/토픽 준비")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
