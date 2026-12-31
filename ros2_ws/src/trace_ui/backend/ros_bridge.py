"""Jazzy 서비스 및 토픽을 웹 이벤트 루프에 연결한다."""

import asyncio
from threading import Thread

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from trace_interfaces.msg import MissionUiState, SystemHealth

from .contract import HEALTH_TOPIC, MISSION_TOPIC, SERVICES, ros_services


# 재구독 시 캐시된 상태도 받도록 계약의 내구성과 신뢰도를 쓴다.
def state_qos():
    return QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


# ROS executor는 별도 스레드에서 돌리고, 웹 상태 갱신은 asyncio 루프로 넘긴다.
class ROSBridge:
    def __init__(self, mission_sink, health_sink):
        self.mission_sink = mission_sink
        self.health_sink = health_sink
        self.context = Context()
        self.services = ros_services()

    # 실제 토픽 구독과 네 가지 ROS 서비스 클라이언트를 준비한다.
    async def start(self):
        self.loop = asyncio.get_running_loop()
        rclpy.init(context=self.context)
        self.node = Node("trace_gateway_node", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.node.create_subscription(MissionUiState, MISSION_TOPIC, self.on_mission, state_qos())
        self.node.create_subscription(SystemHealth, HEALTH_TOPIC, self.on_health, state_qos())
        self.clients = {key: self.node.create_client(cls, SERVICES[key]) for key, cls in self.services.items()}
        self.thread = Thread(target=self.executor.spin, name="trace-ros", daemon=True)
        self.thread.start()

    # ROS 자료를 복사해 웹 루프에서 순서대로 처리하도록 전달한다.
    def on_mission(self, message):
        self.loop.call_soon_threadsafe(self.mission_sink, message_to_ordereddict(message))

    def on_health(self, message):
        self.loop.call_soon_threadsafe(self.health_sink, message_to_ordereddict(message))

    # 서비스 연결과 응답 대기 시간을 제한하며 웹 루프를 막지 않는다.
    async def call(self, service, values):
        client = self.clients[service]
        request = self.services[service].Request()
        set_message_fields(request, values)
        async with asyncio.timeout(5):
            while not client.service_is_ready():
                await asyncio.sleep(0.05)
            pending = client.call_async(request)
            result = self.loop.create_future()

            # ROS 스레드가 보낸 결과를 asyncio Future에 옮긴다.
            def complete(future):
                if result.done():
                    return
                error = future.exception()
                if error is not None:
                    result.set_exception(error)
                else:
                    result.set_result(message_to_ordereddict(future.result()))

            pending.add_done_callback(lambda future: self.loop.call_soon_threadsafe(complete, future))
            try:
                return await result
            finally:
                if not pending.done():
                    client.remove_pending_request(pending)

    # DDS 콜백을 멈춘 뒤 노드와 ROS 컨텍스트를 해제한다.
    async def close(self):
        await asyncio.to_thread(self.executor.shutdown)
        await asyncio.to_thread(self.thread.join)
        self.node.destroy_node()
        self.context.try_shutdown()
