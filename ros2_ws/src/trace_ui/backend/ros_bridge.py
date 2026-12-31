"""Jazzy 서비스 및 토픽을 웹 이벤트 루프에 연결한다."""

import asyncio
import json
from threading import Thread
from time import monotonic

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_action_status_default,
                       qos_profile_sensor_data)
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import MissionUiState, PerceptionStatus, RobotPose, SystemHealth

# 도킹 메시지는 로봇 제조사 패키지에 있다. 없는 PC에서도 다른 정보는 볼 수 있게 한다.
try:
    from irobot_create_msgs.msg import DockStatus
except ImportError:
    DockStatus = None

from .contract import HEALTH_TOPIC, MISSION_TOPIC, ORDER_TOPIC, ROBOT_TOPICS, SERVICES, camera_topic, ros_services
from .robots import ROBOTS, number, shorten, yaw_of

# 화면이 이 시간(초) 동안 카메라를 요청하지 않으면 구독을 끊는다.
CAMERA_KEEP = 5.0
# 받은 사진의 첫 바이트로 형식을 확인한다. compressedDepth 같은 다른 자료는 보여 주지 않는다.
MAGIC = {b"\xff\xd8": "image/jpeg", b"\x89PNG": "image/png"}
RUNNING = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}


# 재구독 시 캐시된 상태도 받도록 계약의 내구성과 신뢰도를 쓴다.
def state_qos():
    return QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


# 최신 값만 필요한 로봇 상태에 쓴다. BEST_EFFORT 구독은 두 신뢰도의 발행을 모두 받는다.
def latest_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


# 아래 네 함수는 ROS 메시지를 robots.py가 쓰는 값으로 바꾼다. 쓸 수 없는 메시지는 None이다.
def pose_value(message):
    position, turn = message.map_pose.pose.position, message.map_pose.pose.orientation
    values = [number(value) for value in (position.x, position.y, yaw_of(turn.x, turn.y, turn.z, turn.w))]
    if None in values:
        return None
    return {**dict(zip(("x", "y", "yaw"), values)), "zone_id": message.zone_id,
            "is_localized": message.is_localized, "covariance": number(message.position_covariance)}


def vision_value(message):
    # 두 시각을 같은 비전 노드가 채우므로 Gateway의 시계와 비교하지 않는다.
    frame = seconds(message.last_frame_stamp)
    return {"mode": message.mode, "error_code": message.error_code,
            "frame_age_sec": round(max(seconds(message.header.stamp) - frame, 0.0), 1) if frame else None}


def plan_value(message):
    if message.header.frame_id.lstrip("/") != "map":
        return None
    return shorten([(item.pose.position.x, item.pose.position.y) for item in message.poses])


def progress_value(message):
    feedback = message.feedback
    return {"active": True, "index": feedback.current_waypoint_index, "total": feedback.total_waypoints,
            "zone_id": feedback.current_zone_id, "progress": number(feedback.progress)}


# ROS executor는 별도 스레드에서 돌리고, 웹 상태 갱신은 asyncio 루프로 넘긴다.
class ROSBridge:
    def __init__(self, mission_sink, health_sink, robot_sink):
        self.mission_sink = mission_sink
        self.health_sink = health_sink
        self.robot_sink = robot_sink
        self.progress = dict.fromkeys(ROBOTS)  # 진행 중인 경로의 마지막 피드백
        self.wanted = dict.fromkeys(ROBOTS, 0.0)  # 카메라 구독을 유지할 시각
        self.cameras = {}
        self.frames = {}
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
        for robot in ROBOTS:
            self.watch(robot)
        if not DockStatus:
            self.node.get_logger().warning("도킹 여부를 볼 수 없습니다. ros-jazzy-irobot-create-msgs를 설치해 주세요.")
        # 지난 미션의 순서를 나중에 켜진 노드가 받지 않도록 저장하지 않고(VOLATILE) 보낸다.
        self.order_publisher = self.node.create_publisher(String, ORDER_TOPIC, 10)
        self.camera_topic = camera_topic()
        # 구독을 만들고 지우는 일은 ROS 스레드에서만 한다.
        self.node.create_timer(0.5, self.update_cameras)
        self.clients = {key: self.node.create_client(cls, SERVICES[key]) for key, cls in self.services.items()}
        self.thread = Thread(target=self.executor.spin, name="trace-ros", daemon=True)
        self.thread.start()

    # 한 로봇의 위치, 도킹, 비전, 경로, 주행 진행을 구독한다.
    def watch(self, robot):
        def subscribe(kind, message_type, qos, convert, name=None):
            def receive(message):
                value = convert(message)
                if value is not None:
                    self.loop.call_soon_threadsafe(self.robot_sink, robot, kind, value)
            self.node.create_subscription(message_type, ROBOT_TOPICS[name or kind].format(ns=robot), receive, qos)

        if DockStatus:
            subscribe("dock", DockStatus, latest_qos(), lambda message: message.is_docked)

        # 진행 정보는 지점이 바뀔 때만 오므로, 끝났다는 상태가 올 때까지 기억한다.
        def feedback(message):
            self.progress[robot] = progress_value(message)
            return self.progress[robot]

        def status(message):
            if not any(goal.status in RUNNING for goal in message.status_list):
                self.progress[robot] = None
                # 가장 나중에 받은 목표의 결과를 함께 넘겨 도착과 실패를 구분한다.
                last = max(message.status_list, key=lambda goal: seconds(goal.goal_info.stamp), default=None)
                return {"active": False, "result": last.status} if last else {"active": False}
            return self.progress[robot] or {"active": True}

        subscribe("pose", RobotPose, latest_qos(), pose_value)
        subscribe("vision", PerceptionStatus, latest_qos(), vision_value)
        subscribe("plan", Path, latest_qos(), plan_value)
        subscribe("nav", ExecuteRoute.Impl.FeedbackMessage, 10, feedback, "nav_feedback")
        subscribe("nav", GoalStatusArray, qos_profile_action_status_default, status, "nav_status")

    # 화면이 보고 있는 로봇의 카메라만 구독한다. 항상 받으면 로봇 무선망을 계속 쓴다.
    def update_cameras(self):
        for robot in ROBOTS:
            wanted = monotonic() < self.wanted[robot]
            if wanted and robot not in self.cameras:
                self.cameras[robot] = self.node.create_subscription(
                    CompressedImage, self.camera_topic.format(ns=robot),
                    lambda message, robot=robot: self.on_camera(robot, message),
                    QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability))
            elif not wanted and robot in self.cameras:
                self.node.destroy_subscription(self.cameras.pop(robot))
                self.frames.pop(robot, None)

    # 마지막 한 장만 메모리에 둔다.
    def on_camera(self, robot, message):
        data = bytes(message.data)
        media_type = next((name for magic, name in MAGIC.items() if data.startswith(magic)), None)
        if media_type:
            self.frames[robot] = {"data": data, "media_type": media_type, "at": monotonic()}

    # 카메라 구독을 이어 가게 하고 받아 둔 화면을 돌려준다.
    def camera(self, robot):
        self.wanted[robot] = monotonic() + CAMERA_KEEP
        frame = self.frames.get(robot)
        return frame and {**frame, "age": monotonic() - frame["at"]}

    # ROS 자료를 복사해 웹 루프에서 순서대로 처리하도록 전달한다.
    def on_mission(self, message):
        self.loop.call_soon_threadsafe(self.mission_sink, message_to_ordereddict(message))

    def on_health(self, message):
        self.loop.call_soon_threadsafe(self.health_sink, message_to_ordereddict(message))

    # 관제가 신고를 받은 뒤 구역별 탐색 순서를 딕셔너리(JSON 글자)로 한 번 보낸다.
    def send_order(self, order):
        self.order_publisher.publish(String(data=json.dumps(order)))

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
