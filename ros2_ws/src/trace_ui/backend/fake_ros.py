"""격리된 ROS 도메인에서 Gateway를 검증하는 가상 Coordinator와 Monitor."""

import argparse
from math import cos, sin

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import CompressedImage
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import MissionUiState, PerceptionStatus, RobotPose, SystemHealth

from .contract import HEALTH_TOPIC, MISSION_TOPIC, ROBOT_TOPICS, SERVICES, camera_topic, ros_services
from .fixture import CoordinatorFixture, INTERVAL, fake_camera
from .robots import ROBOTS
from .ros_bridge import DockStatus, state_qos


# 기존 IDL의 네 서비스와 상태 두 토픽을 실제 DDS 위에서 제공한다.
class FakeNode(Node):
    def __init__(self, simulate_fault, simulate_blocked=0, simulate_guard=False):
        super().__init__("trace_ui_fake_fixture")
        self.fixture = CoordinatorFixture(simulate_fault, simulate_blocked=simulate_blocked,
                                          simulate_guard=simulate_guard)
        self.mission_publisher = self.create_publisher(MissionUiState, MISSION_TOPIC, state_qos())
        self.health_publisher = self.create_publisher(SystemHealth, HEALTH_TOPIC, state_qos())
        # 로봇 상태는 실제 노드와 같은 이름, 형식, QoS로 발행한다.
        types = {"pose": (RobotPose, qos_profile_sensor_data), "vision": (PerceptionStatus, qos_profile_sensor_data),
                 "plan": (Path, 1), "nav_status": (GoalStatusArray, qos_profile_action_status_default),
                 "nav_feedback": (ExecuteRoute.Impl.FeedbackMessage, 10)}
        if DockStatus:
            types["dock"] = (DockStatus, qos_profile_sensor_data)
        self.robot_publishers = {(robot, kind): self.create_publisher(cls, ROBOT_TOPICS[kind].format(ns=robot), qos)
                                 for robot in ROBOTS for kind, (cls, qos) in types.items()}
        self.camera_publishers = {robot: self.create_publisher(CompressedImage, camera_topic().format(ns=robot),
                                                               qos_profile_sensor_data) for robot in ROBOTS}
        for key, service_class in ros_services().items():
            self.create_service(service_class, SERVICES[key], self.handler(key))
        self.create_timer(INTERVAL, self.publish)

    # 검증용 요청 처리는 fixture와 공유해 Mock/DDS 환경의 결과를 맞춘다.
    def handler(self, key):
        def handle(request, response):
            values = getattr(self.fixture, key)(message_to_ordereddict(request))
            set_message_fields(response, values)
            if key == "submit":
                self.get_logger().info(f"신고 ID {request.report_id} 접수: {values['accepted']}")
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
        for robot, kind, value in self.fixture.telemetry():
            self.publish_robot(robot, kind, value)
        for robot, publisher in self.camera_publishers.items():
            if publisher.get_subscription_count():
                publisher.publish(CompressedImage(format="jpeg", data=fake_camera(robot)))

    def pose(self, x, y, yaw=0.0):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
        return pose

    # 가상 관제의 로봇 값을 실제 메시지로 바꿔 발행한다.
    def publish_robot(self, robot, kind, value):
        send = lambda name, message: self.robot_publishers[robot, name].publish(message)  # noqa: E731
        now = self.get_clock().now().to_msg()
        if kind == "pose":
            pose = self.pose(value["x"], value["y"], value["yaw"])
            send("pose", RobotPose(header=pose.header, robot_id=robot, map_pose=pose, zone_id=value["zone_id"],
                                   is_localized=value["is_localized"], position_covariance=value["covariance"]))
        elif kind == "dock":
            if DockStatus:
                message = DockStatus(is_docked=value, dock_visible=value)
                message.header.stamp = now
                send("dock", message)
        elif kind == "vision":
            message = PerceptionStatus(robot_id=robot, mode=value["mode"], last_frame_stamp=now, last_infer_stamp=now)
            message.header.stamp = now
            send("vision", message)
        elif kind == "plan":
            message = Path(poses=[self.pose(**point) for point in value["points"]])
            message.header.frame_id = "map"
            send("plan", message)
        else:
            running = GoalStatus.STATUS_EXECUTING if value["active"] else GoalStatus.STATUS_SUCCEEDED
            send("nav_status", GoalStatusArray(status_list=[GoalStatus(status=running)]))
            if value["active"]:
                message = ExecuteRoute.Impl.FeedbackMessage()
                message.feedback.current_waypoint_index = value["index"]
                message.feedback.total_waypoints = value["total"]
                message.feedback.current_zone_id = value["zone_id"]
                message.feedback.progress = value["progress"]
                send("nav_feedback", message)


# 하드웨어 접근 없이 가상 노드만 실행한다.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fault", action="store_true")
    parser.add_argument("--blocked", type=int, default=0, metavar="횟수", help="길이 막히는 미션 수")
    parser.add_argument("--guard", action="store_true", help="현장 물품 미확인 알림을 한 번 켰다가 끔")
    args = parser.parse_args()
    rclpy.init()
    node = FakeNode(args.fault, args.blocked, args.guard)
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
