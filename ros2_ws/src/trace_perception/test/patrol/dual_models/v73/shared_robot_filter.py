import math
from collections import deque
from threading import Lock


class SharedRobotFilter:

    def __init__(self, robot_id, radius=0.22, max_age=0.5,
                 max_covariance=0.01):

        self.robot_id = robot_id.strip("/")
        self.radius = radius
        self.max_age = max_age
        self.max_covariance = max_covariance
        self.poses = {}
        self.lock = Lock()

    def update(self, msg):

        robot_id = msg.robot_id.strip("/")

        if robot_id == self.robot_id:
            return

        frame = msg.map_pose.header.frame_id
        stamp = msg.header.stamp
        pos = msg.map_pose.pose.position

        t = stamp.sec + stamp.nanosec / 1e9

        valid = (
            msg.is_localized
            and frame == "map"
            and 0 <= msg.position_covariance <= self.max_covariance
            and math.isfinite(pos.x)
            and math.isfinite(pos.y)
        )

        with self.lock:
            history = self.poses.setdefault(
                robot_id, deque(maxlen=50)
            )

            history.append((t, pos.x, pos.y, valid))

    def check(self, object_xyz, frame_time):

        if object_xyz is None:
            return "HOLD_POSITION"

        x, y = object_xyz[:2]

        if not all(map(math.isfinite, (x, y, frame_time))):
            return "HOLD_POSITION"

        expected = {"robot1", "robot2"} - {self.robot_id}

        with self.lock:
            histories = {
                k: list(v) for k, v in self.poses.items()
            }

        unknown = False

        for robot_id in expected:

            history = histories.get(robot_id, [])

            samples = [
                p for p in history
                if abs(p[0] - frame_time) <= self.max_age
            ]

            if not samples:
                unknown = True
                continue

            stamp, rx, ry, valid = min(
                samples, key=lambda p: abs(p[0] - frame_time)
            )

            if not valid:
                unknown = True
                continue

            distance = math.hypot(x-rx, y-ry)

            if distance <= self.radius:
                return "HOLD_OTHER_ROBOT"

        if unknown:
            return "REVIEW_ROBOT_POSE"

        return "CLEAR"

    def subscribe(self, node):

        from trace_interfaces.msg import RobotPose
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.subscriptions = []

        for rid in ("robot1", "robot2"):

            if rid == self.robot_id:
                continue

            sub = node.create_subscription(
                RobotPose,
                f"/{rid}/robot_pose",
                self.update,
                qos
            )

            self.subscriptions.append(sub)
