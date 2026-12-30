import argparse
import time

import cv2
import numpy as np
import rclpy
import message_filters

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from tf2_ros import Buffer, TransformListener
from ultralytics import YOLOE

from patrol_v51 import detect


def transform_matrix(tf):
    t = tf.transform.translation
    q = tf.transform.rotation

    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(
        [q.x, q.y, q.z, q.w]
    ).as_matrix()
    T[:3, 3] = [t.x, t.y, t.z]

    return T


class PatrolLive(Node):
    def __init__(self, args):
        super().__init__("patrol_v52_test")

        self.args = args
        self.model = YOLOE(args.model)
        self.bridge = CvBridge()
        self.info = None

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

        self.info_sub = self.create_subscription(
            CameraInfo, args.info,
            self.set_info, qos_profile_sensor_data
        )

        self.rgb_sub = message_filters.Subscriber(
            self, CompressedImage, args.rgb,
            qos_profile=qos_profile_sensor_data
        )

        self.depth_sub = message_filters.Subscriber(
            self, Image, args.depth,
            qos_profile=qos_profile_sensor_data
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 5, 0.04
        )

        self.sync.registerCallback(self.callback)

    def set_info(self, msg):
        self.info = msg

    def callback(self, rgb_msg, depth_msg):
        start = time.perf_counter()

        try:
            if self.info is None:
                return

            frame = rgb_msg.header.frame_id

            if (frame != depth_msg.header.frame_id
                    or frame != self.info.header.frame_id):
                raise ValueError("RGB-Depth alignment required")

            rgb = self.bridge.compressed_imgmsg_to_cv2(
                rgb_msg, "bgr8"
            )

            depth = self.bridge.imgmsg_to_cv2(
                depth_msg, "passthrough"
            ).astype(np.float32)

            if depth_msg.encoding == "16UC1":
                depth *= 0.001

            elif depth_msg.encoding != "32FC1":
                raise ValueError("Invalid depth encoding")

            if (rgb.shape[:2] != depth.shape
                    or rgb.shape[:2] != (
                        self.info.height, self.info.width)):
                raise ValueError("Image size mismatch")

            K = np.array(self.info.p).reshape(3, 4)[:, :3]

            if K[0, 0] <= 0 or K[1, 1] <= 0:
                raise ValueError("Invalid CameraInfo")

            tf = self.tf.lookup_transform(
                self.args.ground,
                frame,
                Time.from_msg(rgb_msg.header.stamp)
            )

            T = transform_matrix(tf)

            objects = detect(
                self.model, rgb, depth,
                K, T, self.args.device
            )

            for obj in objects:
                state = obj["state"]

                if state == "ACCEPT":
                    color = (0, 255, 0)

                elif state in ("HOLD_PERSON", "REVIEW_PERSON"):
                    color = (0, 165, 255)

                else:
                    continue

                x1, y1, x2, y2 = map(int, obj["box"])

                cv2.rectangle(
                    rgb, (x1, y1), (x2, y2), color, 2
                )

                cv2.putText(
                    rgb, f'{obj["name"]} {state}',
                    (x1, max(15, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, color, 2
                )

            fps = 1 / max(time.perf_counter() - start, 0.001)

            cv2.putText(
                rgb, f"Processing FPS: {fps:.1f}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2
            )

            cv2.imshow("TRACE Patrol V5.1", rgb)
            cv2.waitKey(1)

        except Exception as error:
            self.get_logger().warning(
                str(error), throttle_duration_sec=2.0
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    for name in ("rgb", "depth", "info", "ground", "model"):
        parser.add_argument("--" + name, required=True)

    parser.add_argument("--device", default="cpu")

    args = parser.parse_args()

    rclpy.init(args=[])
    node = PatrolLive(args)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()

        if rclpy.ok():
            rclpy.shutdown()
