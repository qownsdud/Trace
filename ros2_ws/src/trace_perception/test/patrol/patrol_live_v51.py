import argparse
import struct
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
from patrol_wall_map import WallMap


def decode_depth(msg):
    data = bytes(msg.data)
    offset = data.find(bytes.fromhex("89504e470d0a1a0a"))

    if offset not in (0, 12):
        raise ValueError("PNG compressedDepth required")

    image = cv2.imdecode(
        np.frombuffer(data[offset:], dtype=np.uint8),
        cv2.IMREAD_UNCHANGED
    )

    if image is None or image.dtype != np.uint16 or image.ndim != 2:
        raise ValueError("Invalid depth image")

    depth = image.astype(np.float32)
    encoding = msg.format.split(";")[0].strip().upper()

    if encoding == "16UC1":
        return depth * 0.001

    if encoding == "32FC1" and offset == 12:
        _, a, b = struct.unpack_from("<iff", data)
        valid = (depth > 0) & (depth > b)
        output = np.full(depth.shape, np.nan, dtype=np.float32)
        output[valid] = a / (depth[valid] - b)
        return output

    raise ValueError("Unsupported depth encoding")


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
        super().__init__(
            "patrol_v51_" + args.robot,
            cli_args=[
                "--ros-args",
                "-r", f"/tf:=/{args.robot}/tf",
                "-r", f"/tf_static:=/{args.robot}/tf_static"
            ]
        )

        self.args = args
        self.wall_map = WallMap(args.wall_map) if args.wall_map else None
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
            self, CompressedImage, args.depth,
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


            depth = decode_depth(depth_msg)

            if rgb.shape[:2] != depth.shape:
                raise ValueError("RGB-Depth size mismatch")

            K = np.array(self.info.p).reshape(3, 4)[:, :3].copy()
            K[0, 0] *= self.args.focal_scale
            K[1, 1] *= self.args.focal_scale

            if K[0, 0] <= 0 or K[1, 1] <= 0:
                raise ValueError("Invalid CameraInfo")

            tf = self.tf.lookup_transform(
                self.args.ground,
                frame,
                Time.from_msg(rgb_msg.header.stamp)
            )

            T = transform_matrix(tf)
            pitch = self.args.pitch

            if pitch is None:
                pitch = 4.0 if self.args.robot == "robot1" else 0.0

            T[:3, :3] = T[:3, :3] @ Rotation.from_euler(
                "x", -pitch, degrees=True
            ).as_matrix()

            wall_check = None

            if self.wall_map is not None:
                tf_map = self.tf.lookup_transform(
                    self.args.map_frame, self.args.ground,
                    Time.from_msg(rgb_msg.header.stamp)
                )
                Tmap = transform_matrix(tf_map) @ T

                def wall_check(mask):
                    return self.wall_map.overlap(depth, mask, K, Tmap)

            objects = detect(
                self.model, rgb, depth,
                K, T, self.args.device, wall_check=wall_check
            )

            if self.wall_map is not None:
                removed = sum(o["state"] == "WALL_MAP" for o in objects)
                cv2.putText(rgb, f"Map wall removed: {removed}",
                            (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 255, 255), 2)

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
    parser.add_argument("--robot", required=True,
                        choices=["robot1", "robot2"])
    parser.add_argument("--focal-scale", type=float, default=1280/704)
    parser.add_argument("--pitch", type=float, default=None)

    parser.add_argument("--wall-map")
    parser.add_argument("--map-frame", default="map")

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
