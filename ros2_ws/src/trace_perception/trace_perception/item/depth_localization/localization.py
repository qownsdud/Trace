# geometry.py가 만든 카메라 좌표(m)를 ROS TF의 위치·회전 정보를 이용해 로봇과 지도에 옮긴다.
# Camera Optical은 오른쪽·아래·앞이 +X·+Y·+Z이고, 보통 base_link는 앞·왼쪽·위가 +X·+Y·+Z다.
# odom은 로봇의 연속 이동을 기록하는 기준이라 오차가 누적될 수 있다. map은 위치 추정으로 보정하는
# 공통 지도 기준이다. 이 코드는 odom을 직접 조회하지 않으며 TF 연결 경로에 포함될 수 있다.
"""Timestamped TF2 lookups and occupancy-map metadata."""

from math import atan2, cos, hypot, isfinite, radians, sin
from pathlib import Path
from threading import RLock
from time import time_ns
from weakref import WeakSet

import cv2
from numpy.linalg import LinAlgError
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
import yaml


# 입력 점에 축 회전과 원점 이동을 적용해 새 좌표계의 점을 반환한다.
# 비정상 TF나 수치 계산 오류는 None으로 처리해 표시나 JSON 응답에 잘못된 좌표가 들어가지 않게 한다.
def transform_point(point, transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    if not all(map(isfinite, (translation.x, translation.y, translation.z,
                              rotation.x, rotation.y, rotation.z, rotation.w))):
        return None
    try:
        transformed = do_transform_point(point, transform)
    except (FloatingPointError, LinAlgError):
        return None
    xyz = transformed.point
    return transformed if all(map(isfinite, (xyz.x, xyz.y, xyz.z))) else None


# 지도 YAML과 이미지로부터 브라우저에 보낼 PNG와 픽셀 크기·지도 원점·해상도를 준비한다.
class MapImage:
    def __init__(self, path):
        path = Path(path)
        with path.open(encoding="utf-8") as source:
            config = yaml.safe_load(source)
        # resolution은 픽셀 하나당 미터, origin은 [지도 X(m), 지도 Y(m), 회전각(rad)]이다.
        self.resolution = float(config["resolution"])
        self.origin = [float(value) for value in config["origin"]]
        if (len(self.origin) != 3 or not all(map(isfinite, self.origin))
                or not isfinite(self.resolution) or self.resolution <= 0):
            raise ValueError("지도의 origin 또는 resolution이 유효하지 않습니다")
        image = cv2.imread(str(path.parent / config["image"]), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError("YAML이 가리키는 지도 이미지를 열 수 없습니다")
        self.height, self.width = image.shape
        ok, png = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("지도를 PNG로 변환할 수 없습니다")
        self.png = png.tobytes()

    def metadata(self):
        return dict(width=self.width, height=self.height, resolution=self.resolution,
                    origin=self.origin)


# 로봇별 TF를 보관하고 촬영 시점의 물체 좌표와 최근 로봇 자세를 제공한다.
class RobotTransforms:
    # 로봇 이름과 옵션으로 TF 구독을 만들고 robot1의 광학축 보정각을 설정한다.
    def __init__(self, node, namespace, options):
        self.node = node
        self.base_frame = options.base_frame.format(namespace=namespace)
        self.map_frame = options.map_frame.format(namespace=namespace)
        self.max_age = options.tf_max_age
        pitch_deg = getattr(options, "robot1_camera_pitch_deg", 0.0) if namespace == "robot1" else 0.0
        self.optical_rotation_rad = radians(-pitch_deg)  # 광학 X축에 적용할 회전각
        node.get_logger().info(f"{namespace} 카메라 피치 보정: {pitch_deg:g}°")
        # 로봇마다 TF 저장소를 따로 둬서 동일한 base_link 이름을 써도 서로 섞이지 않게 한다.
        # 변환은 최소 10초 보관하며 영상 만료 시간이 길면 그보다 2초 여유를 둔다.
        self.buffer = Buffer(cache_time=Duration(seconds=max(10, options.timeout + 2)))
        self.capture_lock = RLock()  # 이전 프레임의 좌표 계산과 시각 초기화가 동시에 일어나지 않게 한다.
        self.capture_epoch = 0  # 같은 촬영 시각이 다시 나와도 이전 프레임과 구별한다.
        self.stabilizers = WeakSet()  # 이 로봇의 배치에 실제 연결된 안정화 이력만 초기화한다.
        self.tf_recovery = None  # 역행 후에만 새 촬영 구간의 시각 경계를 적용한다.
        self.namespace = namespace
        dynamic = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        static = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, options.tf_topic.format(namespace=namespace),
                                 lambda msg, info: self.on_tf(msg, info), dynamic)
        node.create_subscription(TFMessage, options.tf_static_topic.format(namespace=namespace),
                                 self.on_static_tf, static)

    # 해당 로봇의 영상 시각이 역행하면 동적 TF와 물품 이력을 비운다. Jazzy Buffer.clear는 정적 TF를 유지한다.
    def reset_capture(self, stamp_ns, lead_ns, now):
        with self.capture_lock:
            self.buffer.clear()
            self.capture_epoch += 1
            self.tf_recovery = (stamp_ns, stamp_ns, lead_ns, time_ns(), now)
            for stabilizer in self.stabilizers:
                stabilizer.reset(robot_id=self.namespace)

    # 새 영상 시각을 따라 동적 TF 허용 범위를 전진시킨다. 초기화 전에는 기존 TF 수신과 같다.
    def advance_capture(self, stamp_ns, now):
        with self.capture_lock:
            if self.tf_recovery is not None:
                start, latest, lead, received_after, latest_rx = self.tf_recovery
                # 늦게 온 이전 구간의 영상이 시각 경계를 한꺼번에 앞당기지 못하게 한다.
                if stamp_ns > latest + int((now - latest_rx) * 1e9) + lead:
                    return False
                if stamp_ns > latest:
                    self.tf_recovery = (start, stamp_ns, lead, received_after, now)
            return True

    # 동적 TF를 저장한다. 역행 후에는 이미 수신 큐에 있던 메시지와 새 영상보다 너무 앞선 TF를 제외한다.
    def on_tf(self, message, message_info=None):
        with self.capture_lock:
            if self.tf_recovery is not None:
                start, latest, lead, received_after, _ = self.tf_recovery
                received = (message_info or {}).get("received_timestamp", 0)
                if received and received <= received_after:
                    return
            for transform in message.transforms:
                if self.tf_recovery is not None:
                    timestamp = Time.from_msg(transform.header.stamp).nanoseconds
                    if not start <= timestamp <= latest + lead:
                        continue
                self.buffer.set_transform(transform, "ros")

    def on_static_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform_static(transform, "ros")

    # 카메라 프레임 이름과 Depth 촬영 시각(ns)을 받아 두 단계의 TF와 상태를 돌려준다.
    # 로봇이 움직일 수 있으므로 현재 위치 대신 깊이를 측정한 당시의 위치 및 방향을 사용한다.
    def at_capture(self, optical_frame, depth_stamp):
        if depth_stamp <= 0:
            return None, None, "Depth 촬영 시각 없음"
        time = Time(nanoseconds=depth_stamp)
        try:
            camera_to_base = self.buffer.lookup_transform(self.base_frame, optical_frame, time)
        except TransformException:
            return None, None, "촬영 시점 Camera → Base TF 없음"
        try:
            base_to_map = self.buffer.lookup_transform(self.map_frame, self.base_frame, time)
        except TransformException:
            return camera_to_base, None, "촬영 시점 Base → Map TF 없음"
        return camera_to_base, base_to_map, "촬영 시점 TF 사용 가능"

    # 지도 위 로봇 아이콘용 최근 위치·방향을 반환한다. 기본 5초를 넘긴 값은 사용하지 않는다.
    def current_pose(self):
        try:
            transform = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None, "Map → Base TF 대기 중"
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= 0 or abs(age) > self.max_age:
            return None, "Map → Base TF 시각 범위 초과"
        translation = transform.transform.translation
        q = transform.transform.rotation
        if not all(map(isfinite, (translation.x, translation.y, q.x, q.y, q.z, q.w))):
            return None, "Map → Base TF 값이 유효하지 않습니다"
        # TF 회전을 담은 네 수(쿼터니언)에서 지도 평면의 회전각만 라디안으로 꺼낸다.
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return dict(x=translation.x, y=translation.y, yaw=yaw), "Map → Base TF 수신 중"

    # 원본 카메라 XYZ(m)와 촬영 시각으로 Base·Map 좌표 및 Base 수평거리(m)를 구한다.
    # 배치가 넘긴 TF도 읽기만 하며, 광학 회전은 이번 변환에 쓰는 점에만 적용한다.
    def locate(self, xyz, optical_frame, depth_stamp, *, capture_tf=None):
        """Project a point using TF for this optical frame and Depth timestamp."""
        # 단계별 반환을 구분한다. Depth가 없으면 TF를 쓰지 않고, Map 변환에 실패하면 Base만 보존한다.
        result = dict(base_xyz_m=None, map_xyz_m=None, horizontal_m=None,
                      base_frame=self.base_frame, map_frame=self.map_frame)
        if xyz is None:
            return dict(result, tf_status="유효 Depth 없음")
        if not all(map(isfinite, xyz)):
            return dict(result, tf_status="Camera → Base 좌표 변환 실패")
        if capture_tf is None:
            capture_tf = self.at_capture(optical_frame, depth_stamp)
        camera_to_base, base_to_map, status = capture_tf
        result["tf_status"] = status
        if camera_to_base is None:
            return result
        point = PointStamped()
        point.header.frame_id = optical_frame
        point.header.stamp = Time(nanoseconds=depth_stamp).to_msg()
        point.point.x, point.point.y, point.point.z = xyz
        if self.optical_rotation_rad:
            # 광학축(+X 오른쪽, +Y 아래, +Z 전방)에서 R_x(-pitch)를 적용한다.
            cosine, sine = cos(self.optical_rotation_rad), sin(self.optical_rotation_rad)
            y, z = point.point.y, point.point.z  # 두 계산에 회전 전 좌표를 사용한다.
            point.point.y = cosine * y - sine * z
            point.point.z = sine * y + cosine * z
        if not all(map(isfinite, (point.point.x, point.point.y, point.point.z))):
            return dict(result, tf_status="Camera → Base 좌표 변환 실패")
        base = transform_point(point, camera_to_base)
        if base is None:
            return dict(result, tf_status="Camera → Base 좌표 변환 실패")
        result["base_xyz_m"] = [base.point.x, base.point.y, base.point.z]
        # 로봇 수평거리는 base_link에서 높이 Z를 제외한 평면 거리(m)다.
        horizontal = hypot(base.point.x, base.point.y)
        result["horizontal_m"] = horizontal if isfinite(horizontal) else None
        if base_to_map is not None:
            mapped = transform_point(base, base_to_map)
            if mapped is None:
                return dict(result, tf_status="Base → Map 좌표 변환 실패")
            result["map_xyz_m"] = [mapped.point.x, mapped.point.y, mapped.point.z]
        return result
