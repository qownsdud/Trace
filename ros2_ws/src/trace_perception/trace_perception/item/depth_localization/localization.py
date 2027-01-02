"""카메라 기준 좌표를 로봇이 알려 주는 TF(좌표 관계)로 지도 좌표까지 옮긴다.

카메라 기준은 오른쪽·아래·앞이 +X·+Y·+Z이고, 로봇(base_link) 기준은 앞·왼쪽·위가 +X·+Y·+Z다.
"""
from math import cos, isfinite, radians, sin

from geometry_msgs.msg import PointStamped
from numpy.linalg import LinAlgError
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

BASE, MAP = 'base_link', 'map'  # 로봇 몸체와 지도의 좌표 이름


# 입력 점에 축 회전과 원점 이동을 적용해 새 좌표계의 점을 반환한다.
# 비정상 TF나 수치 계산 오류는 None으로 처리해 결과에 잘못된 좌표가 들어가지 않게 한다.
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


# 로봇 한 대의 TF를 모아 두고, 사진을 찍은 순간의 물품 좌표를 구한다.
class RobotTransforms:
    # 로봇 이름과 카메라 기울기(도)를 받아 TF를 받기 시작한다. 기울기 보정은 robot1에만 쓴다.
    def __init__(self, node, namespace, robot1_pitch_deg):
        pitch_deg = robot1_pitch_deg if namespace == 'robot1' else 0.0
        self.optical_rotation_rad = radians(-pitch_deg)  # 카메라의 가로축을 중심으로 돌릴 각도
        node.get_logger().info(f'{namespace} 카메라 피치 보정: {pitch_deg:g}°')
        # 기본으로 최근 10초를 보관한다. 두 로봇의 좌표 이름이 같아서 로봇마다 따로 둔다.
        self.buffer = Buffer()
        moving = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        fixed = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, f'/{namespace}/tf', self.on_tf, moving)
        node.create_subscription(TFMessage, f'/{namespace}/tf_static', self.on_static_tf, fixed)

    # 움직이는 좌표 관계(지도 → 로봇)를 저장한다.
    def on_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, 'ros')

    # 변하지 않는 좌표 관계(로봇 → 카메라)를 저장한다.
    def on_static_tf(self, message):
        for transform in message.transforms:
            self.buffer.set_transform_static(transform, 'ros')

    # 카메라 프레임 이름과 Depth 촬영 시각(ns)을 받아 두 단계의 TF와 상태를 돌려준다.
    # 로봇이 움직일 수 있으므로 현재 위치 대신 깊이를 측정한 당시의 위치 및 방향을 사용한다.
    def at_capture(self, optical_frame, depth_stamp):
        if depth_stamp <= 0:
            return None, None, "Depth 촬영 시각 없음"
        time = Time(nanoseconds=depth_stamp)
        try:
            camera_to_base = self.buffer.lookup_transform(BASE, optical_frame, time)
        except TransformException:
            return None, None, "촬영 시점 Camera → Base TF 없음"
        try:
            base_to_map = self.buffer.lookup_transform(MAP, BASE, time)
        except TransformException:
            return camera_to_base, None, "촬영 시점 Base → Map TF 없음"
        return camera_to_base, base_to_map, "촬영 시점 TF 사용 가능"

    # 카메라 좌표(m)를 (로봇 기준 좌표, 지도 좌표, 못 구한 이유)로 바꾼다. 못 구한 좌표는 None이다.
    # capture_tf는 at_capture()의 결과다.
    def locate(self, xyz, capture_tf):
        camera_to_base, base_to_map, status = capture_tf
        if camera_to_base is None:
            return None, None, status
        point = PointStamped()
        point.point.x, point.point.y, point.point.z = xyz
        if self.optical_rotation_rad:  # 카메라가 기울어진 만큼 점을 돌린다
            cosine, sine = cos(self.optical_rotation_rad), sin(self.optical_rotation_rad)
            y, z = point.point.y, point.point.z  # 두 계산에 회전 전 좌표를 쓴다
            point.point.y = cosine * y - sine * z
            point.point.z = sine * y + cosine * z
        base = transform_point(point, camera_to_base)
        if base is None:
            return None, None, 'Camera → Base 좌표 변환 실패'
        base_xyz = [base.point.x, base.point.y, base.point.z]
        if base_to_map is None:
            return base_xyz, None, status
        mapped = transform_point(base, base_to_map)
        if mapped is None:
            return base_xyz, None, 'Base → Map 좌표 변환 실패'
        return base_xyz, [mapped.point.x, mapped.point.y, mapped.point.z], ''
