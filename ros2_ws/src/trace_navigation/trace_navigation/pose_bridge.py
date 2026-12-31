"""`TF(map -> base_link)` + `amcl_pose` 공분산을 결합해 `RobotPose`를 15 Hz로 발행한다.

실물 `/robot1` 검증 결과 반영(`2026-12-30`):
- `/{ns}/amcl_pose` 발행 QoS는 `RELIABLE + TRANSIENT_LOCAL`이며 정지 중에는 새 메시지가 오지 않는다.
  따라서 반드시 `TRANSIENT_LOCAL` 구독으로 마지막 latched 공분산 값을 받아와야 한다.
- Nav2 AMCL은 `map -> odom` TF를 약 `+1.0 s` 미래 타임스탬프로 발행한다.
  따라서 `tf_age = now_sec - tf_stamp_sec` 검사 시 `-2.0 <= tf_age <= tf_stale_sec` 범위를 허용한다.
- `/{ns}/robot_pose`는 `IF-07` 규약대로 `BEST_EFFORT`, `KEEP_LAST(5)`, `VOLATILE`로 발행한다.
"""
import math
import os
import threading
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
import tf2_ros
from trace_interfaces.msg import RobotPose
import yaml

# 미래 타임스탬프 허용 하한(초): 실물 AMCL +1.0 s 여유 포함
MIN_TF_AGE_SEC = -2.0


def load_zone_points(zones_file: str) -> List[Tuple[str, float, float]]:
    """`zones.yaml`에서 `(zone_id, x, y)` 탐색·안전 도착 좌표 목록을 읽어 온다.

    파일 경로가 비어 있거나 파일이 없으면 예외 대신 빈 리스트를 반환한다.
    주의:
    - 각 zone의 `search_waypoints`와 `safe_arrival_pose`(x, y가 있는 경우)를 모두 포함한다.
    - `dock_approach_poses`는 구역 ID 매칭 대상이 아니므로 제외한다(도크 위치는 `zone_id == ''`).
    """
    if not zones_file or not os.path.isfile(zones_file):  # 없으면 매칭 생략
        return []
    try:
        with open(zones_file, encoding='utf-8') as stream:  # 구역 파일 읽기
            data = yaml.safe_load(stream) or {}  # 빈 파일은 빈 dict
        points = []  # (zone_id, x, y) 누적 목록
        for zone in data.get('zones', []):  # dock_approach_poses는 읽지 않음
            candidates = list(zone.get('search_waypoints', []))  # 탐색 지점
            safe = zone.get('safe_arrival_pose')  # 안전 도착 지점(없을 수 있음)
            if isinstance(safe, dict) and 'x' in safe and 'y' in safe:  # 좌표가 있을 때만
                candidates.append(safe)
            points += [  # 구역 ID와 평면 좌표만 저장
                (str(zone['zone_id']), float(point['x']), float(point['y']))
                for point in candidates
            ]
        return points
    except (OSError, yaml.YAMLError, AttributeError,
            KeyError, TypeError, ValueError):  # 형식 오류는 빈 목록
        return []


def match_zone_id(
    x: float,
    y: float,
    zone_points: List[Tuple[str, float, float]],
    match_radius_m: float = 1.2,
) -> str:
    """현재 위치 `(x, y)`에서 가장 가까운 구역 ID를 반환한다(반경 초과 시 빈 문자열)."""
    best_id = ''  # 가장 가까운 구역
    best_distance = float(match_radius_m)  # 허용 반경(m)
    for zone_id, zone_x, zone_y in zone_points:
        distance = math.hypot(x - zone_x, y - zone_y)
        if distance <= best_distance:
            best_id, best_distance = zone_id, distance
    return best_id


class PoseBridge:
    """로봇별 `RobotPose` 메시지를 정지·주행·미정합 상태 모두에서 주기 발행하는 브리지."""

    def __init__(
        self,
        node,
        robot_id: str,
        map_frame: str = 'map',
        base_frame: str = 'base_link',
        publish_hz: float = 15.0,
        max_amcl_cov: float = 0.5,
        tf_stale_sec: float = 3.0,
        zone_match_radius_m: float = 1.2,
        zones_file: str = '',
        amcl_topic_name: str = 'amcl_pose',
        robot_pose_topic_name: str = 'robot_pose',
        tf_buffer: Optional[tf2_ros.Buffer] = None,
    ):
        """TF 리스너, `amcl_pose` 구독, `robot_pose` 발행기와 주기 타이머를 생성한다."""
        self._node = node
        self._robot_id = str(robot_id)
        self._map_frame = str(map_frame)
        self._base_frame = str(base_frame)
        self._publish_hz = max(1.0, float(publish_hz))
        self._max_amcl_cov = float(max_amcl_cov)
        self._tf_stale_sec = float(tf_stale_sec)
        self._zone_match_radius_m = float(zone_match_radius_m)

        # 구역 매칭용 기준점 로드(오류 시 빈 목록 유지)
        self._zone_points = load_zone_points(zones_file)

        # 스레드 안전 콜백 그룹 및 AMCL 공분산 저장소
        self._cb_group = ReentrantCallbackGroup()
        self._amcl_lock = threading.Lock()
        self._has_amcl = False
        self._last_cov = -1.0

        # TF Buffer 및 Listener(테스트 주입 가능, node 실행기를 직접 써 GIL 경합 제거)
        self._tf_buffer = tf_buffer if tf_buffer is not None else tf2_ros.Buffer()
        self._tf_listener = None
        if tf_buffer is None:
            self._tf_listener = tf2_ros.TransformListener(
                self._tf_buffer, node, spin_thread=False)

        # 실물 AMCL 발행 QoS(RELIABLE + TRANSIENT_LOCAL)에 맞춰 latched 메시지 즉시 수신
        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._amcl_sub = node.create_subscription(
            PoseWithCovarianceStamped,
            amcl_topic_name,
            self._on_amcl_pose,
            amcl_qos,
            callback_group=self._cb_group,
        )

        # IF-07 규약 QoS(BEST_EFFORT, KEEP_LAST(5), VOLATILE)로 RobotPose 발행
        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._pose_pub = node.create_publisher(
            RobotPose,
            robot_pose_topic_name,
            pose_qos,
            callback_group=self._cb_group,
        )

        # 정지 중에도 10~20 Hz(기본 15 Hz)로 끊김 없이 발행하는 타이머
        self._timer = node.create_timer(
            1.0 / self._publish_hz,
            self.publish_once,
            callback_group=self._cb_group,
        )

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """마지막 AMCL 공분산(`max(cov[0], cov[7])`)을 스레드 안전하게 갱신한다."""
        cov_x = float(msg.pose.covariance[0])  # x 분산
        cov_y = float(msg.pose.covariance[7])  # y 분산
        valid = math.isfinite(cov_x) and math.isfinite(cov_y)  # NaN·inf 차단
        with self._amcl_lock:
            self._has_amcl = True
            self._last_cov = max(cov_x, cov_y) if valid else -1.0

    def build_robot_pose(self) -> RobotPose:
        """현재 TF와 마지막 AMCL 공분산을 결합해 `RobotPose` 메시지를 구성한다.

        판정 규칙(6A):
        - `tf_ok`: `lookup_transform(map_frame, base_frame, Time())` 성공.
        - `tf_fresh`: `MIN_TF_AGE_SEC <= (now_sec - tf_stamp_sec) <= tf_stale_sec`.
        - `is_localized`: `tf_ok and tf_fresh and has_amcl and (0.0 <= cov <= max_amcl_cov)`.
        - TF 조회 실패 시에도 예외를 던지지 않고 `is_localized=False`, `position_covariance=-1.0`으로 반환.
        """
        now = self._node.get_clock().now()  # 노드 시계(시뮬레이션 시간 지원)
        msg = RobotPose()
        msg.header.stamp = now.to_msg()  # TF 실패 시 현재 시각 사용
        msg.header.frame_id = self._map_frame
        msg.robot_id = self._robot_id
        msg.map_pose.header.stamp = now.to_msg()
        msg.map_pose.header.frame_id = self._map_frame
        msg.map_pose.pose.orientation.w = 1.0  # 기본 방향
        msg.is_localized = False
        msg.position_covariance = -1.0
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time())  # 최신 TF
        except Exception:  # TF가 없거나 연결이 끊긴 경우
            return msg
        stamp = transform.header.stamp
        msg.header.stamp = stamp  # 좌표 측정 시각
        msg.map_pose.header.stamp = stamp
        translation = transform.transform.translation
        msg.map_pose.pose.position.x = translation.x
        msg.map_pose.pose.position.y = translation.y
        msg.map_pose.pose.position.z = translation.z
        msg.map_pose.pose.orientation = transform.transform.rotation
        msg.zone_id = match_zone_id(
            translation.x, translation.y,
            self._zone_points, self._zone_match_radius_m)
        with self._amcl_lock:
            has_amcl, cov = self._has_amcl, self._last_cov
        msg.position_covariance = float(cov)
        tf_age = (  # 초 단위 TF 나이(미래 스탬프면 음수)
            now.nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9))
        msg.is_localized = bool(
            MIN_TF_AGE_SEC <= tf_age <= self._tf_stale_sec
            and has_amcl
            and 0.0 <= cov <= self._max_amcl_cov
        )
        return msg

    def publish_once(self) -> RobotPose:
        """`RobotPose` 메시지를 1회 생성해 발행하고 반환한다."""
        msg = self.build_robot_pose()
        self._pose_pub.publish(msg)
        return msg
