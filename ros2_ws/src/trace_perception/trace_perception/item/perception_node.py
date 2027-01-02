"""물품 찾기 노드. 로봇 한 대를 맡아 영상을 받고, 모드에 맞는 갈래를 실행해 관제로 보낸다.

로봇이 두 대면 로봇 이름만 바꿔 두 번 켠다. 한쪽이 꺼져도 다른 쪽은 계속 돈다.
이 파일은 받고 보내는 일과 순서만 맡는다. 나머지는 아래 파일에 있다.
    detector.py          : 모델로 물품 찾기
    frame_builder.py     : 컬러와 Depth 맞추기
    depth_localization/  : 지도 좌표 구하기
    map_area.py          : 지도 안에 있는 물품인지 보기
    patrol_filter.py     : 순찰에서만 쓰는 거르기(충전 독, 사람이 든 것, 떠 있는 것, 상대 로봇)
    mode_logic.py        : 보낼지 말지 판단
"""
from threading import Lock
import time
import uuid

from geometry_msgs.msg import PoseWithCovarianceStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage
from tf2_msgs.msg import TFMessage
from trace_interfaces.msg import DetectionEvent, GuardAlert, PerceptionStatus
from trace_interfaces.srv import SetPerceptionMode

from .depth_localization.batch_localization import localize_batch
from .depth_localization.localization import RobotTransforms
from .detector import Detector
from .frame_builder import crop_jpeg, decode_color, FrameBuilder, stamp_ns
from .map_area import MapArea
from .mode_logic import CandidateFilter, GuardBranch, PatrolBranch, RequestBranch
from .patrol_filter import OtherRobots, PatrolFilter
from ..common import MODE_REGISTER, MODE_TRACK, number, open_csv, read_config, run_node

Mode = SetPerceptionMode.Request  # 모드 번호(MODE_IDLE 등)가 들어 있는 명령 메시지
RETRY_SEC = 5.0  # 모델을 못 불러왔을 때 다시 해 보는 간격(초)
ROBOTS = ('robot1', 'robot2')  # 함께 다니는 로봇. 내가 아닌 쪽의 위치를 받는다

# perception.yaml에서 읽을 설정과 자료형. 값과 그 이유는 yaml에만 적는다.
PARAMETERS = {
    'yoloe_weights': str, 'finetuned_weights': str, 'device': str, 'image_size': int,
    'confidence': float, 'finetuned_confidence': float, 'patrol_names': list,
    'process_hz': float, 'pair_slop_sec': float, 'camera_timeout_sec': float,
    'focal_scale': float, 'robot1_camera_pitch_deg': float, 'depth_min_mm': int, 'depth_max_mm': int,
    'confirm_hits': int, 'confirm_window': int, 'same_item_radius_m': float,
    'min_distance_m': float, 'max_distance_m': float, 'map_margin_m': float,
    'guard_radius_m': float, 'guard_missing_sec': float, 'crop_margin': float, 'log_csv': str,
    # 순찰에서만 쓰는 거르기
    'same_box_overlap': float, 'dock_overlap': float, 'person_margin': float, 'person_overlap': float, 'person_gap_m': float,
    'floor_height_m': float, 'floor_band_m': float, 'floor_tolerance_m': float, 'floor_max_slope': float,
    'floor_min_ratio': float, 'height_min_known': float, 'same_depth_m': float, 'patrol_depth_max_m': float,
    'robot_radius_m': float, 'robot_pose_max_age_sec': float, 'robot_pose_max_covariance': float,
}
LOG_HEAD = ['영상 번호', '받은 시각(초)', '지연(ms)', '모드', '이름', '점수', '거리(m)', '깊이 Z(m)',
            '지도 x', '지도 y', '보냄']


class PerceptionNode(Node):
    """로봇 한 대의 물품 찾기 노드."""

    # ------------------------------------------------------------------ 켜기
    def __init__(self, detector=None, **kwargs):
        """설정과 모델을 준비하고 토픽과 서비스를 연다. detector는 시험할 때 가짜 모델을 넣는 자리다."""
        super().__init__('trace_perception_node', **kwargs)
        self.robot_id = self.get_namespace().strip('/')  # '/robot1'에서 'robot1'만 꺼낸다
        if not self.robot_id:
            raise SystemExit('로봇을 정해야 합니다. 예: --ros-args -r __ns:=/robot2')
        self.config = read_config(self, PARAMETERS, 'perception.launch.py')

        # 아래 값은 여러 콜백이 동시에 읽고 쓴다. 섞이지 않게 바꿀 때마다 lock으로 잠근다.
        self.lock = Lock()
        self.request = Mode()  # 관제의 마지막 명령. 처음은 쉬기(0)
        self.branch = None  # 지금 모드의 갈래. 쉬기면 None
        self.latest_pair = None  # 아직 처리하지 않은 가장 새 영상 (컬러, Depth, 받은 때)
        self.last_pair_time = None  # 마지막으로 영상을 받은 때. 노트북 시계로 재서 영상 끊김을 안다
        self.last_frame_stamp = Time().to_msg()  # 마지막 영상을 찍은 시각(상태 보고용)
        self.last_infer_stamp = Time().to_msg()  # 마지막으로 탐지를 마친 시각(상태 보고용)
        self.detector_failed = False  # 마지막 탐지가 오류로 끝났는지

        self.detector = detector or self._load_detector()
        self.builder = FrameBuilder(self.config.focal_scale, self.config.depth_min_mm, self.config.depth_max_mm)
        self.map_area = MapArea(self.config.map_margin_m)
        # 순찰에서만 쓰는 거르기. 뺀 이유는 2초에 한 번까지만 화면에 적는다.
        self.patrol_filter = PatrolFilter(
            self.config, lambda text: self.get_logger().info(text, throttle_duration_sec=2.0))
        self.other_robots = OtherRobots(self.config.robot_radius_m, self.config.robot_pose_max_age_sec,
                                        self.config.robot_pose_max_covariance)
        # 로봇의 위치 정보(TF)를 켤 때부터 계속 모아 둔다. 그래야 사진을 찍은 순간의 위치를 나중에 꺼낼 수 있다.
        self.transforms = RobotTransforms(self, self.robot_id, self.config.robot1_camera_pitch_deg)
        # 검증 기록은 켤 때 log:=이름을 준 경우에만 남긴다.
        self.log_file = None
        self.frame_count = 0  # 기록에 적는 영상 번호
        if self.config.log_csv:
            self.log_file, self.log = open_csv(self.config.log_csv.replace('{robot}', self.robot_id), LOG_HEAD)
        self._open_outputs()
        self._open_inputs()  # 모든 준비가 끝난 뒤에 받기 시작한다
        self.get_logger().info(f'{self.robot_id} 비전 노드 준비됨. 쉬기(0)로 시작합니다')

    def _load_detector(self):
        """모델을 불러온다. 파일이 없거나 GPU 메모리가 부족해도 꺼지지 않고 될 때까지 다시 해 본다."""
        c = self.config
        while True:
            try:
                return Detector(c.yoloe_weights, c.finetuned_weights, c.device, c.image_size, c.confidence,
                                c.finetuned_confidence)
            except Exception as error:
                self.get_logger().error(f'모델을 불러오지 못했습니다. {RETRY_SEC:g}초 뒤 다시 합니다: {error}')
                time.sleep(RETRY_SEC)

    def _open_outputs(self):
        """관제로 보내는 토픽 세 개를 연다. 이름 앞에는 로봇 이름이 저절로 붙는다."""
        self.detection_pub = self.create_publisher(DetectionEvent, 'perception/detections', 10)  # 찾은 물품
        self.guard_pub = self.create_publisher(GuardAlert, 'perception/guard_alert', 10)  # 안 보임, 다시 보임
        self.status_pub = self.create_publisher(PerceptionStatus, 'perception/status', 5)  # 1초마다 상태

    def _open_inputs(self):
        """관제의 명령과 로봇의 영상을 받기 시작한다."""
        # 같은 묶음끼리는 차례로, 다른 묶음끼리는 동시에 실행된다.
        # 묶음을 나눠서 모델이 도는 동안에도 명령과 상태 보고가 멈추지 않게 한다.
        control = MutuallyExclusiveCallbackGroup()
        vision = MutuallyExclusiveCallbackGroup()
        self.create_service(SetPerceptionMode, 'set_perception_mode', self.on_set_mode, callback_group=control)
        # 관제는 이용객 등록(6)·추적(7)도 위 서비스로 보낸다. 웹캠을 맡은 follow_node에 그대로 넘겨준다.
        self.follow_client = self.create_client(SetPerceptionMode, 'follow/set_mode', callback_group=control)
        self.create_timer(1.0, self.publish_status, callback_group=control)
        self.create_timer(1.0 / self.config.process_hz, self.process_latest, callback_group=vision)
        # 영상은 놓치면 다음 것을 쓰면 되므로 다시 보내 달라고 하지 않는다(BEST_EFFORT).
        qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info',
                                 lambda message: self.builder.set_info('color_info', message), qos)
        self.create_subscription(CameraInfo, 'oakd/stereo/camera_info',
                                 lambda message: self.builder.set_info('depth_info', message), qos)
        # 지도는 localization이 켜질 때 한 번만 보낸다. 늦게 켜도 받을 수 있게 TRANSIENT_LOCAL로 받는다.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched, callback_group=control)
        for robot in ROBOTS:
            if robot != self.robot_id:
                self._listen_other_robot(robot, latched)
        # 컬러와 Depth는 따로 온다. 찍은 시각의 차이가 pair_slop_sec 안인 것끼리 짝지어 on_pair에 준다.
        # 숫자 5는 짝을 기다리며 쌓아 두는 영상 수다.
        color = Subscriber(self, CompressedImage, 'oakd/rgb/image_raw/compressed', qos_profile=qos)
        depth = Subscriber(self, CompressedImage, 'oakd/stereo/image_raw/compressedDepth', qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer([color, depth], 5, self.config.pair_slop_sec)
        self.sync.registerCallback(self.on_pair)

    def _listen_other_robot(self, robot, latched):
        """상대 로봇의 위치(TF)와 위치 오차(amcl_pose)를 받는다. 이름이 '/'로 시작하면 내 로봇 이름이 앞에 붙지 않는다."""
        others = self.other_robots
        # 움직이는 TF는 계속 오므로 놓쳐도 된다. 고정 TF와 amcl_pose는 가끔만 오므로 마지막 것을 꼭 받는다.
        moving = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        fixed = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, f'/{robot}/tf', lambda m: others.on_tf(robot, m), moving)
        self.create_subscription(TFMessage, f'/{robot}/tf_static', lambda m: others.on_static_tf(robot, m), fixed)
        self.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                                 lambda m: others.on_amcl(robot, m), latched)

    def on_map(self, message):
        """지도를 받으면 지도 밖의 물품을 거르기 시작한다."""
        self.map_area.set_map(message)
        self.get_logger().info('지도를 받았습니다. 지도 밖의 물품은 보내지 않습니다')

    # -------------------------------------------------------------- 관제의 명령
    def on_set_mode(self, request, response):
        """관제가 모드를 바꿀 때 불린다. 못 하는 명령이면 거부하고 이전 모드를 그대로 둔다."""
        try:
            branch = self._make_branch(request)
        except ValueError as error:
            response.success, response.message = False, str(error)
            self.get_logger().warning(f'명령을 거부했습니다: {error}')
            return response
        with self.lock:
            self.request, self.branch = request, branch
            self.latest_pair = None  # 명령을 받기 전에 찍은 영상은 쓰지 않는다
        if self.follow_client.service_is_ready():
            self.follow_client.call_async(request)  # 다른 모드도 넘겨야 안내가 끝난 것을 안다. 답은 기다리지 않는다
        response.success, response.message = True, f'모드 {request.mode}(으)로 바꿨습니다'
        self.get_logger().info(f'{response.message}. 찾을 이름: {branch.names if branch else "없음"}')
        return response

    def _make_branch(self, request):
        """모드 번호에 맞는 갈래를 새로 만든다. 새로 만들기 때문에 앞 명령의 기록은 남지 않는다."""
        c = self.config
        if request.mode in (MODE_REGISTER, MODE_TRACK):  # 안내하는 로봇은 물품을 찾지 않는다
            if not self.follow_client.service_is_ready():
                raise ValueError('이용객 확인 노드(follow_node)가 켜져 있지 않습니다')
            return None
        if request.mode == Mode.MODE_IDLE:
            return None
        if request.mode == Mode.MODE_PATROL:  # 순찰은 찾을 이름을 설정 파일에서 가져온다
            return PatrolBranch(list(self.patrol_filter.names), c.same_item_radius_m, self._make_filter())
        if request.mode not in (Mode.MODE_ACTIVE_SEARCH, Mode.MODE_SPOT_VERIFY, Mode.MODE_GUARD):
            raise ValueError(f'쓰지 않는 모드입니다: {request.mode}')
        # 여기부터는 무엇을 찾을지 관제가 알려 줘야 하는 모드다.
        names = [name.strip() for name in request.text_prompts if name.strip()]  # 빈 이름은 뺀다
        if not names:
            raise ValueError('찾을 물품의 영어 이름(text_prompts)이 비어 있습니다')
        target = (request.target_point.x, request.target_point.y)
        if request.mode == Mode.MODE_GUARD:
            return GuardBranch(names, target, c.guard_radius_m, c.guard_missing_sec, c.camera_timeout_sec)
        rejected = [(point.x, point.y) for point in request.rejected_points]
        if request.mode == Mode.MODE_ACTIVE_SEARCH:
            target = None  # 탐색은 어디에 있는지 모르므로 위치 조건이 없다
        return RequestBranch(names, c.same_item_radius_m, self._make_filter(), rejected, target)

    def _make_filter(self):
        """5장 중 3장, 거리, 지도 안인지로 거르는 도구를 만든다."""
        c = self.config
        return CandidateFilter(c.confirm_hits, c.confirm_window, c.same_item_radius_m,
                               c.min_distance_m, c.max_distance_m, self.map_area.contains)

    # -------------------------------------------------------------- 영상 처리
    def on_pair(self, color, depth):
        """영상 한 쌍이 올 때마다 불린다. 압축을 풀지 않고 가장 새것만 남긴다."""
        with self.lock:
            self.last_pair_time = time.monotonic()  # 쉬는 중에도 적어야 카메라가 살아 있는지 안다
            self.last_frame_stamp = color.header.stamp
            self.latest_pair = (color, depth, self.last_pair_time) if self.branch else None

    def process_latest(self):
        """1초에 3번 불린다. 영상 한 장을 찾기 → 좌표 → 판단 → 보내기 순서로 처리한다."""
        # 가장 새 영상을 꺼내고 자리를 비운다. 같은 영상을 두 번 처리하지 않는다.
        with self.lock:
            pair, self.latest_pair = self.latest_pair, None
            branch, request = self.branch, self.request
        if pair is None or branch is None:  # 새 영상이 없거나 쉬는 중
            return
        color, depth, received = pair
        try:
            image = decode_color(color)
            items = self.find(image, branch.names)
            # Depth를 풀고 맞추는 데 시간이 걸리므로 물품을 찾은 영상에서만 한다.
            if items and request.mode == Mode.MODE_PATROL:
                items = self.find_lost_items(image, color, depth, items)
            elif items:
                self.locate(self.builder.build(image, color, depth), items)
        except Exception as error:  # 영상 한 장의 문제로 노드가 꺼지지 않게 한다
            self.get_logger().error(f'영상을 처리하지 못했습니다: {error}', throttle_duration_sec=2.0)
            return
        stamp = stamp_ns(color)  # 사진을 찍은 시각
        with self.lock:
            if self.branch is not branch:  # 모델이 도는 사이 관제가 모드를 바꿨으면 이 결과는 버린다
                return
            decision = branch.handle(items, stamp / 1e9)
            if decision.finished:  # 탐색은 하나를 보내면 끝이므로 쉬면서 다음 명령을 기다린다
                self.request, self.branch = Mode(), None
        # 판단한 결과를 관제로 보낸다.
        for item in decision.reports:
            self.publish_detection(image, stamp, item, request)
        if decision.missing_sec is not None:
            self.publish_guard_alert(True, decision.missing_sec, request)
        if decision.found_again:
            self.publish_guard_alert(False, 0.0, request)
        self._write_log(received, request.mode, items, decision.reports)

    def find(self, image, names):
        """모델로 물품을 찾는다. 성공했는지도 적어 두어 상태 보고에 쓴다."""
        try:
            items = self.detector.detect(image, names)
        except Exception:
            self.detector_failed = True
            raise  # 오류 처리는 process_latest가 한다
        self.detector_failed = False
        self.last_infer_stamp = self.get_clock().now().to_msg()
        return items

    def find_lost_items(self, image, color, depth, found):
        """순찰에서만 부른다. 분실물이 아닌 것을 빼고, 남은 물품의 좌표를 채워 돌려준다."""
        items, persons, docks = self.patrol_filter.sort(found)
        items = self.patrol_filter.drop_docks(items, docks)
        if not items:  # 사람이나 충전 독만 보였다. 시간이 걸리는 Depth는 풀지 않는다
            return []
        frame = self.builder.build(image, color, depth)
        items = self.patrol_filter.drop_unlikely(items, persons, frame, self.transforms)
        self.locate(frame, items)
        return self.patrol_filter.drop_robots(items, self.other_robots, stamp_ns(color))

    def locate(self, frame, items):
        """찾은 물품마다 거리와 지도 좌표를 채운다. 못 구한 물품은 None으로 남는다."""
        results = localize_batch(frame, [item.bbox for item in items], self.transforms)
        for item, result in zip(items, results):  # 결과는 넣은 순서대로 나온다
            item.map_xyz = result['map_xyz_m']
            item.distance_m = result['distance_m']
            item.depth_m = result['xyz_m'][2] if result['xyz_m'] else None
            if item.map_xyz is None:
                self.get_logger().warning(f'{item.label}의 좌표를 못 구했습니다: {result["reason"]}',
                                          throttle_duration_sec=2.0)

    def _write_log(self, received, mode, items, reports):
        """검증 기록을 남긴다. 물품마다 한 줄을 쓰고, 못 찾은 영상도 세도록 빈 줄 하나를 쓴다."""
        if self.log_file is None:
            return
        self.frame_count += 1
        delay_ms = (time.monotonic() - received) * 1000  # 영상을 받은 때부터 결과를 보낼 때까지
        head = [self.frame_count, number(received), f'{delay_ms:.0f}', mode]
        if not items:
            self.log.writerow(head + [''] * (len(LOG_HEAD) - len(head)))
        for item in items:
            x, y = item.map_xyz[:2] if item.map_xyz else (None, None)
            sent = int(any(item is report for report in reports))  # 관제로 보낸 물품이면 1
            self.log.writerow(head + [item.label, number(item.confidence), number(item.distance_m),
                                      number(item.depth_m), number(x), number(y), sent])
        self.log_file.flush()  # 갑자기 꺼져도 기록이 남게 바로 저장한다

    # -------------------------------------------------------------- 관제로 보내기
    def publish_detection(self, image, stamp, item, request):
        """찾은 물품의 이름, 위치, 사진을 보낸다."""
        message = DetectionEvent()
        message.header.stamp = Time(nanoseconds=stamp).to_msg()  # 보낸 시각이 아니라 사진을 찍은 시각
        message.header.frame_id = 'map'  # 좌표가 지도 기준이라는 뜻
        message.robot_id = self.robot_id
        message.mission_id = request.mission_id  # 어느 명령의 결과인지 관제가 알 수 있게 돌려준다
        message.candidate_id = f'{self.robot_id}-{uuid.uuid4().hex[:8]}'  # 겹치지 않는 번호
        message.mode = request.mode
        message.label = item.label
        message.confidence = item.confidence
        message.object_pose.x, message.object_pose.y, message.object_pose.z = item.map_xyz
        message.snapshot_jpeg.header = message.header
        message.snapshot_jpeg.format = 'jpeg'
        message.snapshot_jpeg.data = crop_jpeg(image, item.bbox, self.config.crop_margin)
        self.detection_pub.publish(message)
        self.get_logger().info(f'보냄: {item.label} ({item.map_xyz[0]:.2f}, {item.map_xyz[1]:.2f}) '
                               f'거리 {item.distance_m:.2f}m 점수 {item.confidence:.2f}')

    def publish_guard_alert(self, is_missing, missing_sec, request):
        """지키던 물품이 안 보이거나(True) 다시 보인다고(False) 알린다."""
        message = GuardAlert()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.robot_id = self.robot_id
        message.mission_id = request.mission_id
        message.is_missing = is_missing
        message.missing_duration_sec = missing_sec
        # 가려진 것인지 누가 가져간 것인지 영상만으로는 알 수 없어 '안 보임'으로만 알린다.
        message.reason = 'OCCLUDED_OR_NOT_DETECTED' if is_missing else 'DETECTED_AGAIN'
        self.guard_pub.publish(message)
        text = f'물품이 {missing_sec:.1f}초 동안 안 보입니다' if is_missing else '물품이 다시 보입니다'
        self.get_logger().info(text)

    def publish_status(self):
        """1초마다 상태를 보낸다. 쉬는 중이어도 보내야 관제가 노드가 살아 있는지 안다."""
        message = PerceptionStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.robot_id = self.robot_id
        with self.lock:
            message.mode = self.request.mode
            message.last_frame_stamp = self.last_frame_stamp
            message.last_infer_stamp = self.last_infer_stamp
            last = self.last_pair_time
        # 정상이면 오류 칸(error_code)을 빈 글자로 둔다.
        if last is None or time.monotonic() - last > self.config.camera_timeout_sec:
            message.error_code = 'ERR_CAMERA_LOST'
        elif self.detector_failed:
            message.error_code = 'ERR_DETECTOR_FAILURE'
        self.status_pub.publish(message)

    def destroy_node(self):
        """노드를 끌 때 기록 파일을 닫는다."""
        if self.log_file is not None:
            self.log_file.close()
        super().destroy_node()


def main():
    """ros2 run과 launch가 부르는 시작점. 명령, 영상, 상태 보고가 겹쳐도 되게 4개까지 동시에 실행한다."""
    run_node(PerceptionNode, threads=4)


if __name__ == '__main__':
    main()
