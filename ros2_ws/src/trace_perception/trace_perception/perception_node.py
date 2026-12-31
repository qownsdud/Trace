"""비전 노드. 로봇 한 대를 맡아 영상을 받고, 모드에 맞는 갈래를 실행해 관제로 보낸다.

로봇이 두 대면 네임스페이스만 바꿔 두 번 켠다. 판단은 mode_logic.py, 모델은 detector.py,
좌표는 depth_localization/에 있고, 이 파일은 받고 보내는 일과 순서만 맡는다.
"""
from threading import Lock
import time
from types import SimpleNamespace
import uuid

from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage
from trace_interfaces.msg import DetectionEvent, GuardAlert, PerceptionStatus
from trace_interfaces.srv import SetPerceptionMode

from .depth_localization.batch_localization import localize_batch
from .depth_localization.localization import RobotTransforms
from .detector import Detector
from .frame_builder import crop_jpeg, FrameBuilder
from .mode_logic import GuardBranch, PatrolBranch, RequestBranch

Mode = SetPerceptionMode.Request
RETRY_SEC = 5.0  # 모델을 못 불러왔을 때 다시 해 보는 간격(초)

# perception.yaml에서 읽을 설정과 종류. 값은 yaml에만 둔다.
PARAMETERS = {
    'yoloe_weights': str, 'finetuned_weights': str, 'device': str, 'image_size': int, 'confidence': float,
    'patrol_names': list, 'process_hz': float, 'pair_slop_sec': float, 'camera_timeout_sec': float,
    'focal_scale': float, 'robot1_camera_pitch_deg': float, 'depth_min_mm': int, 'depth_max_mm': int,
    'same_item_radius_m': float, 'guard_radius_m': float, 'guard_missing_sec': float, 'crop_margin': float,
}
PARAMETER_TYPES = {
    str: rclpy.Parameter.Type.STRING, int: rclpy.Parameter.Type.INTEGER,
    float: rclpy.Parameter.Type.DOUBLE, list: rclpy.Parameter.Type.STRING_ARRAY,
}


class PerceptionNode(Node):
    """로봇 한 대의 비전 노드."""

    # ------------------------------------------------------------------ 켜기
    def __init__(self, detector=None, **kwargs):
        super().__init__('trace_perception_node', **kwargs)
        self.robot_id = self.get_namespace().strip('/')
        if not self.robot_id:
            raise SystemExit('로봇을 정해야 합니다. 예: --ros-args -r __ns:=/robot2')
        self.config = SimpleNamespace(**{name: self._read(name, kind) for name, kind in PARAMETERS.items()})

        self.lock = Lock()  # 아래 값은 여러 콜백이 함께 쓰므로 잠그고 바꾼다
        self.request = Mode()  # 관제의 마지막 명령. 처음은 쉬기(0)
        self.branch = None  # 지금 모드의 갈래. 쉬기면 None
        self.latest_pair = None  # 아직 처리하지 않은 가장 새 영상 한 쌍
        self.last_pair_time = None  # 마지막으로 영상을 받은 때(노트북 시계)
        self.last_frame_stamp = Time().to_msg()  # 마지막 영상의 촬영 시각
        self.last_infer_stamp = Time().to_msg()  # 마지막으로 탐지를 마친 시각
        self.detector_failed = False

        self.detector = detector or self._load_detector()  # 시험할 때는 가짜 탐지기를 넣는다
        self.builder = FrameBuilder(self.config.focal_scale, self.config.depth_min_mm, self.config.depth_max_mm)
        # 로봇의 TF를 켤 때부터 계속 받아 모아 둔다. 그래야 사진을 찍은 시각의 위치를 꺼낼 수 있다.
        self.transforms = RobotTransforms(self, self.robot_id, SimpleNamespace(
            base_frame='base_link', map_frame='map', tf_max_age=5.0, timeout=2.0,
            tf_topic='/{namespace}/tf', tf_static_topic='/{namespace}/tf_static',
            robot1_camera_pitch_deg=self.config.robot1_camera_pitch_deg))
        self._open_outputs()
        self._open_inputs()
        self.get_logger().info(f'{self.robot_id} 비전 노드 준비됨. 쉬기(0)로 시작합니다')

    def _read(self, name, kind):
        self.declare_parameter(name, PARAMETER_TYPES[kind])
        try:
            return self.get_parameter(name).value
        except rclpy.exceptions.ParameterUninitializedException:
            raise SystemExit(f'설정 {name}이(가) 없습니다. perception.launch.py로 켜세요') from None

    def _load_detector(self):
        c = self.config
        while True:
            try:
                return Detector(c.yoloe_weights, c.finetuned_weights, c.device, c.image_size, c.confidence)
            except Exception as error:  # 파일이 없거나 GPU 메모리가 부족해도 꺼지지 않고 다시 해 본다
                self.get_logger().error(f'모델을 불러오지 못했습니다. {RETRY_SEC:g}초 뒤 다시 합니다: {error}')
                time.sleep(RETRY_SEC)

    def _open_outputs(self):
        self.detection_pub = self.create_publisher(DetectionEvent, 'perception/detections', 10)
        self.guard_pub = self.create_publisher(GuardAlert, 'perception/guard_alert', 10)
        self.status_pub = self.create_publisher(PerceptionStatus, 'perception/status', 5)

    def _open_inputs(self):
        # 모델이 도는 동안에도 명령과 상태 보고가 멈추지 않게 묶음을 나눈다.
        control = MutuallyExclusiveCallbackGroup()
        vision = MutuallyExclusiveCallbackGroup()
        self.create_service(SetPerceptionMode, 'set_perception_mode', self.on_set_mode, callback_group=control)
        self.create_timer(1.0, self.publish_status, callback_group=control)
        self.create_timer(1.0 / self.config.process_hz, self.process_latest, callback_group=vision)
        qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        color, depth = 'oakd/rgb', 'oakd/stereo'
        self.create_subscription(CameraInfo, color + '/camera_info',
                                 lambda msg: self.builder.set_info('color_info', msg), qos)
        self.create_subscription(CameraInfo, depth + '/camera_info',
                                 lambda msg: self.builder.set_info('depth_info', msg), qos)
        self.image_subs = [  # 지워지지 않게 변수에 남겨 둔다
            Subscriber(self, CompressedImage, color + '/image_raw/compressed', qos_profile=qos),
            Subscriber(self, CompressedImage, depth + '/image_raw/compressedDepth', qos_profile=qos),
        ]
        self.sync = ApproximateTimeSynchronizer(self.image_subs, 5, self.config.pair_slop_sec)
        self.sync.registerCallback(self.on_pair)

    # -------------------------------------------------------------- 관제의 명령
    def on_set_mode(self, request, response):
        """모드 번호를 보고 알맞은 갈래를 새로 만든다. 못 하는 명령이면 이전 모드를 그대로 둔다."""
        try:
            branch = self._make_branch(request)
        except ValueError as error:
            response.success, response.message = False, str(error)
            self.get_logger().warning(f'명령을 거부했습니다: {error}')
            return response
        with self.lock:
            self.request, self.branch = request, branch
            self.latest_pair = None  # 명령을 받기 전에 찍은 영상은 쓰지 않는다
        response.success, response.message = True, f'모드 {request.mode}(으)로 바꿨습니다'
        self.get_logger().info(f'{response.message}. 찾을 이름: {branch.names if branch else "없음"}')
        return response

    def _make_branch(self, request):
        c = self.config
        names = [name.strip() for name in request.text_prompts if name.strip()]
        target = (request.target_point.x, request.target_point.y)
        rejected = [(point.x, point.y) for point in request.rejected_points]
        if request.mode == Mode.MODE_IDLE:
            return None
        if request.mode == Mode.MODE_PATROL:
            return PatrolBranch(c.patrol_names, c.same_item_radius_m)
        if request.mode not in (Mode.MODE_ACTIVE_SEARCH, Mode.MODE_SPOT_VERIFY, Mode.MODE_GUARD):
            raise ValueError(f'쓰지 않는 모드입니다: {request.mode}')
        if not names:
            raise ValueError('찾을 물품의 영어 이름(text_prompts)이 비어 있습니다')
        if request.mode == Mode.MODE_ACTIVE_SEARCH:
            return RequestBranch(names, c.same_item_radius_m, rejected)
        if request.mode == Mode.MODE_SPOT_VERIFY:
            return RequestBranch(names, c.same_item_radius_m, rejected, target)
        return GuardBranch(names, target, c.guard_radius_m, c.guard_missing_sec, c.camera_timeout_sec)

    # -------------------------------------------------------------- 영상 처리
    def on_pair(self, color, depth):
        """영상 한 쌍이 오면 가장 새것만 남긴다. 여기서는 풀지 않아 쉬는 동안 컴퓨터를 쓰지 않는다."""
        with self.lock:
            self.last_pair_time = time.monotonic()
            self.last_frame_stamp = color.header.stamp
            self.latest_pair = (color, depth) if self.branch else None

    def process_latest(self):
        """1초에 3번: 가장 새 영상 → 탐지 → 지도 좌표 → 갈래의 판단 → 보내기."""
        with self.lock:
            pair, self.latest_pair = self.latest_pair, None
            branch, request = self.branch, self.request
        if pair is None or branch is None:
            return
        try:
            frame = self.builder.build(*pair)
            items = self.find(frame, branch.names)
            if items:
                self.locate(frame, items)
        except Exception as error:  # 영상 한 장의 문제로 노드가 꺼지지 않게 한다
            self.get_logger().error(f'영상을 처리하지 못했습니다: {error}', throttle_duration_sec=2.0)
            return
        with self.lock:
            # 모델이 도는 사이 관제가 모드를 바꿨으면 이 결과는 버린다.
            if self.branch is not branch:
                return
            decision = branch.handle(items, frame.rgb_stamp / 1e9)
            if decision.finished:
                self.request, self.branch = Mode(), None  # 하나 보냈으니 쉬면서 다음 명령을 기다린다
        for item in decision.reports:
            self.publish_detection(frame, item, request)
        if decision.missing_sec is not None:
            self.publish_guard_alert(decision.missing_sec, request)

    def find(self, frame, names):
        try:
            items = self.detector.detect(frame.color, names)
        except Exception:
            self.detector_failed = True
            raise
        self.detector_failed = False
        self.last_infer_stamp = self.get_clock().now().to_msg()
        return items

    def locate(self, frame, items):
        """찾은 물품마다 지도 좌표를 채운다. 못 구한 물품은 None으로 남는다."""
        results = localize_batch(frame, [{'bbox': item.bbox} for item in items],
                                 self.transforms, robot_id=self.robot_id)
        for item, result in zip(items, results):
            item.map_xyz = result['map_xyz_m']
            if item.map_xyz is None:
                self.get_logger().warning(f'{item.label}의 좌표를 못 구했습니다: {result["reason"]}',
                                          throttle_duration_sec=2.0)

    # -------------------------------------------------------------- 관제로 보내기
    def publish_detection(self, frame, item, request):
        message = DetectionEvent()
        message.header.stamp = Time(nanoseconds=frame.rgb_stamp).to_msg()  # 사진을 찍은 시각
        message.header.frame_id = 'map'
        message.robot_id = self.robot_id
        message.mission_id = request.mission_id
        message.candidate_id = f'{self.robot_id}-{uuid.uuid4().hex[:8]}'
        message.mode = request.mode
        message.label = item.label
        message.confidence = item.confidence
        message.object_pose.x, message.object_pose.y, message.object_pose.z = item.map_xyz
        message.snapshot_jpeg.header = message.header
        message.snapshot_jpeg.format = 'jpeg'
        message.snapshot_jpeg.data = crop_jpeg(frame.color, item.bbox, self.config.crop_margin)
        self.detection_pub.publish(message)
        self.get_logger().info(f'보냄: {item.label} ({item.map_xyz[0]:.2f}, {item.map_xyz[1]:.2f}) '
                               f'점수 {item.confidence:.2f}')

    def publish_guard_alert(self, missing_sec, request):
        message = GuardAlert()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.robot_id = self.robot_id
        message.mission_id = request.mission_id
        message.is_missing = True
        message.missing_duration_sec = float(missing_sec)
        message.reason = 'OCCLUDED_OR_NOT_DETECTED'
        self.guard_pub.publish(message)
        self.get_logger().warning(f'물품이 {missing_sec:.1f}초 동안 안 보입니다')

    def publish_status(self):
        """쉬는 중이어도, 물품이 없어도 1초마다 보낸다."""
        message = PerceptionStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.robot_id = self.robot_id
        with self.lock:
            message.mode = self.request.mode
            message.last_frame_stamp = self.last_frame_stamp
            message.last_infer_stamp = self.last_infer_stamp
            last = self.last_pair_time
        if last is None or time.monotonic() - last > self.config.camera_timeout_sec:
            message.error_code = 'ERR_CAMERA_LOST'
        elif self.detector_failed:
            message.error_code = 'ERR_DETECTOR_FAILURE'
        self.status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = PerceptionNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
