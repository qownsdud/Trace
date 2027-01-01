"""카메라와 추론 모델 없이 실제 비전 노드와 같은 인터페이스를 제공하는 가짜 비전 노드다."""
import math  # 물품과 거절 위치의 거리를 계산한다.
import os  # 사진 파일의 경로를 만든다.
import sys  # 종료 코드를 전달한다.
import time  # 모드를 바꾼 뒤 지난 시간을 잰다.
import uuid  # 겹치지 않는 후보 ID를 만든다.

from ament_index_python.packages import get_package_share_directory  # 설치된 사진을 찾는다.
from rcl_interfaces.msg import ParameterDescriptor  # 파라미터의 성질을 정한다.
from rclpy.node import Node  # ROS 2 노드의 기본 클래스다.
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # 통신 방식을 정한다.
from trace_interfaces.msg import DetectionEvent, GuardAlert, PerceptionStatus  # 비전 메시지다.
from trace_interfaces.srv import SetPerceptionMode  # 비전 모드를 바꾸는 서비스다.
import yaml  # zones.yaml을 읽는다.

from trace_fakes.common import (  # 가짜 노드가 함께 쓰는 기능이다.
    declare_zones_file,  # 구역 파일 경로 읽기
    ensure_no_server,  # 이미 켜진 서버 확인
    FakeStartError,  # 시작할 수 없을 때의 오류
    robot_id_from_namespace,  # 로봇 이름 읽기
    run_node,  # 노드 실행
    SERVER_CHECK_SEC,  # 서버 확인 시간
    watch_duplicate_server,  # 켠 뒤의 서버 확인
)

# 서비스 요청에 정의된 모드 값을 짧게 쓴다.
Mode = SetPerceptionMode.Request
# 받아들이는 모드 여섯 개다.
KNOWN_MODES = (
    Mode.MODE_IDLE,  # 쉬기
    Mode.MODE_PATROL,  # 순찰
    Mode.MODE_PATROL_PLUS_RESEARCH,  # 순찰하며 다시 찾기
    Mode.MODE_ACTIVE_SEARCH,  # 탐색
    Mode.MODE_SPOT_VERIFY,  # 현장 재확인
    Mode.MODE_GUARD,  # 지키기
)
# 후보를 보내는 모드다.
DETECT_MODES = (Mode.MODE_ACTIVE_SEARCH, Mode.MODE_SPOT_VERIFY)
# 거절한 위치에서 다시 알리지 않는 거리(m)다. 상세 설계의 60cm를 쓴다.
REJECT_RADIUS_M = 0.6
# 후보와 알림을 보낼 때가 됐는지 확인하는 간격(초)이다.
CHECK_STEP_SEC = 0.1


# 기능: zones.yaml에서 구역마다 방 안 지점을 읽는다.
# 입력: 구역 파일 경로. 출력: {구역 이름: [x, y]}.
# 주의: search_waypoints는 방 입구, 방 안 순서다. 방 밖인 safe_arrival_pose는 쓰지 않는다.
def load_inside_points(zones_file):
    # 한글 주석이 있는 파일이므로 UTF-8로 연다.
    with open(zones_file, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    # 구역 이름마다 마지막 탐색 지점을 모은다.
    points = {}
    for zone in data.get('zones', []):
        waypoints = zone.get('search_waypoints')
        # 탐색 지점이 없는 구역은 뺀다.
        if waypoints:
            points[zone['zone_id']] = [float(waypoints[-1]['x']), float(waypoints[-1]['y'])]
    # 모은 지점을 돌려준다.
    return points


# 기능: 모드에 따라 후보, 물품 미확인 알림, 상태를 보낸다.
# 입력: 서버 확인 시간(초), Node에 전달할 값. 출력: ROS 2 토픽과 서비스.
class FakePerceptionNode(Node):
    """시험용 가짜 비전 노드다."""

    # 기능: 파라미터를 읽고 겹치는 서버가 없을 때만 서비스를 연다.
    # 입력: 서버 확인 시간, Node 인자. 출력: 없음(시작할 수 없으면 FakeStartError).
    def __init__(self, check_sec=SERVER_CHECK_SEC, **kwargs):
        # 실제 노드와 구분되는 이름을 쓴다.
        super().__init__('fake_perception_node', **kwargs)
        # 메시지에 넣을 로봇 이름이다.
        self._robot_id = self.declare_parameter('robot_id', robot_id_from_namespace(self)).value
        # 물품 위치를 정할 때 쓰는 구역별 좌표다.
        self._inside_points = load_inside_points(declare_zones_file(self))
        # 이 로봇이 물품을 발견할지 정한다.
        self.declare_parameter('has_item', False)
        # 물품이 있는 구역이다.
        # 켠 경우에만 순찰 모드에서도 같은 시험 물품을 한 번 발행한다.
        self.declare_parameter('emit_patrol_detection', False)
        self.declare_parameter('item_zone', 'zone_a')
        self.declare_parameter('omit_zone_id', False)  # 탐지 메시지의 구역 누락을 재현한다.
        # 정하지 않으면 item_zone의 방 안 좌표를 쓴다. 정수로 적은 값도 받는다.
        self.declare_parameter('item_position', None, ParameterDescriptor(dynamic_typing=True))
        # 후보에 넣을 물품 이름이다.
        self.declare_parameter('item_label', 'black bag')
        # 탐색을 시작한 뒤 발견할 때까지의 시간(초)이다.
        self.declare_parameter('detect_after_sec', 5.0)
        # 지키기를 시작한 뒤 물품을 놓칠 때까지의 시간(초)이다. 음수면 놓치지 않는다.
        self.declare_parameter('guard_missing_after_sec', -1.0)
        # 놓친 뒤 다시 찾을 때까지의 시간(초)이다. 음수면 다시 찾지 않는다.
        self.declare_parameter('guard_recover_after_sec', -1.0)
        # false로 바꾸면 상태 발행을 멈춘다.
        self.declare_parameter('publish_status', True)
        # 장애 주입: ERR_CAMERA_LOST 같은 오류 코드를 상태에 싣는다. 빈 값이면 정상이다.
        self.declare_parameter('error_code', '')
        # 물품 위치를 잘못 적었으면 시작할 때 알려 준다.
        self._item_position()

        # 서비스를 열기 전에 실제 노드가 켜져 있는지 확인한다.
        ensure_no_server(self, {}, {'set_perception_mode': SetPerceptionMode}, check_sec)

        # 후보에 넣을 시험용 그림을 읽는다.
        image_path = os.path.join(get_package_share_directory('trace_fakes'), 'resource', 'test_item.jpg')
        with open(image_path, 'rb') as stream:
            self._image = stream.read()
        # 처음에는 쉬는 상태로 시작한다.
        self._start_mode(Mode())

        # 후보와 알림에 쓰는 통신 방식이다.
        event_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,  # 최근 메시지만 보관
            depth=10,  # 보관할 개수
            reliability=ReliabilityPolicy.RELIABLE,  # 놓치면 다시 보냄
        )
        # 상태에 쓰는 통신 방식이다.
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,  # 최근 메시지만 보관
            depth=5,  # 보관할 개수
            reliability=ReliabilityPolicy.RELIABLE,  # 놓치면 다시 보냄
        )
        # 후보 토픽을 연다.
        self._detection_publisher = self.create_publisher(DetectionEvent, 'perception/detections', event_qos)
        # 물품 미확인 알림 토픽을 연다.
        self._guard_publisher = self.create_publisher(GuardAlert, 'perception/guard_alert', event_qos)
        # 상태 토픽을 연다.
        self._status_publisher = self.create_publisher(PerceptionStatus, 'perception/status', status_qos)
        # 모드 변경 서비스를 연다.
        self.create_service(SetPerceptionMode, 'set_perception_mode', self._on_set_mode)
        # 후보나 알림을 보낼 때가 됐는지 자주 확인한다.
        self.create_timer(CHECK_STEP_SEC, self._check_events)
        # 상태는 설계와 같이 1Hz로 보낸다.
        self.create_timer(1.0, self._publish_status)
        # 늦게 나타난 실제 노드가 있으면 가짜 노드를 끝낸다.
        watch_duplicate_server(self, [], ['set_perception_mode'])
        # 실제 노드로 착각하지 않게 알린다.
        self.get_logger().warning(f'가짜 노드: {self._robot_id}의 비전을 흉내 냅니다. 실제 카메라와 모델을 쓰지 않습니다.')

    # 기능: 새 모드를 처음부터 시작한다.
    # 입력: SetPerceptionMode 요청. 출력: 없음.
    def _start_mode(self, request):
        # 구역, 거절 위치, 미션 ID를 함께 기억한다.
        self._request = request
        # 이 모드를 시작한 시각이다.
        self._mode_began = time.monotonic()
        # 후보를 보냈는지 기억해 한 번만 보낸다.
        self._detected = False
        # 물품을 놓친 시각이다. None이면 아직 놓치지 않았다.
        self._missing_began = None
        # 다시 찾았다고 알렸는지 기억한다.
        self._recovered = False

    # 기능: 비전 모드를 바꾼다.
    # 입력: SetPerceptionMode 요청. 출력: 성공 여부와 설명.
    # 주의: 같은 모드를 다시 보내도 발견 시간을 처음부터 센다.
    def _on_set_mode(self, request, response):
        # 정의되지 않은 모드는 거부하고 이전 모드를 유지한다.
        response.success = request.mode in KNOWN_MODES
        # 받은 모드로 새로 시작한다.
        if response.success:
            self._start_mode(request)
            response.message = f'가짜 비전 모드를 {request.mode}(으)로 바꿨습니다.'
        # 거부한 이유를 알려 준다.
        else:
            response.message = f'알 수 없는 모드입니다: {request.mode}'
        return response

    # 기능: 물품의 지도 좌표를 구한다.
    # 입력: 없음(파라미터 사용). 출력: [x, y] 또는 [x, y, z].
    # 주의: 좌표를 정할 수 없으면 FakeStartError를 낸다.
    def _item_position(self):
        # 직접 정한 좌표를 먼저 쓴다.
        position = self.get_parameter('item_position').value
        if position is None:
            # 물품이 있는 구역의 방 안 지점을 쓴다. 없는 구역이면 빈 목록이다.
            position = self._inside_points.get(self.get_parameter('item_zone').value, [])
        # x, y와 선택 값인 z만 받는다.
        if len(position) not in (2, 3):
            raise FakeStartError('물품 위치가 없습니다. item_zone을 확인하거나 item_position:=[x, y]로 정하세요.')
        # 확인한 좌표를 돌려준다.
        return position

    # 기능: 지금 물품을 후보로 보내도 되는지 정한다.
    # 입력: 물품 좌표. 출력: 보낼 수 있으면 True.
    def _can_detect(self, position):
        # 관제가 정한 탐색 구역이다. 비어 있으면 모든 구역으로 본다.
        zones = self._request.active_zones
        # 물품이 탐색 구역 밖에 있으면 보이지 않는 것으로 한다.
        if zones and self.get_parameter('item_zone').value not in zones:
            return False
        # 거절한 위치 중 하나라도 60cm 안에 있으면 다시 알리지 않는다.
        return all(
            math.hypot(position[0] - point.x, position[1] - point.y) >= REJECT_RADIUS_M
            for point in self._request.rejected_points
        )

    # 기능: 모드와 지난 시간에 따라 후보나 알림을 보낸다.
    # 입력: 없음(타이머가 호출). 출력: DetectionEvent 또는 GuardAlert.
    def _check_events(self):
        # 이 모드에서 지난 시간(초)이다.
        elapsed = time.monotonic() - self._mode_began
        # 기본 후보 동작에 더해, 시험 옵션이 켜졌을 때만 순찰 관측을 발행한다.
        patrol_detection = (
            self._request.mode == Mode.MODE_PATROL
            and self.get_parameter('emit_patrol_detection').value
        )
        if (self._request.mode in DETECT_MODES or patrol_detection) and not self._detected:
            # 물품이 있고 정한 시간이 지났을 때만 확인한다.
            if self.get_parameter('has_item').value and elapsed >= self.get_parameter('detect_after_sec').value:
                self._publish_detection()
        # 지키기에서는 물품을 놓치거나 다시 찾은 것을 알린다.
        if self._request.mode == Mode.MODE_GUARD:
            self._check_guard(elapsed)

    # 기능: 조건이 맞으면 후보를 보낸다.
    # 입력: 없음. 출력: DetectionEvent 메시지.
    def _publish_detection(self):
        # 실행 중에 잘못된 위치로 바꿔도 노드가 꺼지지 않게 한다.
        try:
            position = self._item_position()
        except FakeStartError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        # 구역이나 거절 위치 조건에 걸리면 보내지 않는다.
        if not self._can_detect(position):
            return
        # 보낼 메시지를 만든다.
        message = DetectionEvent()
        message.header.frame_id = 'map'  # 지도 기준 좌표
        message.header.stamp = self.get_clock().now().to_msg()  # 촬영한 것으로 볼 시각
        message.robot_id = self._robot_id  # 발견한 로봇
        message.mission_id = self._request.mission_id  # 관제가 보낸 미션 ID
        message.candidate_id = f'{self._robot_id}-{uuid.uuid4().hex[:8]}'  # 후보마다 다른 ID
        message.mode = self._request.mode  # 발견할 때의 모드
        message.label = self.get_parameter('item_label').value  # 물품 이름
        message.confidence = 0.9  # 시험용 고정값이며 측정한 점수가 아니다.
        message.object_pose.x = float(position[0])  # 지도 x(m)
        message.object_pose.y = float(position[1])  # 지도 y(m)
        message.object_pose.z = float(position[2]) if len(position) == 3 else 0.0  # 높이(m)
        message.zone_id = (
            '' if self.get_parameter('omit_zone_id').value
            else self.get_parameter('item_zone').value
        )  # 구역 누락 옵션은 메시지에만 적용한다.
        message.snapshot_jpeg.header = message.header  # 사진에도 같은 시각을 쓴다.
        message.snapshot_jpeg.format = 'jpeg'  # 사진 형식
        message.snapshot_jpeg.data = self._image  # 시험용 그림
        # 메시지를 보내고 다시 보내지 않게 기억한다.
        self._detection_publisher.publish(message)
        self._detected = True

    # 기능: 물품을 놓치거나 다시 찾을 때가 됐는지 확인한다.
    # 입력: 지키기를 시작한 뒤 지난 시간(초). 출력: 필요하면 GuardAlert 메시지.
    def _check_guard(self, elapsed):
        # 놓칠 때까지의 시간이다.
        missing_after = self.get_parameter('guard_missing_after_sec').value
        # 다시 찾을 때까지의 시간이다.
        recover_after = self.get_parameter('guard_recover_after_sec').value
        # 아직 놓치지 않았으면 놓칠 시간이 됐는지 본다.
        if self._missing_began is None:
            if missing_after >= 0 and elapsed >= missing_after:
                self._missing_began = time.monotonic()
                self._publish_guard(True, elapsed)
        # 놓친 뒤에는 다시 찾을 시간이 됐는지 본다.
        elif not self._recovered and recover_after >= 0:
            if time.monotonic() - self._missing_began >= recover_after:
                self._recovered = True
                self._publish_guard(False, elapsed)

    # 기능: 물품 미확인 알림을 보낸다.
    # 입력: 보이지 않는지 여부, 보이지 않은 시간(초). 출력: GuardAlert 메시지.
    # 주의: 지키기를 시작할 때부터 보이지 않은 것으로 계산한다.
    def _publish_guard(self, is_missing, duration):
        # 보낼 메시지를 만든다.
        message = GuardAlert()
        message.header.frame_id = 'map'  # 지도 기준
        message.header.stamp = self.get_clock().now().to_msg()  # 알림 시각
        message.robot_id = self._robot_id  # 지키는 로봇
        message.mission_id = self._request.mission_id  # 관제가 보낸 미션 ID
        message.is_missing = is_missing  # True는 보이지 않음, False는 다시 보임
        message.missing_duration_sec = duration  # 보이지 않은 시간(초)
        message.reason = 'OCCLUDED_OR_NOT_DETECTED' if is_missing else ''  # 도난으로 단정하지 않는다.
        # 메시지를 보낸다.
        self._guard_publisher.publish(message)

    # 기능: 현재 모드와 최근 처리 시각을 보낸다.
    # 입력: 없음(타이머가 호출). 출력: PerceptionStatus 메시지.
    def _publish_status(self):
        # 비전 끊김을 흉내 내는 동안에는 보내지 않는다.
        if not self.get_parameter('publish_status').value:
            return
        # 보낼 메시지를 만든다.
        message = PerceptionStatus()
        message.header.stamp = self.get_clock().now().to_msg()  # 현재 시각
        message.robot_id = self._robot_id  # 로봇 이름
        message.mode = self._request.mode  # 현재 모드
        message.last_frame_stamp = message.header.stamp  # 영상을 방금 받은 것으로 한다.
        message.last_infer_stamp = message.header.stamp  # 추론을 방금 마친 것으로 한다.
        message.error_code = self.get_parameter('error_code').value  # 기본값은 빈 정상 코드다.
        self._status_publisher.publish(message)


# 기능: 가짜 비전 노드를 실행한다.
# 입력: 명령행 인자. 출력: 종료 코드.
def main(args=None):
    return run_node(FakePerceptionNode, args)


# 파일을 직접 실행했을 때만 노드를 켠다.
if __name__ == '__main__':
    sys.exit(main())
