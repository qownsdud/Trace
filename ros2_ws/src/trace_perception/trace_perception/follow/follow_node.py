"""이용객 확인 노드. 로봇 뒤쪽 웹캠으로 안내 중인 이용객이 따라오는지 보고 관제에 상태를 알린다.

관제와 연결할 때: 관제의 등록(6)·추적(7) 명령을 guide_reporter.py가 받고, 관제의 형식으로 상태를 보낸다.
혼자 시험할 때: follow/register를 부름 → 이용객 등록 → follow/state로 GO, STOP, ALERT를 봄 → follow/clear로 끝
로봇의 웹캠 영상은 등록을 시작할 때부터 안내가 끝날 때까지만 받는다. 쉬는 동안 와이파이를 쓰지 않기 위해서다.
로봇을 직접 멈추지 않는다. 명령하는 곳이 둘이면 서로 부딪치므로 멈춤과 재출발은 관제만 내린다.
"""
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .follow_logic import estimate_distance, FollowWatcher, GuestKeeper, GuestMemory, Registration
from .guide_reporter import GuideReporter
from .person_finder import PersonFinder
from ..common import number, open_csv, read_config, run_node

# GO, STOP, ALERT 말고 노드의 형편을 알리는 상태: 등록 전, 영상 끊김, 처리 오류
IDLE, CAMERA_LOST, ERROR = 'IDLE', 'CAMERA_LOST', 'ERROR'

# follow.yaml에서 읽을 설정과 자료형. 값과 그 이유는 yaml에만 적는다.
PARAMETERS = {
    'camera_device': int, 'image_topic': str, 'camera_start_sec': float, 'camera_timeout_sec': float,
    'person_weights': str, 'reid_weights': str, 'device': str, 'image_size': int, 'confidence': float,
    'process_hz': float, 'use_reid': bool, 'same_person_limit': float,
    'keep_guest': bool, 'keep_overlap': float, 'keep_sure_count': int,
    'learn_after_sec': float, 'learn_every_sec': float, 'learn_max': int,
    'register_frames': int, 'register_timeout_sec': float,
    'lost_sec': float, 'back_sec': float, 'alert_sec': float, 'blink_sec': float,
    'far_m': float, 'near_m': float, 'far_sec': float,
    'distance_by': str, 'distance_slope': float, 'distance_offset': float, 'log_csv': str,
}
LOG_HEAD = ['시각(초)', '사람 수', '이용객 점수', '닮은 정도', '어림 거리(m)', '안 보인 시간(초)', '상태', '처리 시간(ms)',
            '더 배운 장수']


class FollowNode(Node):
    """로봇 한 대의 이용객 확인 노드."""

    # ------------------------------------------------------------------ 켜기
    def __init__(self, finder=None, **kwargs):
        """설정과 모델을 준비하고 토픽과 서비스를 연다. finder는 시험할 때 가짜 모델을 넣는 자리다."""
        super().__init__('trace_follow_node', **kwargs)
        self.config = c = read_config(self, PARAMETERS, 'follow.launch.py')
        if c.distance_by not in ('height', 'bottom'):  # 잘못 적은 설정으로 엉뚱한 거리가 나오는 것을 막는다
            raise SystemExit(f'distance_by는 height나 bottom이어야 합니다: {c.distance_by}')
        self.finder = finder or PersonFinder(c.person_weights, c.reid_weights, c.device, c.image_size,
                                             c.confidence, c.use_reid)
        # 아래 값은 여러 콜백이 동시에 읽고 쓴다. 섞이지 않게 바꿀 때마다 lock으로 잠근다.
        self.lock = Lock()
        self.latest = None  # 아직 처리하지 않은 가장 새 영상
        self.image_sub = None  # 로봇의 웹캠 영상을 받는 중일 때만 있다
        self.camera_opened = None  # 영상을 받기 시작한 때(노트북 시계). 받지 않는 중이면 None
        self.last_image_time = None  # 마지막으로 영상을 받은 때(노트북 시계). 아직 안 왔으면 None
        self.registration = None  # 등록하는 중일 때만 있다
        self.guest = None  # 등록한 이용객의 특징
        self.keeper = None  # 계속 보이는 이용객을 이어 보는 도구. keep_guest가 false면 없다
        self.watcher = None  # 가도 되는지 판단하는 도구. 등록이 끝나야 생긴다
        self.registered = Event()  # 등록이 끝났다고 on_register에 알리는 신호
        self.register_result = None  # 등록 결과 (성공 여부, 설명)
        self.state = IDLE
        # 마지막으로 처리한 영상의 결과. 관제에 보낼 때 쓴다.
        self.people_count = 0  # 보인 사람 수
        self.visible = False  # 이용객이 있었는지
        self.distance = None  # 이용객까지의 거리(m). 모르면 None
        # 검증 기록은 켤 때 log:=이름을 준 경우에만 남긴다.
        self.log_file = None
        if c.log_csv:
            self.log_file, self.log = open_csv(c.log_csv, LOG_HEAD)
        self._open_ros()
        # 관제가 등록(6)이나 추적(7)을 보낼 때만 일한다. 그 전에는 아무것도 보내지 않는다.
        self.reporter = GuideReporter(self, self._facts, self._start_registration, self._forget,
                                      MutuallyExclusiveCallbackGroup())
        if c.distance_slope == 0.0:
            self.get_logger().warning('거리 환산값을 아직 안 쟀습니다. 멀어짐은 판단하지 않습니다(follow_calibrate 참고)')
        self.get_logger().info('이용객 확인 노드 준비됨. 등록을 기다립니다')

    def _open_ros(self):
        """토픽, 서비스, 타이머를 열고 영상을 받기 시작한다. 이름 앞에는 로봇 이름이 저절로 붙는다."""
        # 묶음을 나눠서 등록 서비스가 결과를 기다리는 동안에도 영상 처리가 멈추지 않게 한다.
        control, vision = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
        self.state_pub = self.create_publisher(String, 'follow/state', 10)
        self.create_service(Trigger, 'follow/register', self.on_register, callback_group=control)
        self.create_service(Trigger, 'follow/clear', self.on_clear, callback_group=control)
        self.create_timer(1.0 / self.config.process_hz, self.process_latest, callback_group=vision)
        self.create_timer(1.0, self.publish_state, callback_group=vision)  # 바뀌지 않아도 살아 있음을 알린다
        if self.config.camera_device >= 0:
            # 웹캠을 이 노트북에 꽂은 경우. 읽는 동안 기다리게 되므로 따로 돌린다.
            self.camera_opened = time.monotonic()
            Thread(target=self._read_camera, daemon=True).start()
        # 로봇이 영상을 보내 주는 경우는 등록을 시작할 때 _open_camera가 연다.

    # -------------------------------------------------------------- 영상 받기
    def _open_camera(self):
        """로봇의 웹캠 영상을 받기 시작한다. 이미 받고 있거나 노트북에 꽂은 웹캠이면 할 일이 없다."""
        if self.camera_opened is not None:
            return
        with self.lock:
            self.latest = self.last_image_time = None  # 지난 안내의 영상은 쓰지 않는다
            self.camera_opened = time.monotonic()
        # 가장 새 영상 하나만 필요하므로 쌓아 두지 않는다(depth=1).
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(CompressedImage, self.config.image_topic, self.on_image, qos)

    def _close_camera(self):
        """웹캠 영상을 그만 받는다. 받는 곳이 없으면 로봇의 webcam_pub.py도 보내기를 멈춘다."""
        with self.lock:
            subscription, self.image_sub = self.image_sub, None
            if subscription is not None:
                self.latest = self.last_image_time = self.camera_opened = None
        if subscription is not None:
            self.destroy_subscription(subscription)

    def on_image(self, image):
        """영상이 올 때마다 가장 새것만 남긴다. 압축은 처리할 때 풀어서 쉬는 동안 컴퓨터를 쓰지 않는다."""
        with self.lock:
            self.latest, self.last_image_time = image, time.monotonic()

    def _read_camera(self):
        """이 노트북에 꽂은 웹캠을 계속 읽는다. 끊기면 1초마다 다시 열어 본다."""
        while rclpy.ok(context=self.context):
            camera = cv2.VideoCapture(self.config.camera_device)
            camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 밀린 옛 영상이 쌓이지 않게 한다
            ok = camera.isOpened()
            while ok and rclpy.ok(context=self.context):
                ok, image = camera.read()
                if ok:
                    self.on_image(image)
            camera.release()
            time.sleep(1.0)

    def _take_image(self):
        """가장 새 영상을 꺼내고 자리를 비운다. 새것이 없으면 None."""
        with self.lock:
            image, self.latest = self.latest, None
        if isinstance(image, CompressedImage):  # 로봇이 보낸 영상은 압축을 푼다. USB 웹캠 영상은 이미 풀려 있다
            image = cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_COLOR)
        return image

    def _camera_is_lost(self, now):
        """영상을 받기 시작했는데 오지 않거나, 오다가 끊긴 지 오래됐는지 본다. 받지 않는 중이면 False."""
        with self.lock:
            opened, last = self.camera_opened, self.last_image_time
        if last is None:  # 받기 시작한 직후에는 로봇과 연결되는 시간을 기다려 준다
            return opened is not None and now - opened > self.config.camera_start_sec
        return now - last > self.config.camera_timeout_sec

    # -------------------------------------------------------------- 관제의 명령
    def on_register(self, request, response):
        """출발할 때 불린다. 웹캠 앞의 한 명을 등록하고 결과를 답한다. 몇 초 걸린다."""
        c = self.config
        now = time.monotonic()
        if self._camera_is_lost(now):
            response.success, response.message = False, '웹캠 영상이 오지 않습니다'
            return response
        self._start_registration()
        # 사진을 모으는 일은 process_latest가 한다. 여기서는 끝났다는 신호를 기다린다.
        # 웹캠이 연결되는 시간과, 마지막 영상을 처리할 2초를 더 기다린다.
        if self.registered.wait(c.camera_start_sec + c.register_timeout_sec + 2.0):
            response.success, response.message = self.register_result
        else:
            response.success, response.message = False, '웹캠 영상이 오지 않습니다'
        if not response.success:  # 등록한 사람이 없으므로 영상도 그만 받는다
            self._forget()
        self.get_logger().info(f'등록: {response.message}')
        return response

    def _start_registration(self):
        """앞 이용객의 정보를 지우고, 웹캠 영상을 받으면서 새로 등록하기 시작한다."""
        self.registered.clear()
        self._clear_guest()
        self._open_camera()
        with self.lock:
            self.registration = Registration(self.config.register_frames, self.config.register_timeout_sec)

    def _forget(self):
        """안내가 끝났을 때 부른다. 이용객 정보를 지우고 웹캠 영상도 그만 받는다."""
        self._clear_guest()
        self._close_camera()

    def _clear_guest(self):
        """이용객의 특징과 상태를 모두 지운다."""
        with self.lock:
            self.guest = self.keeper = self.watcher = self.registration = None
            self.register_result = None
            self.people_count, self.visible, self.distance = 0, False, None

    def on_clear(self, request, response):
        """안내가 끝나면 불린다. 이용객의 특징을 지우고 쉰다."""
        self._forget()
        response.success, response.message = True, '이용객 정보를 지웠습니다'
        self.get_logger().info(response.message)
        return response

    # -------------------------------------------------------------- 영상 처리
    def process_latest(self):
        """1초에 5번 불린다. 사람 찾기 → 이용객 고르기 → 거리 어림 → 판단 순서로 처리한다."""
        with self.lock:
            registration, guest, keeper, watcher = self.registration, self.guest, self.keeper, self.watcher
        if registration is None and watcher is None:  # 등록 전이거나 안내가 끝남
            self._change_state(IDLE)
            return
        now = time.monotonic()
        if self._camera_is_lost(now):
            self._change_state(CAMERA_LOST)  # 영상이 없는 것을 '사람이 없음'으로 착각하지 않게 구분한다
            return
        image = self._take_image()
        if image is None:
            return
        try:
            people = self.finder.find(image)
            self.people_count = len(people)
            if registration is not None:  # 등록 중이면 특징만 모으고 끝낸다
                self._register(registration, people, image, now)
                return
            person = self._pick_guest(guest, keeper, people, image, now)
        except Exception as error:  # 영상 한 장의 문제로 노드가 꺼지지 않게 한다
            self.get_logger().error(f'영상을 처리하지 못했습니다: {error}', throttle_duration_sec=2.0)
            self._change_state(ERROR)
            return
        distance = None
        if person is not None:
            c = self.config
            distance = estimate_distance(person.bbox, image.shape[0], c.distance_by, c.distance_slope,
                                         c.distance_offset)
        with self.lock:
            if self.watcher is not watcher:  # 모델이 도는 사이 등록이 바뀌었으면 이 결과는 버린다
                return
            state = watcher.update(person is not None, distance, now)
            self.visible, self.distance = person is not None, distance
        missing = watcher.missing_sec(now)
        self._change_state(state, distance, missing)
        self._write_log(now, people, person, distance, missing, len(keeper.learned) if keeper else 0)

    def _register(self, registration, people, image, now):
        """영상 한 장을 등록에 더하고, 다 모였으면 확인을 시작한다."""
        feature = None
        if len(people) == 1:  # 사람이 한 명일 때만 특징을 뽑는다. 구분을 끄면 자리만 채운다
            feature = self.finder.feature(image, people[0].bbox) if self.config.use_reid else np.ones(1)
        registration.add(len(people), feature, now)
        if registration.result is None:  # 아직 모으는 중
            return
        c = self.config
        with self.lock:
            if self.registration is not registration:  # 그사이 취소됐으면 결과를 쓰지 않는다
                return
            self.registration = None
            self.register_result = registration.result
            if registration.result[0]:  # 성공했으면 이용객을 기억하고 지켜보기 시작한다
                self.guest = GuestMemory(registration.features)
                self.visible = True
                if c.use_reid and c.keep_guest:
                    self.keeper = GuestKeeper(self.guest, c.same_person_limit, c.blink_sec, c.keep_overlap,
                                              c.keep_sure_count, c.learn_after_sec, c.learn_every_sec, c.learn_max)
                self.watcher = FollowWatcher(c.lost_sec, c.back_sec, c.alert_sec, c.blink_sec,
                                             c.far_m, c.near_m, c.far_sec)
        self.registered.set()  # 기다리는 on_register를 깨운다

    def _pick_guest(self, guest, keeper, people, image, now):
        """보이는 사람 가운데 이용객을 고른다. 이용객 같은 사람이 없으면 None."""
        if not people:
            return None
        if not self.config.use_reid:  # 구분을 끄면 가장 크게 보이는(가까운) 사람을 이용객으로 본다
            return max(people, key=lambda p: (p.bbox[2] - p.bbox[0]) * (p.bbox[3] - p.bbox[1]))
        features = [self.finder.feature(image, person.bbox) for person in people]
        for person, feature in zip(people, features):
            person.likeness = guest.likeness(feature)
        best = max(people, key=lambda p: p.likeness)
        # 이어 보기는 영상마다 불러야 끊겼는지를 안다.
        kept = keeper.keep(people, features, image.shape[1], now) if keeper else None
        # 가장 닮은 사람이라도 기준보다 낮으면 다른 사람으로 본다. 단, 계속 이어 보던 이용객이면 그대로 인정한다.
        return best if best.likeness >= self.config.same_person_limit else kept

    # -------------------------------------------------------------- 알리기
    def _change_state(self, state, distance=None, missing=0.0):
        """상태가 바뀌었으면 기다리지 않고 바로 알린다."""
        if state == self.state:
            return
        far = '모름' if distance is None else f'{distance:.1f}m'
        self.get_logger().info(f'{self.state} -> {state} (안 보인 시간 {missing:.1f}초, 거리 {far})')
        self.state = state
        self.publish_state()

    def _facts(self):
        """관제에 보낼 사실을 모은다. 이름은 관제의 parse_person_track_status가 읽는 이름과 같다."""
        lost = self._camera_is_lost(time.monotonic())
        broken = self.state == ERROR
        with self.lock:
            failed = self.register_result is not None and not self.register_result[0]
            if lost:  # 영상이 없는 것을 '사람이 없음'으로 착각하지 않게 먼저 본다
                reason = '웹캠 영상이 오지 않습니다'
            elif broken:
                reason = '영상을 처리하지 못했습니다'
            elif failed:
                reason = self.register_result[1]  # 예: 화면에 두 명 이상 있습니다
            else:
                reason = ''
            return {'registering': self.registration is not None,  # 아직 등록하는 중인지
                    'target_locked': self.guest is not None,  # 등록한 이용객이 있는지
                    'person_count': self.people_count,
                    'detected': self.people_count > 0 and not lost,  # 누구든 사람이 보이는지
                    'same_person': self.visible and not lost,  # 등록한 이용객이 보이는지
                    'distance_m': self.distance,  # None이면 관제는 거리로 멈추지 않는다
                    'camera_ok': not lost and not broken,
                    'fault_reason': reason}

    def publish_state(self):
        """지금 상태를 보낸다."""
        self.state_pub.publish(String(data=self.state))

    def _write_log(self, now, people, person, distance, missing, learned):
        """검증 기록을 영상마다 한 줄 남긴다."""
        if self.log_file is None:
            return
        # 이용객이 아니라고 본 경우에도 가장 높은 닮은 정도를 적는다. 나중에 기준값을 정할 때 쓴다.
        likeness = max((p.likeness for p in people if p.likeness is not None), default=None)
        self.log.writerow([number(now), len(people), number(person.confidence if person else None),
                           number(likeness),
                           number(distance), number(missing), self.state,
                           f'{(time.monotonic() - now) * 1000:.0f}', learned])
        self.log_file.flush()  # 갑자기 꺼져도 기록이 남게 바로 저장한다

    def destroy_node(self):
        """노드를 끌 때 기록 파일을 닫는다."""
        if self.log_file is not None:
            self.log_file.close()
        super().destroy_node()


def main():
    """ros2 run과 launch가 부르는 시작점. 등록 대기, 영상 처리, 영상 받기, 관제 보고를 위해 4개까지 동시에 실행한다."""
    run_node(FollowNode, threads=4)


if __name__ == '__main__':
    main()
