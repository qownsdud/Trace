#!/usr/bin/env python3
"""RViz `2D Pose Estimate` 수신을 기다렸다가 안정화 텀 후 정상 종료하는 브링업 헬퍼.

`robot_nav_stack.launch.py`에서 `OnProcessExit` 이벤트와 연결해 사용한다:
1. `/<robot_ns>/initialpose` 구독자(AMCL)가 나타날 때까지 대기한다.
   (`amcl_wait_timeout_sec`를 넘겨도 경고만 띄우고 계속 기다린다.)
2. 사용자가 RViz에서 `2D Pose Estimate`를 찍어 `/<robot_ns>/initialpose` 메시지를
   1회 수신하면, AMCL이 `map -> odom` TF를 발행할 수 있도록 `post_pose_delay_sec`초 대기한다.
3. 정상 완료 시 `0`, `SIGINT`/`SIGTERM`(`Ctrl+C`) 중단 시 `130`을 반환해
   중단 시점에 Nav2가 실수로 기동되지 않도록 차단한다.
"""
import argparse  # 명령행 인자 파싱
import signal  # SIGINT/SIGTERM 종료 처리
import sys  # 종료 코드 반환
import threading  # 수신 완료 이벤트
import time  # 단조 시각 및 대기

from geometry_msgs.msg import PoseWithCovarianceStamped  # initialpose 메시지 타입
import rclpy  # ROS 2 파이썬 클라이언트
from rclpy.node import Node  # 노드 기반 클래스
from rclpy.qos import (  # 구독 QoS 설정
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.signals import SignalHandlerOptions  # rclpy 기본 시그널 처리 끄기


class InitialPoseWaiter(Node):
    """`/<robot_ns>/initialpose` 구독자 준비와 메시지 1회 수신을 기다리는 노드."""

    def __init__(self, robot_ns: str):
        """네임스페이스별 `/initialpose` 구독자를 생성한다."""
        super().__init__('wait_initial_pose')  # 노드 생성
        self.robot_ns = robot_ns.strip().strip('/')  # 앞뒤 슬래시 제거
        self.topic_name = f'/{self.robot_ns}/initialpose'  # 구독 대상 토픽
        self.pose_event = threading.Event()  # 수신 완료 신호
        self.received_xy = None  # 수신한 (x, y) 좌표

        qos = QoSProfile(  # RViz 발행과 호환되는 구독 설정
            history=HistoryPolicy.KEEP_LAST,  # 최근 메시지만 보관
            depth=1,  # 1개만 보관
            reliability=ReliabilityPolicy.RELIABLE,  # 유실 없이 수신
            durability=DurabilityPolicy.VOLATILE,  # 과거 메시지는 받지 않음
        )
        self.subscription = self.create_subscription(  # 초기 위치 구독자 생성
            PoseWithCovarianceStamped, self.topic_name, self._on_initial_pose, qos)

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """첫 번째 `initialpose` 수신 시 좌표를 저장하고 완료 이벤트를 설정한다."""
        if self.pose_event.is_set():  # 두 번째부터는 무시
            return
        position = msg.pose.pose.position  # 지정한 위치
        self.received_xy = (position.x, position.y)  # 안내 출력용 좌표 저장
        self.pose_event.set()  # 대기 루프에 수신 완료 알림


def parse_args(argv=None) -> argparse.Namespace:
    """CLI 인자(`--robot-ns`, `--post-pose-delay-sec`, `--amcl-wait-timeout-sec`)를 파싱한다."""
    parser = argparse.ArgumentParser(  # 인자 해석기
        description='RViz 2D Pose Estimate 수신을 기다립니다.')
    parser.add_argument('--robot-ns', required=True)  # 로봇 네임스페이스(필수)
    parser.add_argument('--post-pose-delay-sec', type=float, default=2.5)  # 수신 후 안정화 시간(초)
    parser.add_argument('--amcl-wait-timeout-sec', type=float, default=30.0)  # 경고까지 시간(초)
    return parser.parse_args(argv)  # 파싱 결과 반환


def main(argv=None) -> int:
    """AMCL 대기 -> initialpose 수신 -> 안정화 텀 -> exit 0(중단 시 130) 흐름을 실행한다."""
    args = parse_args(argv)  # 명령행 인자 읽기
    stop_event = threading.Event()  # 중단 요청 플래그

    def _request_stop(signum, frame):
        """종료 시그널을 받으면 중단 플래그만 켠다."""
        stop_event.set()  # 각 대기 루프가 0.1초 안에 확인

    signal.signal(signal.SIGINT, _request_stop)  # Ctrl+C 처리
    signal.signal(signal.SIGTERM, _request_stop)  # 종료 요청 처리

    node = None  # finally에서 확인할 노드
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # 시그널은 직접 처리
        node = InitialPoseWaiter(args.robot_ns)  # 구독 노드 생성
        ns = node.robot_ns  # 정리된 네임스페이스

        print(f'[1/3] /{ns} Localization(AMCL) 준비 대기 중...', flush=True)
        deadline = time.monotonic() + args.amcl_wait_timeout_sec  # 경고 시점
        warned = False  # 경고 1회 제한
        # 이 노드 자신도 구독하므로 AMCL까지 합쳐 2개 이상일 때 준비 완료로 판정한다.
        while node.count_subscribers(node.topic_name) < 2:
            if stop_event.is_set():  # 중단 요청 확인
                return 130
            if not warned and time.monotonic() >= deadline:  # 제한 시간 초과
                print(f'[경고] /{ns} AMCL이 아직 없습니다. 계속 기다립니다.', flush=True)
                warned = True  # 다시 경고하지 않음
            stop_event.wait(0.1)  # 0.1초 간격 재확인

        print(
            f"[2/3] /{ns} AMCL 준비 완료! RViz 상단 '2D Pose Estimate'로 "
            '로봇 초기 위치를 지정하세요.',
            flush=True,
        )
        while not node.pose_event.is_set():  # 초기 위치 수신 대기
            if stop_event.is_set():  # 중단 요청 확인
                return 130
            rclpy.spin_once(node, timeout_sec=0.1)  # 구독 콜백 처리

        x, y = node.received_xy  # 수신한 좌표
        print(
            f'[3/3] /{ns} 초기 위치 수신(x={x:.2f}, y={y:.2f}). '
            f'{args.post_pose_delay_sec:.1f}초 후 Nav2를 시작합니다...',
            flush=True,
        )
        end_time = time.monotonic() + args.post_pose_delay_sec  # 안정화 종료 시각
        while not stop_event.is_set():  # 안정화 중에도 중단 감시
            remaining = end_time - time.monotonic()  # 남은 시간
            if remaining <= 0.0:  # 안정화 완료
                return 0
            stop_event.wait(min(0.1, remaining))  # 최대 0.1초씩 대기
        return 130  # 안정화 중 중단
    finally:
        if node is not None:  # 생성된 경우에만 해제
            node.destroy_node()
        if rclpy.ok():  # 초기화된 경우에만 종료
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())  # main 결과를 종료 코드로 전달
