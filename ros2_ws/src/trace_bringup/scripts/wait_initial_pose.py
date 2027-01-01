#!/usr/bin/env python3
"""RViz `2D Pose Estimate` 수신과 안정화를 기다리는 브링업 헬퍼.

종료 코드: 0 정상(런치가 Nav2 기동), 130 중단, 2 인자 오류.
실행: python3 wait_initial_pose.py --robot-ns robot1 --post-pose-delay-sec 2.5
"""
import argparse  # 명령행 인자 해석
import signal  # 종료 시그널 처리
import sys  # 프로세스 종료 코드
import threading  # 스레드 안전 플래그 `Event`
import time  # 역행 없는 `monotonic` 시계

from geometry_msgs.msg import PoseWithCovarianceStamped  # initialpose 타입
import rclpy  # ROS 2 클라이언트
from rclpy.node import Node  # 노드 기반 클래스
from rclpy.qos import (  # 통신 품질(QoS)
    DurabilityPolicy,  # 과거 메시지 전달 여부
    HistoryPolicy,  # 보관 방식
    QoSProfile,  # 설정 묶음
    ReliabilityPolicy,  # 유실 재전송 여부
)
from rclpy.signals import SignalHandlerOptions  # rclpy 시그널 처리기 설치 선택


class InitialPoseWaiter(Node):
    """`/<robot_ns>/initialpose` 첫 수신 대기 노드.

    출력: `pose_event`(수신 여부), `received_xy`(x, y[m] 또는 None, frame_id 미확인).
    주의: spin해야 콜백 호출.
    """

    def __init__(self, robot_ns: str):
        """구독자 생성. 입력: `robot_ns`(앞뒤 `/` 허용). 주의: `rclpy.init` 이후 호출."""
        super().__init__('wait_initial_pose')  # 노드 이름 등록
        self.robot_ns = robot_ns.strip().strip('/')  # 공백·슬래시 제거
        self.topic_name = f'/{self.robot_ns}/initialpose'  # 절대 토픽명
        self.pose_event = threading.Event()  # 수신 완료 플래그
        self.received_xy = None  # 첫 수신 좌표

        qos = QoSProfile(  # RViz 발행과 호환
            history=HistoryPolicy.KEEP_LAST,  # 최신분만 유지
            depth=1,  # 1개
            reliability=ReliabilityPolicy.RELIABLE,  # 전달 보장
            durability=DurabilityPolicy.VOLATILE,  # 구독 전 발행분 제외
        )
        self.subscription = self.create_subscription(  # 참조 보관으로 구독 유지
            PoseWithCovarianceStamped, self.topic_name, self._on_initial_pose, qos)  # 콜백 연결

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """첫 `msg`의 x·y 저장 후 이벤트 설정.

        주의: 이후 수신 무시. 위치 추정은 AMCL 담당.
        """
        if self.pose_event.is_set():  # 중복 수신
            return  # 무시
        position = msg.pose.pose.position  # 공분산 pose 안의 위치
        self.received_xy = (position.x, position.y)  # 플래그보다 먼저 저장
        self.pose_event.set()  # 대기 루프에 알림


def parse_args(argv=None) -> argparse.Namespace:
    """명령행 해석. 입력: `argv`(None이면 `sys.argv[1:]`). 출력: Namespace.

    주의: 형식 오류 시 argparse가 종료. 시간의 음수 검사는 런치 담당.
    """
    parser = argparse.ArgumentParser(  # 인자 해석기
        description='RViz 2D Pose Estimate 수신을 기다립니다.')  # --help 문구
    parser.add_argument('--robot-ns', required=True)  # 대상 로봇(필수)
    parser.add_argument('--post-pose-delay-sec', type=float, default=2.5)  # 안정화(초)
    parser.add_argument('--amcl-wait-timeout-sec', type=float, default=30.0)  # 경고 기준(초)
    return parser.parse_args(argv)  # 이름의 `-`는 속성 `_`


def main(argv=None) -> int:
    """AMCL 대기 → initialpose 수신 → 안정화. 출력: 0 정상, 130 중단.

    주의: 중단 전까지 무기한 대기. 메인 스레드에서 호출.
    """
    args = parse_args(argv)  # 설정 읽기
    stop_event = threading.Event()  # 중단 요청 플래그

    def _request_stop(signum, frame):
        """시그널 처리기. 플래그만 설정, 정리는 대기 루프 쪽에서 수행."""
        stop_event.set()  # 안전 종료 요청

    signal.signal(signal.SIGINT, _request_stop)  # Ctrl+C의 KeyboardInterrupt 대체
    signal.signal(signal.SIGTERM, _request_stop)  # 즉시 종료 대신 정리

    node = None  # 정리 대상
    try:
        # NO: rclpy 처리기 미설치, 위 처리기로 130 보장
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # ROS 2 초기화
        node = InitialPoseWaiter(args.robot_ns)  # 구독 시작
        ns = node.robot_ns  # 정리된 이름

        print(f'[1/3] /{ns} Localization(AMCL) 준비 대기 중...', flush=True)  # 버퍼 없이 출력
        deadline = time.monotonic() + args.amcl_wait_timeout_sec  # 경고 시각
        warned = False  # 경고 1회 제한
        # 구독자 수(자신 포함) 2 미만이면 AMCL 미준비. 구독자 종류는 구분 불가
        while node.count_subscribers(node.topic_name) < 2:
            if stop_event.is_set():  # 중단 확인
                return 130  # 128+SIGINT 관례, SIGTERM도 동일
            if not warned and time.monotonic() >= deadline:  # 시간 초과
                print(f'[경고] /{ns} AMCL이 아직 없습니다. 계속 기다립니다.', flush=True)  # 안내만
                warned = True  # 재경고 방지
            stop_event.wait(0.1)  # 0.1초 대기, 중단 시 즉시 해제

        print(  # 조작 안내
            f"[2/3] /{ns} AMCL 준비 완료! RViz 상단 '2D Pose Estimate'로 "  # 버튼 지정
            '로봇 초기 위치를 지정하세요.',  # 사용자 작업
            flush=True,  # 즉시 표시
        )
        while not node.pose_event.is_set():  # 수신 전까지
            if stop_event.is_set():  # 매 주기 확인
                return 130  # 수신 전 중단
            rclpy.spin_once(node, timeout_sec=0.1)  # 콜백 1건 처리 또는 0.1초 대기

        x, y = node.received_xy  # 저장 좌표
        print(  # 수신 결과
            f'[3/3] /{ns} 초기 위치 수신(x={x:.2f}, y={y:.2f}). '  # 좌표 표시
            f'{args.post_pose_delay_sec:.1f}초 후 Nav2를 시작합니다...',  # 예고
            flush=True,  # 지연 없이 표시
        )
        end_time = time.monotonic() + args.post_pose_delay_sec  # AMCL `map→odom` TF 여유
        while not stop_event.is_set():  # 안정화 중 중단 감시
            remaining = end_time - time.monotonic()  # 잔여(초)
            if remaining <= 0.0:  # 완료
                return 0  # Nav2 기동 허용
            stop_event.wait(min(0.1, remaining))  # 초과 대기 방지
        return 130  # 안정화 중 중단
    finally:
        if node is not None:  # 생성 성공분
            node.destroy_node()  # shutdown 전 해제
        if rclpy.ok():  # 초기화 성공분
            rclpy.shutdown()  # ROS 2 종료


if __name__ == '__main__':  # 직접 실행 시만
    sys.exit(main())  # 결과를 종료 코드로 전달
