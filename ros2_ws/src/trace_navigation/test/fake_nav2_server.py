"""Fake Nav2 `NavigateToPose` · `Spin` 액션 서버 및 가짜 `odom` 발행기.

단위 테스트에서 실물 로봇 없이 다음 시나리오를 주입할 수 있게 한다:
- 정상 도착(지연 시간 조절 가능) 및 피드백 발행
- `ABORTED` 지정 횟수 반환 후 성공(재시도 성공/초과 `BLOCKED` 검증)
- `STATUS_UNKNOWN` 반환(오재시도 금지 검증)
- 목표 거부(`GoalResponse.REJECT`)
- 늦은 목표 수락(`accept_delay_sec` > 응답 제한 시간 -> 늦은 수락 자동 취소 검증)
- 취소 거부(`CancelResponse.REJECT`) 또는 취소 후 미종결(`hang_on_cancel`)
- 취소 수락 뒤에도 `odom` 속도가 남아 있는 상황(`moving_after_cancel`)
"""
import threading
import time
from typing import List, Optional

from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup


class FakeNav2Server:
    """네임스페이스별 가짜 Nav2 액션 서버 묶음."""

    def __init__(
        self,
        node,
        nav_action_name: str = 'navigate_to_pose',
        spin_action_name: str = 'spin',
        odom_topic_name: str = 'odom',
    ):
        """가짜 `NavigateToPose`, `Spin` 서버와 `odom` 발행기를 생성한다."""
        self._node = node
        self._cb_group = ReentrantCallbackGroup()

        # 시나리오 제어 속성(테스트가 실행 전에 직접 설정)
        self.lock = threading.Lock()
        self.nav_mode_queue: List[str] = []  # 'succeed' | 'abort' | 'unknown' | 'reject' | 'delay_succeed' | 'late_accept' | 'hang_cancel' | 'reject_cancel' | 'abort_on_cancel'
        self.default_nav_mode: str = 'succeed'
        self.spin_mode: str = 'succeed'      # 'succeed' | 'abort' | 'reject' | 'delay_succeed'
        self.exec_duration_sec: float = 0.2
        self.accept_delay_sec: float = 0.0
        self.moving_after_cancel: bool = False

        # 관찰 기록(테스트 assertion용)
        self.nav_goal_count: int = 0
        self.spin_goal_count: int = 0
        self.received_poses: List = []
        self.cancel_accepted_count: int = 0
        self.late_goal_canceled: bool = False
        self.closing: bool = False  # 테스트 종료 시 실행 루프 중단
        self._nav_mode: str = 'succeed'  # 현재 목표의 시나리오

        self._odom_pub = node.create_publisher(Odometry, odom_topic_name, 10)
        self._nav_server = ActionServer(
            node,
            NavigateToPose,
            nav_action_name,
            execute_callback=self._execute_nav,
            goal_callback=self._goal_nav,
            cancel_callback=self._cancel_nav,
            callback_group=self._cb_group,
        )
        self._spin_server = ActionServer(
            node,
            Spin,
            spin_action_name,
            execute_callback=self._execute_spin,
            goal_callback=self._goal_spin,
            cancel_callback=self._cancel_spin,
            callback_group=self._cb_group,
        )

    def reset_stats(self) -> None:
        """누적 카운터와 큐를 초기화한다."""
        with self.lock:
            self.nav_mode_queue.clear()
            self.default_nav_mode = 'succeed'
            self.spin_mode = 'succeed'
            self.exec_duration_sec = 0.2
            self.accept_delay_sec = 0.0
            self.moving_after_cancel = False
            self.nav_goal_count = 0
            self.spin_goal_count = 0
            self.received_poses.clear()
            self.cancel_accepted_count = 0
            self.late_goal_canceled = False

    def publish_odom(self, vx: float = 0.0, wz: float = 0.0) -> None:
        """테스트용 `Odometry` 속도 메시지를 1회 발행한다."""
        msg = Odometry()
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.angular.z = float(wz)
        self._odom_pub.publish(msg)

    def _goal_nav(self, goal_request) -> GoalResponse:
        """`NavigateToPose` 수락/거부를 결정한다."""
        with self.lock:  # 이번 목표에 적용할 시나리오 확정
            mode = (self.nav_mode_queue.pop(0)
                    if self.nav_mode_queue else self.default_nav_mode)
            self._nav_mode = mode
            self.nav_goal_count += 1
            self.received_poses.append(goal_request.pose)
        if mode == 'reject':
            return GoalResponse.REJECT
        if mode == 'late_accept':
            time.sleep(self.accept_delay_sec)  # 클라이언트 제한보다 늦게 수락
        return GoalResponse.ACCEPT

    def _cancel_nav(self, goal_handle) -> CancelResponse:
        """`NavigateToPose` 취소 수락/거부를 결정한다."""
        if self._nav_mode == 'reject_cancel':
            return CancelResponse.REJECT
        with self.lock:
            self.cancel_accepted_count += 1
            if self._nav_mode == 'late_accept':
                self.late_goal_canceled = True  # 늦은 목표가 취소됨
        return CancelResponse.ACCEPT

    def _execute_nav(self, goal_handle) -> NavigateToPose.Result:
        """`NavigateToPose` 시나리오 실행(피드백, 지연, 취소, 결과 코드 반환)."""
        mode = self._nav_mode
        feedback = NavigateToPose.Feedback()
        feedback.distance_remaining = 1.0  # 시험용 남은 거리(m)
        long_modes = ('late_accept', 'hang_cancel')  # 오래 실행해야 하는 시나리오
        duration = 3.0 if mode in long_modes else self.exec_duration_sec
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline and not self.closing:
            if goal_handle.is_cancel_requested and mode != 'hang_cancel':
                if mode == 'abort_on_cancel':
                    goal_handle.abort()  # 취소 처리 중 ABORTED
                else:
                    self.publish_odom(0.2 if self.moving_after_cancel else 0.0)
                    time.sleep(0.1)  # odom이 먼저 도착하도록 대기
                    goal_handle.canceled()
                return NavigateToPose.Result()
            goal_handle.publish_feedback(feedback)
            time.sleep(0.02)
        if mode == 'unknown':
            goal_handle.destroy()  # 결과 상태가 STATUS_UNKNOWN이 됨
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif mode == 'abort':
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return NavigateToPose.Result()

    def _goal_spin(self, goal_request) -> GoalResponse:
        """`Spin` 수락/거부를 결정한다."""
        with self.lock:
            self.spin_goal_count += 1
        if self.spin_mode == 'reject':
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_spin(self, goal_handle) -> CancelResponse:
        """`Spin` 취소 수락."""
        return CancelResponse.ACCEPT

    def _execute_spin(self, goal_handle) -> Spin.Result:
        """`Spin` 시나리오 실행."""
        scale = 5 if self.spin_mode == 'delay_succeed' else 1  # 지연 배율
        deadline = time.monotonic() + self.exec_duration_sec * scale
        while time.monotonic() < deadline and not self.closing:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Spin.Result()
            time.sleep(0.02)
        if self.spin_mode == 'abort':
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return Spin.Result()

    def destroy(self) -> None:
        """액션 서버 리소스를 정리한다."""
        self.closing = True  # 실행 중 콜백 종료 유도
        time.sleep(0.2)
        self._nav_server.destroy()
        self._spin_server.destroy()
