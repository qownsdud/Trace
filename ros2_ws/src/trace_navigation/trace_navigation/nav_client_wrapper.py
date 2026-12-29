"""Nav2에 이동을 요청하고 도착, 취소, 막힘, 실패 중 하나로 정리한다.

이 파일은 노드를 직접 만들지 않는다. navigation_node.py가 자기 노드를 넘겨 사용한다.
"""
from dataclasses import dataclass
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

# NavigateRobot.action의 결과 번호와 같은 값이다. 액션 파일이 생기면 그 상수로 바꾼다.
STATUS_SUCCEEDED = 0
STATUS_CANCELED = 1
STATUS_BLOCKED = 2
STATUS_FAILED = 3

# 설계 문서에 정해진 오류 코드이다.
ERR_PATH_BLOCKED = 'ERR_PATH_BLOCKED'
# 아래 두 코드는 임시 이름이다. 파트 3과 합의한 뒤 확정한다.
ERR_NAV_UNAVAILABLE = 'ERR_NAV_UNAVAILABLE'
ERR_CANCEL_TIMEOUT = 'ERR_CANCEL_TIMEOUT'

# 응답이 왔는지 확인하는 간격(초)이다.
POLL_SEC = 0.05


@dataclass
class GoalResult:
    """이동 요청 하나의 최종 결과."""

    status: int            # 위의 STATUS_ 값 중 하나
    error_code: str = ''   # 정상 도착이나 취소이면 빈 문자열
    message: str = ''      # 사람이 읽을 설명
    retry_count: int = 0   # 첫 시도를 뺀 재시도 횟수


class NavClientWrapper:
    """로봇별 Nav2 연결을 관리하고 이동 요청을 처리한다."""

    def __init__(self, node, retry_limit=3, retry_wait_sec=2.0,
                 action_template='/{ns}/navigate_to_pose', response_timeout_sec=5.0):
        """설정을 저장한다.

        입력: ROS 노드, 재시도 횟수, 재시도 전 대기(초), 액션 이름 형식, Nav2 응답 제한(초)
        """
        self._node = node
        self._retry_limit = retry_limit
        self._retry_wait_sec = retry_wait_sec
        self._action_template = action_template
        self._response_timeout_sec = response_timeout_sec
        # send_goal이 기다리는 동안에도 Nav2 응답을 받을 수 있게 한다.
        self._group = ReentrantCallbackGroup()
        # 로봇 이름별 액션 연결을 보관한다.
        self._clients = {}

    def add_robot(self, robot_ns):
        """로봇의 Nav2 연결을 만든다. 노드를 시작할 때 로봇마다 한 번 부른다."""
        name = self._action_template.format(ns=robot_ns)
        self._clients[robot_ns] = ActionClient(
            self._node, NavigateToPose, name, callback_group=self._group)

    def send_goal(self, robot_ns, pose, should_cancel=lambda: False, on_feedback=None):
        """목표에 도착하거나 끝날 때까지 기다린 뒤 결과를 반환한다.

        입력: 로봇 이름, map 좌표의 목표 위치(PoseStamped),
              취소 여부를 반환하는 함수, 진행 상황을 받을 함수(남은 거리 m, 재시도 횟수)
        출력: GoalResult
        주의: 끝날 때까지 돌아오지 않으므로 MultiThreadedExecutor로 노드를 실행해야 한다.
        """
        client = self._clients[robot_ns]
        # 0은 첫 시도이고, 1부터 재시도이다.
        for retry in range(self._retry_limit + 1):
            # 두 번째 시도부터는 길이 비켜지도록 잠시 기다린다.
            if retry and self._wait(should_cancel, self._retry_wait_sec):
                return GoalResult(STATUS_CANCELED, '', '재시도를 기다리는 중 취소됨', retry - 1)
            result = self._try_once(client, pose, should_cancel, on_feedback, retry)
            # None은 Nav2가 이동을 포기했다는 뜻이므로 다음 시도로 넘어간다.
            if result is not None:
                result.retry_count = retry
                return result
        # 허용한 횟수를 모두 썼으므로 길이 막힌 것으로 보고한다.
        return GoalResult(STATUS_BLOCKED, ERR_PATH_BLOCKED,
                          f'재시도 {self._retry_limit}회 후에도 이동하지 못함', self._retry_limit)

    def _try_once(self, client, pose, should_cancel, on_feedback, retry):
        """목표를 한 번 보낸다. 출력: GoalResult, Nav2가 포기했으면 None."""
        # Nav2가 준비되거나 취소 요청이 올 때까지 기다린다.
        self._wait(lambda: client.server_is_ready() or should_cancel(),
                   self._response_timeout_sec)
        # 아직 목표를 보내지 않았으므로 바로 취소할 수 있다.
        if should_cancel():
            return GoalResult(STATUS_CANCELED, '', '출발 전 취소됨')
        if not client.server_is_ready():
            return GoalResult(STATUS_FAILED, ERR_NAV_UNAVAILABLE, 'Nav2에 연결할 수 없음')

        def feedback(msg):
            # Nav2의 남은 거리를 요청한 쪽에 전달한다.
            if on_feedback:
                on_feedback(msg.feedback.distance_remaining, retry)

        sent = client.send_goal_async(NavigateToPose.Goal(pose=pose), feedback_callback=feedback)
        # 취소 요청이 와도 수락 응답은 기다린다. 그래야 보낸 목표를 취소할 수 있다.
        if not self._wait(sent.done, self._response_timeout_sec):
            # 뒤늦게 수락되면 로봇이 혼자 출발하지 않도록 바로 취소한다.
            sent.add_done_callback(self._cancel_late_goal)
            return GoalResult(STATUS_FAILED, ERR_NAV_UNAVAILABLE, 'Nav2가 목표에 응답하지 않음')
        goal = sent.result()
        if not goal.accepted:
            return GoalResult(STATUS_FAILED, ERR_NAV_UNAVAILABLE, 'Nav2가 목표를 거부함')
        return self._wait_result(client, goal, should_cancel)

    def _wait_result(self, client, goal, should_cancel):
        """이동이 끝나기를 기다린다. 출력: GoalResult, Nav2가 포기했으면 None."""
        done = goal.get_result_async()
        cancel_time = None            # 취소를 보낸 시각
        last_seen = time.monotonic()  # Nav2 연결을 마지막으로 확인한 시각
        while not done.done():
            now = time.monotonic()
            # 취소 요청은 한 번만 Nav2에 전달한다.
            if cancel_time is None and should_cancel():
                goal.cancel_goal_async()
                cancel_time = now
            # 취소 확인을 받지 못하면 멈췄다고 보고하지 않는다.
            if cancel_time and now - cancel_time > self._response_timeout_sec:
                return GoalResult(STATUS_FAILED, ERR_CANCEL_TIMEOUT,
                                  '취소 확인을 받지 못함. 로봇이 움직일 수 있음')
            if client.server_is_ready():
                last_seen = now
            # 이동 중 Nav2가 사라지면 끝없이 기다리지 않는다.
            elif now - last_seen > self._response_timeout_sec:
                # 연결이 잠시 끊긴 것일 수 있으므로 취소를 시도한다.
                goal.cancel_goal_async()
                return GoalResult(STATUS_FAILED, ERR_NAV_UNAVAILABLE,
                                  '이동 중 Nav2 연결이 끊김. 로봇이 움직일 수 있음')
            time.sleep(POLL_SEC)
        status = done.result().status
        # 취소와 도착이 겹치면 실제 결과인 도착으로 보고한다.
        if status == GoalStatus.STATUS_SUCCEEDED:
            return GoalResult(STATUS_SUCCEEDED, '', '목적지 도착')
        # 취소하는 중에 Nav2가 포기해도 다시 출발하지 않는다.
        if cancel_time or status == GoalStatus.STATUS_CANCELED:
            return GoalResult(STATUS_CANCELED, '', '이동이 취소됨')
        return None

    @staticmethod
    def _cancel_late_goal(sent):
        """제한 시간 뒤에 수락된 목표를 취소한다."""
        goal = sent.result()
        if goal and goal.accepted:
            goal.cancel_goal_async()

    @staticmethod
    def _wait(condition, timeout_sec):
        """조건이 참이 될 때까지 기다린다. 출력: 제한 시간 안에 참이 되면 True."""
        end = time.monotonic() + timeout_sec
        while not condition():
            if time.monotonic() >= end:
                return False
            time.sleep(POLL_SEC)
        return True
