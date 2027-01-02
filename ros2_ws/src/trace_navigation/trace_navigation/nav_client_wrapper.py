"""Nav2 `NavigateToPose` · `Spin` 액션을 안전하게 호출하고 결과를 정규화한다.

기존 초안(`baeksewoong.html` 기록)에서 발생한 예외 결함(결과 미상 시 오재시도,
취소 거부/타임아웃 시 오보고, 통신 예외 미처리, 중복 목표 진입)을 구조적으로 차단한다.

주의:
- 이 모듈은 노드를 직접 생성하지 않고 상위 `TraceNavigationNode`가 넘겨준 노드를 사용한다.
- `send_goal()` / `spin_step()`은 완료까지 블로킹되므로 `MultiThreadedExecutor`가 필수다.
- 실물 `/robot1`에서 `/{ns}/odom`은 `RELIABLE + TRANSIENT_LOCAL`로 발행되므로
  `qos_profile_sensor_data` (`BEST_EFFORT`, `VOLATILE`) 구독이 호환된다.
"""
from dataclasses import dataclass
import math
import threading
import time
from typing import Callable, Optional, Tuple

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data

# 상위 RouteExecutor와 공유하는 정규화 결과 코드
OUTCOME_SUCCEEDED = 'SUCCEEDED'  # 정상 도착 또는 회전 완료
OUTCOME_CANCELED = 'CANCELED'    # 취소 요청이 수락되고 정지 확인까지 끝남
OUTCOME_BLOCKED = 'BLOCKED'      # STATUS_ABORTED 재시도 한도 초과(경로 차단)
OUTCOME_FAILED = 'FAILED'        # 서버 미응답·거부·STATUS_UNKNOWN·취소 실패·통신 예외

# 설계 문서(04_detailed_design.md 7-2절) 기준 오류 코드
ERR_PATH_BLOCKED = 'ERR_PATH_BLOCKED'
ERR_NAV_FAILED = 'ERR_NAV_FAILED'

# 비동기 완료 대기 폴링 간격(초)
POLL_SEC = 0.05

# odom 정지 판정 기본 임계값 (선속도 m/s, 각속도 rad/s)
STOP_LINEAR_EPS = 0.02
STOP_ANGULAR_EPS = 0.05

# 정지 근거로 인정하는 odom의 최대 나이(초). 관제의 길안내 정지 판정(guide_freshness_sec=1.0)과 같은 값이다.
# 실물 odom 수신 간격을 재서 정한 값이 아니므로, 무선 환경에서 바꿀 때는 수신 간격을 측정하고 기록한다.
ODOM_FRESH_SEC = 1.0


@dataclass
class NavCallResult:
    """단일 Nav2 액션 호출(`send_goal` 또는 `spin_step`)의 최종 결과."""

    outcome: str               # OUTCOME_* 상수 중 하나
    error_code: str = ''       # 성공·취소 시 빈 문자열, 차단·실패 시 ERR_* 코드
    message: str = ''          # 사람이 읽을 수 있는 한글 요약 메시지
    retry_count: int = 0       # 첫 시도를 제외한 재시도 횟수
    stop_confirmed: bool = True  # 취소·종료 시 실제 정지 확인 여부(미확인 시 False)


class NavClientWrapper:
    """단일 로봇의 Nav2 `navigate_to_pose` / `spin` 클라이언트 및 정지 감시기."""

    def __init__(
        self,
        node,
        retry_limit: int = 3,
        retry_wait_sec: float = 2.0,
        response_timeout_sec: float = 5.0,
        stop_confirm_timeout_sec: float = 1.5,
        verify_odom_stop: bool = True,
        nav_action_name: str = 'navigate_to_pose',
        spin_action_name: str = 'spin',
        odom_topic_name: str = 'odom',
        odom_fresh_sec: float = ODOM_FRESH_SEC,
    ):
        """Nav2 액션 클라이언트와 odom 속도 구독을 초기화한다.

        입력:
            node: 상위 ROS 2 노드(상대 토픽/액션 이름은 노드 네임스페이스를 자동 따른다).
            retry_limit: `STATUS_ABORTED` 시 최대 재시도 횟수(기본 3회).
            retry_wait_sec: 재시도 전 대기 시간(초, 기본 2.0초).
            response_timeout_sec: 서버 준비·목표 수락·취소 응답 제한 시간(초, 기본 5.0초).
            stop_confirm_timeout_sec: 취소 후 odom 속도 0 수렴 확인 제한 시간(초, 기본 1.5초).
            verify_odom_stop: True이면 최신 odom으로 실제 정지를 확인한다. False는 확인을 건너뛰는 시험용 설정이다.
            nav_action_name: 이동 액션 이름(네임스페이스 상대, 기본 'navigate_to_pose').
            spin_action_name: 회전 액션 이름(네임스페이스 상대, 기본 'spin').
            odom_topic_name: 오도메트리 토픽 이름(네임스페이스 상대, 기본 'odom').
            odom_fresh_sec: 정지 근거로 인정하는 odom의 최대 나이(초, 기본 1.0초). 양의 유한값이어야 한다.
        """
        # 상위 노드 및 설정 저장
        self._node = node
        self._retry_limit = max(0, int(retry_limit))
        self._retry_wait_sec = max(0.0, float(retry_wait_sec))
        self._response_timeout_sec = max(0.1, float(response_timeout_sec))
        self._stop_confirm_timeout_sec = max(0.1, float(stop_confirm_timeout_sec))
        self._verify_odom_stop = bool(verify_odom_stop)
        self._odom_fresh_sec = float(odom_fresh_sec)
        if not math.isfinite(self._odom_fresh_sec) or self._odom_fresh_sec <= 0.0:
            raise ValueError('odom_fresh_sec는 0보다 큰 유한값이어야 합니다.')  # 잘못된 값으로 판정을 끄지 못하게 함
        if not self._verify_odom_stop:  # 안전 확인을 끈 사실을 숨기지 않음
            node.get_logger().warning(
                'verify_odom_stop=False: 실제 정지를 확인하지 않습니다. 실물 주행에는 쓰지 마세요.')

        # 블로킹 대기 중에도 액션/odom 콜백이 동시에 처리되도록 재진입 콜백 그룹 사용
        self._cb_group = ReentrantCallbackGroup()

        # 단일 로봇 동시 목표 진입(중복 Goal) 차단용 락과 상태 플래그
        self._flight_lock = threading.Lock()
        self._in_flight = False

        # 최신 odom 속도 스냅샷(스레드 안전 접근용 락)
        self._odom_lock = threading.Lock()
        self._odom_at: Optional[float] = None  # 마지막 odom을 받은 단조 시각(초). None이면 미수신
        self._odom_stamp = 0.0  # 마지막 odom의 측정 시각(header.stamp, ROS 시각 초). 0이면 시각 없음
        self._last_vx = 0.0
        self._last_wz = 0.0

        # 끝났는지 확인하지 못한 Nav2 목표 목록: (클라이언트, goal_handle, 결과 future)
        self._leftover_lock = threading.Lock()
        self._leftovers = []
        self._unanswered = []  # 수락 응답을 받지 못한 전송 future. 나중에 출발할 수 있어 끝난 것으로 보지 않음

        # Nav2 기본 액션 클라이언트 생성 (네임스페이스 상대 이름 사용)
        self._nav_client = ActionClient(
            node,
            NavigateToPose,
            nav_action_name,
            callback_group=self._cb_group,
        )
        self._spin_client = ActionClient(
            node,
            Spin,
            spin_action_name,
            callback_group=self._cb_group,
        )

        # 실제 정지 확인을 위한 odom 구독 (BEST_EFFORT는 RELIABLE/TRANSIENT_LOCAL 발행과 호환)
        self._odom_sub = node.create_subscription(
            Odometry,
            odom_topic_name,
            self._on_odom,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )

    def _on_odom(self, msg: Odometry) -> None:
        """최신 선속도·각속도와 측정·수신 시각을 스레드 안전하게 갱신한다.

        주의: 순서가 바뀌어 늦게 온 과거 값은 최신 값을 덮어쓰지 않는다. 최신 값이 오래된 뒤에는
              로봇 시계가 뒤로 바뀐 경우일 수 있어 다시 받는다.
        """
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = time.monotonic()
        with self._odom_lock:  # 구독 콜백과 판정 스레드의 동시 접근 보호
            recent = self._odom_at is not None and now - self._odom_at <= self._odom_fresh_sec
            if recent and stamp < self._odom_stamp:
                return
            self._odom_at = now
            self._odom_stamp = stamp
            self._last_vx = float(msg.twist.twist.linear.x)  # 최신 선속도(m/s)
            self._last_wz = float(msg.twist.twist.angular.z)  # 최신 각속도(rad/s)

    def odom_stop_issue(self, since: Optional[float] = None) -> str:
        """정지했다고 볼 수 없는 이유를 반환한다(최신 odom 속도가 0이면 빈 문자열).

        입력: `since`((단조 시각, ROS 시각), 초). 지정하면 그 뒤에 측정하고 그 뒤에 받은 odom만 근거로 쓴다.
        주의: 미수신·오래됨·비정상 값은 모두 "정지 아님"이다. 데이터가 없다는 것은 정지의 근거가 아니다.
              방금 도착한 메시지도 측정 시각(header.stamp)이 오래됐으면 근거가 아니다. 로봇과 PC의 시계가
              `odom_fresh_sec`보다 어긋나면 정지를 확인하지 못한다(잘못된 성공 대신 실패하는 쪽).
        """
        ros_now = self._ros_now()
        with self._odom_lock:  # 시각과 두 속도를 같은 표본 기준으로 읽음
            received_at, stamp = self._odom_at, self._odom_stamp
            vx, wz = self._last_vx, self._last_wz
        if received_at is None:  # 한 번도 받지 못함
            return 'odom을 받지 못했습니다.'
        age = time.monotonic() - received_at  # 마지막 수신 뒤 지난 시간
        if age > self._odom_fresh_sec:  # 끊긴 뒤의 마지막 값은 근거가 아님
            return f'odom이 오래됐습니다({age:.1f}초 전).'
        if stamp <= 0.0:  # 언제 측정했는지 알 수 없음
            return 'odom에 측정 시각이 없습니다.'
        measured_age = ros_now - stamp  # 측정한 뒤 지난 시간. 통신에서 밀린 값을 찾아냄
        if measured_age > self._odom_fresh_sec:
            return f'odom이 오래됐습니다({measured_age:.1f}초 전 측정).'
        if measured_age < -self._odom_fresh_sec:  # 시계가 어긋나 최신인지 판단할 수 없음
            return f'odom 측정 시각이 {-measured_age:.1f}초 미래입니다. 로봇과 PC의 시계를 확인하세요.'
        if since is not None and (received_at < since[0] or stamp < since[1]):  # 확인 전에 잰 표본
            return '정지 확인을 시작한 뒤 새 odom을 받지 못했습니다.'
        if not (math.isfinite(vx) and math.isfinite(wz)):  # NaN·무한대
            return 'odom 속도 값이 올바르지 않습니다.'
        if abs(vx) > STOP_LINEAR_EPS or abs(wz) > STOP_ANGULAR_EPS:  # 아직 움직임
            return f'로봇이 움직입니다(선속도 {vx:.2f}m/s, 각속도 {wz:.2f}rad/s).'
        return ''

    def _ros_now(self) -> float:
        """odom 측정 시각과 비교할 현재 ROS 시각(초)을 반환한다."""
        return self._node.get_clock().now().nanoseconds * 1e-9

    def is_odom_stopped(self) -> bool:
        """최신 odom이 정지를 나타낼 때만 True를 반환한다(미수신·오래됨은 False)."""
        return not self._verify_odom_stop or not self.odom_stop_issue()

    def wait_stopped(self) -> Tuple[bool, str]:
        """지금부터 새로 받은 odom으로 정지를 확인한다.

        출력: `(정지 확인 여부, 확인하지 못한 이유)`. 최대 `stop_confirm_timeout_sec` 동안 기다린다.
        """
        if not self._verify_odom_stop:  # 명시적으로 끈 시험 설정
            return True, ''
        since = (time.monotonic(), self._ros_now())  # 이보다 먼저 재거나 받은 값은 쓰지 않음
        if self._wait_until(
                lambda: not self.odom_stop_issue(since), self._stop_confirm_timeout_sec):
            return True, ''
        return False, self.odom_stop_issue(since) or '정지 확인 시간이 초과됐습니다.'

    def _remember_leftover(self, client: ActionClient, goal_handle, result_future=None) -> None:
        """끝났는지 모르는 Nav2 목표를 기억한다. 다음 STOP에서 `cancel_leftovers()`가 다시 취소한다."""
        if result_future is None:  # 늦게 수락된 목표는 결과를 아직 요청하지 않음
            result_future = goal_handle.get_result_async()
        with self._leftover_lock:
            self._leftovers.append((client, goal_handle, result_future))

    def cancel_leftovers(self, timeout_sec: float) -> Tuple[bool, str]:
        """끝났는지 모르는 Nav2 목표를 다시 취소하고 종료를 확인한다.

        입력: 전체 대기 시간(초). 출력: `(모든 목표가 끝났는지, 이유)`.
        주의: 그 목표를 모른다고 Nav2가 답하면 목록에서 뺀다. 서버가 안 보이거나 수락 응답이 오지 않았으면
              끝났다는 근거가 없으므로 실패로 답하고, 목록에 남겨 다음 STOP에서 다시 확인한다.
              수락 응답이 영영 오지 않으면 주행 노드를 다시 켜야 한다. 실제 정지는 호출자가 odom으로 확인한다.
        """
        deadline = time.monotonic() + timeout_sec
        if not self._wait_until(lambda: not self._unanswered, timeout_sec):  # 늦은 수락은 취소 목록으로 옮겨짐
            return False, '이전 Nav2 목표의 수락 응답을 받지 못해 나중에 출발할 수 있습니다.'
        with self._leftover_lock:
            leftovers = list(self._leftovers)
        for entry in leftovers:
            client, goal_handle, result_future = entry
            gone = (  # 서버가 이 목표를 더는 실행하지 않는다는 취소 응답
                CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID,
                CancelGoal.Response.ERROR_GOAL_TERMINATED,
            )
            if not result_future.done():
                if not client.server_is_ready():  # 안 보이는 것은 끝났다는 근거가 아님
                    return False, 'Nav2에 연결되지 않아 이전 목표가 끝났는지 확인할 수 없습니다.'
                cancel_future = goal_handle.cancel_goal_async()  # 취소를 다시 요청

                def finished(result=result_future, cancel=cancel_future, server=client) -> bool:
                    """목표가 끝났거나 서버에 그 목표가 없으면 True."""
                    return (
                        result.done()
                        or not server.server_is_ready()
                        or (cancel.done() and cancel.result().return_code in gone)
                    )

                if not self._wait_until(finished, max(0.0, deadline - time.monotonic())):
                    return False, '이전 Nav2 목표가 아직 끝나지 않았습니다.'
                unknown = cancel_future.done() and cancel_future.result().return_code in gone
                if not (result_future.done() or unknown):
                    return False, '확인하는 사이 Nav2 연결이 끊겼습니다.'
            with self._leftover_lock:
                if entry in self._leftovers:  # 동시에 온 다른 STOP이 먼저 뺐을 수 있음
                    self._leftovers.remove(entry)
        return True, ''

    def send_goal(
        self,
        pose: PoseStamped,
        should_cancel: Callable[[], bool] = lambda: False,
        on_feedback: Optional[Callable[[float, int], None]] = None,
    ) -> NavCallResult:
        """Nav2 `NavigateToPose`로 이동을 요청하고 결과를 정규화해 반환한다.

        불변조건:
        - 이미 실행 중인 호출이 있으면 즉시 OUTCOME_FAILED(중복 목표 거부) 반환.
        - `STATUS_ABORTED`일 때만 `retry_wait_sec` 대기 후 최대 `retry_limit`회 재시도한다.
        - `STATUS_UNKNOWN`, 목표 거부, 서버 미응답/끊김, 취소 거부/타임아웃, 통신 예외는
          절대 재시도하지 않고 즉시 `OUTCOME_FAILED`(`ERR_NAV_FAILED`)를 반환한다.
        - 취소 시 Cancel 응답 수락 + 최종 STATUS_CANCELED + (조건부) odom 정지 확인을 모두 통과해야
          `stop_confirmed=True` 및 `OUTCOME_CANCELED`를 반환한다.
        - 수락 대기 타임아웃 뒤 늦게 수락된 Goal은 콜백에서 즉시 취소 요청한다.
        """
        if not self._flight_lock.acquire(blocking=False):  # 다른 호출이 진행 중
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '이미 실행 중인 Nav2 호출이 있어 중복 목표를 거부했습니다.',
                stop_confirmed=False,  # 진행 중인 주행이 있어 정지로 볼 수 없음
            )
        retry_idx = 0  # 현재 시도 번호(0이 첫 시도)
        try:
            self._in_flight = True  # 실행 중 표시
            for retry_idx in range(self._retry_limit + 1):  # 첫 시도 + 재시도
                if retry_idx > 0:  # ABORTED 뒤 재시도 전 대기
                    if self._wait_until(should_cancel, self._retry_wait_sec):
                        return self._canceled_without_goal(retry_idx - 1)
                result = self._try_navigate_once(
                    pose, should_cancel, on_feedback, retry_idx)
                if result is not None:  # None만 재시도 신호
                    return result
            stopped, issue = self.wait_stopped()  # 막혔다는 결과만으로는 정지를 알 수 없음
            return NavCallResult(  # 재시도 한도까지 모두 ABORTED
                OUTCOME_BLOCKED,
                ERR_PATH_BLOCKED,
                ('재시도 한도를 넘어 경로가 차단된 것으로 판단했습니다. ' + issue).strip(),
                retry_count=self._retry_limit,
                stop_confirmed=stopped,
            )
        except Exception as exc:  # rclpy 통신 예외는 재시도하지 않음
            self._node.get_logger().error(f'NavigateToPose 통신 예외: {exc}')
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                f'Nav2 통신 예외: {exc}',
                retry_count=retry_idx,
                stop_confirmed=False,
            )
        finally:
            self._in_flight = False  # 실행 중 표시 해제
            self._flight_lock.release()  # 다음 목표 허용

    def spin_step(
        self,
        target_yaw_rad: float,
        time_allowance_sec: float = 10.0,
        should_cancel: Callable[[], bool] = lambda: False,
    ) -> NavCallResult:
        """Nav2 `Spin` 액션으로 지정 각도(rad)만큼 제자리 회전을 요청한다.

        입력:
            target_yaw_rad: 상대 회전 각도(rad).
            time_allowance_sec: 회전 허용 시간(초).
            should_cancel: 중단 요청 여부를 반환하는 콜백.
        출력:
            NavCallResult (서버 미가용·거부·ABORTED 시 OUTCOME_FAILED/BLOCKED 반환,
            상위 RouteExecutor가 이를 받아 정지 관찰로 폴백한다).
        주의:
            회전 스캔은 재시도하지 않고 단일 시도 결과만 반환한다.
        """
        if not self._flight_lock.acquire(blocking=False):  # 이동·회전 중복 차단
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '이미 실행 중인 Nav2 호출이 있어 회전을 거부했습니다.',
                stop_confirmed=False,
            )
        try:
            self._in_flight = True  # 실행 중 표시
            self._wait_until(  # 서버 준비 또는 취소 요청을 기다림
                lambda: should_cancel() or self._spin_client.server_is_ready(),
                self._response_timeout_sec,
            )
            if should_cancel():  # 전송 전에 취소되면 목표를 보내지 않음
                return self._canceled_without_goal(0)
            if not self._spin_client.server_is_ready():  # 서버 미가용
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 액션 서버를 사용할 수 없습니다.',
                    stop_confirmed=self.is_odom_stopped(),
                )
            goal = Spin.Goal()  # 회전 목표 생성
            goal.target_yaw = float(target_yaw_rad)  # 상대 회전 각도(rad)
            seconds = max(0.0, float(time_allowance_sec))  # 음수 방지
            goal.time_allowance = Duration(  # 초를 sec/nanosec으로 분리
                sec=int(seconds),
                nanosec=int((seconds - int(seconds)) * 1e9),
            )
            send_future = self._spin_client.send_goal_async(goal)  # 목표 전송
            if not self._wait_until(
                    send_future.done, self._response_timeout_sec):
                self._watch_unanswered(self._spin_client, send_future)
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 목표 수락 응답 시간이 초과됐습니다.',
                    stop_confirmed=False,
                )
            goal_handle = send_future.result()  # 수락 결과
            if goal_handle is None or not goal_handle.accepted:  # 거부
                return NavCallResult(
                    OUTCOME_FAILED,
                    ERR_NAV_FAILED,
                    'Spin 목표가 거부됐습니다.',
                    stop_confirmed=self.is_odom_stopped(),
                )
            return self._wait_action_result(  # 완료·취소 대기(재시도 없음)
                self._spin_client, goal_handle, should_cancel, False)
        except Exception as exc:  # 통신 예외 방어
            self._node.get_logger().error(f'Spin 통신 예외: {exc}')
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                f'Spin 통신 예외: {exc}',
                stop_confirmed=False,
            )
        finally:
            self._in_flight = False  # 실행 중 표시 해제
            self._flight_lock.release()  # 다음 목표 허용

    def _try_navigate_once(
        self,
        pose: PoseStamped,
        should_cancel: Callable[[], bool],
        on_feedback: Optional[Callable[[float, int], None]],
        retry_idx: int,
    ) -> Optional[NavCallResult]:
        """`NavigateToPose`를 1회 전송한다.

        반환값:
            `NavCallResult`: 최종 확정된 결과(성공·취소·실패).
            `None`: Nav2가 `STATUS_ABORTED`를 반환해 재시도가 필요한 경우에만 반환한다.
        """
        self._wait_until(  # 서버 준비 또는 취소 요청을 기다림
            lambda: should_cancel() or self._nav_client.server_is_ready(),
            self._response_timeout_sec,
        )
        if should_cancel():  # 전송 전에 취소되면 목표를 보내지 않음
            return self._canceled_without_goal(retry_idx)
        if not self._nav_client.server_is_ready():  # 서버 미가용은 재시도 금지
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                'NavigateToPose 액션 서버를 사용할 수 없습니다.',
                retry_count=retry_idx,
                stop_confirmed=self.is_odom_stopped(),
            )

        def _feedback(feedback_msg) -> None:
            """Nav2 피드백에서 남은 거리와 복구 횟수를 전달한다."""
            if on_feedback is not None:  # 수신자가 있을 때만 전달
                on_feedback(
                    float(feedback_msg.feedback.distance_remaining),
                    int(feedback_msg.feedback.number_of_recoveries),
                )

        goal = NavigateToPose.Goal()  # 이동 목표 생성
        goal.pose = pose  # map 좌표 목적지
        send_future = self._nav_client.send_goal_async(
            goal, feedback_callback=_feedback)
        if not self._wait_until(send_future.done, self._response_timeout_sec):
            self._watch_unanswered(self._nav_client, send_future)  # 늦은 수락 취소
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                '목표 수락 응답 시간이 초과됐습니다.',
                retry_count=retry_idx,
                stop_confirmed=False,
            )
        goal_handle = send_future.result()  # 수락 결과
        if goal_handle is None or not goal_handle.accepted:  # 거부는 재시도 금지
            return NavCallResult(
                OUTCOME_FAILED,
                ERR_NAV_FAILED,
                'Nav2가 목표를 거부했습니다.',
                retry_count=retry_idx,
                stop_confirmed=self.is_odom_stopped(),
            )
        result = self._wait_action_result(
            self._nav_client, goal_handle, should_cancel, True)
        if result is not None:  # 확정 결과에는 재시도 횟수를 기록
            result.retry_count = retry_idx
        return result

    def _wait_action_result(
        self,
        client: ActionClient,
        goal_handle,
        should_cancel: Callable[[], bool],
        is_navigate: bool,
    ) -> Optional[NavCallResult]:
        """수락된 Nav2 Goal의 완료를 기다리며 취소·연결 끊김·예외를 처리한다.

        반환값:
            `is_navigate=True`이고 최종 상태가 `STATUS_ABORTED`일 때만 `None`(재시도 신호)을 반환한다.
            그 외 상태(`SUCCEEDED`, `CANCELED`, `UNKNOWN`, 취소 거부/타임아웃, 서버 끊김, 예외)는
            모두 명시적 `NavCallResult`로 반환해 오재시도와 오보고를 차단한다.
        """
        def _failed(message: str) -> NavCallResult:
            """정지를 확인하지 못한 실패 결과를 만든다."""
            return NavCallResult(
                OUTCOME_FAILED, ERR_NAV_FAILED, message, stop_confirmed=False)

        def _canceled() -> NavCallResult:
            """취소된 목표의 실제 정지를 확인해 결과를 만든다."""
            stopped, issue = self.wait_stopped()  # 새로 받은 odom의 속도 0 확인
            if stopped:
                return NavCallResult(
                    OUTCOME_CANCELED, message='취소 후 정지했습니다.')
            return _failed(f'취소됐지만 odom 정지를 확인하지 못했습니다. {issue}')

        def _unfinished(message: str) -> NavCallResult:
            """끝나지 않은 목표를 기억하고 실패 결과를 만든다. 다음 STOP에서 다시 취소한다."""
            self._remember_leftover(client, goal_handle, result_future)
            return _failed(message)

        try:
            result_future = goal_handle.get_result_async()  # 최종 결과 요청
            cancel_future = None  # 취소 요청 future(1회만 전송)
            cancel_accepted = False  # 서버의 취소 수락 여부
            deadline = 0.0  # 취소 응답 또는 종결 제한 시각
            lost_since = None  # 서버 끊김이 시작된 시각
            while True:
                finished = result_future.done()  # 결과 도착 여부
                now = time.monotonic()  # 벽시계 변경에 영향받지 않는 시간
                if not finished and cancel_future is None and should_cancel():
                    cancel_future = goal_handle.cancel_goal_async()  # 취소 요청
                    deadline = now + self._response_timeout_sec
                if cancel_future is not None and not cancel_accepted:
                    if cancel_future.done():  # 취소 응답 확인
                        if cancel_future.result().goals_canceling:
                            cancel_accepted = True
                            deadline = now + self._response_timeout_sec
                        elif not result_future.done():  # 실행 중인데 거부됨
                            return _unfinished('Nav2가 취소 요청을 거부했습니다.')
                    elif now > deadline:
                        return _unfinished('취소 응답 시간이 초과됐습니다.')
                elif cancel_accepted and not finished and now > deadline:
                    return _unfinished('취소 수락 뒤 목표가 종료되지 않았습니다.')
                if finished and (
                    cancel_future is None
                    or cancel_accepted
                    or cancel_future.done()
                ):
                    break  # 결과와 취소 응답이 모두 정리됨
                if not finished:
                    if client.server_is_ready():  # 연결 정상
                        lost_since = None
                    elif lost_since is None:  # 끊김 시작
                        lost_since = now
                    elif now - lost_since >= self._response_timeout_sec:
                        if cancel_future is None:  # 남은 목표 취소 시도
                            goal_handle.cancel_goal_async()
                        return _unfinished('Nav2 서버 연결이 끊겼습니다.')
                time.sleep(POLL_SEC)
            status = result_future.result().status  # 최종 상태 코드
        except Exception:
            try:
                goal_handle.cancel_goal_async()  # 예외 시에도 주행 취소 시도
                self._remember_leftover(client, goal_handle)  # 끝났는지 모르므로 다음 STOP에서 확인
            except Exception as cancel_exc:
                self._node.get_logger().warning(f'예외 뒤 취소 실패: {cancel_exc}')
            raise  # 호출자가 OUTCOME_FAILED로 정규화

        if status == GoalStatus.STATUS_SUCCEEDED:  # 정상 완료
            return NavCallResult(OUTCOME_SUCCEEDED, message='목표를 완료했습니다.')
        if status == GoalStatus.STATUS_CANCELED:
            if not cancel_accepted:  # 우리가 수락받은 취소가 아님
                return _failed('취소 수락 없이 목표가 취소됐습니다.')
            return _canceled()
        if status == GoalStatus.STATUS_ABORTED:
            if cancel_future is not None:  # 취소 중 ABORTED는 재시도 금지
                return _canceled()
            if is_navigate:
                return None  # 유일한 재시도 신호
            stopped, issue = self.wait_stopped()  # 회전 중단 뒤에도 실제 정지를 확인
            return NavCallResult(
                OUTCOME_BLOCKED, ERR_PATH_BLOCKED, f'회전이 중단됐습니다. {issue}'.strip(),
                stop_confirmed=stopped)
        return _failed(f'Nav2 결과를 알 수 없습니다(status={status}).')

    def _watch_unanswered(self, client: ActionClient, send_future) -> None:
        """수락 응답을 받지 못한 전송을 기억하고, 응답이 오면 취소 처리한다."""
        with self._leftover_lock:
            self._unanswered.append(send_future)  # 콜백이 바로 실행될 수 있어 먼저 등록
        send_future.add_done_callback(lambda done: self._cancel_late_goal(client, done))

    def _cancel_late_goal(self, client: ActionClient, send_future) -> None:
        """타임아웃 이후 늦게 수락된 Nav2 Goal이 혼자 주행하지 않도록 즉시 취소한다."""
        try:
            goal_handle = send_future.result()  # 늦게 도착한 수락 결과
            if goal_handle is not None and goal_handle.accepted:
                self._node.get_logger().warning('늦게 수락된 Nav2 목표를 취소합니다.')
                goal_handle.cancel_goal_async()  # 혼자 주행하지 않도록 취소
                self._remember_leftover(client, goal_handle)  # 취소가 실패해도 다음 STOP에서 다시 취소
            with self._leftover_lock:  # 취소 목록에 넣은 뒤에 빼야 그 사이 STOP이 놓치지 않음
                self._unanswered.remove(send_future)
        except Exception as exc:  # 콜백 예외가 실행기를 멈추지 않게 함
            self._node.get_logger().error(f'늦은 목표 취소 실패: {exc}')

    def _canceled_without_goal(self, retry_count: int) -> NavCallResult:
        """보낸 목표가 없는 상태의 취소 결과를 정지 확인 후 만든다."""
        stopped, issue = self.wait_stopped()  # 직전 주행이 멈췄는지 확인
        if stopped:
            return NavCallResult(
                OUTCOME_CANCELED,
                message='목표 전송 전에 취소됐습니다.',
                retry_count=retry_count,
            )
        return NavCallResult(
            OUTCOME_FAILED,
            ERR_NAV_FAILED,
            f'취소 요청 뒤 odom 정지를 확인하지 못했습니다. {issue}',
            retry_count=retry_count,
            stop_confirmed=False,
        )

    @staticmethod
    def _wait_until(
        condition: Callable[[], bool],
        timeout_sec: float,
    ) -> bool:
        """조건이 참이 되거나 제한 시간이 지날 때까지 `POLL_SEC` 간격으로 대기한다."""
        deadline = time.monotonic() + timeout_sec  # 제한 시각
        while True:
            if condition():  # 조건 충족
                return True
            if time.monotonic() >= deadline:  # 시간 초과
                return False
            time.sleep(POLL_SEC)
