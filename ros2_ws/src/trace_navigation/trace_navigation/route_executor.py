"""`ExecuteRoute` 액션 순차 주행 루프 및 `NavControl` 일시정지·재개·정지 제어기.

설계 규약(`docs/04_detailed_design.md` 및 합의 정책 1A~4A):
- `waypoints`와 `zone_ids`는 1:1 대응하며 입력 순서를 절대 재정렬하지 않는다.
- `TASK_SEARCH`/`TASK_PATROL`: 정지 관찰(`waypoint_dwell_sec`), 옵션(`enable_waypoint_scan=True`) 시
  `Spin` + `scan_step_dwell_sec` 반복. `Spin` 실패/미가용 시 전체 실패 대신 정지 관찰로 폴백한다.
- `TASK_SPOT_VERIFY`: 정지 관찰만 수행한다(360도 회전 없음).
- `TASK_GUIDE_PICKUP`/`TASK_GUIDE_ESCORT`/`TASK_RETURN_DOCK`(도크 복귀 `dock_approach_poses`): 도착 즉시 완료(대기·회전 없음).
- `CMD_PAUSE`: 진행 중인 하위 Goal/대기만 중단하고 `current_waypoint_index`를 유지한다.
- `CMD_RESUME`: 멈춘 `current_waypoint_index`부터 재전송한다(완료된 지점 재방문 없음).
- `CMD_STOP`: 하위 Goal 취소 및 정지 확인 후 `STATUS_CANCELED`로 종료한다.
- `STATUS_BLOCKED` 시 즉시 루트를 중단하고 미완료 현재 구역 및 잔여 구역 전부를 `unverified_zones`로 반환한다.
- PAUSE·STOP의 성공 응답은 항상 새로 받은 odom의 정지 근거가 있어야 한다.
- 정지를 확인하지 못했거나 관제 연결이 끊겨 끝난 경로 뒤에는 `CMD_STOP`이 성공할 때까지 새 Goal을 받지 않는다.
- 동일 `zone_id`의 모든 웨이포인트와 관찰 단계가 완료된 경우에만 `verified_zones`에 중복 없이 기록한다.
"""
import math
import threading
import time
from typing import Callable, List, Optional, Tuple

from trace_interfaces.action import ExecuteRoute
from trace_interfaces.srv import NavControl

from trace_navigation.nav_client_wrapper import (
    ERR_NAV_FAILED,
    ERR_PATH_BLOCKED,
    NavCallResult,
    NavClientWrapper,
    OUTCOME_BLOCKED,
    OUTCOME_CANCELED,
    OUTCOME_FAILED,
    OUTCOME_SUCCEEDED,
)

# 루트 실행기 내부 상태 상수
STATE_IDLE = 'IDLE'
STATE_ACCEPTED = 'ACCEPTED'  # Goal 수락 직후 execute() 진입 전 예약 상태
STATE_RUNNING = 'RUNNING'
STATE_PAUSING = 'PAUSING'
STATE_PAUSED = 'PAUSED'
STATE_STOPPING = 'STOPPING'

# 대기·제어 상태 확인 폴링 간격(초)
CONTROL_POLL_SEC = 0.05
# 응답을 기다리며 실행기 스레드를 차지할 수 있는 PAUSE·STOP 수의 상한이다. 경로 실행도 스레드 1개를 쓴다.
# 넘치면 Nav2 취소 응답과 odom을 받을 스레드가 없어 정지를 확인할 수 없게 된다.
MAX_WAITING_COMMANDS = 5
NAV_EXECUTOR_THREADS = MAX_WAITING_COMMANDS + 1 + 2  # 명령 대기 + 경로 실행 1 + 통신 콜백용 2


def compute_zone_summary(
    zone_ids: List[str],
    completed_indices: set,
) -> Tuple[List[str], List[str]]:
    """`zone_ids`와 완료된 인덱스 집합을 바탕으로 `(verified_zones, unverified_zones)`를 집계한다.

    불변조건:
    - 각 `zone_id`의 최초 등장 순서를 유지하고 중복 없이 반환한다.
    - 같은 `zone_id`에 속한 모든 인덱스가 `completed_indices`에 포함될 때만 `verified_zones`에 넣는다.
    - 하나라도 미완료면 `unverified_zones`에 넣는다(부분 방문 구역을 완료로 처리하지 않음).
    """
    groups = {}  # 구역 ID -> 인덱스 목록 (dict는 최초 등장 순서를 유지)
    for index, zone_id in enumerate(zone_ids):
        groups.setdefault(zone_id, []).append(index)
    verified = []  # 모든 지점을 완료한 구역
    unverified = []  # 하나라도 남은 구역
    for zone_id, indices in groups.items():
        done = all(i in completed_indices for i in indices)  # 부분 방문은 미완료
        (verified if done else unverified).append(zone_id)
    return verified, unverified


class RouteExecutor:
    """`ExecuteRoute` 목표 실행과 `NavControl` 상태 전이를 조율하는 클래스."""

    def __init__(
        self,
        node,
        nav_wrapper: NavClientWrapper,
        waypoint_dwell_sec: float = 2.0,
        enable_waypoint_scan: bool = False,
        scan_yaw_steps: int = 4,
        scan_step_dwell_sec: float = 2.0,
        spin_time_allowance_sec: float = 10.0,
        stop_wait_timeout_sec: float = 7.0,
        link_monitor=None,
    ):
        """실행기와 파라미터를 초기화한다.

        `link_monitor`(`ControlLinkMonitor`)를 주면 경로 실행 중 관제 단절을 감시한다. None이면 감시하지 않는다.
        """
        self._node = node
        self._nav_wrapper = nav_wrapper
        # 실제 Nav2 호출기는 재시작 전 미확인 목표도 검사한다. 가짜 호출기에는 하위 목표가 없다.
        self._goal_tracking_issue = getattr(nav_wrapper, 'goal_tracking_issue', lambda: '')
        self._waypoint_dwell_sec = max(0.0, float(waypoint_dwell_sec))
        self._enable_waypoint_scan = bool(enable_waypoint_scan)
        self._scan_yaw_steps = max(1, int(scan_yaw_steps))
        self._scan_step_dwell_sec = max(0.0, float(scan_step_dwell_sec))
        self._spin_time_allowance_sec = max(1.0, float(spin_time_allowance_sec))
        self._stop_wait_timeout_sec = max(0.5, float(stop_wait_timeout_sec))
        self._link_monitor = link_monitor

        # 스레드 안전 상태 관리(ExecuteRoute 스레드 vs NavControl 서비스 스레드)
        self._lock = threading.Lock()
        self._state = STATE_IDLE
        self._pause_requested = False
        self._stop_requested = False
        self._current_index = 0

        # 정지/일시정지 완료 대기 이벤트(handle_nav_control에서 사용)
        self._pause_done = threading.Event()
        self._stop_done = threading.Event()
        self._last_stop_confirmed = True
        self._last_stop_message = ''

        self._recovery_reason = ''  # 비어 있지 않으면 CMD_STOP 성공 전까지 새 Goal을 거부하는 이유
        # 명령이 겹칠 때의 순서 보장. 두 수는 self._lock으로 보호한다.
        self._stop_calls = 0  # 처리 중인 STOP 수. 0이 될 때까지 새 Goal과 재개를 거부
        self._pause_calls = 0  # 처리 중인 PAUSE 수. PAUSE 응답 전에 재개되지 않게 함
        self._stop_order = threading.Lock()  # STOP 판정을 하나씩 처리해 늦은 실패가 나중 성공을 뒤집지 않게 함

        self._closing = False  # 노드 종료 중이면 새 Goal과 재개를 받지 않음

        # 마지막 실행 중인 구역 요약 정보(외부 진단 참고용)
        self._active_goal_handle = None

    def get_state(self) -> str:
        """현재 실행기 상태 문자열(`STATE_*`)을 반환한다."""
        with self._lock:
            return self._state

    def get_current_index(self) -> int:
        """현재 처리 중(또는 일시정지된) 웨이포인트 인덱스를 반환한다."""
        with self._lock:
            return self._current_index

    def validate_goal(self, goal: ExecuteRoute.Goal) -> Tuple[bool, str]:
        """`ExecuteRoute` Goal 수락 전 기본 유효성과 중복 실행 여부를 검사한다.

        반환값: `(수락 가능 여부, 한글 사유 메시지)`.
        """
        with self._lock:  # 세 값을 같은 시점 기준으로 읽음
            state, closing, recovery = self._state, self._closing, self._recovery_reason
            stopping = self._stop_calls > 0
        if closing:  # 종료 중에는 새로 출발하지 않음
            return False, '주행 노드가 종료 중입니다.'
        if state != STATE_IDLE:  # 로봇 1대는 경로 1개만 실행
            return False, '이미 실행 중인 경로가 있습니다.'
        if stopping:  # 정지를 확인하는 중에는 출발하지 않음
            return False, '정지를 확인하는 중입니다.'
        link_failure = '' if self._link_monitor is None else self._link_monitor.failure()
        if link_failure:  # 관제 단절을 알아챌 수 없음
            return False, link_failure
        if recovery:  # 안전을 확인하지 못한 채 끝난 경로가 있음
            return False, f'CMD_STOP으로 정지를 확인해야 합니다: {recovery}'
        tracking_issue = self._goal_tracking_issue()  # 재시작 뒤에는 메모리의 recovery_reason이 비어 있다.
        if tracking_issue:
            return False, tracking_issue
        if not goal.waypoints:  # 빈 경로
            return False, '웨이포인트가 비어 있습니다.'
        if len(goal.waypoints) != len(goal.zone_ids):  # 1:1 대응 필수
            return False, 'waypoints와 zone_ids의 개수가 다릅니다.'
        if not (  # 허용된 임무 유형(0: 순찰 ~ 5: 도크 복귀) 범위 확인
            ExecuteRoute.Goal.TASK_PATROL
            <= goal.task_type
            <= ExecuteRoute.Goal.TASK_RETURN_DOCK
        ):
            return False, '알 수 없는 task_type입니다.'
        if any(p.header.frame_id != 'map' for p in goal.waypoints):
            return False, '모든 웨이포인트의 frame_id는 map이어야 합니다.'
        return True, '경로를 수락합니다.'

    def reserve_goal(self, goal: ExecuteRoute.Goal) -> Tuple[bool, str]:
        """`goal_callback`에서 Goal 유효성을 검사하고 원자적으로 실행 슬롯을 예약한다.

        입력: `ExecuteRoute.Goal`
        출력: `(수락 가능 여부, 한글 사유 메시지)`
        불변조건:
        - `self._lock` 안에서 `self._state == STATE_IDLE` 및 Goal 유효성을 확인한다.
        - 통과 시 원자적으로 `self._state = STATE_ACCEPTED`로 전환하고
          `_pause_requested`, `_stop_requested`, `_current_index`, `_pause_done`,
          `_stop_done`, `_last_stop_confirmed`, `_last_stop_message`, `_active_goal_handle=None`을
          초기화한다.
        - 실패 시 기존 상태를 전혀 건드리지 않고 `(False, 사유)`를 반환한다.
        """
        accepted, message = self.validate_goal(goal)  # Goal 내용은 불변이라 락 밖에서 검사
        if not accepted:  # 실패 시 상태를 건드리지 않음
            return False, message
        with self._lock:  # 상태 확인과 예약을 원자적으로 수행
            if (self._state != STATE_IDLE or self._closing
                    or self._recovery_reason or self._stop_calls or self._goal_tracking_issue()):
                return False, '검사하는 사이에 다른 경로나 정지 처리가 시작됐습니다.'
            self._reset_run_state()  # 이전 실행의 플래그·이벤트 초기화
            self._active_goal_handle = None  # execute() 진입 전
            self._state = STATE_ACCEPTED  # 실행 슬롯 예약
        if self._link_monitor is not None:
            self._link_monitor.start_route(goal.mission_id)  # 이 경로의 관제 감시 시작
        return True, message

    def _reset_run_state(self) -> None:
        """새 경로용 플래그·인덱스·이벤트를 초기화한다(`self._lock`을 잡고 호출)."""
        self._pause_requested = False  # 일시정지 요청
        self._stop_requested = False  # 정지 요청
        self._current_index = 0  # 첫 웨이포인트
        self._pause_done.clear()  # 일시정지 완료 알림
        self._stop_done.clear()  # 정지 완료 알림
        self._last_stop_confirmed = True  # 정지 확인 결과
        self._last_stop_message = ''  # 정지 미확인 사유

    def handle_nav_control(
        self,
        command: int,
        reason: str = '',
    ) -> Tuple[bool, str]:
        """`NavControl` 서비스 명령(`CMD_PAUSE`, `CMD_RESUME`, `CMD_STOP`)을 처리한다.

        반환값: `(success, message)`.
        주의:
        - `CMD_PAUSE` / `CMD_STOP`에서 실제 정지 확인에 실패하면 `success=False`와
          `정지 미확인` 안내 문구를 반환한다.
        - `CMD_RESUME`은 `STATE_PAUSED`일 때만 `True`를 반환한다.
        - 알 수 없는 명령 코드는 `False`를 반환한다.
        - 우선순위는 STOP > PAUSE > RESUME이다. STOP은 누가 보내도 즉시 반영하고, 처리 중인 STOP이나
          PAUSE가 있으면 RESUME을 거부한다. STOP이 끝날 때까지 새 Goal도 받지 않는다.
        - 응답을 기다리는 명령이 `MAX_WAITING_COMMANDS`개면 더 기다리지 않는다. 이때도 STOP의 정지 요청은
          반영하며, 확인하지 못했으므로 `False`로 답한다.
        """
        self._node.get_logger().info(
            f'NavControl command={command} reason={reason}')
        if command == NavControl.Request.CMD_RESUME:
            with self._lock:
                if self._closing:  # 종료 중에는 다시 움직이지 않음
                    return False, '주행 노드가 종료 중이라 재개할 수 없습니다.'
                if self._stop_calls or self._pause_calls or self._recovery_reason:
                    return False, '다른 정지 명령을 처리 중이거나 정지를 확인하지 못해 재개할 수 없습니다.'
                if self._state != STATE_PAUSED:  # 일시정지 상태에서만 재개
                    return False, '일시 정지 상태가 아니어서 재개할 수 없습니다.'
                self._pause_requested = False
                self._state = STATE_RUNNING
                self._pause_done.clear()  # 다음 일시정지를 위해 초기화
            return True, '남은 웨이포인트 주행을 재개합니다.'

        if command == NavControl.Request.CMD_PAUSE:
            with self._lock:
                if self._state == STATE_IDLE:
                    return False, '실행 중인 경로가 없습니다.'
                if self._state == STATE_STOPPING:
                    return False, '정지 처리 중이라 일시 정지할 수 없습니다.'
                paused = self._state == STATE_PAUSED
                if not paused:
                    self._pause_requested = True  # 실행 스레드가 확인
                    self._state = STATE_PAUSING
                if self._waiting_commands() >= MAX_WAITING_COMMANDS:  # 정지 요청만 남기고 기다리지 않음
                    return False, '정지 미확인: 처리 중인 명령이 너무 많습니다.'
                self._pause_calls += 1  # 이 응답을 정할 때까지 재개를 막음
            try:
                return self._wait_paused(paused)
            finally:
                with self._lock:
                    self._pause_calls -= 1

        if command == NavControl.Request.CMD_STOP:
            return self._stop(self._stop_wait_timeout_sec)

        return False, f'알 수 없는 명령 코드입니다: {command}'

    def _waiting_commands(self) -> int:
        """응답을 기다리며 실행기 스레드를 쓰는 명령 수를 반환한다(`self._lock`을 잡고 호출)."""
        return self._stop_calls + self._pause_calls

    def _wait_paused(self, already_paused: bool) -> Tuple[bool, str]:
        """일시정지가 끝나고 실제로 멈췄는지 확인한다.

        입력: 명령을 받았을 때 이미 일시정지 상태였는지. 출력: `(정지 확인 여부, 설명)`.
        주의: 기다리는 사이 STOP이나 경로 종료로 상태가 바뀌었으면 일시정지 성공으로 답하지 않는다.
        """
        if already_paused:  # 상태 이름만 믿지 않고 지금 멈춰 있는지 다시 확인
            stopped, issue = self._nav_wrapper.wait_stopped()
            if not stopped:
                return False, f'정지 미확인: {issue}'
        elif not self._pause_done.wait(self._stop_wait_timeout_sec):
            return False, '정지 미확인: 일시 정지 대기 시간이 초과됐습니다.'
        with self._lock:
            if not already_paused and not self._last_stop_confirmed:
                return False, f'정지 미확인: {self._last_stop_message}'
            if self._state == STATE_IDLE:  # 대기 중 경로가 끝남
                return False, '경로가 이미 종료되어 일시 정지 상태가 아닙니다.'
            if self._state != STATE_PAUSED:  # 대기 중 STOP이 시작됨
                return False, '정지 처리가 먼저 시작되어 일시 정지 상태가 아닙니다.'
        return True, '이미 일시 정지 상태입니다.' if already_paused else '일시 정지했습니다.'

    def _stop(self, timeout_sec: float, limited: bool = True) -> Tuple[bool, str]:
        """실행 중인 경로를 끝내고 실제 정지를 확인한다.

        입력: 앞선 STOP, 경로 종료와 남은 Nav2 목표의 취소를 기다릴 전체 시간(초), 대기 수 제한 적용 여부.
              그 뒤 odom 정지 확인에 `stop_confirm_timeout_sec`가 더 걸릴 수 있다.
        출력: `(정지 확인 여부, 설명)`.
        주의: 정지 요청은 순서를 기다리지 않고 바로 반영한다. 판정은 하나씩 하며, 실패하면 이유와 관계없이
              새 Goal을 막고 성공한 경우에만 푼다. 성공에는 남은 Nav2 목표가 없고 새 odom이 정지여야 한다.
        """
        deadline = time.monotonic() + timeout_sec
        with self._lock:
            if self._state != STATE_IDLE:
                self._stop_requested = True  # 실행 스레드가 확인
                self._state = STATE_STOPPING
            if limited and self._waiting_commands() >= MAX_WAITING_COMMANDS:
                self._recovery_reason = '처리 중인 명령이 너무 많아 정지를 확인하지 못했습니다.'
                return False, f'정지 미확인: {self._recovery_reason}'
            self._stop_calls += 1  # 이때부터 새 Goal과 재개를 거부
        ordered = False  # 판정 순서를 얻었는지
        stopped, message = False, '정지 미확인: 정지 처리 중 예외가 났습니다.'
        try:
            ordered = self._stop_order.acquire(timeout=max(0.0, timeout_sec))
            if ordered:
                stopped, message = self._finish_stop(deadline)
            else:
                message = '정지 미확인: 먼저 온 정지 처리가 끝나지 않았습니다.'
            return stopped, message
        finally:
            with self._lock:
                self._recovery_reason = '' if stopped else message  # 명시적 정지 확인으로만 차단을 해제
                self._stop_calls -= 1
            if ordered:
                self._stop_order.release()

    def _finish_stop(self, deadline: float) -> Tuple[bool, str]:
        """경로 종료, 남은 Nav2 목표, odom을 차례로 확인한다(`self._stop_order`를 잡고 호출).

        입력: 경로와 목표 종료를 기다릴 마감 단조 시각(초). 출력: `(정지 확인 여부, 설명)`.
        """
        with self._lock:
            idle = self._state == STATE_IDLE
        if not idle:
            if not self._stop_done.wait(max(0.0, deadline - time.monotonic())):
                return False, '정지 미확인: 정지 대기 시간이 초과됐습니다.'
            with self._lock:
                if not self._last_stop_confirmed:
                    return False, f'정지 미확인: {self._last_stop_message}'
        done, issue = self._nav_wrapper.cancel_leftovers(
            max(0.0, deadline - time.monotonic()))  # 이전에 끝내지 못한 목표를 다시 취소
        if done:  # 경로가 막 끝난 경우에도 지금의 정지를 확인
            done, issue = self._nav_wrapper.wait_stopped()
        if not done:
            return False, f'정지 미확인: {issue}'
        with self._lock:
            if self._state != STATE_IDLE:  # 확인하는 사이 새 경로가 수락됨
                return False, '정지 미확인: 확인하는 사이 새 경로가 시작됐습니다.'
        if idle:
            return True, '실행 중인 경로가 없으며 정지 상태입니다.'
        return True, '주행을 정지했습니다.'

    def shutdown_stop(self, timeout_sec: float) -> Tuple[bool, str]:
        """노드 종료 전에 새 Goal을 막고, 제한 시간 안에서 정지가 확인될 때까지 STOP을 시도한다.

        입력: 전체 제한 시간(초). 출력: `(정지 확인 여부, 설명)`.
        주의: 실행기가 계속 돌고 있을 때 호출해야 한다. 그래야 Nav2 취소 응답과 odom을 받을 수 있다.
        """
        with self._lock:
            self._closing = True  # 수락과 재개를 먼저 막아 종료와의 경합을 없앰
        deadline = time.monotonic() + timeout_sec
        while True:
            remaining = deadline - time.monotonic()
            stopped, message = self._stop(max(0.1, remaining), limited=False)
            if stopped or time.monotonic() >= deadline:
                return stopped, message
            time.sleep(CONTROL_POLL_SEC)

    def _link_lost(self) -> str:
        """관제 연결이 끊겼으면 이유를, 감시하지 않거나 정상이면 빈 문자열을 반환한다."""
        return '' if self._link_monitor is None else self._link_monitor.lost_reason()

    def _confirm_stopped(self) -> bool:
        """새 odom으로 정지를 확인해 마지막 정지 결과에 기록한다."""
        self._last_stop_confirmed, self._last_stop_message = self._nav_wrapper.wait_stopped()
        return self._last_stop_confirmed

    def execute(self, goal_handle) -> ExecuteRoute.Result:
        """수락된 `ExecuteRoute` Goal을 순서대로 실행하고 최종 Result를 반환한다.

        흐름:
        1) `STATE_RUNNING` 전환 후 `idx = 0`부터 루프 시작.
        2) 매 루프 시작 시 `stop` 요청(종료) / `pause` 대기(인덱스 유지) 처리.
        3) Feedback 발행(`current_waypoint_index`, `total_waypoints`, `current_zone_id`, `progress`).
        4) `nav_wrapper.send_goal()` 호출.
           - `OUTCOME_CANCELED`: `stop`이면 `STATUS_CANCELED` 종료, `pause`이면 정지 확인 후 `STATE_PAUSED` 대기(idx 유지).
           - `OUTCOME_BLOCKED` / `OUTCOME_FAILED`: 즉시 루트 중단 및 Result 반환(`unverified_zones` 포함).
           - `OUTCOME_SUCCEEDED`: 임무 유형별 도착 후 관찰/스캔 수행.
             - 관찰/스캔 중 `pause`면 `STATE_PAUSED` 대기(idx 유지, 재개 시 해당 idx의 NavigateToPose부터 재수행).
             - 관찰/스캔 중 `stop`이면 `STATUS_CANCELED` 종료.
             - 관찰/스캔 완료 시에만 `completed_indices.add(idx)` 및 `idx += 1`.
        5) 모든 인덱스 완료 시 `STATUS_COMPLETED` 반환.
        6) 종료 시 `finally`에서 상태를 `STATE_IDLE`로 복귀하고 대기 이벤트를 해제한다.
        """
        goal = goal_handle.request  # 수락된 Goal 내용
        zone_ids = list(goal.zone_ids)
        total = len(goal.waypoints)
        completed = set()  # 관찰까지 끝난 인덱스
        with self._lock:
            reserved = (  # reserve_goal()이 예약했고 아직 연결된 Goal이 없는 상태
                self._active_goal_handle is None
                and self._state in (STATE_ACCEPTED, STATE_PAUSING, STATE_STOPPING)
            )
            busy = not reserved and self._state != STATE_IDLE  # 동시 실행 경합 방어
            if reserved:  # 수락~실행 사이에 온 PAUSE/STOP 요청과 이벤트를 보존
                self._active_goal_handle = goal_handle
                if self._state == STATE_ACCEPTED:
                    self._state = STATE_RUNNING
            elif not busy:  # reserve_goal() 없이 바로 실행(validate_goal 호환)
                self._reset_run_state()
                self._state = STATE_RUNNING
                self._active_goal_handle = goal_handle
        if busy:  # 다른 경로의 상태는 건드리지 않음
            goal_handle.abort()
            return self._build_result(
                ExecuteRoute.Result.STATUS_FAILED, zone_ids, completed,
                '이미 실행 중인 경로가 있습니다.')

        link_lost = ''  # 관제 단절 이유. 한 번 끊기면 신호가 돌아와도 이 경로는 재개하지 않음

        def _check_link() -> bool:
            """관제가 끊겼는지 확인하고 결과를 유지한다."""
            nonlocal link_lost
            link_lost = link_lost or self._link_lost()
            return bool(link_lost)

        def _should_cancel() -> bool:
            """일시정지·정지·액션 취소·관제 단절 중 하나라도 있으면 True."""
            return (
                self._stop_requested
                or self._pause_requested
                or goal_handle.is_cancel_requested
                or _check_link()
            )

        def _finish(status: int, message: str) -> ExecuteRoute.Result:
            """액션 상태를 확정하고 Result를 만든다. 정지 미확인과 관제 단절은 다음 Goal을 막는다."""
            if status != ExecuteRoute.Result.STATUS_COMPLETED:
                reason = link_lost or (
                    '' if self._last_stop_confirmed else self._last_stop_message or '정지 미확인')
                if reason:  # 결과를 알리기 전에 막아야 새 Goal이 먼저 들어오지 못함
                    with self._lock:
                        self._recovery_reason = reason
                    self._node.get_logger().error(
                        f'새 경로를 막습니다. CMD_STOP으로 정지를 확인하세요: {reason}')
            if status == ExecuteRoute.Result.STATUS_COMPLETED:
                goal_handle.succeed()
            elif (
                status == ExecuteRoute.Result.STATUS_CANCELED
                and goal_handle.is_cancel_requested
            ):
                goal_handle.canceled()  # 액션 Cancel로 종료
            else:
                goal_handle.abort()  # CMD_STOP·차단·실패
            return self._build_result(status, zone_ids, completed, message)

        try:
            index = 0
            while index < total:
                if self._stop_requested or goal_handle.is_cancel_requested:
                    # Nav2 전송 전 취소도 CMD_STOP과 같은 odom 기준으로 정지를 확인
                    if not self._confirm_stopped():  # 멈췄다는 근거 없이 취소 완료로 알리지 않음
                        return _finish(
                            ExecuteRoute.Result.STATUS_FAILED,
                            f'{ERR_NAV_FAILED}: 정지 미확인: {self._last_stop_message}')
                    return _finish(
                        ExecuteRoute.Result.STATUS_CANCELED, '주행이 취소됐습니다.')
                if _check_link():  # Nav2 목표를 취소한 뒤에 도달한다. 일시정지 중에도 경로를 끝냄
                    stopped = self._confirm_stopped()
                    detail = '정지했습니다.' if stopped else f'정지 미확인: {self._last_stop_message}'
                    return _finish(
                        ExecuteRoute.Result.STATUS_FAILED,
                        f'{ERR_NAV_FAILED}: 관제 연결 끊김: {link_lost} {detail}')
                if self._pause_requested:
                    if not self._confirm_stopped():  # 관찰 중 일시정지도 실제 정지를 확인
                        return _finish(
                            ExecuteRoute.Result.STATUS_FAILED,
                            f'{ERR_NAV_FAILED}: 정지 미확인: {self._last_stop_message}')
                    self._wait_while_paused(goal_handle, _check_link)  # 재개·정지·단절까지 대기
                    continue  # 인덱스를 유지한 채 조건 재확인
                with self._lock:
                    self._current_index = index
                self._publish_feedback(
                    goal_handle, index, total, zone_ids[index], len(completed))
                result = self._nav_wrapper.send_goal(
                    goal.waypoints[index], _should_cancel)
                if result.outcome != OUTCOME_SUCCEEDED:
                    self._last_stop_confirmed = result.stop_confirmed
                    self._last_stop_message = result.message
                if result.outcome == OUTCOME_CANCELED:
                    continue  # 루프 시작에서 정지·일시정지 처리
                if result.outcome == OUTCOME_BLOCKED:
                    return _finish(
                        ExecuteRoute.Result.STATUS_BLOCKED,
                        f'{result.error_code}: {result.message}')
                if result.outcome == OUTCOME_FAILED:
                    return _finish(
                        ExecuteRoute.Result.STATUS_FAILED,
                        f'{result.error_code}: {result.message}')
                # 같은 구역의 마지막 웨이포인트(예: 방 안)에서만 360도 회전 스캔을 수행한다.
                is_zone_last = (
                    index == total - 1  # 전체 경로의 마지막 지점
                    or zone_ids[index + 1] != zone_ids[index]  # 다음 지점부터 다른 구역
                )
                observed = self._run_post_arrival(
                    goal.task_type,
                    _should_cancel,
                    is_zone_last_waypoint=is_zone_last,
                    zone_id=zone_ids[index],
                )
                if observed != 'DONE':
                    if not self._last_stop_confirmed:  # 회전 취소 후 정지 미확인
                        return _finish(
                            ExecuteRoute.Result.STATUS_FAILED,
                            f'{ERR_NAV_FAILED}: {self._last_stop_message}')
                    continue  # 재개하면 같은 지점부터 다시 이동
                completed.add(index)  # 관찰까지 끝난 뒤에만 완료 처리
                index += 1
            return _finish(
                ExecuteRoute.Result.STATUS_COMPLETED,
                '모든 웨이포인트를 완료했습니다.')
        except Exception as exc:  # 예상 밖 오류도 Result로 반환
            self._node.get_logger().error(f'경로 실행 예외: {exc}')
            self._last_stop_confirmed = False
            self._last_stop_message = str(exc)
            return _finish(
                ExecuteRoute.Result.STATUS_FAILED, f'{ERR_NAV_FAILED}: {exc}')
        finally:
            with self._lock:
                self._state = STATE_IDLE
                self._pause_requested = False
                self._stop_requested = False
                self._active_goal_handle = None
                self._pause_done.set()  # 대기 중인 서비스 해제
                self._stop_done.set()

    def _run_post_arrival(
        self,
        task_type: int,
        should_cancel: Callable[[], bool],
        is_zone_last_waypoint: bool = True,
        zone_id: str = '',
    ) -> str:
        """웨이포인트 도착 후 임무 유형별 정지 관찰 및 구역 최종 지점 회전 스캔을 수행한다.

        입력:
            `task_type`: `ExecuteRoute.Goal.TASK_*` 임무 유형.
            `should_cancel`: 취소 요청 여부를 반환하는 콜백.
            `is_zone_last_waypoint`: 해당 구역의 마지막 웨이포인트 여부(기본 `True`).
            `zone_id`: 로그 식별용 구역 ID(기본 `''`).
        반환값:
            `'DONE'`: 관찰/스캔 완료(또는 즉시 완료 임무).
            `'CANCELED'`: 대기·회전 중 `should_cancel()`(PAUSE/STOP/외부취소)로 중단됨.
        """
        if task_type in (  # 길안내(3·4)와 도크 복귀(5)는 도착 즉시 관찰·회전 없이 완료
            ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
            ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
            ExecuteRoute.Goal.TASK_RETURN_DOCK,
        ):
            self._node.get_logger().info(  # 우리 스캔 생략 여부를 터미널에서 바로 구분
                f'즉시 완료 임무(task_type={task_type}, zone={zone_id}): 관찰·회전 스캔 생략')
            return 'DONE'  # 정지 대기·회전 스캔 생략
        if not self._wait_dwell(self._waypoint_dwell_sec, should_cancel):
            return 'CANCELED'
        if (
            task_type == ExecuteRoute.Goal.TASK_SPOT_VERIFY  # 현장 확인은 회전 없음
            or not self._enable_waypoint_scan
        ):
            return 'DONE'
        if not is_zone_last_waypoint:  # 방 입구 등 중간 지점은 정지 관찰만 하고 회전 생략
            self._node.get_logger().info(
                f'구역 {zone_id} 중간 웨이포인트: 360도 회전 스캔 생략')
            return 'DONE'
        self._node.get_logger().info(  # 구역 최종 지점 회전 스캔 시작 기록
            f'구역 {zone_id} 최종 웨이포인트: 360도 회전 스캔 시작({self._scan_yaw_steps}단계)')
        step_yaw = 2.0 * math.pi / self._scan_yaw_steps  # 1회 회전 각도(rad)
        for _ in range(self._scan_yaw_steps):
            if should_cancel():
                return 'CANCELED'
            result = self._nav_wrapper.spin_step(
                step_yaw, self._spin_time_allowance_sec, should_cancel)
            if result.outcome == OUTCOME_CANCELED or should_cancel():
                if not result.stop_confirmed:  # 정지 미확인을 상위에 전달
                    self._last_stop_confirmed = False
                    self._last_stop_message = result.message
                return 'CANCELED'
            if result.outcome != OUTCOME_SUCCEEDED:  # 실패는 정지 관찰로 대체
                if not result.stop_confirmed:  # 멈췄는지 모르면 관찰로 대체하지 않음
                    self._last_stop_confirmed = False
                    self._last_stop_message = result.message
                    return 'CANCELED'
                self._node.get_logger().warning(
                    f'Spin 실패, 정지 관찰로 대체합니다: {result.message}')
                if not self._wait_dwell(
                        self._scan_step_dwell_sec, should_cancel):
                    return 'CANCELED'
                return 'DONE'  # 남은 회전은 시도하지 않음
            if not self._wait_dwell(self._scan_step_dwell_sec, should_cancel):
                return 'CANCELED'
        return 'DONE'

    def _wait_dwell(
        self,
        duration_sec: float,
        should_cancel: Callable[[], bool],
    ) -> bool:
        """지정 시간 동안 `CONTROL_POLL_SEC` 간격으로 대기한다. 취소되면 False 반환."""
        deadline = time.monotonic() + duration_sec  # 관찰 종료 시각
        while True:
            if should_cancel():  # 일시정지·정지·취소
                return False
            if time.monotonic() >= deadline:
                return True
            time.sleep(CONTROL_POLL_SEC)

    def _wait_while_paused(
        self, goal_handle, link_lost: Callable[[], bool] = lambda: False,
    ) -> bool:
        """`STATE_PAUSED` 상태에서 `CMD_RESUME`이 올 때까지 대기한다.

        입력: 실행 중인 Goal, 관제 단절 여부를 반환하는 함수.
        반환값: `True`(재개 진행) / `False`(대기 중 STOP, Action Cancel, 관제 단절, 새 PAUSE).
        주의: 재개 직후 폴링 간격 안에 새 PAUSE가 오면 상태가 `PAUSING`으로 바뀐다. 이때도 빠져나가야
              호출자가 정지를 다시 확인하고 PAUSE 응답을 보낼 수 있다.
        """
        with self._lock:
            if self._pause_requested and not self._stop_requested:
                self._state = STATE_PAUSED  # 하위 Goal이 없는 상태
            self._pause_done.set()  # PAUSE 서비스에 완료 알림
        while True:
            if self._stop_requested or goal_handle.is_cancel_requested or link_lost():
                return False
            state = self.get_state()
            if state != STATE_PAUSED:  # 재개(RUNNING) 또는 재개 직후의 새 일시정지(PAUSING)
                return state == STATE_RUNNING
            time.sleep(CONTROL_POLL_SEC)

    def _publish_feedback(
        self,
        goal_handle,
        index: int,
        total: int,
        zone_id: str,
        completed_count: int,
    ) -> None:
        """`ExecuteRoute.Feedback` 메시지를 생성해 발행한다."""
        feedback = ExecuteRoute.Feedback()
        feedback.current_waypoint_index = index  # 0부터 시작
        feedback.total_waypoints = total
        feedback.current_zone_id = zone_id
        feedback.progress = float(completed_count) / float(max(1, total))  # 0~1
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _build_result(
        status: int,
        zone_ids: List[str],
        completed_indices: set,
        message: str,
    ) -> ExecuteRoute.Result:
        """최종 `ExecuteRoute.Result` 메시지와 구역 집계를 생성한다."""
        result = ExecuteRoute.Result()
        result.status = status
        result.verified_zones, result.unverified_zones = compute_zone_summary(
            zone_ids, completed_indices)
        result.message = message
        return result
