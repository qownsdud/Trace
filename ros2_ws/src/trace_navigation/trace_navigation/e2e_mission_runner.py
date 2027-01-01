"""TRACE 파트 1 커버리지 탐색 전 구간 자동 E2E 통합 시험 러너.

명령 1줄로 다음 단계를 수동 폴더 증가나 수동 명령 복사 없이 자동 수행한다:
0. 고유 결과 폴더 자동 할당(`allocate_run_dir`) 및 블라인드 가상 물건 배치
1. 사전 점검(두 로봇 `robot_pose` 정합, `execute_route`/`nav_control`, `bt_navigator == active[3]`) 및 카운트다운
2. `coverage_search_node` 기동, 2초 주기 시간별 로그 중계, 가상 물건 `1.5s` 관측 발견 판정
3. 두 로봇 정지(`pause` + 필요 시 `CMD_STOP`) 확인, 탐색 노드 종료 후 안정화, `/virtual_item` 마커 발행
4. 못 찾은(`guide`) 로봇 이용객 마중(`TASK_GUIDE_PICKUP=3`) 및 발견 구역 안내(`TASK_GUIDE_ESCORT=4`)
5. `guide` 로봇 1순위 도크 앞 복귀(`TASK_RETURN_DOCK=5`)
6. `finder` 로봇 2순위 도크 앞 복귀(`TASK_RETURN_DOCK=5`) 및 비식별화 산출물·로봇별 로그 저장

주의:
- `experiments/virtual_find/` 원본 및 `trace_interfaces`는 수정하지 않는다.
- 가상 물건 발견은 카메라·탐지 모델을 쓰지 않고 로봇 위치·방향·벽 가림으로 판정한다.
- 통신·응답 지연으로 단계가 실패하면 `CMD_STOP` 정리 후 넉넉한 타임아웃·자동 재시도로 복구한다.
"""
import argparse  # 명령행 인자 파싱
import csv  # results.csv 생성
from dataclasses import asdict, dataclass, field  # 결과·설정 구조체
from datetime import datetime  # 한국어 로그 시각 및 run_id
import json  # 이벤트·요약 JSON 변환
import math  # 거리·각도 계산
import os  # 경로·환경 변수·프로세스 그룹 제어
from pathlib import Path  # 파일 경로 처리
import random  # 가상 물건 무작위 배치
import re  # 결과 폴더 이름 정리
import shutil  # 설정 스냅샷 복사(또는 read/write 비식별화)
import signal  # SIGINT/SIGTERM/SIGHUP 안전 정지 처리
import subprocess  # coverage_search_node 자식 프로세스 실행
import sys  # stderr/종료 코드
import threading  # 이벤트 기록·상태 보호
import time  # 단조 시각·타임아웃 계산
from typing import Any, Callable, Dict, List, Optional, Tuple  # 타입 표기

import numpy as np  # PGM 지도 자유 공간 배열 처리
import yaml  # map.yaml / zones.yaml / coverage_params.yaml 읽기

import trace_navigation  # 자식 프로세스가 같은 소스를 쓰도록 위치 확인
from trace_navigation.navigation_node import resolve_default_zones_file  # zones.yaml 자동 탐색
from trace_navigation.part1_integration_runner import (  # 기존 유틸 재사용
    load_zones_config,
    make_pose_stamped,
    _sanitize_text,
)
from trace_navigation.robot_log_monitor import format_event_for_robot  # 로그 포맷 재사용

# 공통 이벤트/로그 토픽 규약 (trace_interfaces 무변경, 표준 std_msgs/String)
EVENT_TOPIC = '/amr_e2e/events'
ROBOT_LOG_TOPIC_FMT = '/amr_e2e/log/{robot}'
VIRTUAL_ITEM_TOPIC = '/virtual_item'
COVERAGE_COMMAND_TOPIC = '/coverage/command'
COVERAGE_STATUS_TOPIC = '/navigation/coverage_status'

# 이벤트 단계 상수
PHASE_PREFLIGHT = 'PREFLIGHT'
PHASE_COUNTDOWN = 'COUNTDOWN'
PHASE_SEARCH = 'SEARCH'
PHASE_FOUND = 'FOUND'
PHASE_STOP = 'STOP'
PHASE_GUIDE_PICKUP = 'GUIDE_PICKUP'
PHASE_GUIDE_ESCORT = 'GUIDE_ESCORT'
PHASE_RETURN_GUIDE = 'RETURN_GUIDE'
PHASE_RETURN_FINDER = 'RETURN_FINDER'
PHASE_RETRY = 'RETRY'
PHASE_WARN = 'WARN'
PHASE_FINISHED = 'FINISHED'

# 로그 심각도 상수
LEVEL_INFO = 'INFO'
LEVEL_WARN = 'WARN'
LEVEL_ERROR = 'ERROR'

# 단계 판정 상태 상수
STATUS_PASS = 'PASS'
STATUS_FAIL = 'FAIL'
STATUS_SKIPPED = 'SKIPPED'

# 가상 물건 발견 조건 (coverage_params.yaml 및 virtual_find.py 기준 정합)
MIN_RANGE_M = 0.70  # 비전 최소 탐지 거리(m)
MAX_RANGE_M = 1.60  # 커버리지 탐색 최대 거리(m)
HALF_FOV_RAD = math.radians(30.0)  # 수평 화각 60도의 절반
NEED_SEEN_SEC = 1.5  # 관측 확정 누적 시간(s)
GUIDE_GAP_M = 0.80  # 안내 로봇 대기 자리 이격 거리(m)
STILL_POS_M = 0.03  # 정지 판정 이동 허용 오차(m)
STILL_YAW_RAD = 0.05  # 정지 판정 회전 허용 오차(rad)
MAX_POSE_GAP_SEC = 0.25  # 관측 누적 시 통신 공백 상한(s)
LIFECYCLE_STATE_ACTIVE = 3  # lifecycle_msgs/State.PRIMARY_STATE_ACTIVE

# 넉넉한 기본 타임아웃·재시도 설정 (공유기 지연·실물 주행 여유 반영)
DEFAULT_PREFLIGHT_TIMEOUT_SEC = 90.0
DEFAULT_SERVER_WAIT_SEC = 60.0
DEFAULT_GOAL_ACCEPT_TIMEOUT_SEC = 45.0
DEFAULT_SERVICE_TIMEOUT_SEC = 30.0
DEFAULT_ROUTE_TIMEOUT_SEC = 300.0
DEFAULT_SEARCH_TIMEOUT_SEC = 420.0
DEFAULT_STOP_WAIT_SEC = 30.0
DEFAULT_STAGE_RETRIES = 3  # 최초 1회 + 자동 재시도 최대 3회 (총 4회)
DEFAULT_RETRY_BACKOFF_SEC = 3.0
DEFAULT_STATUS_LOG_INTERVAL_SEC = 2.0
DEFAULT_COUNTDOWN_SEC = 5
DEFAULT_SEARCH_READY_SEC = 40.0
DEFAULT_POST_STOP_SETTLE_SEC = 1.5

# 내부 동작 보조 상수
CHECK_SEC = 3.0  # DDS 발견을 기다린 뒤 사전 점검을 판정하는 최소 시간(s, virtual_find 기준)
STOP_CONFIRM_MIN_SEC = 1.5  # 정지 명령 뒤 이 시간이 지나야 정지로 인정(s)
STOP_ESCALATE_SEC = 2.0  # pause만으로 정지 확인이 안 되면 CMD_STOP을 병행하는 시점(s)
POSE_FRESH_SEC = 3.0  # 사전 점검에서 최신 위치로 보는 최대 경과 시간(s)


@dataclass
class E2EConfig:
    """단일 E2E 자동 시험의 실행 옵션과 타임아웃 SSOT 설정."""

    zone: str = 'random'
    seed: Optional[int] = None
    rounds: int = 1
    skip_guide: bool = False
    output_root: str = ''
    run_name: str = ''
    robots: Tuple[str, str] = ('robot1', 'robot2')
    zones_file: str = ''
    map_yaml: str = ''
    coverage_params_file: str = ''
    preflight_timeout_sec: float = DEFAULT_PREFLIGHT_TIMEOUT_SEC
    server_wait_sec: float = DEFAULT_SERVER_WAIT_SEC
    goal_accept_timeout_sec: float = DEFAULT_GOAL_ACCEPT_TIMEOUT_SEC
    service_timeout_sec: float = DEFAULT_SERVICE_TIMEOUT_SEC
    route_timeout_sec: float = DEFAULT_ROUTE_TIMEOUT_SEC
    search_timeout_sec: float = DEFAULT_SEARCH_TIMEOUT_SEC
    stop_wait_sec: float = DEFAULT_STOP_WAIT_SEC
    stage_retries: int = DEFAULT_STAGE_RETRIES
    retry_backoff_sec: float = DEFAULT_RETRY_BACKOFF_SEC
    status_log_interval_sec: float = DEFAULT_STATUS_LOG_INTERVAL_SEC
    countdown_sec: int = DEFAULT_COUNTDOWN_SEC
    search_ready_sec: float = DEFAULT_SEARCH_READY_SEC
    post_stop_settle_sec: float = DEFAULT_POST_STOP_SETTLE_SEC


@dataclass
class StageResult:
    """E2E 단일 단계의 실행 결과 및 재시도 횟수 기록."""

    stage_id: str
    title: str
    status: str  # 'PASS' | 'FAIL' | 'SKIPPED'
    attempts: int
    duration_sec: float
    detail: str
    metrics: Dict[str, Any] = field(default_factory=dict)


class FloorMap:
    """저장된 `map.yaml`/`map.pgm`에서 빈 바닥과 벽 가림 여부를 판정하는 지도 도구."""

    def __init__(self, map_yaml: Path):
        """`map.yaml`과 연결된 P5 PGM 파일을 읽어 자유 공간 배열을 만든다."""
        info = yaml.safe_load(Path(map_yaml).read_text(encoding='utf-8'))  # 지도 메타정보
        self.res = float(info['resolution'])  # 셀 크기(m)
        self.ox, self.oy = map(float, info['origin'][:2])  # 지도 원점(m)
        raw = (Path(map_yaml).parent / info['image']).read_bytes()  # PGM 전체 바이트
        pos, head = 0, []  # 머리말 읽기 위치와 항목
        while len(head) < 4:  # 형식, 너비, 높이, 최댓값
            end = raw.index(b'\n', pos)  # 한 줄의 끝
            head += raw[pos:end].split(b'#')[0].split()  # 주석 제외
            pos = end + 1  # 다음 줄
        if head[0] != b'P5':  # 이진 PGM만 지원
            raise ValueError('P5 형식의 PGM 지도만 지원합니다.')
        width, height = int(head[1]), int(head[2])  # 지도 크기(셀)
        image = np.frombuffer(raw, np.uint8, width * height, pos).reshape(height, width)
        self.free = np.flipud(image) >= 250  # y가 커지는 방향으로 뒤집고 빈 바닥만 True

    def is_free(self, x: float, y: float) -> bool:
        """지도 실좌표 `(x, y)`가 빈 바닥 셀이면 True를 반환한다."""
        row = math.floor((y - self.oy) / self.res)  # 행 번호
        col = math.floor((x - self.ox) / self.res)  # 열 번호
        inside = 0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1]  # 지도 안
        return bool(inside and self.free[row, col])

    def is_clear(self, a: Tuple[float, float], b: Tuple[float, float]) -> bool:
        """두 실좌표 `a`, `b` 직선 사이에 벽·미지 셀이 없으면 True를 반환한다."""
        steps = max(1, math.ceil(math.dist(a, b) / (self.res / 2)))  # 격자 절반 간격
        return all(
            self.is_free(a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps)
            for i in range(steps + 1)
        )


def timestamp_str(now: Optional[datetime] = None) -> str:
    """로그 접두사용 로컬 시각 문자열(`YYYY-MM-DD HH:MM:SS`)을 반환한다."""
    return (now or datetime.now()).strftime('%Y-%m-%d %H:%M:%S')  # 전달값이 없으면 현재 시각


def allocate_run_dir(output_root: Path, run_name: str = '') -> Path:
    """충돌 없는 고유 실행 결과 폴더를 자동 생성해 반환한다.

    입력: 상위 결과 폴더 `output_root`, 선택적 이름 `run_name`(비면 현재 시각 `YYYYMMDD-HHMMSS`).
    출력: 생성 완료된 고유 `Path` (동명 폴더가 있으면 `_02`, `_03` 자동 접미사 부여).
    불변조건: 기존 폴더를 절대 덮어쓰거나 `FileExistsError`로 중단하지 않는다.
    """
    output_root = Path(output_root)
    output_root.mkdir(parents=True, exist_ok=True)  # 상위 폴더 준비
    name = re.sub(r'[^A-Za-z0-9_-]', '_', run_name or '')  # 경로 탈출 문자를 제거
    name = name or datetime.now().strftime('%Y%m%d-%H%M%S')  # 이름이 없으면 현재 시각
    index = 1  # 접미사 번호
    while True:
        candidate = output_root / (name if index == 1 else f'{name}_{index:02d}')
        try:
            candidate.mkdir(exist_ok=False)  # 생성에 성공한 쪽만 폴더를 소유
            return candidate
        except FileExistsError:  # 이미 있거나 동시에 생성되면 다음 번호
            index += 1


def resolve_default_bringup_dir(anchor_file: str = __file__) -> Path:
    """`trace_bringup` 소스/설정 디렉터리(maps, config)를 자동 탐색한다."""
    zones = resolve_default_zones_file(anchor_file)  # <bringup>/config/zones.yaml
    if zones:
        return Path(zones).parent.parent
    from ament_index_python.packages import get_package_share_directory  # 설치 경로 폴백
    return Path(get_package_share_directory('trace_bringup'))


def _repo_root() -> Path:
    """`ros2_ws`를 가진 저장소 루트를 찾는다. 없으면 현재 작업 디렉터리를 쓴다."""
    for parent in Path(__file__).resolve().parents:  # 상위 폴더 순회
        if (parent / 'ros2_ws').is_dir():  # 저장소 루트의 표식
            return parent
    return Path.cwd()


def _git_info() -> Dict[str, str]:
    """실험 기록용 브랜치·커밋·미커밋 변경 목록을 읽는다. 실패하면 '확인 못함'이다."""
    commands = {  # 기록 항목별 git 명령
        'branch': ['git', 'rev-parse', '--abbrev-ref', 'HEAD'],
        'commit': ['git', 'rev-parse', 'HEAD'],
        'uncommitted': ['git', 'status', '--porcelain'],
    }
    info = {}
    for key, command in commands.items():
        try:
            info[key] = subprocess.run(
                command, cwd=_repo_root(), capture_output=True, text=True,
                timeout=10.0, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):  # git이 없거나 저장소가 아님
            info[key] = '확인 못함'
    return info


def hide_virtual_item(floor: FloorMap, zone: dict, rng: random.Random) -> Tuple[float, float]:
    """지정 구역 안에서 `inside` 기준점으로부터 `0.70~1.60m` 가시 바닥 중 물건 좌표를 고른다."""
    first, last = zone['search_waypoints'][0], zone['search_waypoints'][-1]  # 입구, 방 안
    entrance = (float(first['x']), float(first['y']))
    inside = (float(last['x']), float(last['y']))
    spots = []  # 숨길 수 있는 후보
    for row, col in np.argwhere(floor.free):
        spot = (  # 격자 중심의 지도 좌표
            float(floor.ox + (col + 0.5) * floor.res), float(floor.oy + (row + 0.5) * floor.res))
        if (math.dist(spot, inside) < math.dist(spot, entrance)  # 입구보다 방 안에 가까움
                and MIN_RANGE_M <= math.dist(spot, inside) <= MAX_RANGE_M  # 탐지 거리
                and floor.is_clear(inside, spot)):  # 벽에 가리지 않음
            spots.append(spot)
    if not spots:
        raise ValueError(f"{zone['zone_id']}에 물건을 숨길 곳이 없습니다.")
    return rng.choice(spots)


def can_see_item(
    floor: FloorMap,
    pose: Tuple[float, float, float],
    item: Tuple[float, float],
    door_front: Tuple[float, float],
) -> bool:
    """현재 로봇 자세에서 가상 물건을 발견 조건(거리·화각·이격·벽 가림)에 맞게 보는지 확인한다."""
    here = pose[:2]  # 로봇 위치
    turn = math.atan2(item[1] - here[1], item[0] - here[0]) - pose[2]  # 정면과의 각도 차
    turn = math.atan2(math.sin(turn), math.cos(turn))  # -pi~pi로 정규화
    return (
        MIN_RANGE_M <= math.dist(here, item) <= MAX_RANGE_M  # 탐지 거리 안
        and abs(turn) <= HALF_FOV_RAD  # 화각 안
        and math.dist(here, door_front) >= GUIDE_GAP_M  # 안내 로봇 자리를 막지 않음
        and floor.is_clear(here, item)  # 벽 가림 없음
    )


def run_with_retries(
    stage_name: str,
    action_fn: Callable[[int], Tuple[bool, str, Dict[str, Any]]],
    max_retries: int,
    backoff_sec: float,
    on_retry: Optional[Callable[[int, int, str], None]] = None,
    cleanup_fn: Optional[Callable[[], None]] = None,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> StageResult:
    """단계를 최초 1회 + 최대 `max_retries`회 자동 재시도하며 실행한다.

    입력: 단계 이름, `attempt(1-based)`를 받아 `(성공여부, 설명, metrics)`를 반환하는 함수,
    재시도 한도, 재시도 전 대기 시간(초), 재시도 알림/정리 콜백, 대기 함수(테스트 주입용).
    출력: 최종 `StageResult` (`attempts`는 실제 수행 횟수).
    """
    max_attempts = max(0, int(max_retries)) + 1  # 최초 1회 + 재시도
    started = time.monotonic()  # 단계 시작 시각
    for attempt in range(1, max_attempts + 1):
        try:
            ok, detail, metrics = action_fn(attempt)
        except Exception as exc:  # 예외도 실패 사유로 기록(KeyboardInterrupt는 통과)
            ok, detail, metrics = False, f'{type(exc).__name__}: {exc}', {}
        if ok or attempt == max_attempts:  # 성공 또는 마지막 시도
            break
        if cleanup_fn is not None:
            cleanup_fn()  # 남은 주행·프로세스 정리
        if on_retry is not None:
            on_retry(attempt, max_attempts, detail)  # 재시도 알림
        sleep_fn(backoff_sec)  # 잠시 대기
    return StageResult(
        stage_id=stage_name, title=stage_name, status=STATUS_PASS if ok else STATUS_FAIL,
        attempts=attempt, duration_sec=round(time.monotonic() - started, 3),
        detail=detail, metrics=metrics)


def format_robot_event_line(my_robot: str, event: dict) -> str:
    """이벤트 JSON dict를 특정 로봇(`robot1` 또는 `robot2`) 관점 한 줄 한글 로그로 변환한다.

    - `FOUND`일 때 `finder == my_robot`이면 `[물건 발견 - 우리 로봇(robotN)]` 표시
    - `finder != my_robot`이면 `[물건 발견 - 다른 로봇(robotM)]` 및 안내 전환 안내 표시
    - 모든 줄은 `[YYYY-MM-DD HH:MM:SS] [<my_robot>] ...` 형식으로 시작
    """
    return format_event_for_robot(my_robot, event)  # 모니터와 같은 포맷 사용


def write_e2e_artifacts(
    run_dir: Path,
    meta: Dict[str, Any],
    stage_results: List[StageResult],
    timeline_lines: List[str],
    robot_lines: Dict[str, List[str]],
    snapshots: Dict[str, Path],
) -> None:
    """E2E 실행 결과(`e2e_summary.json`, `results.csv`, `README.md`, 로그 3종, 설정 사본)를 비식별화 저장한다."""
    run_dir = Path(run_dir)
    kind = '가상 물건 발견(카메라·탐지 모델 미사용)'  # 실제 탐지가 아님을 명시

    def save(name: str, text: str) -> None:
        """개인 경로를 지운 뒤 UTF-8로 저장한다."""
        (run_dir / name).write_text(_sanitize_text(text), encoding='utf-8')

    summary = {'kind': kind, **meta, 'stages': [asdict(r) for r in stage_results]}  # 요약
    save('e2e_summary.json', json.dumps(summary, ensure_ascii=False, indent=2, default=str) + '\n')
    with open(run_dir / 'results.csv', 'w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)  # 단계별 표
        writer.writerow(
            ['stage_id', 'title', 'status', 'attempts', 'duration_sec', 'detail', 'metrics'])
        for r in stage_results:
            metrics = json.dumps(r.metrics, ensure_ascii=False, default=str)
            writer.writerow([_sanitize_text(str(v)) for v in (
                r.stage_id, r.title, r.status, r.attempts, r.duration_sec, r.detail, metrics)])
    git = meta.get('git') or {}  # 코드 버전
    lines = [  # 사람이 읽는 보고서
        '# 파트 1 커버리지 E2E 자동 시험 결과', '',
        f'- 종류: {kind}',
        f"- 실행 ID: {meta.get('run_id', '')}",
        f"- 시작/종료: {meta.get('started_at', '')} / {meta.get('finished_at', '')}",
        f"- 구역: {meta.get('zone', '')}, seed: {meta.get('seed')}",
        f"- 물건 좌표(m): {meta.get('item_xy_m')}",
        f"- 발견 로봇: {meta.get('finder') or '없음'}, 안내 로봇: {meta.get('guide') or '없음'}",
        f"- 종료 코드: {meta.get('exit_code')}, 중단 여부: {meta.get('interrupted')}",
        f"- 브랜치/커밋: {git.get('branch')} / {git.get('commit')}",
        f"- 실행 명령: {meta.get('command', '')}",
        '- 장비·환경(실물/시뮬레이션): 확인 못함. 실험자가 확인해 기록해야 합니다.', '',
        '| 단계 | 판정 | 시도 | 시간(초) | 설명 |', '|---|---|---|---|---|',
    ]
    for r in stage_results:
        detail = str(r.detail).replace('|', '/').replace('\n', ' ')  # 표 깨짐 방지
        lines.append(f'| {r.title} | {r.status} | {r.attempts} | {r.duration_sec} | {detail} |')
    lines += ['', '재현: `ros2 run trace_navigation e2e_mission_test '
              f"--zone {meta.get('zone', 'random')} --seed {meta.get('seed')}`"]
    save('README.md', '\n'.join(lines) + '\n')
    save('timeline.log', ''.join(f'{line}\n' for line in timeline_lines))
    for robot, robot_log in robot_lines.items():  # 로봇별 로그
        save(f'{robot}.log', ''.join(f'{line}\n' for line in robot_log))
    for name, source in snapshots.items():  # 존재하는 설정만 사본 저장
        if Path(source).is_file():
            shutil.copyfile(source, run_dir / name)
            save(name, (run_dir / name).read_text(encoding='utf-8', errors='replace'))
    search_log = run_dir / 'search.log'
    if search_log.is_file():  # 자식 노드 로그의 개인 경로도 제거
        save('search.log', search_log.read_text(encoding='utf-8', errors='replace'))


def _close_subprocess(proc: Optional[subprocess.Popen]) -> None:
    """별도 세션으로 띄운 `coverage_search_node`를 SIGINT→SIGTERM→SIGKILL 순으로 종료한다."""
    for sign in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):  # 점점 강한 신호
        if proc is None or proc.poll() is not None:  # 이미 종료됨
            return
        try:
            os.killpg(proc.pid, sign)  # 프로세스 그룹 전체에 전달
            proc.wait(timeout=5.0)
        except ProcessLookupError:  # 그사이 종료됨
            return
        except subprocess.TimeoutExpired:  # 다음 신호로 넘어감
            continue


def _yaw_from_quat(q) -> float:
    """쿼터니언에서 평면 yaw(rad)를 계산한다."""
    return math.atan2(  # yaw의 사인·코사인 성분
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class E2EMissionRunner:
    """사전 점검부터 탐색·발견·정지·안내·순차 복귀·기록까지 1회 실행으로 조율하는 E2E 러너."""

    def __init__(self, config: E2EConfig):
        """설정과 ROS 2 통신 클라이언트·이벤트 발행기·내부 상태를 준비한다."""
        self.config = config
        bringup = resolve_default_bringup_dir()  # 지도·설정 폴더
        self._zones_file = Path(config.zones_file or bringup / 'config' / 'zones.yaml')
        self._map_yaml = Path(config.map_yaml or bringup / 'maps' / 'map.yaml')
        self._coverage_params_file = Path(
            config.coverage_params_file or bringup / 'config' / 'coverage_params.yaml')
        self._nav2_file = bringup / 'config' / 'nav2.yaml'  # 설정 사본용
        self._output_root = Path(
            config.output_root or _repo_root() / 'experiments' / 'p1_coverage_e2e' / 'results')
        self._floor = FloorMap(self._map_yaml)  # 가림 판정 지도
        data = load_zones_config(str(self._zones_file))  # 구역 설정
        self._zones = {z['zone_id']: z for z in data['zones']}
        self._wait_zones = data.get('user_wait_zones') or []  # 이용객 대기 지점
        self._dock_poses = {  # 로봇별 도크 앞 위치
            str(d['robot_ns']).strip('/'): d['pose']
            for d in (data.get('dock_approach_poses') or [])
        }
        if config.zone != 'random' and config.zone not in self._zones:
            raise ValueError(f'없는 구역입니다: {config.zone}')
        self._lock = threading.RLock()  # 이벤트 버퍼 보호
        self._node = None  # ROS 노드(_setup_ros에서 생성)
        self._executor = None  # 이 러너 전용 실행기
        self._action_clients: dict = {}  # execute_route 클라이언트
        self._nav2_clients: dict = {}  # navigate_to_pose 클라이언트
        self._owns_rclpy = False  # 직접 초기화했는지 여부
        self._search_proc: Optional[subprocess.Popen] = None  # 탐색 노드 프로세스
        self._interrupted = False  # 종료 신호 수신 여부
        self._cleaning = False  # 정리 중에는 중단 예외를 다시 내지 않음
        self._reset_state()

    def _reset_state(self) -> None:
        """회차마다 새로 쓰는 로그 버퍼와 관측 상태를 초기화한다."""
        self._run_id = ''
        self._timeline: List[str] = []  # 관제 로그
        self._robot_lines = {ns: [] for ns in self.config.robots}  # 로봇별 로그
        self._history = {ns: [] for ns in self.config.robots}  # (시각, x, y, yaw)
        self._localized = {ns: False for ns in self.config.robots}  # AMCL 정합 여부
        self._seen = {ns: 0.0 for ns in self.config.robots}  # 누적 관측 시간(s)
        self._finder = ''  # 처음 발견한 로봇
        self._searching = False  # 관측 누적 여부
        self._item: Optional[Tuple[float, float]] = None  # 가상 물건 좌표
        self._door_front: Tuple[float, float] = (0.0, 0.0)  # 방 앞 좌표
        self._coverage_status: dict = {}  # 최신 커버리지 상태
        self._active_goals: dict = {}  # 로봇별 진행 중 goal_handle
        self._stop_unconfirmed = False  # 정지 확인 실패 여부

    def _setup_ros(self) -> None:
        """ROS 2를 초기화하고 구독·발행·클라이언트를 만든다."""
        from lifecycle_msgs.srv import GetState  # ROS 의존성은 실행 시에만 불러온다.
        from nav2_msgs.action import NavigateToPose
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from trace_interfaces.action import ExecuteRoute
        from trace_interfaces.msg import RobotPose
        from trace_interfaces.srv import NavControl
        from visualization_msgs.msg import Marker

        self._owns_rclpy = not rclpy.ok()  # 바깥에서 초기화했으면 종료하지 않음
        if self._owns_rclpy:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('e2e_mission_runner')
        pose_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)  # 위치
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 마커
        self._command_pub = node.create_publisher(String, COVERAGE_COMMAND_TOPIC, 10)
        self._event_pub = node.create_publisher(String, EVENT_TOPIC, 50)
        self._log_pubs = {
            ns: node.create_publisher(String, ROBOT_LOG_TOPIC_FMT.format(robot=ns), 50)
            for ns in self.config.robots}
        self._marker_pub = node.create_publisher(Marker, VIRTUAL_ITEM_TOPIC, latched)
        node.create_subscription(String, COVERAGE_STATUS_TOPIC, self._on_coverage_status, 10)
        self._control_clients, self._bt_clients = {}, {}
        for ns in self.config.robots:  # 로봇별 연결
            node.create_subscription(
                RobotPose, f'/{ns}/robot_pose',
                lambda msg, n=ns: self._on_pose(n, msg), pose_qos)
            self._action_clients[ns] = ActionClient(node, ExecuteRoute, f'/{ns}/execute_route')
            self._nav2_clients[ns] = ActionClient(node, NavigateToPose, f'/{ns}/navigate_to_pose')
            self._control_clients[ns] = node.create_client(NavControl, f'/{ns}/nav_control')
            self._bt_clients[ns] = node.create_client(
                GetState, f'/{ns}/bt_navigator/get_state')
        self._executor = SingleThreadedExecutor()  # 다른 노드의 spin과 겹치지 않게 분리
        self._executor.add_node(node)
        self._node = node

    def _teardown_ros(self) -> None:
        """노드를 정리하고 직접 초기화한 경우에만 rclpy를 종료한다."""
        import rclpy
        if self._node is not None:
            for client in [*self._action_clients.values(), *self._nav2_clients.values()]:
                client.destroy()  # 액션 클라이언트는 따로 해제
            self._executor.shutdown()
            self._node.destroy_node()
            self._node, self._executor = None, None
            self._action_clients, self._nav2_clients = {}, {}
        if self._owns_rclpy:
            rclpy.try_shutdown()
            self._owns_rclpy = False

    def _on_pose(self, robot: str, msg) -> None:
        """위치 이력을 저장하고 탐색 중이면 가상 물건 관측 시간을 누적한다."""
        pose = msg.map_pose.pose
        x, y, yaw = pose.position.x, pose.position.y, _yaw_from_quat(pose.orientation)
        now = time.monotonic()
        history = self._history[robot]
        gap = min(now - history[-1][0], MAX_POSE_GAP_SEC) if history else 0.0  # 공백 상한
        self._history[robot] = [h for h in history if now - h[0] < 2.0] + [(now, x, y, yaw)]
        self._localized[robot] = bool(msg.is_localized)
        if (self._searching and not self._finder and msg.is_localized
                and can_see_item(self._floor, (x, y, yaw), self._item, self._door_front)):
            self._seen[robot] += gap
            if self._seen[robot] >= NEED_SEEN_SEC:  # 관측 확정
                self._finder = robot

    def _on_coverage_status(self, msg) -> None:
        """커버리지 상태 JSON을 저장한다."""
        try:
            data = json.loads(msg.data)
        except ValueError:  # 형식 오류는 무시
            return
        if isinstance(data, dict):
            self._coverage_status = data

    def _emit_event(
        self,
        phase: str,
        message: str,
        level: str = LEVEL_INFO,
        zone: str = '',
        finder: str = '',
        guide: str = '',
        item_xy_m: Optional[Tuple[float, float]] = None,
        attempt: int = 0,
        max_attempts: int = 0,
        extra: Optional[Dict[str, Any]] = None,
    ) -> dict:
        """관제 콘솔·파일 버퍼·`/amr_e2e/events`·`/amr_e2e/log/robot{1,2}`에 동시 발행한다."""
        event = {
            'timestamp': timestamp_str(), 'phase': phase, 'level': level,
            'run_id': self._run_id, 'zone': zone, 'finder': finder, 'guide': guide,
            'item_xy_m': [round(float(v), 3) for v in item_xy_m] if item_xy_m else None,
            'attempt': attempt, 'max_attempts': max_attempts, 'message': message,
            'robots': list(self.config.robots),
        }
        event.update(extra or {})  # 추가 항목 병합
        line = f"[{event['timestamp']}] [{phase}] {message}"  # 관제 로그 줄
        with self._lock:
            self._timeline.append(line)
            try:
                print(line, flush=True)
            except OSError:  # 터미널이 닫혀도 정리는 계속
                pass
            for ns in self.config.robots:
                robot_line = format_robot_event_line(ns, event)  # 로봇 관점 문장
                self._robot_lines[ns].append(robot_line)
                self._publish_text(self._log_pubs[ns] if self._node else None, robot_line)
            self._publish_text(
                self._event_pub if self._node else None,
                json.dumps(event, ensure_ascii=False, default=str))
        return event

    def _publish_text(self, publisher, text: str) -> None:
        """발행기가 있을 때만 문자열을 발행한다. 통신 종료 중의 오류는 무시한다."""
        if publisher is None:
            return
        from std_msgs.msg import String
        try:
            publisher.publish(String(data=text))
        except Exception:  # 종료 경합 시에도 파일 기록은 유지
            pass

    def _spin_once(self, timeout_sec: float = 0.05) -> None:
        """콜백을 한 번 처리하고, 종료 신호가 있었으면 중단 예외를 낸다."""
        self._executor.spin_once(timeout_sec=timeout_sec)
        if self._interrupted and not self._cleaning:  # 콜백 안에서 신호를 받은 경우 대비
            raise KeyboardInterrupt

    def _spin_for(self, seconds: float) -> None:
        """지정 시간(초) 동안 ROS 콜백을 계속 처리한다."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._spin_once()

    def _wait_condition(self, condition: Callable[[], bool], timeout_sec: float) -> bool:
        """ROS 콜백을 돌리면서 `condition()`이 참이 될 때까지 최대 `timeout_sec`초 대기한다."""
        end = time.monotonic() + timeout_sec
        while not condition():
            if time.monotonic() >= end:  # 시간 초과
                return False
            self._spin_once()
        return True

    def _is_robot_still(self, robot: str) -> bool:
        """최근 1초 동안 이동·회전이 정지 기준 이내인지 반환한다."""
        now = time.monotonic()
        recent = [h for h in self._history[robot] if now - h[0] <= 1.0]
        if len(recent) < 3 or recent[-1][0] - recent[0][0] < 0.7:  # 표본 부족은 정지 아님
            return False
        first = recent[0]
        return all(
            math.dist(h[1:3], first[1:3]) < STILL_POS_M
            and abs(math.atan2(math.sin(h[3] - first[3]), math.cos(h[3] - first[3])))
            < STILL_YAW_RAD
            for h in recent
        )

    def _send_nav_stop(self, robot: str) -> Tuple[bool, str]:
        """지정 로봇의 `/{robot}/nav_control`에 비동기 `CMD_STOP`을 보내고 결과를 반환한다."""
        client = self._control_clients[robot]
        if not self._wait_condition(client.service_is_ready, self.config.service_timeout_sec):
            return False, f'{robot}: nav_control 서비스가 준비되지 않았습니다.'
        future = self._call_stop(robot)
        if not self._wait_condition(future.done, self.config.service_timeout_sec):
            return False, f'{robot}: CMD_STOP 응답 시간 초과'
        response = future.result()
        return bool(response.success), str(response.message)

    def _call_stop(self, robot: str):
        """`CMD_STOP` 요청을 기다리지 않고 보내 Future를 반환한다."""
        from trace_interfaces.srv import NavControl
        request = NavControl.Request()
        request.command = NavControl.Request.CMD_STOP
        request.reason = 'e2e mission stop'
        return self._control_clients[robot].call_async(request)

    def _stop_all_robots(self) -> Tuple[bool, float]:
        """`/coverage/command` `pause` 및 필요 시 `CMD_STOP`으로 두 로봇 정지를 확인한다."""
        began = time.monotonic()
        last_pause, last_stop, stopped = 0.0, 0.0, False
        was_cleaning, self._cleaning = self._cleaning, True  # 정지 절차는 중간에 끊지 않음
        try:
            while not stopped and time.monotonic() - began < self.config.stop_wait_sec:
                now = time.monotonic()
                if now - last_pause >= 1.0:  # 탐색 노드 일시정지 반복
                    self._publish_text(self._command_pub, json.dumps({'cmd': 'pause'}))
                    last_pause = now
                urgent = self._interrupted or now - began >= STOP_ESCALATE_SEC  # 직접 정지
                if urgent and now - last_stop >= 5.0:
                    for ns in self.config.robots:  # 한 로봇이 늦어도 다른 로봇을 막지 않음
                        if self._control_clients[ns].service_is_ready():
                            self._call_stop(ns)
                            last_stop = now
                self._spin_once()
                stopped = (time.monotonic() - began >= STOP_CONFIRM_MIN_SEC
                           and all(self._is_robot_still(ns) for ns in self.config.robots))
        finally:
            self._cleaning = was_cleaning
        self._stop_unconfirmed = not stopped
        if not stopped:
            self._emit_event(
                PHASE_WARN, '두 로봇의 정지를 확인하지 못했습니다. 현장에서 바로 비상 정지하세요.',
                level=LEVEL_ERROR)
        return stopped, time.monotonic() - began

    def _query_bt_active(self, robot: str) -> Optional[bool]:
        """`/{robot}/bt_navigator/get_state`로 `active[3]` 여부를 비동기 확인한다(미지원 시 None)."""
        client = self._bt_clients[robot]
        if not client.service_is_ready():  # lifecycle 서비스 없음
            return None
        from lifecycle_msgs.srv import GetState
        future = client.call_async(GetState.Request())
        if not self._wait_condition(future.done, 2.0):  # 응답 지연은 비활성으로 보고 다시 확인
            client.remove_pending_request(future)
            return False
        return future.result().current_state.id == LIFECYCLE_STATE_ACTIVE

    def _stage_preflight(self) -> Tuple[bool, str, Dict[str, Any]]:
        """Stage 1: 두 로봇 위치 정합, 액션/서비스, `bt_navigator` 활성, 기존 탐색 노드 미실행 확인."""
        began = time.monotonic()
        next_log = began  # 다음 진행 로그 시각
        while True:
            now = time.monotonic()
            missing, metrics = [], {}  # 미준비 항목과 확인 결과
            for ns in self.config.robots:
                history = self._history[ns]
                active = self._query_bt_active(ns)
                if active is None:  # Fake 환경 등은 Nav2 액션 서버 준비로 대신 판정
                    active = self._nav2_clients[ns].server_is_ready()
                checks = {
                    'pose': bool(history) and time.monotonic() - history[-1][0] < POSE_FRESH_SEC,
                    'localized': self._localized[ns],
                    'execute_route': self._action_clients[ns].server_is_ready(),
                    'nav_control': self._control_clients[ns].service_is_ready(),
                    'bt_navigator': bool(active),
                }
                metrics[ns] = checks
                missing += [f'{ns}:{key}' for key, ok in checks.items() if not ok]
            if self._command_pub.get_subscription_count():  # 이미 켜진 탐색 노드
                missing.append('기존 coverage_search_node 실행 중')
            if not missing and now - began >= CHECK_SEC:  # DDS 발견 시간 뒤 판정
                return True, '두 로봇 준비 확인', metrics
            if now - began >= self.config.preflight_timeout_sec:
                return False, '사전 점검 시간 초과: ' + ', '.join(missing), metrics
            if now >= next_log:
                next_log = now + self.config.status_log_interval_sec
                self._emit_event(
                    PHASE_PREFLIGHT, '준비 대기: ' + (', '.join(missing) or '확인 중'))
            self._spin_for(0.2)

    def _stage_search_and_find(
        self, run_dir: Path, zone_id: str, item_xy: Tuple[float, float], door_front: Tuple[float, float],
    ) -> Tuple[bool, str, Dict[str, Any]]:
        """Stage 2: `coverage_search_node` 기동, 2초 주기 진행 로그, 가상 물건 `1.5s` 발견 판정."""
        cfg = self.config
        if self._stop_unconfirmed and not self._stop_all_robots()[0]:  # 미확인 상태로 출발 금지
            return False, '이전 정지를 확인하지 못해 탐색을 시작하지 않습니다.', {}
        if not self._wait_condition(
                lambda: not self._command_pub.get_subscription_count(), 10.0):
            return False, '다른 coverage_search_node가 실행 중입니다.', {}
        self._item, self._door_front = item_xy, door_front
        self._seen = {ns: 0.0 for ns in cfg.robots}
        self._finder, self._coverage_status = '', {}
        env = os.environ.copy()  # 격리 도메인 등 부모 ROS 환경 상속
        package_parent = os.path.dirname(os.path.dirname(os.path.abspath(
            trace_navigation.__file__)))  # 지금 로드된 소스 위치
        env['PYTHONPATH'] = os.pathsep.join(
            p for p in (package_parent, env.get('PYTHONPATH', '')) if p)
        command = [  # coverage_search_node 실행(ros2 run과 같은 진입 함수)
            sys.executable, '-c',
            'from trace_navigation.coverage_coordinator_node import main; main()',
            '--ros-args', '--params-file', str(self._coverage_params_file),
            '-p', f'zones_file:={self._zones_file}',
        ]
        failure, search_sec = '', 0.0
        with open(Path(run_dir) / 'search.log', 'ab') as log:  # 재시도 로그를 이어 씀
            self._search_proc = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True, env=env)
        proc = self._search_proc
        try:
            self._wait_condition(
                lambda: proc.poll() is not None
                or self._command_pub.get_subscription_count() > 0, cfg.search_ready_sec)
            if proc.poll() is not None or not self._command_pub.get_subscription_count():
                failure = '탐색 노드를 켜지 못했습니다. search.log를 확인하세요.'
            else:
                self._emit_event(PHASE_SEARCH, '탐색을 시작했습니다.', zone=zone_id)
                self._searching = True
                started = time.monotonic()
                next_log = started
                while not self._finder:
                    now = time.monotonic()
                    search_sec = now - started
                    if proc.poll() is not None:
                        failure = '탐색 노드가 중간에 꺼졌습니다. search.log를 확인하세요.'
                        break
                    if search_sec > cfg.search_timeout_sec:
                        failure = f'{cfg.search_timeout_sec:.0f}초 안에 발견하지 못했습니다.'
                        break
                    if now >= next_log:  # 진행 상황 로그
                        next_log = now + cfg.status_log_interval_sec
                        self._log_search_progress(zone_id, search_sec)
                    self._spin_once()
                search_sec = time.monotonic() - started
        finally:
            self._searching = False
            stopped, stop_sec = self._stop_all_robots()  # 노드를 끄기 전에 정지 확인
            _close_subprocess(proc)
            self._search_proc = None
        self._spin_for(cfg.post_stop_settle_sec)  # 안정화
        finder = self._finder
        metrics = {
            'finder': finder, 'search_sec': round(search_sec, 1),
            'item_xy_m': [round(v, 3) for v in item_xy],
            'all_stopped': stopped, 'stop_confirm_sec': round(stop_sec, 1),
        }
        if not finder:
            return False, failure or '발견하지 못했습니다.', metrics
        guide = next(ns for ns in cfg.robots if ns != finder)  # 못 찾은 로봇이 안내
        self._publish_marker(item_xy)
        self._emit_event(
            PHASE_FOUND, f'{finder}이(가) {zone_id}에서 가상 물건을 발견했습니다.',
            zone=zone_id, finder=finder, guide=guide, item_xy_m=item_xy,
            extra={
                'item_xy_m': metrics['item_xy_m'], 'finder': finder, 'guide': guide,
                'zone': zone_id, 'search_sec': metrics['search_sec'],
            })
        self._emit_event(
            PHASE_STOP, '두 로봇 정지 확인' if stopped else '두 로봇 정지 미확인',
            level=LEVEL_INFO if stopped else LEVEL_ERROR,
            zone=zone_id, finder=finder, guide=guide)
        return True, f'{finder} 발견', metrics

    def _log_search_progress(self, zone_id: str, elapsed: float) -> None:
        """탐색 진행률과 로봇 위치·상태를 한 줄로 남긴다."""
        ratio = self._coverage_status.get('coverage_ratio')
        robots = self._coverage_status.get('robots') or {}
        items = [f'경과 {elapsed:.0f}초',
                 f'진행률 {float(ratio) * 100:.1f}%' if ratio is not None else '진행률 미수신']
        for ns in self.config.robots:
            history = self._history[ns]
            where = f'({history[-1][1]:.2f}, {history[-1][2]:.2f})' if history else '위치 미수신'
            items.append(f"{ns} {where} {(robots.get(ns) or {}).get('state', '-')}")
        self._emit_event(PHASE_SEARCH, ', '.join(items), zone=zone_id)

    def _publish_marker(self, item_xy: Tuple[float, float]) -> None:
        """발견 뒤 RViz에 가상 물건을 노란 상자로 표시한다."""
        from visualization_msgs.msg import Marker
        marker = Marker(type=Marker.CUBE, action=Marker.ADD)
        marker.header.frame_id = 'map'
        marker.pose.position.x, marker.pose.position.y = float(item_xy[0]), float(item_xy[1])
        marker.pose.position.z = 0.1  # 바닥 위 높이(m)
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.2  # 상자 크기(m)
        marker.color.r, marker.color.g, marker.color.a = 1.0, 0.8, 1.0  # 노란색
        self._marker_pub.publish(marker)

    def _execute_route_once(
        self, robot: str, task_type: int, points: List[Tuple[str, object]], phase: str, attempt: int,
    ) -> Tuple[bool, str, Dict[str, Any]]:
        """단일 `ExecuteRoute` Goal을 넉넉한 타임아웃으로 전송·대기하고 진행 상황을 로그로 남긴다."""
        from trace_interfaces.action import ExecuteRoute
        cfg = self.config
        client = self._action_clients[robot]
        metrics: Dict[str, Any] = {'robot': robot, 'attempt': attempt}
        if not self._wait_condition(client.server_is_ready, cfg.server_wait_sec):
            return False, f'{robot}: execute_route 서버를 찾지 못했습니다.', metrics
        goal = ExecuteRoute.Goal()
        goal.mission_id = f'e2e-{self._run_id}'
        goal.task_type = int(task_type)
        goal.zone_ids = [zone_id for zone_id, _ in points]
        goal.waypoints = [pose for _, pose in points]
        send = client.send_goal_async(goal)
        if not self._wait_condition(send.done, cfg.goal_accept_timeout_sec):
            send.add_done_callback(  # 늦게 수락되면 혼자 주행하지 않도록 취소
                lambda f: f.result().accepted and f.result().cancel_goal_async())
            return False, f'{robot}: Goal 수락 응답 시간 초과', metrics
        handle = send.result()
        if not handle.accepted:
            return False, f'{robot}: Goal이 거부됐습니다.', metrics
        self._active_goals[robot] = handle  # 중단·정리 대상
        result_future = handle.get_result_async()
        started = time.monotonic()
        next_log = started + cfg.status_log_interval_sec
        while not result_future.done():
            now = time.monotonic()
            if now - started > cfg.route_timeout_sec:
                self._cleanup_route(robot)  # 취소와 정지
                return False, f'{robot}: {cfg.route_timeout_sec:.0f}초 안에 결과가 없습니다.', metrics
            if now >= next_log:  # 대기 로그
                next_log = now + cfg.status_log_interval_sec
                self._emit_event(phase, f'{robot} 주행 중 ({now - started:.0f}초 경과)')
            self._spin_once()
        self._active_goals.pop(robot, None)
        result = result_future.result().result
        metrics['status'] = int(result.status)
        metrics['route_sec'] = round(time.monotonic() - started, 1)
        ok = result.status == ExecuteRoute.Result.STATUS_COMPLETED  # 완료만 성공
        return ok, f'{robot}: status={result.status} {result.message}', metrics

    def _cleanup_route(self, robot: str) -> None:
        """재시도 전에 남은 Goal을 취소하고 `CMD_STOP`을 보낸다."""
        handle = self._active_goals.pop(robot, None)
        if handle is not None:
            handle.cancel_goal_async()
        ok, message = self._send_nav_stop(robot)
        if not ok:
            self._emit_event(PHASE_WARN, f'{robot} 정지 요청 실패: {message}', level=LEVEL_WARN)

    def _retry_stage(
        self, name: str, action: Callable[[int], Tuple[bool, str, Dict[str, Any]]],
        cleanup: Optional[Callable[[], None]] = None,
    ) -> StageResult:
        """재시도 알림과 결과 로그를 붙여 `run_with_retries()`를 실행한다."""
        def on_retry(attempt: int, max_attempts: int, detail: str) -> None:
            """실패 사유와 다음 시도 번호를 알린다."""
            self._emit_event(
                PHASE_RETRY, f'{name} 실패, 자동 재시도: {detail}', level=LEVEL_WARN,
                attempt=attempt + 1, max_attempts=max_attempts)

        result = run_with_retries(
            name, action, self.config.stage_retries, self.config.retry_backoff_sec,
            on_retry=on_retry, cleanup_fn=cleanup, sleep_fn=self._spin_for)
        if result.status == STATUS_FAIL:
            if cleanup is not None:
                cleanup()  # 마지막 실패 뒤에도 정지
            self._emit_event(name, f'{name} 최종 실패: {result.detail}', level=LEVEL_ERROR)
        else:
            self._emit_event(name, f'{name} 완료: {result.detail}')
        return result

    def _route_stage(
        self, name: str, robot: str, task_type: int, points: List[Tuple[str, object]],
    ) -> StageResult:
        """한 로봇의 경로 주행을 자동 재시도 단계로 실행한다."""
        return self._retry_stage(
            name,
            lambda attempt: self._execute_route_once(robot, task_type, points, name, attempt),
            lambda: self._cleanup_route(robot))

    def _stage_guide(
        self, finder: str, guide: str, zone_id: str,
    ) -> List[StageResult]:
        """Stage 4: `guide` 로봇의 `wait_desk` 마중(`TASK_GUIDE_PICKUP`) 및 `safe_arrival_pose` 안내(`TASK_GUIDE_ESCORT`)."""
        if self.config.skip_guide:
            return [
                StageResult(name, name, STATUS_SKIPPED, 0, 0.0, '--skip-guide 지정')
                for name in (PHASE_GUIDE_PICKUP, PHASE_GUIDE_ESCORT)]
        from trace_interfaces.action import ExecuteRoute
        self._emit_event(
            PHASE_GUIDE_PICKUP, f'{guide}이(가) 안내 역할을 맡습니다.',
            zone=zone_id, finder=finder, guide=guide)
        results = []
        desk = next((z for z in self._wait_zones if z.get('zone_id') == 'wait_desk'), None)
        pose = (desk or {}).get('pose') or {}
        xyz = [float(pose.get(k, 0.0)) for k in ('x', 'y', 'yaw')]
        if any(xyz):  # (0,0,0)은 미측정 좌표
            results.append(self._route_stage(
                PHASE_GUIDE_PICKUP, guide, ExecuteRoute.Goal.TASK_GUIDE_PICKUP,
                [('wait_desk', make_pose_stamped(*xyz))]))
        else:
            results.append(StageResult(
                PHASE_GUIDE_PICKUP, PHASE_GUIDE_PICKUP, STATUS_SKIPPED, 0, 0.0,
                'wait_desk 좌표 없음'))
        safe = self._zones[zone_id]['safe_arrival_pose']  # 방 앞 안전 도착 지점
        results.append(self._route_stage(
            PHASE_GUIDE_ESCORT, guide, ExecuteRoute.Goal.TASK_GUIDE_ESCORT,
            [(zone_id, make_pose_stamped(safe['x'], safe['y'], safe.get('yaw', 0.0)))]))
        return results

    def _stage_return(self, robot: str, phase: str, label: str) -> StageResult:
        """Stage 5/6: 지정 로봇을 `dock_approach_poses`로 `TASK_RETURN_DOCK(5)` 자동 재시도 복귀."""
        pose = self._dock_poses.get(robot)
        if pose is None:
            return StageResult(
                phase, label, STATUS_FAIL, 0, 0.0, f'{robot}의 dock_approach_poses가 없습니다.')
        from trace_interfaces.action import ExecuteRoute
        self._emit_event(phase, f'{label}: {robot} 도크 앞으로 복귀합니다.')
        result = self._route_stage(
            phase, robot, ExecuteRoute.Goal.TASK_RETURN_DOCK,
            [('dock', make_pose_stamped(pose['x'], pose['y'], pose.get('yaw', 0.0)))])
        result.title = label  # 사람이 읽는 단계 이름
        return result

    def run_round(self, round_index: int = 1, total_rounds: int = 1) -> Tuple[int, Path]:
        """단일 회차 E2E 전 구간을 실행하고 `(종료코드, run_dir)`을 반환한다."""
        cfg = self.config
        self._reset_state()
        self._interrupted = self._cleaning = False
        run_dir = allocate_run_dir(self._output_root, cfg.run_name)
        self._run_id = run_dir.name
        seed = None if cfg.seed is None else cfg.seed + round_index - 1  # 회차별 위치 변경
        rng = random.Random(seed)
        zone_id = rng.choice(sorted(self._zones)) if cfg.zone == 'random' else cfg.zone
        results: List[StageResult] = []
        meta: Dict[str, Any] = {  # 실험 기록
            'run_id': self._run_id, 'started_at': timestamp_str(), 'round': round_index,
            'total_rounds': total_rounds, 'zone': zone_id, 'seed': seed, 'item_xy_m': None,
            'finder': '', 'guide': '', 'config': asdict(cfg), 'git': _git_info(),
            'command': ' '.join(sys.argv), 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', ''),
        }
        signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        on_main = threading.current_thread() is threading.main_thread()  # 신호 설정 가능 여부

        def interrupt(*_) -> None:
            """첫 신호만 받아 중단 처리한다. 이후 신호는 정지 절차를 끊지 못한다."""
            for sign in signals:
                signal.signal(sign, signal.SIG_IGN)
            self._interrupted = True
            raise KeyboardInterrupt

        previous = {sign: signal.getsignal(sign) for sign in signals} if on_main else {}
        for sign in previous:
            signal.signal(sign, interrupt)
        try:
            self._run_stages(run_dir, zone_id, rng, results, meta, round_index, total_rounds)
        except KeyboardInterrupt:
            self._interrupted = self._cleaning = True
            for sign in previous:
                signal.signal(sign, signal.SIG_IGN)
            if self._node is not None:  # 안내보다 정지를 먼저 수행
                for handle in self._active_goals.values():
                    handle.cancel_goal_async()
                self._stop_all_robots()
            self._emit_event(PHASE_WARN, '종료 신호를 받아 중단했습니다.', level=LEVEL_WARN)
        except Exception as exc:  # 예상 밖 오류도 정지 후 기록
            self._cleaning = True
            results.append(StageResult(
                'ERROR', '실행 오류', STATUS_FAIL, 1, 0.0, f'{type(exc).__name__}: {exc}'))
            self._emit_event(PHASE_WARN, f'실행 오류: {exc}', level=LEVEL_ERROR)
            if self._node is not None:
                self._stop_all_robots()
        finally:
            self._cleaning = True
            _close_subprocess(self._search_proc)  # 탐색 노드가 남지 않게 함
            self._search_proc = None
            failed = any(r.status == STATUS_FAIL for r in results)
            code = 130 if self._interrupted else (1 if failed or not results else 0)
            meta.update(
                finished_at=timestamp_str(), exit_code=code, interrupted=self._interrupted)
            try:
                self._emit_event(
                    PHASE_FINISHED, f'시험 종료 (종료 코드 {code}), 결과 폴더: {run_dir.name}',
                    level=LEVEL_INFO if code == 0 else LEVEL_WARN)
                if self._node is not None:
                    self._spin_for(1.0)  # 마지막 이벤트 전달 시간
                write_e2e_artifacts(
                    run_dir, meta, results, self._timeline, self._robot_lines, {
                        'zones_used.yaml': self._zones_file,
                        'nav2_used.yaml': self._nav2_file,
                        'coverage_used.yaml': self._coverage_params_file,
                    })
            finally:
                self._teardown_ros()
                for sign, handler in previous.items():  # 원래 신호 처리기 복원
                    signal.signal(sign, handler if handler is not None else signal.SIG_DFL)
        return code, run_dir

    def _run_stages(
        self, run_dir: Path, zone_id: str, rng: random.Random, results: List[StageResult],
        meta: Dict[str, Any], round_index: int, total_rounds: int,
    ) -> None:
        """단계를 순서대로 실행해 `results`와 `meta`를 채운다."""
        cfg = self.config
        zone = self._zones[zone_id]
        item = hide_virtual_item(self._floor, zone, rng)  # 좌표는 발견 전까지 출력하지 않음
        meta['item_xy_m'] = [round(v, 3) for v in item]
        door = (float(zone['safe_arrival_pose']['x']), float(zone['safe_arrival_pose']['y']))
        self._setup_ros()
        self._emit_event(
            PHASE_PREFLIGHT, f'{round_index}/{total_rounds}회차 시작, 가상 물건을 숨겼습니다.')
        results.append(self._retry_stage(PHASE_PREFLIGHT, lambda _: self._stage_preflight()))
        if results[-1].status != STATUS_PASS:
            return
        for left in range(cfg.countdown_sec, 0, -1):  # 취소할 시간
            self._emit_event(PHASE_COUNTDOWN, f'{left}초 뒤 두 로봇이 움직입니다. 취소: Ctrl+C')
            self._spin_for(1.0)

        def cleanup_search() -> None:
            """탐색 재시도 전에 로봇을 멈추고 노드를 끈다."""
            self._stop_all_robots()
            _close_subprocess(self._search_proc)
            self._search_proc = None

        search = self._retry_stage(
            PHASE_SEARCH,
            lambda _: self._stage_search_and_find(run_dir, zone_id, item, door),
            cleanup_search)
        results.append(search)
        if search.status != STATUS_PASS:
            return
        finder = search.metrics['finder']
        guide = next(ns for ns in cfg.robots if ns != finder)
        meta.update(finder=finder, guide=guide, search_sec=search.metrics['search_sec'])
        stopped = search.metrics['all_stopped']
        results.append(StageResult(
            PHASE_STOP, PHASE_STOP, STATUS_PASS if stopped else STATUS_FAIL, 1,
            search.metrics['stop_confirm_sec'], '정지 확인' if stopped else '정지 미확인'))
        if not stopped:  # 정지를 모르는 상태에서 다음 주행 금지
            results.extend(
                StageResult(name, name, STATUS_SKIPPED, 0, 0.0, '정지 미확인으로 주행하지 않음')
                for name in (PHASE_GUIDE_PICKUP, PHASE_GUIDE_ESCORT,
                             PHASE_RETURN_GUIDE, PHASE_RETURN_FINDER))
            return
        results.extend(self._stage_guide(finder, guide, zone_id))
        results.append(self._stage_return(guide, PHASE_RETURN_GUIDE, '안내 로봇 복귀'))
        results.append(self._stage_return(finder, PHASE_RETURN_FINDER, '발견 로봇 복귀'))


def parse_args(argv: Optional[List[str]] = None) -> E2EConfig:
    """명령행 인자를 파싱해 `E2EConfig` 객체로 반환한다."""
    parser = argparse.ArgumentParser(
        description='커버리지 탐색 E2E 자동 시험. 카운트다운 뒤 실제 로봇이 움직인다.')
    defaults = E2EConfig()  # 기본값 SSOT
    parser.add_argument('--zone', default=defaults.zone, help='zone_a, zone_b, zone_c, random')
    parser.add_argument('--seed', type=int, default=None, help='물건 위치 재현 번호')
    parser.add_argument('--skip-guide', action='store_true', help='마중·안내 단계 생략')
    for name in ('output_root', 'run_name', 'zones_file', 'map_yaml', 'coverage_params_file'):
        parser.add_argument('--' + name.replace('_', '-'), default='')  # 경로·이름 옵션
    for name in (
            'rounds', 'stage_retries', 'countdown_sec', 'preflight_timeout_sec',
            'server_wait_sec', 'goal_accept_timeout_sec', 'service_timeout_sec',
            'route_timeout_sec', 'search_timeout_sec', 'stop_wait_sec', 'retry_backoff_sec',
            'status_log_interval_sec', 'search_ready_sec', 'post_stop_settle_sec'):
        value = getattr(defaults, name)
        parser.add_argument(  # 숫자 옵션은 기본값의 타입을 따름
            '--' + name.replace('_', '-'), type=type(value), default=value)
    return E2EConfig(**vars(parser.parse_args(argv)))


def main(argv: Optional[List[str]] = None) -> int:
    """CLI 진입점: `--rounds` 회차만큼 E2E를 연속 자동 실행하고 모두 통과하면 0을 반환한다."""
    config = parse_args(argv)
    try:
        runner = E2EMissionRunner(config)
    except (OSError, ValueError, KeyError) as exc:  # 설정 파일·구역 오류
        print(f'설정 오류: {exc}', file=sys.stderr)
        return 1
    exit_code = 0
    total = max(1, config.rounds)
    for index in range(1, total + 1):
        try:
            code, run_dir = runner.run_round(index, total)
        except KeyboardInterrupt:  # 회차 사이의 Ctrl+C
            return 130
        print(f'{index}/{total}회차 종료 코드 {code}: {run_dir}', flush=True)
        if code == 130:
            return 130
        exit_code = max(exit_code, code)
        if runner._stop_unconfirmed:  # 정지를 확인하지 못하면 다음 회차를 시작하지 않음
            break
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
