"""관제 노드(trace_coordinator)의 보조 모델·헬퍼 통합 모듈이다.

구성:
1. zones.yaml 로딩 및 PoseStamped 변환
2. 활성 미션 상태 모델(ActiveMission) 및 다중 신고 대기열(MissionQueue)
3. DB(PatrolStore) 기반 우선 현장 재확인 후보 선별(SpotVerifyTarget)
4. GUIDE 우선 순차 도크 복귀 시퀀스(DockReturnSession)
5. 사람 등록 및 후방 추적 판정기(PersonTrackSample, PersonTracker — PER-F13~F15)
6. Queue 기반 4단계 탐색 및 완료/미완료 구역 추적기(SearchStageQueue)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time
from typing import Any

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from trace_interfaces.msg import DetectionEvent, MissionUiState
import yaml


# =====================================================================
# 1. zones.yaml 로딩 및 PoseStamped 변환
# =====================================================================

# 기능: zones.yaml 경로를 파라미터 → trace_bringup 설치 경로 → 저장소 상대 경로 순으로 찾는다.
def resolve_zones_file(zones_file_param: str = '') -> str:
    candidate = (zones_file_param or '').strip()
    if candidate and os.path.isfile(candidate):
        return os.path.abspath(candidate)
    filename = candidate or 'zones.yaml'
    try:
        installed = os.path.join(get_package_share_directory('trace_bringup'), 'config', filename)
        if os.path.isfile(installed):
            return installed
    except PackageNotFoundError:
        pass
    repo_fallback = Path(__file__).resolve().parents[2] / 'trace_bringup' / 'config' / filename
    if repo_fallback.is_file():
        return str(repo_fallback)
    raise FileNotFoundError(f'zones.yaml 파일을 찾을 수 없습니다: {zones_file_param!r}')


# 기능: zones.yaml을 읽어 관제에 필요한 구역·대기·도크 좌표 딕셔너리로 정리한다.
def load_zones_config(zones_file_path: str) -> dict[str, Any]:
    with open(zones_file_path, encoding='utf-8') as stream:
        raw = yaml.safe_load(stream) or {}
    zones = {
        str(item['zone_id']): {
            'zone_id': str(item['zone_id']),
            'name': str(item.get('name', item['zone_id'])),
            'safe_arrival_pose': dict(item['safe_arrival_pose']),
        }
        for item in raw.get('zones', [])
    }
    if not zones:
        raise ValueError(f'zones.yaml에 정의된 구역이 없습니다: {zones_file_path}')
    user_wait_zones = {str(item['zone_id']): dict(item['pose']) for item in raw.get('user_wait_zones', [])}
    dock_approach_poses = {str(item['robot_ns']): dict(item['pose']) for item in raw.get('dock_approach_poses', [])}
    return {
        'map_frame': str(raw.get('map_frame') or 'map'),
        'zone_order': list(zones.keys()),
        'zones': zones,
        'wait_zone_order': list(user_wait_zones.keys()),
        'user_wait_zones': user_wait_zones,
        'dock_approach_poses': dock_approach_poses,
    }


# 기능: x, y, yaw(rad) 좌표를 순정 Nav2·UI 규격 PoseStamped로 변환한다.
def make_pose_stamped(pose_dict: dict[str, Any], frame_id: str = 'map', stamp: Any = None) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    if stamp is not None:
        pose.header.stamp = stamp
    pose.pose.position.x = float(pose_dict['x'])
    pose.pose.position.y = float(pose_dict['y'])
    pose.pose.position.z = float(pose_dict.get('z', 0.0))
    yaw = float(pose_dict.get('yaw', 0.0))
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


# =====================================================================
# 2. 활성 미션 모델(ActiveMission) 및 다중 신고 대기열(MissionQueue)
# =====================================================================

# 기능: 대기열에 보관되는 단일 분실물 신고 요청 데이터다.
@dataclass
class MissionRequestItem:
    """신고 1건의 미션 메타데이터와 대기 상태."""

    mission_id: str
    report_id: str
    item_type: str
    color: str
    features: str
    raw_query_ko: str
    selected_zones: list[str]
    user_wait_pose: PoseStamped
    status: str = 'QUEUED'
    created_at: float = field(default_factory=time.monotonic)


# 기능: 현재 실행 중인 미션의 전체 런타임 상태를 하나로 묶어 초기화를 1줄로 단순화한다.
@dataclass
class ActiveMission:
    """현재 활성 미션의 요청·후보·역할·재확인·복귀 상태 묶음."""

    mission_id: str = ''
    report_id: str = ''
    item_type: str = ''
    color: str = ''
    features: str = ''
    raw_query_ko: str = ''
    selected_zones: list[str] = field(default_factory=list)
    user_wait_pose: PoseStamped = field(default_factory=PoseStamped)
    rejected_points: list[Point] = field(default_factory=list)
    pending_candidate: DetectionEvent | None = None
    current_observation_id: str | None = None
    accepted_zone_id: str = ''
    guard_robot: str = ''
    guide_robot: str = ''
    guard_missing: bool = False
    waiting_departure_confirm: bool = False
    mission_result: int = MissionUiState.RESULT_NONE
    spot_target: SpotVerifyTarget | None = None
    spot_started_at: float = 0.0
    spot_arrived_at: float = 0.0
    spot_base_completed: int = 0
    spot_base_failed: int = 0
    candidate_from_spot_verify: bool = False
    dock_return: DockReturnSession | None = None
    # 사람 추적 안내(STEP 2~3) 등록·일시정지·장기이탈 상태다.
    user_registered: bool = False
    register_started_at: float = 0.0
    escort_paused: bool = False
    escort_long_lost_notified: bool = False
    person_tracker: PersonTracker | None = None
    # 4단계 탐색 큐 및 안내 주행 실패 재시도 횟수다.
    search_stages: SearchStageQueue | None = None
    nav_retry_count: int = 0
    pickup_pose: PoseStamped | None = None

    # 기능: 비전 모드 요청에 공통으로 넣을 영문/한글 검색어 목록을 돌려준다.
    @property
    def text_prompts(self) -> list[str]:
        return [self.raw_query_ko] if self.raw_query_ko else [self.item_type]

    # 기능: MissionRequestItem으로 새 활성 미션 인스턴스를 생성한다.
    @classmethod
    def from_request(cls, item: MissionRequestItem) -> ActiveMission:
        return cls(
            mission_id=item.mission_id, report_id=item.report_id, item_type=item.item_type,
            color=item.color, features=item.features, raw_query_ko=item.raw_query_ko,
            selected_zones=list(item.selected_zones), user_wait_pose=item.user_wait_pose,
        )


# 기능: 분실물 미션의 대기열 등록·순서 조회·취소·FIFO 추출을 담당한다.
class MissionQueue:
    """단일 활성 미션과 대기 중인 신고들을 순서대로 관리하는 큐."""

    def __init__(self, max_size: int = 50) -> None:
        self._max_size = max(1, int(max_size))
        self._queue: deque[MissionRequestItem] = deque()
        self._history: dict[str, str] = {}

    # 기능: 신규 신고를 대기열 끝에 등록하고 1-based 대기 순번을 돌려준다.
    def enqueue(self, item: MissionRequestItem) -> int:
        if len(self._queue) >= self._max_size:
            raise ValueError(f'대기열 최대 한도({self._max_size}건)를 초과했습니다.')
        item.status = 'QUEUED'
        self._queue.append(item)
        self._history[item.mission_id] = 'QUEUED'
        return len(self._queue)

    # 기능: 다음 대기 미션을 꺼내 ACTIVE 상태로 돌려준다(비어 있으면 None).
    def pop_next(self) -> MissionRequestItem | None:
        if not self._queue:
            return None
        item = self._queue.popleft()
        item.status = 'ACTIVE'
        self._history[item.mission_id] = 'ACTIVE'
        return item

    # 기능: 대기열에 남아 있는 특정 미션을 취소·제거한다(성공 시 True).
    def cancel(self, mission_id: str) -> bool:
        for idx, item in enumerate(self._queue):
            if item.mission_id == mission_id:
                del self._queue[idx]
                item.status = 'CANCELED'
                self._history[mission_id] = 'CANCELED'
                return True
        return False

    def mark_status(self, mission_id: str, status: str) -> None:
        if mission_id:
            self._history[mission_id] = status

    def position_of(self, mission_id: str) -> int:
        return next((idx for idx, it in enumerate(self._queue, start=1) if it.mission_id == mission_id), 0)

    def status_of(self, mission_id: str) -> str:
        return self._history.get(mission_id, '')

    def queued_ids(self) -> list[str]:
        return [item.mission_id for item in self._queue]

    # 기능: UI 전달·디버깅용 대기열 스냅샷을 돌려준다.
    def snapshot(self) -> list[dict[str, object]]:
        return [
            {
                'position': idx, 'mission_id': it.mission_id, 'report_id': it.report_id,
                'item_type': it.item_type, 'selected_zones': list(it.selected_zones), 'status': it.status,
            }
            for idx, it in enumerate(self._queue, start=1)
        ]

    def __len__(self) -> int:
        return len(self._queue)

    def is_empty(self) -> bool:
        return not self._queue


# =====================================================================
# 3. DB(PatrolStore) 기반 우선 현장 재확인 후보 선별
# =====================================================================

@dataclass
class SpotVerifyTarget:
    """PatrolStore 관측에서 추린 현장 재확인 목표 정보."""

    observation_id: str
    label: str
    zone_id: str
    x: float
    y: float
    z: float
    confidence: float
    robot_id: str
    observed_at: str


# 기능: ISO-8601 UTC 문자열을 epoch 초로 변환한다.
def parse_utc_timestamp(raw_iso: str | None) -> float | None:
    text = (raw_iso or '').strip()
    if not text:
        return None
    try:
        dt = datetime.fromisoformat(text[:-1] + '+00:00' if text.endswith('Z') else text)
    except ValueError:
        return None
    return (dt.replace(tzinfo=timezone.utc) if dt.tzinfo is None else dt).timestamp()


# 기능: 신고 문자열에서 비교용 중복 제거 소문자 토큰을 추출한다.
def extract_query_tokens(*parts: str) -> list[str]:
    words = [w.strip().lower() for part in parts for w in (part or '').replace(',', ' ').split() if w.strip()]
    return list(dict.fromkeys(words))


# 기능: PatrolStore에서 유효 시간·PRESENT·키워드 일치 순찰 관측 1건을 선별한다.
def select_spot_verify_target(
    store: Any, item_type: str, color: str = '', features: str = '',
    max_age_sec: float = 3600.0, now_utc: float | None = None,
) -> SpotVerifyTarget | None:
    now_ts = datetime.now(timezone.utc).timestamp() if now_utc is None else float(now_utc)
    query_tokens = extract_query_tokens(item_type, color, features)
    if not query_tokens:
        return None

    rows = store.find_observations(words=(item_type or '').strip(), include_gone=False, limit=50)
    if not rows:
        rows = store.find_observations(words='', include_gone=False, limit=50)

    best_rank: tuple[int, float, float] | None = None
    best_row: dict[str, Any] | None = None
    for row in rows:
        if row.get('gone') or str(row.get('status') or 'PRESENT').upper() != 'PRESENT':
            continue
        obs_ts = parse_utc_timestamp(row.get('last_seen_at') or row.get('observed_at'))
        if obs_ts is not None and max_age_sec > 0.0 and (now_ts - obs_ts) > max_age_sec:
            continue
        label_lower = str(row.get('label') or '').lower()
        matched = sum(1 for tok in query_tokens if tok in label_lower)
        if matched == 0:
            continue
        rank = (matched, obs_ts or 0.0, float(row.get('confidence') or 0.0))
        if best_rank is None or rank > best_rank:
            best_rank, best_row = rank, row

    if best_row is None:
        return None
    return SpotVerifyTarget(
        observation_id=str(best_row['observation_id']), label=str(best_row.get('label') or ''),
        zone_id=str(best_row.get('zone_id') or ''), x=float(best_row['x']), y=float(best_row['y']),
        z=float(best_row.get('z') or 0.0), confidence=float(best_row.get('confidence') or 0.0),
        robot_id=str(best_row.get('robot_id') or ''),
        observed_at=str(best_row.get('last_seen_at') or best_row.get('observed_at') or ''),
    )


# =====================================================================
# 4. GUIDE 우선 순차 도크 복귀 시퀀스
# =====================================================================

# 기능: GUIDE 로봇을 먼저, GUARD(나머지) 로봇을 다음에 복귀시키는 순서를 만든다.
def plan_dock_return_order(guide_robot: str, guard_robot: str, robots: tuple[str, ...]) -> list[str]:
    ordered = [r for r in (guide_robot, guard_robot) if r in robots]
    return list(dict.fromkeys([*ordered, *robots]))


# 기능: 진행 중인 순차 도크 복귀 시퀀스의 상태를 추적한다.
@dataclass
class DockReturnSession:
    """로봇별 순차 복귀 진행표."""

    mission_id: str
    order: list[str]
    timeout_sec: float = 60.0
    current_index: int = 0
    current_started_at: float = 0.0
    succeeded: list[str] = field(default_factory=list)
    failed: list[str] = field(default_factory=list)

    @property
    def active_robot(self) -> str:
        return self.order[self.current_index] if 0 <= self.current_index < len(self.order) else ''

    @property
    def is_done(self) -> bool:
        return self.current_index >= len(self.order)

    def mark_started(self, now_sec: float | None = None) -> None:
        self.current_started_at = time.monotonic() if now_sec is None else float(now_sec)

    def advance(self, robot_id: str, success: bool) -> str:
        if robot_id != self.active_robot:
            return self.active_robot
        (self.succeeded if success else self.failed).append(robot_id)
        self.current_index += 1
        self.current_started_at = 0.0
        return self.active_robot

    def is_timed_out(self, now_sec: float | None = None) -> bool:
        if self.is_done or self.current_started_at <= 0.0 or self.timeout_sec <= 0.0:
            return False
        now = time.monotonic() if now_sec is None else float(now_sec)
        return (now - self.current_started_at) >= self.timeout_sec


# =====================================================================
# 5. 사람 등록 및 후방 추적 판정 (TRACE_사람추적_안내_시나리오 · PR #33 PER-F13~15)
# =====================================================================

# PR #33 확정 기본 기준값이다.
DEFAULT_TRACK_PAUSE_LOST_SEC = 3.0        # 3초 초과 미탐지 시 PAUSE (PER-F13)
DEFAULT_TRACK_RESUME_CONFIRM_SEC = 1.0    # 동일인 1초 연속 재확인 시 RESUME (PER-F13)
DEFAULT_TRACK_LONG_LOST_SEC = 30.0        # 30초 초과 이탈 시 장기 이탈 알림 (PER-F13)
DEFAULT_TRACK_PAUSE_DIST_M = 3.5          # 3.5m 초과 멀어짐 시 PAUSE (PER-Q03)
DEFAULT_TRACK_RESUME_DIST_M = 2.0         # 2.0m 이내 복귀 시 RESUME 허용 (PER-Q03)


# 기능: Vision이 발행하는 PersonTrackStatus 1건을 관제 공통 형식으로 담는다.
@dataclass
class PersonTrackSample:
    """후방 웹캠 사람 등록·추적 상태 샘플."""

    mission_id: str = ''
    target_locked: bool = False
    person_count: int = 0
    detected: bool = False
    same_person: bool = False
    distance_m: float | None = None
    camera_ok: bool = True
    fault_reason: str = ''
    received_at: float = field(default_factory=time.monotonic)


# 기능: JSON 문자열(std_msgs/String) 또는 향후 ROS PersonTrackStatus 메시지를 공통 샘플로 파싱한다.
# 주의: GuideTrackingStatus 초안 필드명(subject_selected/visible/same_subject/stream_ok)도 함께 호환한다.
def parse_person_track_status(raw: Any, now_sec: float | None = None) -> PersonTrackSample | None:
    now = time.monotonic() if now_sec is None else float(now_sec)
    if isinstance(raw, str):
        try:
            data = json.loads(raw)
        except (ValueError, TypeError):
            return None
        if not isinstance(data, dict):
            return None
        get = data.get
    elif isinstance(raw, dict):
        get = raw.get
    else:
        get = lambda k, d=None: getattr(raw, k, d)  # noqa: E731

    target_locked = bool(get('target_locked', get('subject_selected', False)))
    detected = bool(get('detected', get('subject_visible', False)))
    same_person = bool(get('same_person', get('same_subject', False)))
    stream_ok = bool(get('stream_ok', True))
    infer_ok = bool(get('inference_ok', True))
    camera_ok = bool(get('camera_ok', stream_ok and infer_ok))

    raw_dist = get('distance_m', None)
    dist_val: float | None = None
    if raw_dist is not None:
        try:
            d = float(raw_dist)
            if math.isfinite(d) and d >= 0.0:
                dist_val = d
        except (ValueError, TypeError):
            dist_val = None

    raw_count = get('person_count', 1 if detected else 0)
    try:
        person_count = max(0, int(raw_count))
    except (ValueError, TypeError):
        person_count = 1 if detected else 0

    return PersonTrackSample(
        mission_id=str(get('mission_id', '') or ''),
        target_locked=target_locked,
        person_count=person_count,
        detected=detected,
        same_person=same_person,
        distance_m=dist_val,
        camera_ok=camera_ok,
        fault_reason=str(get('fault_reason', '') or ''),
        received_at=now,
    )


# 기능: STEP 2(1명 타겟 등록)와 STEP 3(3초 PAUSE / 1초 RESUME / 30초 장기 이탈 / 3.5m·2m 거리 / 카메라 오류)을 판정한다.
class PersonTracker:
    """PR #33(PER-F13~15) 기준 사람 등록·추종 제어 상태 판정기."""

    def __init__(
        self,
        pause_lost_sec: float = DEFAULT_TRACK_PAUSE_LOST_SEC,
        resume_confirm_sec: float = DEFAULT_TRACK_RESUME_CONFIRM_SEC,
        long_lost_sec: float = DEFAULT_TRACK_LONG_LOST_SEC,
        pause_distance_m: float = DEFAULT_TRACK_PAUSE_DIST_M,
        resume_distance_m: float = DEFAULT_TRACK_RESUME_DIST_M,
        stream_stale_sec: float = DEFAULT_TRACK_PAUSE_LOST_SEC,
    ) -> None:
        self.pause_lost_sec = float(pause_lost_sec)
        self.resume_confirm_sec = float(resume_confirm_sec)
        self.long_lost_sec = float(long_lost_sec)
        self.pause_distance_m = float(pause_distance_m)
        self.resume_distance_m = float(resume_distance_m)
        self.stream_stale_sec = float(stream_stale_sec)

        self.paused = False
        self.pause_reason = ''
        self.long_lost_alerted = False
        self._lost_since: float | None = None
        self._resume_ok_since: float | None = None
        self._last_sample_at: float = 0.0

    # 기능: STEP 2 타겟 등록 결과를 판정한다 (PER-F15: 정확히 1명 + target_locked=True일 때만 성공).
    # 출력: ('SUCCESS'|'FAILED'|'PENDING', 안내 문구)
    @staticmethod
    def evaluate_registration(sample: PersonTrackSample) -> tuple[str, str]:
        if not sample.camera_ok:
            return 'FAILED', '후방 카메라 영상 오류로 이용객 등록에 실패했습니다. 카메라 확인 후 다시 시도해 주세요.'
        if sample.target_locked and sample.person_count == 1:
            return 'SUCCESS', '이용객 등록이 완료되었습니다. 안내를 시작합니다. 로봇을 따라 이동해 주세요.'
        if sample.person_count == 0 and (sample.fault_reason or not sample.target_locked):
            return 'FAILED', '카메라에 이용객이 보이지 않습니다(0명). 로봇 후방 카메라 앞에 1명만 서서 다시 시도해 주세요.'
        if sample.person_count >= 2:
            return 'FAILED', f'카메라에 {sample.person_count}명이 감지되었습니다. 이용객 1명만 카메라 앞에 서서 다시 시도해 주세요.'
        if sample.fault_reason:
            return 'FAILED', f'이용객 등록에 실패했습니다({sample.fault_reason}). 다시 시도해 주세요.'
        return 'PENDING', ''

    # 기능: STEP 3 안내 중 수신한 PersonTrackSample을 평가해 관제 동작을 결정한다.
    # 출력: ('NONE'|'PAUSE'|'RESUME'|'LONG_LOST', 사유 코드, UI 안내 문구)
    def evaluate_tracking(self, sample: PersonTrackSample, now_sec: float | None = None) -> tuple[str, str, str]:
        now = sample.received_at if now_sec is None else float(now_sec)
        self._last_sample_at = now

        # 1) 뒤쪽 카메라 끊김은 '사람 없음'과 구분해 즉시 별도 오류로 PAUSE 처리한다 (PER-F14).
        if not sample.camera_ok:
            self._resume_ok_since = None
            if self._lost_since is None:
                self._lost_since = now
            if not self.paused or self.pause_reason != 'CAMERA_FAULT':
                self.paused = True
                self.pause_reason = 'CAMERA_FAULT'
                reason_txt = sample.fault_reason or '후방 카메라 신호 끊김'
                return 'PAUSE', 'CAMERA_FAULT', f'후방 카메라 오류({reason_txt})로 안내를 일시 정지했습니다.'
            return self._check_long_lost(now)

        # 2) 동일 이용객 확인 및 거리 조건 검사 (PER-F13 / PER-Q03).
        is_same_visible = sample.detected and sample.same_person
        too_far = is_same_visible and (sample.distance_m is not None) and (sample.distance_m > self.pause_distance_m)
        within_resume_dist = (sample.distance_m is None) or (sample.distance_m <= self.resume_distance_m)

        # 3) 일시 정지(PAUSE) 중인 경우: 동일인 + 2m 이내 + 1초 연속 유지 시 RESUME, 30초 초과 시 장기 이탈 알림.
        if self.paused:
            if is_same_visible and within_resume_dist:
                if self._resume_ok_since is None:
                    self._resume_ok_since = now
                if (now - self._resume_ok_since) >= self.resume_confirm_sec:
                    self.paused = False
                    self.pause_reason = ''
                    self.long_lost_alerted = False
                    self._lost_since = None
                    self._resume_ok_since = None
                    return 'RESUME', 'REACQUIRED', '이용객이 확인되어 안내를 재개합니다. 로봇을 따라 이동해 주세요.'
                return 'NONE', '', ''
            self._resume_ok_since = None
            if self._lost_since is None:
                self._lost_since = now
            return self._check_long_lost(now)

        # 4) 정상 주행 중인 경우: 3.5m 초과 멀어짐은 즉시 PAUSE, 미탐지/타인은 3초 초과 시 PAUSE.
        if too_far:
            self.paused = True
            self.pause_reason = 'DISTANCE_EXCEEDED'
            self._lost_since = now
            self._resume_ok_since = None
            return 'PAUSE', 'DISTANCE_EXCEEDED', '로봇이 잠시 대기 중입니다. 로봇 뒤 2m 이내로 와주세요.'

        if not is_same_visible:
            if self._lost_since is None:
                self._lost_since = now
            if (now - self._lost_since) >= self.pause_lost_sec:
                self.paused = True
                self.pause_reason = 'PERSON_LOST'
                self._resume_ok_since = None
                return 'PAUSE', 'PERSON_LOST', '로봇이 잠시 대기 중입니다. 로봇 뒤 2m 이내로 와주세요.'
            return 'NONE', '', ''

        # 정상 추종 유지 (3초 미만 잠깐 가려짐 뒤 복귀 시 타이머 초기화).
        self._lost_since = None
        self._resume_ok_since = None
        return 'NONE', '', ''

    # 기능: 워치독 주기에서 추적 토픽 끊김(stale) 또는 30초 장기 이탈 경과를 점검한다.
    def check_tick(self, now_sec: float) -> tuple[str, str, str]:
        if self._last_sample_at > 0.0 and (now_sec - self._last_sample_at) >= self.stream_stale_sec:
            if not self.paused:
                self.paused = True
                self.pause_reason = 'STREAM_STALE'
                self._lost_since = self._lost_since or now_sec
                self._resume_ok_since = None
                return 'PAUSE', 'STREAM_STALE', '후방 추적 신호가 끊겨 안내를 일시 정지했습니다.'
        if self.paused:
            return self._check_long_lost(now_sec)
        return 'NONE', '', ''

    def _check_long_lost(self, now_sec: float) -> tuple[str, str, str]:
        if (
            not self.long_lost_alerted
            and self._lost_since is not None
            and (now_sec - self._lost_since) >= self.long_lost_sec
        ):
            self.long_lost_alerted = True
            return (
                'LONG_LOST',
                'LONG_LOST',
                '이용객이 30초 이상 이탈하여 안내를 대기 중입니다. 로봇 뒤 2m 이내로 합류하거나 관리자에게 문의해 주세요.',
            )
        return 'NONE', '', ''


# =====================================================================
# 6. Queue 기반 4단계 탐색 & 완료/미완료 구역 추적 (SearchStageQueue)
# =====================================================================

DEFAULT_STAGE_COMPLETE_RATIO = 0.85  # 구역 탐색률이 이 값 이상이면 완료 구역으로 인정한다.


# 기능: UI 4단계 탐색 Dictionary(JSON/dict) 또는 기존 selected_zones를 단계별 리스트로 정규화한다.
# 지원 형식:
#   1) {"1": ["zone_a"], "2": ["zone_b"], "3": ["zone_c"], "4": ["lobby"]} / {"stage_1": [...], ...}
#   2) {"zone_a": 1, "zone_b": 2, "zone_c": 3} (기존 /ui/zone_order 우선순위 사전)
#   3) Dictionary 미수신 시: selected_zones(1단계) + 나머지 미선택 구역(2단계 확대)
def normalize_search_stages(
    raw_dict: Any,
    selected_zones: list[str],
    all_valid_zones: list[str],
) -> list[list[str]]:
    valid_set = set(all_valid_zones)
    stages: list[list[str]] = []

    if isinstance(raw_dict, str) and raw_dict.strip():
        try:
            raw_dict = json.loads(raw_dict)
        except (ValueError, TypeError):
            raw_dict = None

    if isinstance(raw_dict, dict) and raw_dict:
        # 형식 2: {"zone_a": 1, "zone_b": 2, ...} (값이 숫자면 우선순위별로 묶는다)
        if all(isinstance(v, (int, float)) for v in raw_dict.values()):
            buckets: dict[int, list[str]] = {}
            for zone_id, rank in raw_dict.items():
                z = str(zone_id).strip()
                if z in valid_set:
                    buckets.setdefault(int(rank), []).append(z)
            for rank in sorted(buckets.keys()):
                uniq = list(dict.fromkeys(buckets[rank]))
                if uniq:
                    stages.append(uniq)
        else:
            # 형식 1: {"1": ["zone_a"], "2": ["zone_b"], ...} (키에서 숫자 추출해 정렬)
            def _key_sort(k: str) -> tuple[int, str]:
                digits = ''.join(ch for ch in str(k) if ch.isdigit())
                return (int(digits) if digits else 999, str(k))

            for k in sorted(raw_dict.keys(), key=_key_sort):
                val = raw_dict[k]
                raw_list = val if isinstance(val, list) else ([val] if isinstance(val, str) else [])
                uniq = list(dict.fromkeys(str(z).strip() for z in raw_list if str(z).strip() in valid_set))
                if uniq:
                    stages.append(uniq)

    # 유효한 Dictionary 단계가 없으면 selected_zones(초기) + 나머지 구역(확대)으로 기본 구성한다.
    if not stages:
        primary = list(dict.fromkeys(z for z in selected_zones if z in valid_set))
        if primary:
            stages.append(primary)
        remaining = [z for z in all_valid_zones if z not in set(primary)]
        if remaining:
            stages.append(remaining)
    return stages


# 기능: 4단계 탐색 구역을 Queue(deque)로 순차 투입하고 완료·미완료 구역을 관리한다.
class SearchStageQueue:
    """단계별 탐색 Queue 및 완료/미완료 구역 상태 관리자."""

    def __init__(
        self,
        stages: list[list[str]],
        all_valid_zones: list[str],
        complete_ratio: float = DEFAULT_STAGE_COMPLETE_RATIO,
    ) -> None:
        self._queue: deque[list[str]] = deque(list(s) for s in stages if s)
        self.total_stages = len(self._queue)
        self.current_stage = 0
        self.current_zones: list[str] = []
        self.all_zones = list(all_valid_zones)
        self.complete_ratio = float(complete_ratio)
        self.verified_zones: list[str] = []

    # 기능: 다음 탐색 단계를 Queue에서 꺼낸다(더 이상 없으면 빈 리스트).
    def pop_next_stage(self) -> list[str]:
        if not self._queue:
            self.current_zones = []
            return []
        self.current_stage += 1
        self.current_zones = self._queue.popleft()
        return list(self.current_zones)

    # 기능: 미완료 구역 목록을 돌려준다.
    @property
    def unverified_zones(self) -> list[str]:
        done = set(self.verified_zones)
        return [z for z in self.all_zones if z not in done]

    # 기능: 남은 대기 단계가 있는지 여부를 돌려준다.
    def has_next_stage(self) -> bool:
        return bool(self._queue)

    # 기능: coverage_status의 zones별 ratio를 반영해 완료 구역을 갱신하고, 현재 단계 완료 여부를 돌려준다.
    def update_from_coverage(self, coverage_status: dict[str, Any]) -> bool:
        zones_info = coverage_status.get('zones')
        if isinstance(zones_info, dict):
            for z_id, info in zones_info.items():
                if not isinstance(info, dict):
                    continue
                ratio = float(info.get('ratio', 0.0) or 0.0)
                if ratio >= self.complete_ratio and z_id not in self.verified_zones:
                    self.verified_zones.append(z_id)
        if not self.current_zones:
            return False
        done = set(self.verified_zones)
        return all(z in done for z in self.current_zones)

    # 기능: UI 전달용 현재 탐색 단계·완료/미완료 구역 스냅샷을 돌려준다.
    def snapshot(self) -> dict[str, Any]:
        return {
            'current_stage': self.current_stage,
            'total_stages': self.total_stages,
            'current_zones': list(self.current_zones),
            'verified_zones': list(self.verified_zones),
            'unverified_zones': self.unverified_zones,
            'remaining_stages': len(self._queue),
        }
