# 04. Detailed Design (DD / LLD) — TRACE

> `[상세 설계 기준선 — 폴더·IDL·흐름·SSOT 고정, 내부 구현 기술은 파트 담당자 자율]`  
> **문서 성격:** V-모델 4단계(Detailed Design) 기준 문서 — 대응 검증 단계: **Unit Testing (`UT-01` ~ `UT-10`)**  
> **상위 문서:** [03_high_level_design.md](./03_high_level_design.md)

---

## 1. 전체 저장소 및 ROS 2 폴더구조

```text
Trace/
├── docs/                                # V-모델 기준 문서 (01~04)
├── runtime/                             # Git ignore 대상 (런타임 생성물)
│   ├── snapshots/{mission_id}/          # Write-once 후보 BBox JPEG 이미지
│   └── logs/                            # 시연·실험·오류 로그
└── ros2_ws/
    └── src/
        ├── trace_interfaces/            # [공통 계약] msg / srv / action (Day 1 동결)
        │   ├── msg/
        │   │   ├── CandidateEvent.msg
        │   │   ├── RobotStatus.msg
        │   │   ├── MissionStatus.msg
        │   │   └── SystemHealth.msg
        │   ├── srv/
        │   │   ├── NormalizePrompt.srv
        │   │   ├── SetDetectionMode.srv
        │   │   ├── StartMission.srv
        │   │   ├── SubmitDecision.srv
        │   │   └── ControlMission.srv
        │   └── action/
        │       └── NavigateRobot.action
        ├── trace_bringup/               # [SSOT 설정 & 런치]
        │   ├── maps/                    # 공통 SLAM 맵 (map.yaml, map.pgm)
        │   ├── config/
        │   │   ├── zones.yaml           # 구역·웨이포인트·안전 도착점·대기 지점
        │   │   └── trace_params.yaml    # 전체 노드 파라미터 단일 원본
        │   └── launch/
        │       ├── robots_bringup.launch.py
        │       └── central_system.launch.py
        ├── trace_navigation/            # [파트 1] MOD-04 Nav2 래핑 액션 서버
        │   ├── trace_navigation/
        │   │   ├── nav_client_wrapper.py
        │   │   └── navigation_node.py
        │   └── test/
        ├── trace_perception/            # [파트 2] MOD-03 탐지·필터·가림 감시
        │   ├── weights/                 # Git LFS 또는 외부 경로 지정
        │   ├── trace_perception/
        │   │   ├── prompt_normalizer.py # 한→영 프롬프트 정규화
        │   │   ├── detector_base.py
        │   │   ├── grounding_dino_detector.py
        │   │   ├── candidate_filter.py
        │   │   ├── guard_monitor.py
        │   │   └── perception_node.py
        │   └── test/
        ├── trace_coordinator/           # [파트 3] MOD-02 미션/로봇 FSM 단일 SSOT
        │   ├── trace_coordinator/
        │   │   ├── models.py
        │   │   ├── zone_allocator.py
        │   │   ├── role_switcher.py
        │   │   ├── mission_fsm.py
        │   │   └── coordinator_node.py
        │   └── test/
        ├── trace_monitor/               # [파트 3] MOD-05 건전성·타임아웃 감시
        │   ├── trace_monitor/
        │   │   ├── health_evaluator.py
        │   │   └── health_monitor_node.py
        │   └── test/
        └── trace_ui/                    # [파트 3] MOD-01 backend · frontend
            ├── backend/
            │   ├── schemas.py
            │   ├── ros_bridge.py
            │   └── gateway_node.py
            └── frontend/
                └── src/
                    ├── api/             # REST/WS 클라이언트 (Mock 전환 가능)
                    └── pages/
                        ├── UserView.*   # 이용객 화면 (요청, 후보 확인, 상태)
                        └── StaffView.*  # 직원 화면 (관제, 오류, 승인 확장)
```

### 1-1. 패키지별 수정 권한(Git 충돌 방지) 및 담당자 자율 범위

| 파트 (인원) | 쓰기 권한 패키지 | 공통 변경 협의 대상 | 담당자 기술 자율 영역 |
| --- | --- | --- | --- |
| 파트 1 (3명) | `trace_navigation/`, `trace_bringup/maps/`, `trace_bringup/config/zones.yaml`, `robots_bringup.launch.py` | `NavigateRobot.action`, `trace_params.yaml` | DDS 설정(Discovery Server 등), SLAM/AMCL/Nav2 파라미터, 코스트맵 복구 플러그인 |
| 파트 2 (3명) | `trace_perception/` | `CandidateEvent.msg`, `SetDetectionMode.srv`, `NormalizePrompt.srv`, `trace_params.yaml` | 한→영 변환기 방식, `Grounding DINO` 추론 라이브러리(`Transformers`/`MMDetection`), 파인튜닝/LoRA 세부 파이프라인, Depth 3D 역투영 방식 |
| 파트 3 (3명) | `trace_coordinator/`, `trace_monitor/`, `trace_ui/`, `trace_interfaces/`, `trace_bringup/launch/central_system.launch.py`, `trace_bringup/config/trace_params.yaml` | 전체 IDL 변경 PR 리뷰·머지 관리 | 웹 백엔드·프론트엔드 프레임워크(FastAPI/React 등), FSM 내부 구조, UI 디자인 시스템, 로그 저장 포맷 |

---

## 2. ROS 2 커스텀 인터페이스 상세 스키마 (`trace_interfaces`)

표준 ROS 2 IDL 유효 타입만 사용한다. 오류 코드 문자열은 7-2절 오류 코드 표를 따른다.

### 2-1. Messages (`msg/`)

#### `CandidateEvent.msg`
```text
uint8 EVENT_CANDIDATE_FOUND=0
uint8 EVENT_VISIBILITY_LOST=1
uint8 EVENT_VISIBILITY_RESTORED=2

builtin_interfaces/Time stamp
uint8 event_type
string mission_id
string candidate_id
string robot_ns
string zone_id
geometry_msgs/Pose2D map_pose
int32[4] bbox            # [x1, y1, x2, y2] 원본 프레임 픽셀 좌표
float32 score            # 모델 출력 후보 점수 (단독 정답/소유권/확률 비교 금지)
string image_uri         # 예: /snapshots/{mission_id}/{candidate_id}.jpg
string error_code        # 예: ERR_GUARD_VISIBILITY_LOST (정상 시 빈 문자열)
string message           # 도난 단정 표현 배제
```

#### `RobotStatus.msg`
```text
string robot_ns
string robot_state       # R_IDLE | R_SEARCHING | R_HOLD_CANDIDATE | R_GUARDING | R_MOVING_TO_USER | R_GUIDING_USER | R_BLOCKED | R_COMM_LOST | R_STOPPED
string current_zone_id
geometry_msgs/Pose2D map_pose
uint32 progress_idx      # 완료한 웨이포인트 수
uint32 progress_total    # 배정된 총 웨이포인트 수
string error_code
```

#### `MissionStatus.msg`
```text
builtin_interfaces/Time stamp
string mission_id
string mission_state     # IDLE | SEARCHING | WAITING_USER_CONFIRM | ROLE_SWITCHING | GUIDING_AND_GUARDING | ARRIVED_HANDOFF | NOT_FOUND | PAUSED_FAULT | ABORTED
string query_text
string search_prompt
string guard_robot       # "" | "robot1" | "robot2"
string guide_robot       # "" | "robot1" | "robot2"
bool awaiting_staff_approval
bool awaiting_departure_confirm
string candidate_decision_status   # "" | "PENDING" | "ACCEPTED" | "REJECTED"
CandidateEvent active_candidate
RobotStatus[] robot_statuses
string active_error_code
string active_message
```

#### `SystemHealth.msg`
```text
builtin_interfaces/Time stamp
string robot_ns
bool comm_ok
bool loc_ok
bool camera_ok
string error_code        # "" | ERR_COMM_LOST | ERR_LOCALIZATION_LOST | ERR_DETECTOR_FAILURE
float32 last_seen_sec    # 마지막 정상 pose 수신 경과 시간(초)
```

### 2-2. Services (`srv/`)

#### `NormalizePrompt.srv`
```text
string query_text
---
bool accepted
string normalized_prompt
string message
```

#### `SetDetectionMode.srv`
```text
uint8 MODE_OFF=0
uint8 MODE_SEARCH=1
uint8 MODE_GUARD=2

string robot_ns
uint8 mode
string mission_id
string prompt_en
int32[4] guard_bbox_ref
geometry_msgs/Pose2D[] rejected_poses   # SSOT 동기화용 최신 거절 좌표 목록
---
bool accepted
string message
```

#### `StartMission.srv`
```text
string query_text
string search_prompt     # 비어 있으면 Coordinator가 NormalizePrompt 호출
string user_wait_zone_id
---
bool accepted
string mission_id
string message
```

#### `SubmitDecision.srv`
```text
uint8 DECISION_ACCEPT=0
uint8 DECISION_REJECT=1

string mission_id
string candidate_id
uint8 decision
bool staff_approved      # require_staff_approval=true 시 검증용
---
bool accepted
string message
```

#### `ControlMission.srv`
```text
uint8 CMD_CONFIRM_DEPARTURE=0
uint8 CMD_STAFF_APPROVE=1
uint8 CMD_RESUME=2
uint8 CMD_ABORT=3
uint8 CMD_CLOSE=4

string mission_id
uint8 command
---
bool accepted
string message
```

### 2-3. Actions (`action/`)

#### `NavigateRobot.action`
```text
uint8 TASK_SEARCH_WAYPOINT=0
uint8 TASK_MOVE_TO_USER=1
uint8 TASK_GUIDE_TO_SAFE_POSE=2

# Goal
string robot_ns
uint8 task_type
string zone_id
geometry_msgs/PoseStamped target_pose   # frame_id는 반드시 "map"
---
uint8 STATUS_SUCCEEDED=0
uint8 STATUS_CANCELED=1
uint8 STATUS_BLOCKED=2
uint8 STATUS_FAILED=3

# Result
uint8 status
string error_code        # 예: ERR_PATH_BLOCKED
string message
---
# Feedback
float32 distance_remaining
uint32 retry_count
```

---

## 3. 엔드투엔드 코드 및 데이터 실행 흐름 (`Phase 0` ~ `Phase 4`)

### Phase 0: `Boot → IDLE`
1. `central_system.launch.py`가 `trace_params.yaml`, `zones.yaml`을 중앙 PC 5개 노드에 주입한다.
2. `/trace_coordinator_node`가 `IDLE` 상태의 `MissionStatus`를 `/trace/mission_status`(`TransientLocal`)로 최초 발행한다.
3. 브라우저 UI는 기동 시 `GET /api/zones`로 구역 정보를 로드하고 `WS /ws/status`로 초기 상태 스냅샷을 수신한다.

### Phase 1: `IDLE → SEARCHING`
1. `UserView`가 `POST /api/prompts/normalize`(확인 UI 활성 시) 또는 `POST /api/missions`를 호출한다.
2. `/trace_gateway_node`가 `/trace/start_mission` 서비스를 호출하면 `/trace_coordinator_node`가 `MissionSession`을 생성한다(SSOT).
3. `search_prompt`가 비어 있으면 `/trace/normalize_prompt`를 호출해 영문 구문(`"black bag ."`)을 채운다.
4. `ZoneAllocator.allocate(zones, robot_poses)`로 `/robot1`, `/robot2`에 비중복 웨이포인트 큐를 배정한다.
5. 양쪽 로봇에 `SetDetectionMode(MODE_SEARCH, mission_id, prompt_en, rejected_poses=[])`를 호출한 뒤, `/trace/navigate_robot`(`TASK_SEARCH_WAYPOINT`) Goal을 비동기로 전송한다.
6. 모든 웨이포인트 방문 완료 시까지 후보가 없으면 탐지를 `MODE_OFF`로 내리고 `NOT_FOUND`(`ERR_NOT_FOUND`)로 전이한다.

### Phase 2: `SEARCHING → WAITING_USER_CONFIRM`
1. `/trace_perception_node`가 각 로봇 압축 영상과 최신 `/robot{1,2}/amcl_pose`를 짝지어 `GroundingDinoDetector.detect()`를 실행한다.
2. `CandidateFilter.update()`가 `K/N` 연속 검출, BBox 흔들림, `rejected_poses` 반경 억제를 통과시키면 후보를 확정한다.
3. BBox를 그린 JPEG을 `runtime/snapshots/{mission_id}/{candidate_id}.jpg`에 **1회 생성(Write-once)**한다.
4. `CandidateEvent(EVENT_CANDIDATE_FOUND)`를 `/trace/candidate_event`로 발행한다.
5. `/trace_coordinator_node`는 즉시 양쪽 로봇의 `/trace/navigate_robot` Goal을 Cancel(`R_HOLD_CANDIDATE` / `R_STOPPED` — 동시 팝업 차단)하고 탐지를 `MODE_OFF`로 전환한다.
6. `MissionStatus(WAITING_USER_CONFIRM, active_candidate)`를 발행하면 UI에 스냅샷 확인 팝업이 열린다.

### Phase 3-A: `REJECT → SEARCHING`
1. 이용객 `아니요` 클릭 → `POST /api/candidates/{id}/decision` → `/trace/submit_decision(DECISION_REJECT)`.
2. `/trace_coordinator_node`가 `active_candidate.map_pose`를 `MissionSession.rejected_poses`에 추가하고 `candidate_decision_status = "REJECTED"`로 갱신한다.
3. 최신 `rejected_poses` 배열을 실어 `SetDetectionMode(MODE_SEARCH)`를 재호출하고, 양쪽 로봇의 중단된 웨이포인트부터 `/trace/navigate_robot`을 재개한다.

### Phase 3-B: `ACCEPT → ROLE_SWITCHING → GUIDING_AND_GUARDING → ARRIVED_HANDOFF`
1. 이용객 `맞아요` 클릭 → `/trace/submit_decision(DECISION_ACCEPT)`. (`require_staff_approval=true`이면 `ControlMission(CMD_STAFF_APPROVE)` 수신 전까지 대기)
2. `RoleSwitcher.assign_roles(finder_ns)`로 `(guard_robot, guide_robot)`을 대칭 배정한다.
3. `guard_robot`에 `SetDetectionMode(MODE_GUARD, guard_bbox_ref)`를 호출해 현 위치 관찰을 시작한다. `GuardMonitor.tick()`이 미검출 `>= occlusion_alert_sec`를 감지하면 `EVENT_VISIBILITY_LOST`(`ERR_GUARD_VISIBILITY_LOST`)를 발행하며, 이는 **안내를 중단하지 않고 도난 단정 없는 확인 불가 알림만 전달**한다.
4. `guide_robot`에 `SetDetectionMode(MODE_OFF)` 후 `/trace/navigate_robot(TASK_MOVE_TO_USER, user_wait_zone)`를 전송한다.
5. 대기 지점 도착 시 `awaiting_departure_confirm=true`를 표시하고, `ControlMission(CMD_CONFIRM_DEPARTURE)` 수신 후 `TASK_GUIDE_TO_SAFE_POSE`(발견 구역 `safe_arrival_pose`)를 전송한다.
6. 도착 시 `ARRIVED_HANDOFF`로 전이하고 실제 공항 기준 직원 확인·인계 연계 문구를 표시한다.

### Phase 4: `Fault → PAUSED_FAULT → RESUME / ABORT`
1. `/trace_navigation_node`가 재시도 한도 초과 후 `STATUS_BLOCKED`(`ERR_PATH_BLOCKED`)를 반환하거나, `/trace_health_monitor_node`가 `SystemHealth(comm_ok=false | loc_ok=false)`를 발행하면 활성 Goal을 Cancel하고 `PAUSED_FAULT`로 전이한다.
2. 담당자 조치 후 `ControlMission(CMD_RESUME)` 수신 시 복귀하고, `CMD_ABORT` 수신 시 전체 탐지 `OFF` 후 `ABORTED` → `CMD_CLOSE`로 `IDLE` 복귀한다.

---

## 4. 핵심 클래스 및 시그니처 명세 (`DD-CLS-01` ~ `DD-CLS-06`)

| ID | 패키지 / 클래스 | 주요 메서드 시그니처 | 역할 |
| --- | --- | --- | --- |
| `DD-CLS-01` | `trace_perception` / `PromptNormalizer`, `DetectorBase` (`GroundingDinoDetector`) | `normalize(query_ko) -> str`, `load(weights_cfg) -> None`, `detect(image_bgr, prompt_en) -> list[Detection]` | 한→영 검색 프롬프트 정규화 및 `Grounding DINO` 제로샷/파인튜닝 가중치를 동일 반환형(`bbox`, `label`, `score`)으로 추상화 |
| `DD-CLS-02` | `trace_perception` / `CandidateFilter` | `update(robot_ns, detections, robot_pose, rejected_poses) -> Detection \| None`, `reset(robot_ns) -> None` | 슬라이딩 윈도우 기반 연속 검출 안정화(BBox 흔들림 억제) 및 거절 좌표 반경 억제 |
| `DD-CLS-03` | `trace_coordinator` / `ZoneAllocator` | `allocate(zones, robot_poses) -> dict[str, list[Waypoint]]` | 터틀봇 2대(`/robot1`, `/robot2`)에 중복 없이 구역/웨이포인트를 분배 |
| `DD-CLS-04` | `trace_coordinator` / `MissionStateMachine`, `RoleSwitcher` | `handle_event(event) -> list[Command]`, `assign_roles(finder_ns) -> tuple[str, str]` | 미션·로봇 FSM 전이 관리, 동시 팝업 방지, 발견 로봇 무관 2대 대칭 역할 배정 |
| `DD-CLS-05` | `trace_perception` / `GuardMonitor` | `start_guard(robot_ns, ref_pose) -> None`, `tick(now_sec, has_detection) -> GuardEvent \| None` | 현장 관찰 중 일시 가림 디바운싱 및 도난 단정 없는 확인 불가 이벤트 생성 |
| `DD-CLS-06` | `trace_navigation` / `NavClientWrapper`, `trace_monitor` / `HealthEvaluator` | `send_goal(robot_ns, pose) -> GoalResult`, `evaluate_health(now_sec) -> list[SystemHealth]` | Nav2 `ABORTED` 대기·재시도·차단 전이 및 heartbeat/공분산 감시 |

---

## 5. 상태 머신 (FSM) 설계

### 5-1. 미션 FSM 다이어그램

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCHING: start_mission
    SEARCHING --> WAITING_USER_CONFIRM: EVENT_CANDIDATE_FOUND
    SEARCHING --> NOT_FOUND: all_waypoints_done
    WAITING_USER_CONFIRM --> SEARCHING: DECISION_REJECT
    WAITING_USER_CONFIRM --> ROLE_SWITCHING: DECISION_ACCEPT
    ROLE_SWITCHING --> GUIDING_AND_GUARDING: CMD_CONFIRM_DEPARTURE
    GUIDING_AND_GUARDING --> ARRIVED_HANDOFF: guide_arrived_safe_pose
    ARRIVED_HANDOFF --> IDLE: CMD_CLOSE
    NOT_FOUND --> IDLE: CMD_CLOSE
    SEARCHING --> PAUSED_FAULT: fault_detected
    WAITING_USER_CONFIRM --> PAUSED_FAULT: fault_detected
    ROLE_SWITCHING --> PAUSED_FAULT: fault_detected
    GUIDING_AND_GUARDING --> PAUSED_FAULT: fault_detected
    PAUSED_FAULT --> SEARCHING: CMD_RESUME
    PAUSED_FAULT --> ABORTED: CMD_ABORT
    ABORTED --> IDLE: CMD_CLOSE
```

- **동시 팝업 충돌 방지 정책:** 한 로봇이 후보를 발견해 `WAITING_USER_CONFIRM`에 진입하면 발견 로봇(`R_HOLD_CANDIDATE`)과 타 로봇(`R_STOPPED`)을 모두 정지·대기시켜 팝업 경합을 막는다. `DECISION_REJECT` 수신 시 양쪽 탐색을 재개한다.
- **실공항 확장 정책:** `require_staff_approval=true` 설정 시 `DECISION_ACCEPT` 이후 `CMD_STAFF_APPROVE` 수신 전까지 `ROLE_SWITCHING` 진입을 보류한다.

### 5-2. 미션 FSM 상태 전이표

| 현재 상태 | 이벤트 / 조건 | 내부 수행 동작 | 다음 상태 | 단위 테스트 (UT) |
| --- | --- | --- | --- | --- |
| `IDLE` | `start_mission` | `ZoneAllocator.allocate()`, `SetDetectionMode(MODE_SEARCH)`, 양쪽 `NavigateRobot` 전송 | `SEARCHING` | `UT-01` |
| `SEARCHING` | `EVENT_CANDIDATE_FOUND` | 양쪽 Goal Cancel, 탐지 `MODE_OFF`, `MissionStatus(PENDING)` 발행 | `WAITING_USER_CONFIRM` | `UT-03`, `UT-04` |
| `SEARCHING` | `all_waypoints_done` | 양쪽 탐지 `MODE_OFF`, `ERR_NOT_FOUND` 기록 및 알림 | `NOT_FOUND` | `UT-04` |
| `WAITING_USER_CONFIRM` | `DECISION_REJECT` | `rejected_poses` 추가, 최신 목록 포함 `MODE_SEARCH` 재호출, 양쪽 탐색 재개 | `SEARCHING` | `UT-04` |
| `WAITING_USER_CONFIRM` | `DECISION_ACCEPT` (+ 승인 통과) | `RoleSwitcher.assign_roles()`, 발견 로봇 `MODE_GUARD`, 안내 로봇 `TASK_MOVE_TO_USER` | `ROLE_SWITCHING` | `UT-05` |
| `ROLE_SWITCHING` | `reached_user` & `CMD_CONFIRM_DEPARTURE` | 안내 로봇 `TASK_GUIDE_TO_SAFE_POSE` 전송 | `GUIDING_AND_GUARDING` | `UT-05` |
| `GUIDING_AND_GUARDING` | `guide_arrived_safe_pose` | 안내 완료 알림(직원 확인·인계 연계 문구 병기) | `ARRIVED_HANDOFF` | `UT-05` |
| `GUIDING_AND_GUARDING` | `EVENT_VISIBILITY_LOST` | 상태 유지(안내 중단 안 함), `ERR_GUARD_VISIBILITY_LOST` 알림 발행 | `GUIDING_AND_GUARDING` | `UT-06`, `UT-07` |
| 임의 활성 상태 | `fault_detected` (`STATUS_BLOCKED` / `SystemHealth` 이상) | 활성 Goal Cancel, 담당자 화면에 오류 코드 발행 | `PAUSED_FAULT` | `UT-08`, `UT-09` |
| `PAUSED_FAULT` | `CMD_RESUME` / `CMD_ABORT` | 재개 시 `SEARCHING` 복귀, 중단 시 전체 탐지 `OFF` 및 정지 | `SEARCHING` / `ABORTED` | `UT-09` |

### 5-3. 개별 로봇 FSM 상태 전이표

| 현재 상태 | 이벤트 / 조건 | 내부 수행 동작 | 다음 상태 | 단위 테스트 (UT) |
| --- | --- | --- | --- | --- |
| `R_IDLE` | `cmd_search(waypoints)` | 웨이포인트 큐 적재, 첫 지점 `NavigateRobot` 전송 | `R_SEARCHING` | `UT-01` |
| `R_SEARCHING` | `waypoint_reached` (큐 잔여) | 다음 웨이포인트 Goal 전송 | `R_SEARCHING` | `UT-01` |
| `R_SEARCHING` | `self_candidate_found` | 현재 Goal 취소 및 정지, 현장 자세 유지 | `R_HOLD_CANDIDATE` | `UT-04` |
| `R_SEARCHING` | `peer_candidate_found` | 현재 Goal 일시 취소 및 현 위치 대기 | `R_STOPPED` | `UT-04` |
| `R_HOLD_CANDIDATE` | `DECISION_REJECT` | 중단된 웨이포인트 재전송 | `R_SEARCHING` | `UT-04` |
| `R_HOLD_CANDIDATE` | `assigned_guard` | 제자리 대기, `GuardMonitor.start_guard()` 실행 | `R_GUARDING` | `UT-05`, `UT-06` |
| `R_STOPPED` | `assigned_guide(user_zone)` | `TASK_MOVE_TO_USER` 전송 | `R_MOVING_TO_USER` | `UT-05` |
| `R_STOPPED` | `DECISION_REJECT` | 중단된 웨이포인트 큐 재개 | `R_SEARCHING` | `UT-04` |
| `R_MOVING_TO_USER` | `reached_user` & `CMD_CONFIRM_DEPARTURE` | `TASK_GUIDE_TO_SAFE_POSE` 전송 | `R_GUIDING_USER` | `UT-05` |
| `R_GUIDING_USER` | `reached_safe_pose` | 정지, 도착 완료 보고 | `R_IDLE` | `UT-05` |
| `R_SEARCHING` / `R_MOVING_TO_USER` / `R_GUIDING_USER` | `STATUS_BLOCKED` (재시도 초과) | 정지, `ERR_PATH_BLOCKED` 발행 | `R_BLOCKED` | `UT-08` |
| 임의 상태 | `heartbeat_timeout` | 즉시 정지 명령 발행(가능 시), `ERR_COMM_LOST` 기록 | `R_COMM_LOST` | `UT-09` |

---

## 6. 핵심 알고리즘 의사코드

### 6-1. 구역·웨이포인트 분배 (`ZoneAllocator`)
```text
function allocate(zones, robot_poses):
    robots = ["robot1", "robot2"]
    assignments = { r: [] for r in robots }
    unassigned = copy(zones)
    while unassigned is not empty:
        for r in robots:
            if unassigned is empty: break
            nearest = argmin(unassigned, key = z -> dist(robot_poses[r], z.search_waypoints[0]))
            assignments[r].extend(nearest.search_waypoints)
            remove nearest from unassigned
    return assignments
```

### 6-2. 후보 안정화 및 거절 좌표 억제 (`CandidateFilter`)
```text
function update(robot_ns, detections, robot_pose, rejected_poses):
    valid = []
    for d in detections:
        if d.score < params.box_threshold: continue
        est_pose = estimate_map_pose(robot_pose, d.bbox)   # Depth 가용 시 3D 역투영, 미가용 시 로봇 pose 근사
        if any(dist(est_pose, rej) < params.reject_suppress_radius_m for rej in rejected_poses):
            continue
        valid.append((d, est_pose))

    window[robot_ns].append(valid[0] if valid else None)
    trim window[robot_ns] to last params.confirm_window_n

    hits = [item for item in window[robot_ns] if item is not None]
    if len(hits) >= params.confirm_hits_k:
        centers = [bbox_center(item[0].bbox) for item in hits]
        if max_pairwise_dist(centers) <= params.max_bbox_jitter_px:
            return hits[-1]
    return None
```

### 6-3. 대칭 역할 전환 (`RoleSwitcher`)
```text
function assign_roles(finder_ns):
    if finder_ns == "robot1":
        return ("robot1", "robot2")   # (guard_robot, guide_robot)
    return ("robot2", "robot1")
```

### 6-4. 현장 가림 디바운싱 (`GuardMonitor`)
```text
function tick(now_sec, has_detection):
    if has_detection:
        last_seen_sec = now_sec
        if alert_active:
            alert_active = false
            return GuardEvent(type="VISIBILITY_RESTORED", message="물품이 다시 확인됩니다.")
        return None

    elapsed = now_sec - last_seen_sec
    if elapsed >= params.occlusion_alert_sec and not alert_active:
        alert_active = true
        return GuardEvent(
            type="VISIBILITY_LOST",
            code="ERR_GUARD_VISIBILITY_LOST",
            message="물품이 일정 시간 화면에서 확인되지 않습니다. 가림 또는 인식 실패 가능성이 있습니다."
        )
    return None
```

### 6-5. 경로 차단 재시도 및 통신 타임아웃 (`NavClientWrapper`, `HealthEvaluator`)
- **경로 차단:** Nav2 Action이 `ABORTED`를 반환하면 `retry_count < nav_retry_limit` 동안 `nav_retry_wait_sec` 대기 후 동일 Goal을 재전송한다. 한도 초과 시 `STATUS_BLOCKED`(`ERR_PATH_BLOCKED`)를 반환한다.
- **통신·위치 타임아웃:** `now_sec - last_pose_stamp[robot_ns] > heartbeat_timeout_sec`이면 `comm_ok = false`, `ERR_COMM_LOST`를 발행한다. AMCL 공분산이 `max_amcl_cov`를 초과하면 `loc_ok = false`, `ERR_LOCALIZATION_LOST`를 발행한다.

---

## 7. 설정 파라미터 스키마 (`trace_params.yaml`) 및 오류 코드 표

### 7-1. `trace_bringup/config/trace_params.yaml` (단일 원본 스키마)
```yaml
trace_common:
  ros__parameters:
    robot_namespaces: ["robot1", "robot2"]
    map_frame: "map"
    zones_file: "zones.yaml"
    snapshot_root_dir: "runtime/snapshots"
    camera_topic_template: "/{ns}/camera/image_raw/compressed"
    amcl_pose_topic_template: "/{ns}/amcl_pose"
    nav_action_template: "/{ns}/navigate_to_pose"

trace_coordinator_node:
  ros__parameters:
    require_staff_approval: false     # 교육장 시연 false, 실공항 확장 true
    require_departure_confirm: true   # 이용객 출발 버튼 확인 여부

trace_perception_node:
  ros__parameters:
    detector_weights: "IDEA-Research/grounding-dino-tiny"  # 또는 파인튜닝 체크포인트 경로
    inference_hz_per_robot: 3.0       # TBD (PoC 측정 후 확정)
    box_threshold: 0.35               # TBD (PoC 측정 후 확정, 모델 간 단순 비교 금지)
    text_threshold: 0.25              # TBD (PoC 측정 후 확정)
    confirm_window_n: 5               # TBD (PoC 측정 후 확정)
    confirm_hits_k: 3                 # TBD (PoC 측정 후 확정, K <= N)
    max_bbox_jitter_px: 40.0          # TBD (PoC 측정 후 확정)
    reject_suppress_radius_m: 0.6     # TBD (PoC 측정 후 확정)
    occlusion_alert_sec: 5.0          # TBD (PoC 측정 후 확정)

trace_navigation_node:
  ros__parameters:
    nav_retry_limit: 3                # TBD (실장비 시험 후 확정)
    nav_retry_wait_sec: 2.0           # TBD (실장비 시험 후 확정)

trace_health_monitor_node:
  ros__parameters:
    heartbeat_timeout_sec: 3.0        # TBD (실장비 네트워크 시험 후 확정)
    camera_timeout_sec: 3.0           # TBD (실장비 네트워크 시험 후 확정)
    max_amcl_cov: 0.5                 # TBD (실장비 AMCL 시험 후 확정)
```

*주의:* 위 숫자 중 `# TBD`로 표시된 값은 스키마 예시를 위한 임시 자리값이며, 반드시 제로샷 PoC 및 실장비 시험 결과로 덮어써 확정한다.

### 7-2. 오류 코드 표

| 오류 코드 | 발생 조건 | 시스템 조치 | 화면 표시 원칙 |
| --- | --- | --- | --- |
| `ERR_NOT_FOUND` | 모든 배정 구역 탐색 완료, 확인된 후보 없음 | 미션 `NOT_FOUND` 전이, 탐지 `OFF` | 지정 구역에서 확인된 후보가 없음을 안내(유실물관리소 문의 경로 병기) |
| `ERR_PATH_BLOCKED` | 장애물·타 조 로봇으로 Nav2 재시도 한도 초과 | 로봇 정지(`R_BLOCKED`), 미션 `PAUSED_FAULT` | 차단 발생 로봇과 담당자 확인 필요 표시 |
| `ERR_COMM_LOST` | heartbeat 타임아웃 초과 | 안전 정지 명령 및 `R_COMM_LOST` 전이 | 마지막 수신 시간·로봇 ID 표시 |
| `ERR_DETECTOR_FAILURE` | 추론 예외·모델 응답 지연 초과 | 탐지 중지 및 `PAUSED_FAULT` | 담당자에게 모델/추론 노드 점검 안내 |
| `ERR_GUARD_VISIBILITY_LOST` | 현장 대기 중 `occlusion_alert_sec` 이상 미검출 | 현장 관찰 유지, 알림 이벤트 발행 | **가림·인식 실패 가능성 안내(도난 단정 금지)** |
| `ERR_LOCALIZATION_LOST` | AMCL 공분산 임계 초과 또는 pose 수신 이상 | 로봇 정지 및 `PAUSED_FAULT` | 담당자 위치 재설정 필요 표시 |

---

## 8. 단위 테스트 설계 목록 (`UT-01` ~ `UT-10`)

| UT ID | 대상 클래스 / 함수 | 입력 / 시나리오 | 기대 결과 | 관련 DD / SR |
| --- | --- | --- | --- | --- |
| `UT-01` | `ZoneAllocator.allocate` | `robot1`, `robot2` 2대 초기 위치 및 구역 4개 입력 | 두 로봇에 중복 없이 모든 웨이포인트가 전수 분배됨 | `DD-CLS-03` / `SR-03` |
| `UT-02` | `PromptNormalizer.normalize` | 한국어 입력(예: `"검은 가방"`) 전달 | `Grounding DINO` 영문 프롬프트 규약(예: `"black bag ."`)으로 정규화됨 | `DD-CLS-01` / `SR-01`, `SR-04` |
| `UT-03` | `CandidateFilter.update` | 연속 `N`프레임 중 `K`회 미만 검출 또는 BBox 흔들림 초과 | `None` 반환(후보 미확정); `K`회 이상 & 흔들림 이내 시 후보 반환 | `DD-CLS-02` / `SR-04`, `SR-NFR-02` |
| `UT-04` | `CandidateFilter.update` & `MissionStateMachine` | 거절 반경 내 좌표 재검출, 반경 밖 신규 검출 | 반경 내 무시, 반경 밖만 `WAITING_USER_CONFIRM` 전이 및 거절 시 `SEARCHING` 복귀 | `DD-CLS-02`, `DD-CLS-04` / `SR-05` |
| `UT-05` | `RoleSwitcher.assign_roles` | `finder_ns="robot1"` 및 `"robot2"` 각각 입력 | 발견 로봇이 `guard_robot`, 나머지 로봇이 `guide_robot`으로 대칭 배정됨 | `DD-CLS-04` / `SR-06`, `SR-07` |
| `UT-06` | `GuardMonitor.tick` | 미검출 시간이 `occlusion_alert_sec` 미만 후 재검출 | 타이머 리셋, `VISIBILITY_LOST` 미발행(오알림 방지) | `DD-CLS-05` / `SR-08` |
| `UT-07` | `GuardMonitor.tick` | 미검출 시간이 `occlusion_alert_sec` 이상 지속 | `ERR_GUARD_VISIBILITY_LOST` 1회 발행, 메시지에 도난 단정 표현 미포함 | `DD-CLS-05` / `SR-08` |
| `UT-08` | `NavClientWrapper.send_goal` | Nav2 모의 응답 `ABORTED` 연속 반환 | `nav_retry_limit` 회 대기 후 재시도, 초과 시 `ERR_PATH_BLOCKED` 및 `R_BLOCKED` | `DD-CLS-06` / `SR-09`, `SR-NFR-04` |
| `UT-09` | `HealthEvaluator.evaluate_health` | 특정 로봇 pose 타임스탬프가 `heartbeat_timeout_sec` 초과 | `comm_ok=false` 및 `ERR_COMM_LOST` 발행 | `DD-CLS-06` / `SR-09`, `SR-NFR-05` |
| `UT-10` | `GroundingDinoDetector` 어댑터 계약 | 제로샷 가중치 / 파인튜닝 가중치 설정 모의 반환형 검증 | 두 설정 모두 동일 `list[Detection]` 스키마(`bbox`, `label`, `score`) 반환 | `DD-CLS-01` / `SR-04` |
