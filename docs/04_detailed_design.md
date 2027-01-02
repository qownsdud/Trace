# 04. Detailed Design (DD / LLD) — TRACE

> `[상세 설계 기준선 — 폴더·IDL·흐름·SSOT 고정, 내부 구현 기술은 파트 담당자 자율]`  
> **문서 성격:** V-모델 4단계(Detailed Design) 기준 문서 — 대응 검증 단계: **Unit Testing (`UT-01` ~ `UT-10`)**  
> **상위 문서:** [03_high_level_design.md](./03_high_level_design.md)

---

## 1. 전체 저장소 및 ROS 2 폴더구조

```text
Trace/
├── docs/                                # V-모델 기준 문서 (01~04), 통합 실행 안내 (05)
├── experiments/                         # 시험 기준, 기록 도구, 실험 결과 (모든 파트)
│   ├── README.md
│   ├── traceability.md                  # 요구사항·시험 추적표
│   ├── criteria/                        # 파트별 시험 기준
│   ├── templates/                       # 기록 양식
│   ├── tools/                           # create_experiment.py, record_run.py, fix_pose.py
│   └── <실험명>/<실행ID>/               # 실험 결과
├── runtime/                             # Git ignore 대상 (런타임 생성물)
│   ├── snapshots/{mission_id}/          # 선택적 보조 보관용 후보 BBox JPEG 이미지
│   └── logs/                            # 시연·실험·오류 로그
└── ros2_ws/
    └── src/
        ├── trace_interfaces/            # [공통 계약] msg / srv / action (14종)
        │   ├── msg/
        │   │   ├── RobotPose.msg
        │   │   ├── DetectionEvent.msg
        │   │   ├── GuardAlert.msg
        │   │   ├── PerceptionStatus.msg
        │   │   ├── SystemHealth.msg
        │   │   └── MissionUiState.msg
        │   ├── srv/
        │   │   ├── SubmitLostItem.srv
        │   │   ├── ConfirmCandidate.srv
        │   │   ├── ConfirmDeparture.srv
        │   │   ├── ControlMission.srv
        │   │   ├── SetPerceptionMode.srv
        │   │   ├── NavControl.srv
        │   │   └── ValidatePath.srv
        │   └── action/
        │       └── ExecuteRoute.action
        ├── trace_bringup/               # [SSOT 설정 & 런치 — 공용 브링업 관제 PC 실행]
        │   ├── maps/                    # 공통 SLAM 맵 (map.yaml, map.pgm)
        │   ├── config/
        │   │   ├── zones.yaml           # 구역·웨이포인트·안전 도착점·대기 지점·도킹 전 위치
        │   │   ├── nav2.yaml            # Nav2·Costmap·RPP·Collision Monitor 설정
        │   │   ├── nav2_topdown.rviz    # 로봇별 RViz 화면 설정
        │   │   ├── coverage_params.yaml # 커버리지 탐색 설정 (파트 1 시험)
        │   │   ├── replan_2hz_smooth.xml # Nav2 행동 트리
        │   │   └── trace_params.yaml    # 전체 노드 파라미터 단일 원본
        │   ├── scripts/
        │   │   └── wait_initial_pose.py # 초기 위치를 받을 때까지 Nav2 시작을 미룸
        │   └── launch/
        │       ├── robot_nav_stack.launch.py # 로봇별 위치 추정 → Nav2
        │       ├── robots_bringup.launch.py  # 로봇별 주행 노드
        │       └── central_system.launch.py
        ├── trace_navigation/            # [파트 1] MOD-04 Nav2 래핑 액션 서버 (PC A·PC B 분산 실행)
        │   ├── trace_navigation/
        │   │   ├── coverage_coordinator_node.py # 커버리지 탐색 (파트 1 시험, 관제와 별개)
        │   │   ├── coverage_grid.py
        │   │   ├── nav_client_wrapper.py
        │   │   ├── navigation_node.py
        │   │   ├── part1_integration_runner.py # 파트 1 통합 시험 도구
        │   │   ├── path_validator.py
        │   │   ├── pose_bridge.py
        │   │   └── route_executor.py
        │   └── test/
        ├── trace_perception/            # [파트 2] MOD-03 탐지·필터·가림 감시
        │   ├── weights/                 # Git LFS 또는 외부 경로 지정
        │   ├── trace_perception/
        │   │   ├── prompt_normalizer.py # OPUS-MT 한→영 검색어 변환
        │   │   ├── detector_base.py
        │   │   ├── yoloe_detector.py    # YOLOE-26n/26s 어댑터
        │   │   ├── candidate_filter.py
        │   │   ├── guard_monitor.py
        │   │   └── perception_node.py
        │   └── test/
        ├── trace_coordinator/           # [파트 3] MOD-02 미션/로봇 FSM 단일 SSOT
        │   ├── trace_coordinator/
        │   │   ├── zone_loader.py       # zones.yaml 읽기, 구역 배정
        │   │   └── coordinator_node.py  # 상태 전이, 역할 전환, 통신
        │   └── test/
        ├── trace_monitor/               # [파트 3] MOD-05 건전성·타임아웃 감시
        │   ├── trace_monitor/
        │   │   ├── health_evaluator.py
        │   │   └── health_monitor_node.py
        │   └── test/
        ├── trace_fakes/                 # [파트 3] 시험용 가짜 주행·비전 노드
        │   ├── resource/                # 시험용 그림
        │   ├── trace_fakes/
        │   │   ├── common.py
        │   │   ├── fake_navigation_node.py
        │   │   └── fake_perception_node.py
        │   └── test/
        ├── trace_storage/               # [파트 3] 순찰 관측·미해결 요청 SQLite 라이브러리
        │   ├── trace_storage/
        │   │   ├── schema.sql
        │   │   └── store.py             # PatrolStore
        │   └── test/
        └── trace_ui/                    # [파트 3] MOD-01 backend · frontend
            ├── backend/
            │   ├── main.py              # FastAPI 서버 (REST/WS)
            │   ├── ros_bridge.py        # ROS 2 연결 (ROS_MODE=real)
            │   ├── fixture.py           # 가상 관제 (ROS_MODE=mock)
            │   ├── contract.py, route.py, store.py, accounts.py
            │   └── schema.sql, seed.sql
            └── frontend/
                └── src/
                    ├── api/             # REST/WS 클라이언트 (Mock 전환 가능)
                    └── pages/
                        ├── UserView.*   # 이용객 화면 (요청, 후보 확인, 상태)
                        ├── StaffView.*  # 공항 직원 화면 (유실물, 신고)
                        └── AdminView.*  # 로봇 관리자 화면 (위치, 장애, 재개·중단·종료)
```

### 1-1. 패키지별 수정 권한(Git 충돌 방지) 및 담당자 자율 범위

| 파트 (인원) | 쓰기 권한 패키지 | 공통 변경 협의 대상 | 담당자 기술 자율 영역 |
| --- | --- | --- | --- |
| 파트 1 (3명) | `trace_navigation/`, `trace_bringup/maps/`, `trace_bringup/config/zones.yaml`, `robots_bringup.launch.py` | `ExecuteRoute.action`, `NavControl.srv`, `ValidatePath.srv`, `RobotPose.msg`, `trace_params.yaml` | DDS 설정(Discovery Server 등), SLAM/AMCL/Nav2 파라미터, `local_costmap` 복구 플러그인 |
| 파트 2 (3명) | `trace_perception/` | `DetectionEvent.msg`, `GuardAlert.msg`, `PerceptionStatus.msg`, `SetPerceptionMode.srv`, `trace_params.yaml` | OPUS-MT 한→영 변환, `YOLOE-26n/26s` 추론 및 조건부 파인튜닝, 6중 후보 검증, Depth 3D 역투영 방식 |
| 파트 3 (3명) | `trace_coordinator/`, `trace_monitor/`, `trace_ui/`, `trace_interfaces/`, `trace_fakes/`, `trace_storage/`, `trace_bringup/launch/central_system.launch.py`, `trace_bringup/config/trace_params.yaml` | 전체 IDL 변경 PR 리뷰·머지 관리 | 웹 백엔드·프론트엔드 프레임워크(FastAPI/React 등), FSM 내부 구조, UI 디자인 시스템, 로그 저장 포맷 |

`experiments/`는 모든 파트가 함께 쓰며, 각자 자기 실험 폴더만 수정합니다.

> **실행 위치 원칙:** 공용 `trace_bringup` 런치/노드와 중앙 4개 노드(`gateway`, `coordinator`, `perception`, `health_monitor`)는 **관제 PC(Central PC)**에서 실행한다. 파트 1의 `/robot1/trace_navigation_node`(+ `/robot1` AMCL·Nav2)는 **PC A**, `/robot2/trace_navigation_node`(+ `/robot2` AMCL·Nav2)는 **PC B**에서 대칭 분산 실행하며, `trace_interfaces` 14종 계약은 변경하지 않는다.

---

## 2. ROS 2 커스텀 인터페이스 상세 스키마 (`trace_interfaces` — 14종)

표준 ROS 2 IDL 유효 타입만 사용하며, 실제 원본 파일은 `ros2_ws/src/trace_interfaces/{msg,srv,action}/` 및 [trace_interfaces/README.md](../ros2_ws/src/trace_interfaces/README.md) 와 1:1 일치한다.

### 2-1. Messages (`msg/` — 6종)

- **`RobotPose.msg`** (`/robot{1,2}/robot_pose`, 10~20Hz): `TF(map -> base_link)`(AMCL 보정 + 실시간 Odom 결합) 기반 실시간 공통 지도 좌표(`robot_id`, `map_pose`, `zone_id`, `is_localized`, `position_covariance`)
- **`DetectionEvent.msg`** (`/robot{1,2}/perception/detections`): 6중 검증 통과 후보(`robot_id`, `mission_id`, `candidate_id`, `mode`, `label`, `confidence`, `object_pose`, `zone_id`, `CompressedImage snapshot_jpeg`)
- **`GuardAlert.msg`** (`/robot{1,2}/perception/guard_alert`): GUARD 5초 초과 미확인 경보(`robot_id`, `mission_id`, `is_missing`, `missing_duration_sec`, `reason`)
- **`PerceptionStatus.msg`** (`/robot{1,2}/perception/status`, 1Hz): 비전 생존·추론 감시(`robot_id`, `mode`, `last_frame_stamp`, `last_infer_stamp`, `error_code`)
- **`SystemHealth.msg`** (`/system/health_status`): 로봇별 및 전체(`robot_id=""`) 건전성 상태(`SEVERITY_OK/WARN/CRITICAL/UNKNOWN`, `robot_id`, `is_ready`, `fault_module`, `error_code`, `fault_since`, `last_seen_sec`, `recoverable`, `message`)
- **`MissionUiState.msg`** (`/mission/ui_state`, `TRANSIENT_LOCAL`): UI 실시간 상태(`mission_id`, `fc_stage`, `robot1_role`, `robot2_role`, `robot1_pose`, `robot2_pose`, `has_pending_candidate`, `pending_candidate`, `waiting_departure_confirm`, `guard_missing`, `mission_result(RESULT_NONE=0/COMPLETED=1/NOT_FOUND=2/ABORTED=3)`, `blocked_retry_count`, `status_message`)

### 2-2. Services (`srv/` — 7종)

- **`SubmitLostItem.srv`** (`/ui/submit_request`): 단일 분실물(1개) `report_id`(DB `reports` FK), 외형(`item_type`, `color`, `features`), `selected_zones`, `selected_points`, `user_wait_pose` 제출 → `accepted`, `mission_id`
- **`ConfirmCandidate.srv`** (`/ui/confirm_candidate`): `mission_id`, `candidate_id`, `accept` (`true`=맞아요 / `false`=아니요) → `processed`
- **`ConfirmDeparture.srv`** (`/ui/confirm_departure`): `mission_id`, `confirmed` → `started`
- **`ControlMission.srv`** (`/ui/control_mission`): 직원 UI → 관제 미션 제어(`CMD_RESUME=0`, `CMD_ABORT=1`, `CMD_FINISH=2`)
- **`SetPerceptionMode.srv`** (`/robot{1,2}/set_perception_mode`): 6모드 확정 (`MODE_IDLE=0`, `MODE_PATROL=1`, `MODE_PATROL_PLUS_RESEARCH=2`, `MODE_ACTIVE_SEARCH=3`, `MODE_SPOT_VERIFY=4`, `MODE_GUARD=5` 통일 확정), `raw_query_ko`, `text_prompts`, `active_zones`, `rejected_points`, `target_point`
- **`NavControl.srv`** (`/robot{1,2}/nav_control`): 관제 → 주행 정지 제어 일원화(`CMD_PAUSE=0`, `CMD_RESUME=1`, `CMD_STOP=2`)
- **`ValidatePath.srv`** (`/navigation/validate_path`): 사용자 선택 좌표 `raw_points` → Costmap 유효 `valid_waypoints` 변환

### 2-3. Actions (`action/` — 1종)

- **`ExecuteRoute.action`** (`/robot{1,2}/execute_route`): Goal(`TASK_PATROL=0 / TASK_SEARCH=1 / TASK_SPOT_VERIFY=2 / TASK_GUIDE_PICKUP=3 / TASK_GUIDE_ESCORT=4 / TASK_RETURN_DOCK=5(도크 복귀 확정)`, `waypoints`, `zone_ids`) → Result(`STATUS_COMPLETED/CANCELED/BLOCKED/FAILED`, `verified_zones`, `unverified_zones`) + Feedback(`progress`)
  *(참고: 과거 순찰 기록 `observations` 및 `found_items` 조회는 관제 노드가 로컬 SQLite DB를 직접 `SELECT` 조회하므로 별도 DB 조회 Action을 두지 않는다)*

---

## 3. 엔드투엔드 코드 및 데이터 실행 흐름 (`Phase 0` ~ `Phase 4`)

### Phase 0: `Boot → IDLE / PATROL`
1. **관제 PC(Central PC)**에서 `trace_bringup`(`central_system.launch.py` 등 공용 브링업)을 실행해 `trace_params.yaml`, `zones.yaml`을 중앙 노드(`/trace_gateway_node`, `/trace_coordinator_node`, `/trace_perception_node`, 선택 옵션 `/trace_health_monitor_node`)에 주입한다.
2. **파트 1 PC A(`/robot1`)·PC B(`/robot2`)**에서는 각 로봇 전담 AMCL·Nav2 스택과 `/robot{1,2}/trace_navigation_node`를 분산 기동한다(`trace_params.yaml`·`zones.yaml`·`nav2.yaml` 로드). 전역 `/navigation/validate_path` 중복 등록을 막기 위해 PC A는 `enable_path_validator:=true`, PC B는 `enable_path_validator:=false`(대기, PC A 장애 시 `true` 전환 가능)로 실행한다.
3. **준비 상태(`READY`) 확인 (모니터링 노드 옵션화):** 기본 구성(`use_health_monitor: false`)에서는 `/trace_coordinator_node`가 두 로봇의 `/robot{1,2}/robot_pose`(`is_localized=true`)와 `/robot{1,2}/perception/status` 수신 여부를 직접 확인해 자체적으로 `READY`를 판정한다. 선택 모듈인 `/trace_health_monitor_node`가 함께 구동될 때(`use_health_monitor: true`)는 `/system/health_status` (`SystemHealth.msg`, `robot_id=""`의 `is_ready`)도 함께 반영한다.
4. `/trace_coordinator_node`가 초기 `MissionUiState.msg`를 `/mission/ui_state`(`TRANSIENT_LOCAL`)로 발행하며, 대기 중에는 1시간 주기 정기 순찰(`FC-02`: `SetPerceptionMode(MODE_PATROL)` + `ExecuteRoute(TASK_PATROL)`)을 수행해 관측 DB를 축적한다.
5. 브라우저 UI는 기동 시 `GET /api/zones`로 구역 정보를 로드하고 `WS /ws/status`로 초기 상태 스냅샷을 수신한다.

#### 정기 순찰 실행 조건

- 관제를 켠 뒤 `patrol_interval_sec`가 지나면 순찰 기한이 됩니다. 순찰이 끝나거나 정지를 요청한 때부터 다음 주기를 셉니다. 기한이 되어도 신고 미션, 도크 복귀, 정지 확인 또는 이전 Goal 응답이 남아 있으면 대기합니다. 두 로봇의 위치·위치 추정·비전 신호와 서비스·액션 서버가 모두 준비되어야 출발합니다. Monitor를 켰다면 준비 여부와 중대 장애도 확인합니다.
- `zones.yaml`의 구역 순서를 두 로봇에 교대로 배정하고 각 구역의 `search_waypoints`를 재사용합니다. 배정된 로봇의 `MODE_PATROL` 적용을 확인한 뒤 `TASK_PATROL`을 한 번 보냅니다. 순찰 중 `mission_id`는 빈 값이며 관제 상태는 `FC-02`, 배정된 로봇의 역할은 `ROLE_PATROL`입니다.
- 현재 순찰에서 배정된 로봇의 `MODE_PATROL` 이벤트만 `PatrolStore.record_observation()`으로 기록합니다. 지도 좌표와 배정 구역을 확인하고 `candidate_id`로 재전송을 걸러냅니다. 비전과 관제의 시계는 같은 ROS 시간 기준을 사용해야 이전 순찰 시각의 관측을 제외할 수 있습니다.
- 유효한 신고가 들어오면 순찰 토큰을 무효화하고 비전을 대기로 돌리며 두 로봇에 `CMD_STOP`을 보냅니다. 정지 확인과 겹쳐 순찰 Goal이 늦게 수락되면 취소한 뒤 양쪽 STOP을 다시 확인합니다. 정지하고 준비 상태를 확인한 뒤 기존 FC-03 조회 및 현장 재확인 또는 FC-04 일반 탐색으로 이어갑니다.
- 주행 결과가 실패·차단·취소이거나, 신호 장애·비전 모드 거절·응답 시간 초과가 발생하면 두 로봇을 정지시킵니다. 정지를 확인할 수 없으면 새 이동을 보류합니다. 이때 활성 신고가 없으면 빈 미션 ID의 `CMD_ABORT`로 정지를 재확인할 수 있습니다.

### Phase 1: `IDLE / PATROL → DB 조회 → SEARCHING`
1. `UserView`가 `POST /api/missions`를 호출하면 `/trace_gateway_node`가 `/ui/submit_request` (`SubmitLostItem.srv`)를 호출하고, `/trace_coordinator_node`가 `MissionSession`을 생성한다(SSOT).
2. `FC-03` 과거 관측·습득물 기록 우선 조회 (관제 로컬 SQLite 직접 조회): `/trace_coordinator_node`가 로컬 SQLite DB(`observations`, `found_items`)를 직접 `SELECT` 조회해 `(map_x, map_y, zone_id, image_uri)` 후보가 존재하면 가까운 로봇 1대에 `SetPerceptionMode(MODE_SPOT_VERIFY, target_point=...)` + `ExecuteRoute(TASK_SPOT_VERIFY)`를 지시해 현장 재확인으로 진입한다.
3. 실시간 탐색으로 진입할 경우, 사용자가 지도 위에 직접 좌표를 찍었다면 `/navigation/validate_path` (`ValidatePath.srv`)로 Costmap 기준 유효 웨이포인트로 검증·보정한다.
4. `split_zones_in_order()`로 사용자가 선택한 이동 순서(`selected_zones`/`selected_points`) 기준 비중복 웨이포인트 큐를 `/robot1`, `/robot2`에 배정한다.
5. 양쪽 로봇에 `/robot{1,2}/set_perception_mode` (`SetPerceptionMode.srv`, `MODE_ACTIVE_SEARCH`, `raw_query_ko`, `text_prompts`, `active_zones`, `rejected_points=[]`)를 호출한 뒤, `/robot{1,2}/execute_route` (`ExecuteRoute.action`, `TASK_SEARCH`) Goal을 비동기로 전송한다. 비전 노드는 `raw_query_ko`를 OPUS-MT(단어표 병용)로 영문 검색어로 변환해 추론에 사용한다.
6. **1단계 지정 경로 미발견 → 2단계 전체 탐색(Full Search) 자동 전환:** 사용자가 지정한 이동 순서 웨이포인트를 모두 방문했는데도 후보를 찾지 못하면 바로 종료하지 않고 `zones.yaml`의 미방문 잔여 전체 구역을 두 로봇에 비중복 분배해 2단계 전체 탐색(`ExecuteRoute(TASK_SEARCH)`)을 자동 수행한다.
7. **최종 미발견(`NOT_FOUND`) 및 전화번호 접수 후 종료:** 전체 구역 탐색까지 모두 완료했으나 확인된 후보가 없으면 탐지를 `MODE_IDLE`로 내리고 `NOT_FOUND`(`ERR_NOT_FOUND`)로 전이하며, UI에 이용객 전화번호 입력 화면을 표시해 연락처(`report_contacts`)와 미발견 이력을 저장한 뒤 미션을 종료한다.

### Phase 2: `SEARCHING → WAITING_USER_CONFIRM`
1. `/trace_perception_node`가 각 로봇 전방 RGB-D 압축 영상과 최신 `/robot{1,2}/robot_pose` (`RobotPose.msg`)를 짝지어 `YoloeDetector.detect()`를 실행한다.
2. `CandidateFilter.update()`가 6중 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇·`rejected_points` 제외)을 통과시키면 후보를 확정한다.
3. 가장 선명한 후보 JPEG 1장을 `DetectionEvent.msg`의 `snapshot_jpeg` (`CompressedImage`) 필드에 담아 `/robot{1,2}/perception/detections`로 발행한다(보조 기록이 필요할 때만 `runtime/snapshots/`에 저장).
4. `/trace_coordinator_node`는 즉시 양쪽 로봇에 `/robot{1,2}/nav_control` (`NavControl.srv`, `CMD_PAUSE`)를 호출(발견 로봇 `R_HOLD_CANDIDATE`, 타 로봇 `R_STOPPED` — 동시 팝업 차단)하고 `SetPerceptionMode(MODE_IDLE)`로 전환한다.
5. `MissionUiState`(`has_pending_candidate=true`, `pending_candidate=...`, `fc_stage="FC-06"`)를 발행하면 UI에 스냅샷 확인 팝업이 열린다.

### Phase 3-A: `REJECT (60cm 블락 + 일반 분실물 기록) → SEARCHING`
1. 이용객 `아니요` 클릭 → `POST /api/candidates/{id}/decision` → `/ui/confirm_candidate` (`ConfirmCandidate.srv`, `accept=false`).
2. `/trace_coordinator_node`가 비전의 Depth 값과 주행의 Odom·AMCL 결합 위치(`RobotPose`)로 산출된 `pending_candidate.object_pose`를 **`MissionSession.rejected_points`에 추가(반경 60cm 재알림 차단)**하고, 동시에 **해당 물품의 좌표·구역·물품명·사진을 TRACE DB `found_items`(일반 분실물, `source=ROBOT`)에 기록 저장**한다 *(저장된 기록은 직원 화면 `유실물 현황`에 즉시 표시되며, 추후 다른 이용객이 동일 물품을 신고할 때 `FC-03` 로컬 DB 우선 조회 대상으로 활용된다)*.
3. 경로가 남은 로봇마다 `CMD_PAUSE` 성공 응답을 확인한 뒤 `/robot{1,2}/nav_control`(`CMD_RESUME`)을 호출해 일시정지된 `ExecuteRoute`의 현재 웨이포인트 인덱스(`current_waypoint_index`)부터 이어서 탐색을 재개한다. `CMD_RESUME` 성공 응답을 받은 로봇에만 최신 `rejected_points`를 실어 `SetPerceptionMode(MODE_ACTIVE_SEARCH)`를 재호출하고, 모든 로봇의 재개를 확인한 뒤 `SEARCHING`으로 전이한다. 확인 중에는 `WAITING_USER_CONFIRM`(`FC-06`, 후보 팝업 없음)을 유지한다.

### Phase 3-B: `ACCEPT → ROLE_SWITCHING → GUIDING_AND_GUARDING → ARRIVED_HANDOFF`
1. 이용객 `맞아요` 클릭 → `/ui/confirm_candidate` (`ConfirmCandidate.srv`, `accept=true`). (`require_staff_approval=true` 실공항 확장 설정 시 직원 승인 게이트 통과 전까지 대기)
2. 발견 로봇을 기준으로 `(guard_robot, guide_robot)`을 대칭 배정한다.
3. `guard_robot`에 `SetPerceptionMode(MODE_GUARD, target_point=object_pose)`를 호출해 현장 관찰을 시작한다. `GuardMonitor.tick()`이 미검출 `>= occlusion_alert_sec`(초기 기준 5초, TBD)를 감지하면 `/robot{1,2}/perception/guard_alert` (`GuardAlert.msg`, `is_missing=true`)를 발행하며, 이는 **안내를 중단하지 않고 도난 단정 없는 확인 불가 알림만 전달**한다.
4. `guide_robot`에 `SetPerceptionMode(MODE_IDLE)` 후 `/robot{1,2}/execute_route` (`TASK_GUIDE_PICKUP`, `user_wait_pose`)를 전송한다.
5. 대기 지점 도착 시 `MissionUiState(waiting_departure_confirm=true, fc_stage="FC-07")`를 발행하고, `/ui/confirm_departure` (`ConfirmDeparture.srv`, `confirmed=true`) 수신 후 `ExecuteRoute(TASK_GUIDE_ESCORT)`(발견 구역 `safe_arrival_pose`)를 전송한다.
6. 도착 시 `ARRIVED_HANDOFF`로 전이하고 실제 공항 기준 직원 확인·인계 연계 문구를 표시한다.

### Phase 4: `Path Blocked (도크 복귀 후 실패·자동 대기) & Fault → PAUSED_FAULT → RESUME / ABORT / FINISH`
1. **길 막힘(`STATUS_BLOCKED` / `STATUS_FAILED`) → 타 로봇 이동 취소 · 도크 복귀 후 실패 및 자동 `IDLE` 복귀 (`[다시 찾기]` 최대 3회 제한):** `/robot{1,2}/trace_navigation_node`가 재시도 한도 초과 후 `ExecuteRoute` Result로 `STATUS_BLOCKED`(`unverified_zones` 포함) 또는 `STATUS_FAILED`를 반환하면, 코디네이터는 **다른 로봇의 진행 중 이동도 먼저 취소(`CMD_STOP` / Goal Cancel)**하고 전체 탐지를 `SetPerceptionMode(MODE_IDLE)`로 해제한 뒤 두 로봇을 `zones.yaml`의 충전기 앞 대기 위치(`dock_approach_poses`)로 복귀 주행시킨다 *(복귀 명령은 `ExecuteRoute(TASK_RETURN_DOCK=5)`로 확정, 복귀 중 `MissionUiState.status_message`로 안내, 복귀 경로도 막힌 경우 현 위치 즉시 정지)*. 두 로봇 복귀 완료 시 실패(`ABORTED`)를 기록하고 **직원 `CMD_FINISH` 없이 자동 `IDLE`로 전환**한다.
   - **누적 길 막힘 `[다시 찾기]` 횟수 `< max_path_blocked_retries`(최대 3회):** `"경로가 막혀 대기 위치로 복귀했습니다. 다시 찾아보시겠습니까?"`를 안내하고 이용자가 `[다시 찾기]`(`SubmitLostItem` 새 신고)로 재탐색할 수 있게 한다.
   - **3회 초과 시:** `[다시 찾기]` 버튼을 비활성화하고 `"경로 차단이 반복되어 탐색을 중단합니다. 전화번호를 남기거나 직원에게 문의해 주세요."` 안내 후 종료(`IDLE`)한다.
2. **통신·위치·비전 중대 장애(`PAUSED_FAULT`) 진입:** `RobotPose`·`PerceptionStatus` 수신 타임아웃(또는 `use_health_monitor=true` 시 `SystemHealth.severity == SEVERITY_CRITICAL`)이 감지되면 장애 직전 활성 상태(`prev_state`: `SEARCHING` / `WAITING_USER_CONFIRM` / `ROLE_SWITCHING` / `GUIDING_AND_GUARDING`)를 저장한 뒤 양쪽 `/robot{1,2}/nav_control` (`CMD_STOP`) 및 활성 Goal Cancel을 수행하고 `PAUSED_FAULT`로 전이한다.
3. **장애 복구 재개 또는 종료(`/ui/control_mission`, `ControlMission.srv`):** 담당자 조치 후 `CMD_RESUME` 수신 시 저장된 **`prev_state`로 복귀**(`SEARCHING`: 미확인 구역 `unverified_zones`부터 재탐색, `WAITING_USER_CONFIRM`: 대기 중이던 후보 확인 팝업 유지, `ROLE_SWITCHING` / `GUIDING_AND_GUARDING`: 해당 안내 Goal 재전송)하며, `CMD_ABORT` 수신 시 전체 탐지 `MODE_IDLE` 및 정지 후 `ABORTED`로, `CMD_FINISH` 수신 시 미션을 정리하고 `IDLE`로 복귀한다.

---

## 4. 핵심 클래스 및 시그니처 명세 (`DD-CLS-01` ~ `DD-CLS-06`)

| ID | 패키지 / 클래스 | 주요 메서드 시그니처 | 역할 |
| --- | --- | --- | --- |
| `DD-CLS-01` | `trace_perception` / `PromptNormalizer`, `DetectorBase` (`YoloeDetector`) | `normalize(query_ko) -> list[str]`, `load(weights_cfg) -> None`, `detect(image_bgr, text_prompts) -> list[Detection]` | OPUS-MT(단어표 병용) 한→영 검색어 변환 및 `YOLOE-26n/26s` 제로샷/조건부 파인튜닝 가중치를 동일 반환형(`bbox`, `label`, `confidence`)으로 추상화 |
| `DD-CLS-02` | `trace_perception` / `CandidateFilter` | `update(robot_id, detections, robot_pose, rejected_points) -> Detection \| None`, `reset(robot_id) -> None` | 6중 후보 검증(5장 중 3장, 거리·크기·벽 너머·타 로봇·거절 좌표 반경 억제) 및 가장 선명한 JPEG 1장 선택 |
| `DD-CLS-03` | `trace_coordinator` / `zone_loader.py` *(설계 이름 `ZoneAllocator`)* | `split_zones_in_order(selected_zones, valid_zone_order, robots) -> dict[str, list[str]]` | 신고 순서를 유지하며 터틀봇 2대(`/robot1`, `/robot2`)에 구역을 중복 없이 번갈아 분배 |
| `DD-CLS-04` | `trace_coordinator` / `TraceCoordinatorNode` *(설계 이름 `MissionStateMachine`, `RoleSwitcher`를 한 클래스로 구현)* | `_srv_submit`, `_on_detection`, `_srv_confirm_candidate`, `_srv_confirm_departure`, `_on_route_result`, `_srv_control_mission` | 미션·로봇 FSM 전이 관리, 동시 팝업 방지(`NavControl.CMD_PAUSE`), 발견 로봇 무관 2대 대칭 역할 배정 |
| `DD-CLS-05` | `trace_perception` / `GuardMonitor` | `start_guard(robot_id, target_point) -> None`, `tick(now_sec, has_detection) -> GuardAlert \| None` | 현장 관찰 중 일시 가림 디바운싱 및 도난 단정 없는 `GuardAlert` 이벤트 생성 |
| `DD-CLS-06` | `trace_navigation` / `NavClientWrapper`, `trace_monitor` / `HealthEvaluator` | `send_goal(robot_id, pose) -> GoalResult`, `handle_nav_control(cmd) -> bool`, `evaluate_health(now_sec) -> list[SystemHealth]` | `ExecuteRoute`/`NavControl` 기반 Nav2 `ABORTED` 대기·재시도·차단 정규화 및 `RobotPose`/`PerceptionStatus`(1Hz) 타임아웃·공분산 감시 |

---

## 5. 상태 머신 (FSM) 설계

### 5-1. 미션 FSM 다이어그램

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCHING: SubmitLostItem
    SEARCHING --> WAITING_USER_CONFIRM: DetectionEvent
    SEARCHING --> SEARCHING: 지정 구역 미발견 시 2단계 전체 탐색(Full Search) 자동 전환
    SEARCHING --> NOT_FOUND: 전체 구역 탐색 완료(미발견 · 전화번호 접수 후 종료)
    WAITING_USER_CONFIRM --> SEARCHING: ConfirmCandidate(accept=false)
    WAITING_USER_CONFIRM --> ROLE_SWITCHING: ConfirmCandidate(accept=true)
    ROLE_SWITCHING --> GUIDING_AND_GUARDING: ConfirmDeparture(confirmed=true)
    GUIDING_AND_GUARDING --> ARRIVED_HANDOFF: guide_arrived_safe_pose
    ARRIVED_HANDOFF --> IDLE: ControlMission(CMD_FINISH)
    NOT_FOUND --> IDLE: ControlMission(CMD_FINISH)
    SEARCHING --> ABORTED: path_blocked (타 로봇 취소·도크 복귀 후 실패)
    ROLE_SWITCHING --> ABORTED: path_blocked (타 로봇 취소·도크 복귀 후 실패)
    GUIDING_AND_GUARDING --> ABORTED: path_blocked (타 로봇 취소·도크 복귀 후 실패)
    SEARCHING --> PAUSED_FAULT: fault_detected (prev_state 저장)
    WAITING_USER_CONFIRM --> PAUSED_FAULT: fault_detected (prev_state 저장)
    ROLE_SWITCHING --> PAUSED_FAULT: fault_detected (prev_state 저장)
    GUIDING_AND_GUARDING --> PAUSED_FAULT: fault_detected (prev_state 저장)
    PAUSED_FAULT --> SEARCHING: CMD_RESUME (prev=SEARCHING, 미확인 구역부터)
    PAUSED_FAULT --> WAITING_USER_CONFIRM: CMD_RESUME (prev=WAITING_USER_CONFIRM, 후보 팝업 유지)
    PAUSED_FAULT --> ROLE_SWITCHING: CMD_RESUME (prev=ROLE_SWITCHING)
    PAUSED_FAULT --> GUIDING_AND_GUARDING: CMD_RESUME (prev=GUIDING)
    PAUSED_FAULT --> ABORTED: ControlMission(CMD_ABORT)
    ABORTED --> IDLE: 두 로봇 도크 복귀 완료(자동) / ControlMission(CMD_FINISH)
```

- **동시 팝업 충돌 방지 정책:** 한 로봇이 후보를 발견해 `WAITING_USER_CONFIRM`에 진입하면 `/robot{1,2}/nav_control`(`CMD_PAUSE`)로 발견 로봇(`R_HOLD_CANDIDATE`)과 타 로봇(`R_STOPPED`)을 모두 정지·대기시켜 팝업 경합을 막는다. `ConfirmCandidate(accept=false)` 수신 시 양쪽 탐색을 재개한다. `CMD_PAUSE`나 `CMD_RESUME`이 실패하면 정지를 한 번 다시 확인하고, 또 실패하거나 `stop_response_timeout_sec` 안에 응답이 없으면 양쪽에 `CMD_STOP`을 보내고 `PAUSED_FAULT`로 전이한다.
- **실공항 확장 정책:** `require_staff_approval=true` 설정 시 `ConfirmCandidate(accept=true)` 이후 별도 직원 승인 게이트 통과 전까지 `ROLE_SWITCHING` 진입을 보류한다.

### 5-2. 미션 FSM 상태 전이표

| 현재 상태 | 이벤트 / 조건 | 내부 수행 동작 | 다음 상태 | 단위 테스트 (UT) |
| --- | --- | --- | --- | --- |
| `IDLE` | `SubmitLostItem` | `split_zones_in_order()`, `SetPerceptionMode(MODE_ACTIVE_SEARCH)`, 양쪽 `ExecuteRoute(TASK_SEARCH)` 전송 | `SEARCHING` | `UT-01` |
| `SEARCHING` | `DetectionEvent` | 양쪽 `NavControl(CMD_PAUSE)`, `SetPerceptionMode(MODE_IDLE)`, `MissionUiState(has_pending_candidate=true)` 발행 | `WAITING_USER_CONFIRM` | `UT-03`, `UT-04` |
| `SEARCHING` | `selected_waypoints_done` (1단계 지정 장소 미발견) | `zones.yaml`의 미방문 잔여 전체 구역을 R1·R2에 비중복 분할해 **2단계 전체 탐색(`ExecuteRoute(TASK_SEARCH)`) 자동 전환** | `SEARCHING` *(전체 탐색)* | `UT-01`, `UT-04` |
| `SEARCHING` | `all_full_zones_done` (2단계 전체 탐색 완료, 후보 없음) | 양쪽 `SetPerceptionMode(MODE_IDLE)`, `ERR_NOT_FOUND` 기록, UI에 **이용객 전화번호 입력 요청 → `report_contacts` 저장 후 종료** | `NOT_FOUND` | `UT-04` |
| `WAITING_USER_CONFIRM` | `ConfirmCandidate(accept=false)` | Depth+RobotPose(Odom+AMCL) 기반 `object_pose`를 `rejected_points`(60cm 블락)에 추가 + **일반 분실물(`found_items`)로 DB 자동 저장**, `CMD_PAUSE` 성공 확인 후 `NavControl(CMD_RESUME)` 재개, 재개 확인 후 최신 목록 포함 `MODE_ACTIVE_SEARCH` 재호출 | `SEARCHING` *(모든 로봇의 재개 확인 후)* | `UT-04` |
| `WAITING_USER_CONFIRM` | `ConfirmCandidate(accept=true)` (+ 승인 통과) | `RoleSwitcher.assign_roles()`, 발견 로봇 `MODE_GUARD`, 안내 로봇 `ExecuteRoute(TASK_GUIDE_PICKUP)` | `ROLE_SWITCHING` | `UT-05` |
| `ROLE_SWITCHING` | `reached_user` & `ConfirmDeparture(confirmed=true)` | 안내 로봇 `ExecuteRoute(TASK_GUIDE_ESCORT)` 전송 | `GUIDING_AND_GUARDING` | `UT-05` |
| `GUIDING_AND_GUARDING` | `guide_arrived_safe_pose` | 안내 완료 알림(직원 확인·인계 연계 문구 병기) | `ARRIVED_HANDOFF` | `UT-05` |
| `GUIDING_AND_GUARDING` | `GuardAlert(is_missing=true)` | 상태 유지(안내 중단 안 함), `ERR_GUARD_VISIBILITY_LOST` 알림 발행 | `GUIDING_AND_GUARDING` | `UT-06`, `UT-07` |
| `SEARCHING` / `ROLE_SWITCHING` / `GUIDING_AND_GUARDING` | `ExecuteRoute.STATUS_BLOCKED` / `FAILED` (재시도 초과) | `unverified_zones` 기록, **다른 로봇의 진행 중 이동도 먼저 취소(`CMD_STOP`/Goal Cancel)**, 전체 탐지 `MODE_IDLE`, 두 로봇을 `dock_approach_poses`로 도크 복귀(`TASK_RETURN_DOCK=5` 확정, 복귀 중 `status_message` 안내, 불가 시 현 위치 정지) → 실패 기록 후 **자동 `IDLE` 복귀** (`blocked_retry_count < 3`이면 `[다시 찾기]` 새 신고 허용, **3회 초과 시 `[다시 찾기]` 차단 및 전화번호·직원 문의 안내**) | `ABORTED` → `IDLE` *(자동)* | `UT-08` |
| 임의 활성 상태 | `fault_detected` (`RobotPose`/`PerceptionStatus` 타임아웃 또는 `SystemHealth.SEVERITY_CRITICAL`) | 현재 활성 상태를 `prev_state`에 저장, 양쪽 `NavControl(CMD_STOP)` / 활성 Goal Cancel, 담당자 화면에 `error_code` 발행 | `PAUSED_FAULT` | `UT-08`, `UT-09` |
| `PAUSED_FAULT` | `ControlMission(CMD_RESUME)` / `CMD_ABORT` | `CMD_RESUME`: 저장된 **`prev_state`로 복귀**(`SEARCHING`: 미확인 구역 `unverified_zones`부터 재탐색, **`WAITING_USER_CONFIRM`: 대기 중이던 후보 확인 팝업(`pending_candidate`) 재표시**, `ROLE_SWITCHING`/`GUIDING_AND_GUARDING`: 해당 안내 Goal 재전송) / `CMD_ABORT`: 탐지 `MODE_IDLE` 및 중단 | `prev_state` / `ABORTED` | `UT-09` |
| `ARRIVED_HANDOFF` / `NOT_FOUND` / `ABORTED` | `ControlMission(CMD_FINISH)` *(경로 차단 실패는 두 로봇 도크 복귀 완료 시 자동 전환)* | 미션 정리 및 `MissionUiState` 초기화 (경로 차단 실패는 직원 종료 조작 없이 자동 `IDLE` 복귀해 이용자 `[다시 찾기]` 즉시 신고 가능) | `IDLE` | `UT-09` |

- **상황별 화면 버튼 및 ROS 2 동작 구분 (UI·관제 확정 규약):**
  - 후보 팝업에서 내 물건이 아닐 때: **`[아니오]`** (`ConfirmCandidate(accept=false)`) → 60cm 블락 + `found_items` 저장 후 멈춘 지점부터 탐색 계속
  - 길 막힘 도크 복귀 후: **`[다시 찾기]`** (`POST /api/missions` → `SubmitLostItem` 새 신고 확정, **최대 3회 제한**; 3회 초과 시 차단 및 전화번호/직원 문의 안내)
  - 2단계 전체 탐색까지 미발견 시: 결과 화면(⑥) **`[전화번호 등록 후 종료]`** (`POST /api/missions/{id}/contact` → `report_contacts` 저장 후 `IDLE` 복귀 확정)
  - 통신·위치 장애 정지(`PAUSED_FAULT`) 후: 직원 전용 **`[재개]`** (`ControlMission(CMD_RESUME)`) → `prev_state` 복귀
- **도크 복귀 및 비전 모드 확정 규약:**
  - `ExecuteRoute.action`의 도크 복귀 작업명은 **`TASK_RETURN_DOCK = 5`** 로 확정 반영하며, 복귀 지점은 `zones.yaml`의 충전기 앞 대기 위치(`dock_approach_poses`) 기준으로 운용한다.
  - `SetPerceptionMode.srv`의 지키기 모드 번호는 기존 인터페이스 기준 **`MODE_GUARD = 5`** (`0 IDLE ~ 5 GUARD`)로 통일 확정한다.

### 5-3. 개별 로봇 FSM 상태 전이표

| 현재 상태 | 이벤트 / 조건 | 내부 수행 동작 | 다음 상태 | 단위 테스트 (UT) |
| --- | --- | --- | --- | --- |
| `R_IDLE` | `cmd_search(waypoints)` | 웨이포인트 큐 적재, `ExecuteRoute(TASK_SEARCH)` 전송 | `R_SEARCHING` | `UT-01` |
| `R_SEARCHING` | `waypoint_reached` (큐 잔여) | 다음 웨이포인트 진행 (`ExecuteRoute` Feedback 발행) | `R_SEARCHING` | `UT-01` |
| `R_SEARCHING` | `self_candidate_found` | `NavControl(CMD_PAUSE)`로 정지, 현장 자세 유지 | `R_HOLD_CANDIDATE` | `UT-04` |
| `R_SEARCHING` | `peer_candidate_found` | `NavControl(CMD_PAUSE)`로 현 위치 대기 | `R_STOPPED` | `UT-04` |
| `R_HOLD_CANDIDATE` | `ConfirmCandidate(accept=false)` | `NavControl(CMD_RESUME)`으로 동일 `ExecuteRoute`의 멈춘 웨이포인트 인덱스부터 재개 | `R_SEARCHING` | `UT-04` |
| `R_HOLD_CANDIDATE` | `assigned_guard` | 제자리 대기, `SetPerceptionMode(MODE_GUARD)` 및 `GuardMonitor.start_guard()` 실행 | `R_GUARDING` | `UT-05`, `UT-06` |
| `R_STOPPED` | `assigned_guide(user_wait_pose)` | `ExecuteRoute(TASK_GUIDE_PICKUP)` 전송 | `R_MOVING_TO_USER` | `UT-05` |
| `R_STOPPED` | `ConfirmCandidate(accept=false)` | `NavControl(CMD_RESUME)`으로 동일 `ExecuteRoute`의 멈춘 웨이포인트 인덱스부터 재개 | `R_SEARCHING` | `UT-04` |
| `R_MOVING_TO_USER` | `reached_user` & `ConfirmDeparture(confirmed=true)` | `ExecuteRoute(TASK_GUIDE_ESCORT)` 전송 | `R_GUIDING_USER` | `UT-05` |
| `R_GUIDING_USER` | `reached_safe_pose` | 정지, 도착 완료 보고 (`verified_zones` 반영) | `R_IDLE` | `UT-05` |
| `R_SEARCHING` / `R_MOVING_TO_USER` / `R_GUIDING_USER` | `STATUS_BLOCKED` (재시도 초과) / 타 로봇 차단으로 인한 복귀 지시 | `unverified_zones` 및 `ERR_PATH_BLOCKED` 보고, 다른 로봇 이동도 먼저 취소한 뒤 코디네이터 지시에 따라 두 로봇 모두 `dock_approach_poses`(충전기 앞 대기 위치, `ExecuteRoute(TASK_RETURN_DOCK=5)` 확정)로 복귀(복귀도 차단 시 현 위치 정지 `R_BLOCKED`) | `R_IDLE` *(복귀 불가 시 `R_BLOCKED`)* | `UT-08` |
| 임의 상태 | `heartbeat_timeout` (`SystemHealth.SEVERITY_CRITICAL`) | 즉시 `NavControl(CMD_STOP)` 발행(가능 시), `ERR_COMM_LOST` 기록 | `R_COMM_LOST` | `UT-09` |

### 5-4. 관제 노드 구현 상태

2027-01-01 `integration/eunjeong-trace-robustness`(코드 `55f5df6`) 기준이며 `main`에는 아직 합치지 않았다. 5-1~5-3절은 목표 설계이며 아래와 다르다. 실물 로봇에서 확인한 것이 아니다. 기능별 상태는 [trace_coordinator README](../ros2_ws/src/trace_coordinator/README.md#구현-범위), 시험 결과는 [추가 검증](../experiments/additional_validation/FINAL_VALIDATION_REPORT.md)에 있다.

#### 실행 구성

| 위치 | 노드 | 패키지 |
| --- | --- | --- |
| 관제 PC | `trace_coordinator_node`(미션 상태 SSOT), `trace_health_monitor_node`(선택), 웹 Gateway | `trace_coordinator`, `trace_monitor`, `trace_ui` |
| 비전 PC | 로봇별 `perception_node` (`/robot1`, `/robot2`) | `trace_perception` |
| 로봇별 PC | 주행 노드, Nav2, 위치 추정 | `trace_navigation`, `trace_bringup` |
| 로봇 | TurtleBot 4 2대(LiDAR, OAK-D) | - |

공통 계약은 `trace_interfaces`, 공통 설정은 `trace_bringup/config`(`zones.yaml`, `trace_params.yaml`), 순찰 DB는 `trace_storage`(SQLite)다.

#### 상태 전이

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> IDLE: 위치와 비전 신호 확인
    IDLE --> PATROL: 순찰 주기
    PATROL --> IDLE: 순찰 완료 또는 정지
    PATROL --> SEARCHING: 신고(순찰 정지 확인 뒤)
    IDLE --> SEARCHING: 신고(과거 기록이 있으면 FC-03 재확인)
    SEARCHING --> WAITING_USER_CONFIRM: 탐지
    WAITING_USER_CONFIRM --> SEARCHING: 거절
    WAITING_USER_CONFIRM --> ROLE_SWITCHING: 수락
    ROLE_SWITCHING --> GUIDING_AND_GUARDING: 픽업 도착 후 출발 확인
    GUIDING_AND_GUARDING --> ARRIVED_HANDOFF: 안전 도착
    ARRIVED_HANDOFF --> IDLE: 종료 후 정지 확인
    SEARCHING --> NOT_FOUND: 확대 탐색까지 미발견
    SEARCHING --> ROUTE_FAILED: 경로 실패
    WAITING_USER_CONFIRM --> ROUTE_FAILED: 경로 실패
    ROLE_SWITCHING --> ROUTE_FAILED: 경로 실패
    GUIDING_AND_GUARDING --> ROUTE_FAILED: 경로 실패
    ROLE_SWITCHING --> STOP_FAILED: 정지 확인 실패
    SEARCHING --> STOP_FAILED: 정지 확인 실패
    NOT_FOUND --> IDLE: 종료
    ROUTE_FAILED --> IDLE: 도크 앞 복귀 성공 또는 종료
    STOP_FAILED --> ABORTED: 중단
    SEARCHING --> PAUSED_FAULT: 장애
    WAITING_USER_CONFIRM --> PAUSED_FAULT: 장애
    ROLE_SWITCHING --> PAUSED_FAULT: 장애
    GUIDING_AND_GUARDING --> PAUSED_FAULT: 장애
    PAUSED_FAULT --> SEARCHING: 재개(직전 단계로)
    PAUSED_FAULT --> ABORTED: 중단 또는 종료
    ABORTED --> IDLE: 종료
```

재개는 직전 단계(`SEARCHING`, `WAITING_USER_CONFIRM`, `ROLE_SWITCHING`, `GUIDING_AND_GUARDING`)로 돌아가며 그림에는 하나만 그렸다. 중단(`ABORTED`)은 진행 중인 다른 상태에서도 할 수 있다.

#### 정상 미션

```mermaid
sequenceDiagram
    participant U as 웹
    participant C as 관제
    participant N as 주행(R1, R2)
    participant P as 비전(R1, R2)
    U->>C: /ui/submit_request
    C->>P: set_perception_mode(SEARCH)
    C->>N: execute_route(SEARCH)
    P->>C: perception/detections
    C->>N: nav_control(STOP) 두 로봇
    U->>C: /ui/confirm_candidate(수락)
    N-->>C: STOP 응답 2건
    C->>P: set_perception_mode(GUARD / IDLE)
    C->>N: execute_route(PICKUP)
    U->>C: /ui/confirm_departure
    C->>N: execute_route(ESCORT)
    U->>C: /ui/control_mission(FINISH)
    C->>N: STOP 확인 뒤 execute_route(RETURN_DOCK), 한 대씩
```

#### 장애 감지, 정지, 복구

```mermaid
sequenceDiagram
    participant S as 위치·비전·Monitor
    participant C as 관제
    participant N as 주행(R1, R2)
    participant O as 운영자
    S--xC: 3초 넘게 끊김 또는 CRITICAL
    C->>N: nav_control(STOP) 두 로봇
    alt 두 응답 성공
        C-->>O: PAUSED_FAULT, 단계·후보·남은 구역 보존
    else 응답 없음 또는 거절
        C-->>O: 정지 확인 실패, 이동 금지
    end
    S->>C: 신호 복귀, recovery_stable_sec(3초) 유지
    O->>C: control_mission(RESUME)
    C->>N: 남은 경로만 다시 전송
```

Monitor를 켜면 Monitor의 복구 안정화(2초) 뒤에 관제의 3초가 시작돼, FAKE에서 신호 복귀부터 재개 승인까지 5.15~5.68초였다.

#### Topic, Service, Action

| 이름 | 형식 | 방향 |
| --- | --- | --- |
| `/ui/submit_request`, `/ui/confirm_candidate`, `/ui/confirm_departure`, `/ui/control_mission` | Service | 웹 → 관제 |
| `/mission/ui_state` | `MissionUiState` | 관제 → 웹 |
| `/robot{1,2}/robot_pose` | `RobotPose` | 주행 → 관제, Monitor |
| `/robot{1,2}/perception/detections`, `guard_alert` | `DetectionEvent`, `GuardAlert` | 비전 → 관제 |
| `/robot{1,2}/perception/status` | `PerceptionStatus` | 비전 → 관제, Monitor |
| `/robot{1,2}/set_perception_mode` | `SetPerceptionMode` | 관제 → 비전 |
| `/robot{1,2}/execute_route` | `ExecuteRoute` Action | 관제 → 주행 |
| `/robot{1,2}/nav_control` | `NavControl` | 관제 → 주행 |
| `/system/health_status` | `SystemHealth` | Monitor → 관제 |

주요 파라미터와 현재값은 [`trace_params.yaml`](../ros2_ws/src/trace_bringup/config/trace_params.yaml)에 있다. `TBD` 표시는 실측 전 임시값이다.

#### 목표 설계와의 차이

| 설계 | 지금의 구현 |
| --- | --- |
| `NOT_FOUND`, 2단계 전체 탐색 | 있음. `CMD_FINISH`로 끝낸다 |
| 길 막힘 뒤 도크 앞 복귀와 자동 `IDLE` | 구현됨(실물 미검증). 두 로봇의 정지를 확인한 뒤 한 대씩 복귀하며 `CMD_FINISH`로 끝난 미션도 복귀한다. 설계와 달리 복귀하지 못하면 자동 `IDLE`이 되지 않고, `[다시 찾기]` 횟수 제한은 없다. 조건은 [관제 README](../ros2_ws/src/trace_coordinator/README.md#도크-앞-복귀) 참고 |
| `PAUSED_FAULT`, `CMD_RESUME` | 있음(가짜 노드 시험, 실물 확인 전). 정지 확인과 신호 안정화 뒤에만 재개한다. 장애 화면의 `CMD_FINISH`는 `mission_result`를 발행하지 않는다. [장애 정지와 재개](../ros2_ws/src/trace_coordinator/README.md#장애-정지와-재개) |
| 정기 순찰(`FC-02`) | 구현됨. 가짜 노드 통합 시험 확인(S13, S14), 실물 전 |
| 재탐색(`FC-08`) | 없음 |
| 과거 기록 조회(`FC-03`) | 일부 있음(실물 미검증). 순찰 관측(`observations`)만 조회하고 `found_items`는 보지 않는다. 재확인 실패 시 일반 탐색으로 전환한다. [과거 기록 현장 재확인](../ros2_ws/src/trace_coordinator/README.md#과거-기록-현장-재확인) |
| 거절 물품을 `found_items`에 저장 | 없음. `trace_storage`의 관측 기록만 남는다 |
| 개별 로봇 FSM(5-3절) | 별도 상태로 두지 않고 역할(`ROLE_*`)과 경로 완료 여부로 관리한다 |

---

## 6. 핵심 알고리즘 의사코드

### 6-1. 구역·웨이포인트 분배 (`split_zones_in_order`)
```text
function split_zones_in_order(selected_zones, valid_zone_order):
    source = selected_zones if not empty else valid_zone_order
    ordered = remove duplicates and unknown zones from source, keep order
    assignments = { "robot1": [], "robot2": [] }
    for i, zone in enumerate(ordered):
        robot = "robot1" if i is even else "robot2"
        assignments[robot].append(zone)
    return assignments
```

- 예: `[zone_a, zone_b, zone_c]`면 로봇 1이 `zone_a`, `zone_c`, 로봇 2가 `zone_b`를 맡는다.
- 로봇의 현재 위치는 쓰지 않는다. 처음 설계는 가까운 구역부터 배정했으나, 이용객이 지나온 순서를 지키도록 바뀌었다.
- 웹은 고르지 않은 구역도 뒤에 붙여 전체 구역을 보낸다(`trace_ui/backend/route.py`). 그래서 웹으로 신고하면 두 로봇이 함께 움직인다. 구역 하나만 보내려면 `/ui/submit_request`를 직접 호출한다.

### 6-2. 6중 후보 검증 및 거절 좌표 억제 (`CandidateFilter`)
```text
function update(robot_id, detections, robot_pose, rejected_points):
    valid = []
    for d in detections:
        if d.confidence < params.box_threshold: continue
        est_point = estimate_map_point(robot_pose, d.bbox, depth)   # Depth 중앙값 3D 역투영
        if not (0.7 <= dist_from_camera(est_point) <= 3.0): continue
        if not (0.10 <= est_width_m(d.bbox, depth) <= 0.80): continue
        if is_beyond_wall_or_on_peer_robot(est_point, active_zones): continue
        if any(dist(est_point, rej) < params.reject_suppress_radius_m for rej in rejected_points):
            continue
        valid.append((d, est_point))

    window[robot_id].append(valid[0] if valid else None)
    trim window[robot_id] to last params.confirm_window_n          # 기본 5장

    hits = [item for item in window[robot_id] if item is not None]
    if len(hits) >= params.confirm_hits_k:                         # 기본 3장
        positions = [item[1] for item in hits]
        if max_pairwise_dist_m(positions) <= 0.50:                 # 50cm 일치
            return select_sharpest_jpeg(hits)                      # 가장 선명한 JPEG 1장
    return None
```

### 6-3. 대칭 역할 전환 (`RoleSwitcher`)
```text
function assign_roles(finder_id):
    if finder_id == "robot1":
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
            return GuardAlert(
                robot_id=guard_robot_id,
                mission_id=active_mission_id,
                is_missing=false,
                missing_duration_sec=0.0,
                reason=""
            )
        return None

    elapsed = now_sec - last_seen_sec
    if elapsed >= params.occlusion_alert_sec and not alert_active:
        alert_active = true
        return GuardAlert(
            robot_id=guard_robot_id,
            mission_id=active_mission_id,
            is_missing=true,
            missing_duration_sec=elapsed,
            reason="OCCLUDED_OR_NOT_DETECTED"
        )
    return None
```

### 6-5. 경로 차단 재시도 및 통신·비전·위치 감시 (`NavClientWrapper`, `HealthEvaluator`)
- **경로 차단 (`ExecuteRoute` / `NavClientWrapper`):** Nav2 `NavigateToPose`가 `ABORTED`를 반환하면 `retry_count < nav_retry_limit` 동안 `nav_retry_wait_sec` 대기 후 동일 Goal을 재전송한다. 한도 초과 시 `ExecuteRoute` Result로 `STATUS_BLOCKED`(`unverified_zones` 포함)를 반환하고, Nav2 자체 오류는 `STATUS_FAILED`로 구분한다.
- **센서 경계 (`/scan` vs `IF-03` RGB-D):** `/robot{1,2}/scan`(2D LiDAR `LaserScan`)은 파트 1의 `amcl`, `local_costmap`(`voxel_layer`), `global_costmap`(`obstacle_layer`), `collision_monitor`(`FootprintApproach`) 전용이며 RGB 데이터를 포함하지 않는다(`/robot{1,2}/trace_navigation_node` 자체는 `/scan`을 직접 구독하지 않음). RGB-D(`IF-03`)는 TB4 온보드 OAK-D 카메라 드라이버가 발행하고 관제 PC `/trace_perception_node`가 Discovery Server를 거쳐 직접 구독하며(PC A/B 중계 없음), 실장비 OAK-D 토픽명은 `trace_params.yaml`의 `camera_rgb_topic_template` / `camera_depth_topic_template`으로 주입한다.
- **웨이포인트 도착 시 관찰 동작 (임무 유형별 분리, 수치 `# TBD`):**
  - `TASK_SEARCH` / `TASK_PATROL`: 웨이포인트 도착 후 정지 관찰(`waypoint_dwell_sec`) 및 옵션 단계별 제자리 회전 스캔(`enable_waypoint_scan`, `scan_yaw_steps`, 각 단계 `scan_step_dwell_sec`)을 수행해 연속 회전 블러를 막고 6중 검증(5장 중 3장, 3fps 기준 약 1.7초) 프레임을 확보한다. 회전·대기 중 `CMD_PAUSE` 수신 시 즉시 중단한다.
  - `TASK_SPOT_VERIFY`: 대상 방향 정지 관찰(`waypoint_dwell_sec`)만 수행한다(360° 회전 없음).
  - `TASK_GUIDE_PICKUP` / `TASK_GUIDE_ESCORT`: 도착 즉시 완료 처리한다(정지 관찰·회전 없음).
- **`verified_zones` / `unverified_zones` 집계 규칙:** `ExecuteRoute.Goal`의 `waypoints[i]`와 `zone_ids[i]`는 1:1 대응한다. 동일 `zone_id`에 속한 **모든 웨이포인트와 관찰 단계를 완료한 경우에만** `verified_zones`에 중복 없이 기록한다. `STATUS_BLOCKED` / `STATUS_FAILED` / `STATUS_CANCELED`로 중단되면 미완료 현재 구역과 미방문 잔여 구역 전부를 `unverified_zones`로 반환한다(부분 방문 구역을 확인 완료로 처리하지 않음).
- **`NavControl` (`CMD_PAUSE` / `CMD_RESUME` / `CMD_STOP`) 단일 처리 규칙:**
  - `CMD_PAUSE`: 진행 중인 Nav2 `NavigateToPose`(또는 회전 스캔) 하위 Goal만 취소·정지 완료를 확인한 뒤, 상위 `ExecuteRoute` 액션과 `current_waypoint_index`를 유지한 채 대기한다.
  - `CMD_RESUME`: 멈춰 있던 `current_waypoint_index`부터 `NavigateToPose`를 재전송해 루프를 이어간다(완료된 웨이포인트 재방문 없음).
  - `CMD_STOP`: 하위 Goal 취소·정지 완료를 확인한 뒤 상위 `ExecuteRoute`를 `STATUS_CANCELED`로 종료하고 현재까지의 `verified_zones`/`unverified_zones`를 반환한다.
- **건전성 감시 (`SystemHealth` / `HealthEvaluator`):**
  - `RobotPose` 수신 경과 시간이 `heartbeat_timeout_sec`을 초과하면 `SystemHealth(severity=SEVERITY_CRITICAL, fault_module="comm", error_code="ERR_COMM_LOST")`.
  - `RobotPose.position_covariance > max_amcl_cov` 또는 `is_localized == false` 지속 시 `SystemHealth(severity=SEVERITY_CRITICAL, fault_module="localization", error_code="ERR_LOCALIZATION_LOST")`.
  - `PerceptionStatus`(1Hz)의 `last_frame_stamp` 경과 시간이 `camera_timeout_sec`을 초과하면 `fault_module="camera", error_code="ERR_CAMERA_LOST"`, `last_infer_stamp` 멈춤 또는 비전 예외 시 `fault_module="ai", error_code="ERR_DETECTOR_FAILURE"`를 발행한다.

---

## 7. 설정 파라미터 스키마 (`trace_params.yaml`) 및 오류 코드 표

### 7-1. `trace_bringup/config/trace_params.yaml` (단일 원본 스키마)

> 실제 파일 `ros2_ws/src/trace_bringup/config/trace_params.yaml`은 파트 3 관리 대상이므로, 아래 최신 스키마와의 차이(`detector_weights`, `enable_path_validator`, 웨이포인트 관찰 파라미터 `waypoint_dwell_sec`/`enable_waypoint_scan`/`scan_yaw_steps`/`scan_step_dwell_sec`, RGB-D 및 신규 토픽 템플릿)는 파트 3 별도 동기화 PR에서 반영한다.

```yaml
trace_common:
  ros__parameters:
    robot_namespaces: ["robot1", "robot2"]
    map_frame: "map"
    zones_file: "zones.yaml"
    snapshot_root_dir: "runtime/snapshots"
    camera_rgb_topic_template: "/{ns}/camera/rgb/compressed"    # 실장비 TB4 OAK-D ros2 topic list 확인값으로 매핑
    camera_depth_topic_template: "/{ns}/camera/depth"             # 실장비 TB4 OAK-D ros2 topic list 확인값으로 매핑
    amcl_pose_topic_template: "/{ns}/amcl_pose"
    robot_pose_topic_template: "/{ns}/robot_pose"
    execute_route_action_template: "/{ns}/execute_route"
    nav_control_service_template: "/{ns}/nav_control"
    nav_action_template: "/{ns}/navigate_to_pose"

trace_coordinator_node:
  ros__parameters:
    use_health_monitor: false         # false: RobotPose+PerceptionStatus로 자체 READY/이상 판정, true: SystemHealth 병행
    max_path_blocked_retries: 3       # 길 막힘 도크 복귀 후 이용객 [다시 찾기] 최대 허용 횟수 (3회 초과 시 차단·문의 안내)
    require_staff_approval: false     # 교육장 시연 false, 실공항 확장 true
    require_departure_confirm: true   # 이용객 출발 버튼 확인 여부

trace_perception_node:
  ros__parameters:
    detector_weights: "yoloe-26s.pt"  # TBD (YOLOE-26n/26s 또는 조건부 파인튜닝 체크포인트)
    inference_hz_per_robot: 3.0       # TBD (로봇당 목표 3fps 이상, PoC 측정 후 확정)
    box_threshold: 0.35               # TBD (PoC 측정 후 확정, 모델 간 단순 비교 금지)
    confirm_window_n: 5               # TBD (6중 검증 초기 기준, PoC 측정 후 확정)
    confirm_hits_k: 3                 # TBD (6중 검증 초기 기준, PoC 측정 후 확정, K <= N)
    max_position_spread_m: 0.50       # TBD (6중 검증 50cm 일치 기준, PoC 측정 후 확정)
    reject_suppress_radius_m: 0.6     # TBD (50~60cm 거절 위치 억제, PoC 측정 후 확정)
    occlusion_alert_sec: 5.0          # TBD (초기 기준 5초, 실장비 시험 후 확정)

trace_navigation_node:              # PC A(/robot1) · PC B(/robot2) 분산 노드에 적용
  ros__parameters:
    enable_path_validator: true     # PC A: true(전역 /navigation/validate_path 활성), PC B: false(대기·런치 오버라이드)
    nav_retry_limit: 3              # TBD (실장비 시험 후 확정)
    nav_retry_wait_sec: 2.0         # TBD (실장비 시험 후 확정)
    waypoint_dwell_sec: 2.0         # TBD (웨이포인트 도착 후 정지 관찰 대기, 6중 검증 5장 중 3장 확보)
    enable_waypoint_scan: true      # TBD (TASK_SEARCH/PATROL 단계별 제자리 회전 스캔 사용 여부)
    scan_yaw_steps: 4               # TBD (360도 분할 회전 단계 수, 예: 4=90도 간격)
    scan_step_dwell_sec: 2.0        # TBD (각 회전 단계 정지 관찰 대기 시간)

trace_health_monitor_node:
  ros__parameters:
    heartbeat_timeout_sec: 3.0        # TBD (실장비 네트워크 시험 후 확정)
    camera_timeout_sec: 3.0           # TBD (실장비 네트워크 시험 후 확정)
    max_amcl_cov: 0.5                 # TBD (실장비 AMCL 시험 후 확정)
```

관제 노드가 실제로 읽는 파라미터는 `zones_file`, `patrol_db_path`, `require_staff_approval`(미사용), `require_departure_confirm`, `use_health_monitor`, `require_ready_before_submit`, `ui_state_publish_hz`다. `max_path_blocked_retries`는 아직 읽지 않는다. `trace_params.yaml`에는 이 중 `require_staff_approval`, `require_departure_confirm`만 있고 나머지는 코드의 기본값을 쓴다.

순찰 시작 시 읽는 ROS 파라미터는 `patrol_interval_sec`와 `patrol_timeout_sec`입니다. 기본 주기 `3600.0`초는 FC-02의 1시간 기준이며 `0.0`초로 자동 순찰을 끕니다. 주행 제한 `900.0`초는 다중 웨이포인트의 이동·정지 관찰을 포함하면서 응답이 없는 순찰을 끝내기 위한 임시 상한입니다. 비전 모드 응답과 Goal 수락 대기는 기존 정지 응답 제한 `stop_response_timeout_sec`(기본 15초)를 사용합니다. 실제 주행 시간을 측정한 뒤 주기를 운영 환경에 맞추고 주행 제한을 조정합니다.

*주의:* `trace_common`은 노드 이름이 아니므로 이 항목의 값은 어느 노드에도 전달되지 않는다. 모든 노드에 적용하려면 `/**`로 바꿔야 한다. 지금은 launch가 `zones_file`을 따로 전달한다.

*주의:* 위 숫자 중 `# TBD`로 표시된 값은 스키마 예시·초기 기준을 위한 자리값이며, 반드시 제로샷 PoC 및 실장비 시험 결과로 덮어써 확정한다.

### 7-2. 오류 코드 표

| 오류 코드 | 주요 채널 (`fault_module`) | 발생 조건 | 시스템 조치 | 화면 표시 원칙 |
| --- | --- | --- | --- | --- |
| `ERR_NOT_FOUND` | `MissionUiState` | 1단계 지정 구역 및 2단계 공항 전체 구역 탐색 완료, 확인된 후보 없음 | 미션 `NOT_FOUND` 전이, 탐지 `MODE_IDLE`, 이용객 전화번호(`report_contacts`) 저장 후 종료 | 전체 구역에서 확인된 후보가 없음을 안내하고 이용객 전화번호 입력 후 종료(유실물관리소 문의 경로 병기) |
| `ERR_PATH_BLOCKED` | `ExecuteRoute.STATUS_BLOCKED` (`nav`) | 장애물·타 조 로봇으로 Nav2 재시도 한도 초과 | 다른 로봇 이동 선취소, 전체 탐지 `MODE_IDLE`, 두 로봇 `dock_approach_poses` 복귀(`TASK_RETURN_DOCK=5`, 불가 시 `R_BLOCKED`), 실패(`ABORTED`) 후 **자동 `IDLE` 전환** | 복귀 중 안내 → 3회 미만 시 `"다시 찾아보시겠습니까?"` (`[다시 찾기]` 최대 3회), 3회 초과 시 차단 및 전화번호·직원 문의 안내 |
| `ERR_NAV_FAILED` | `SystemHealth` / `ExecuteRoute.STATUS_FAILED` (`nav`) | Nav2 액션 서버 오류·비정상 주행 실패 | 다른 로봇 이동 선취소, 전체 탐지 `MODE_IDLE`, 두 로봇 `dock_approach_poses` 복귀(불가 시 현 위치 정지), 실패(`ABORTED`) 후 **자동 `IDLE` 전환** | 주행 오류 복귀 안내 및 `[다시 찾기]` 재신고·담당자 점검 안내 |
| `ERR_COMM_LOST` | `SystemHealth` (`comm`) | `RobotPose` heartbeat 타임아웃 초과 | 안전 정지(`NavControl.CMD_STOP`, 가능 시) 및 `R_COMM_LOST` 전이 | 마지막 수신 시간·로봇 ID 표시 |
| `ERR_CAMERA_LOST` | `SystemHealth` / `PerceptionStatus` (`camera`) | `last_frame_stamp` 갱신 중단(`camera_timeout_sec` 초과) | 탐지 중지 및 `PAUSED_FAULT` | 담당자에게 카메라 연결 점검 안내 |
| `ERR_DETECTOR_FAILURE` | `SystemHealth` / `PerceptionStatus` (`ai`) | 추론 예외·`last_infer_stamp` 응답 지연 초과 | 탐지 중지 및 `PAUSED_FAULT` | 담당자에게 모델/추론 노드 점검 안내 |
| `ERR_GUARD_VISIBILITY_LOST` | `GuardAlert` (`is_missing=true`) | 현장 대기 중 `occlusion_alert_sec`(초기 기준 5초, TBD) 이상 미검출 | 현장 관찰 유지(안내 중단 안 함), 알림 이벤트 발행 | **가림·인식 실패 가능성 안내(도난 단정 금지)** |
| `ERR_LOCALIZATION_LOST` | `SystemHealth` (`localization`) | AMCL 공분산 임계 초과 또는 `is_localized=false` 지속 | 로봇 정지 및 `PAUSED_FAULT` | 담당자 위치 재설정 필요 표시 |

---

## 8. 단위 테스트 설계 목록 (`UT-01` ~ `UT-10`)

| UT ID | 대상 클래스 / 함수 | 입력 / 시나리오 | 기대 결과 | 관련 DD / SR |
| --- | --- | --- | --- | --- |
| `UT-01` | `split_zones_in_order` | 순서가 있는 구역 목록, 중복·미등록 구역 포함 | 두 로봇에 중복 없이 모든 유효 구역이 신고 순서대로 번갈아 분배됨 | `DD-CLS-03` / `SR-03` |
| `UT-02` | `PromptNormalizer.normalize` | 한국어 입력(예: `"검은 가방"`) 전달 | OPUS-MT(단어표 병용) 기반 `YOLOE-26n/26s` 영문 프롬프트 목록(예: `["black bag"]`)으로 정규화됨 | `DD-CLS-01` / `SR-01`, `SR-04` |
| `UT-03` | `CandidateFilter.update` | 연속 `N`프레임 중 `K`회 미만 검출 또는 50cm 일치·거리·폭 기준 이탈 | `None` 반환(후보 미확정); 6중 검증 통과 시 가장 선명한 후보 JPEG 반환 | `DD-CLS-02` / `SR-04`, `SR-NFR-02` |
| `UT-04` | `CandidateFilter.update` & `MissionStateMachine` | `rejected_points` 반경 내 좌표 재검출, 반경 밖 신규 검출 | 반경 내 무시, 반경 밖만 `WAITING_USER_CONFIRM` 전이 및 거절 시 `SEARCHING` 복귀 | `DD-CLS-02`, `DD-CLS-04` / `SR-05` |
| `UT-05` | `TraceCoordinatorNode` 후보 수락 *(설계 이름 `RoleSwitcher`)* | `finder_id="robot1"` 및 `"robot2"` 각각 입력 | 발견 로봇이 `guard_robot`, 나머지 로봇이 `guide_robot`으로 대칭 배정됨 | `DD-CLS-04` / `SR-06`, `SR-07` |
| `UT-06` | `GuardMonitor.tick` | 미검출 시간이 `occlusion_alert_sec` 미만 후 재검출 | 타이머 리셋, `GuardAlert(is_missing=true)` 미발행(오알림 방지) | `DD-CLS-05` / `SR-08` |
| `UT-07` | `GuardMonitor.tick` | 미검출 시간이 `occlusion_alert_sec` 이상 지속 | `GuardAlert(is_missing=true, reason="OCCLUDED_OR_NOT_DETECTED")` 1회 발행, 도난 단정 표현 미포함 | `DD-CLS-05` / `SR-08` |
| `UT-08` | `NavClientWrapper.send_goal` | Nav2 모의 응답 `ABORTED` 연속 반환 | `nav_retry_limit` 회 대기 후 재시도, 초과 시 `STATUS_BLOCKED`(`ERR_PATH_BLOCKED`) 및 `R_BLOCKED` | `DD-CLS-06` / `SR-09`, `SR-NFR-04` |
| `UT-09` | `HealthEvaluator.evaluate_health` | 특정 로봇 `RobotPose` 타임스탬프가 `heartbeat_timeout_sec` 초과 | `SystemHealth(severity=SEVERITY_CRITICAL, fault_module="comm", error_code="ERR_COMM_LOST")` 발행 | `DD-CLS-06` / `SR-09`, `SR-NFR-05` |
| `UT-10` | `YoloeDetector` 어댑터 계약 | 제로샷 가중치 / 파인튜닝 가중치 설정 모의 반환형 검증 | 두 설정 모두 동일 `list[Detection]` 스키마(`bbox`, `label`, `confidence`) 반환 | `DD-CLS-01` / `SR-04` |
