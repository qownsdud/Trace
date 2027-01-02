# TRACE 관제 노드(`trace_coordinator`) 통합 체크리스트

> 최종 업데이트: 2027-01-02  
> 기준 브랜치: `integration/direct-amr` (기반: `feat/coordinator-final-direct-nav2`, AMR Direct-Nav2 전환 + 최종 기능 요청서 1~8번 반영)  
> 현재 검증 상태: **단위·가상 통합 테스트 13/13 통과 (`가상 통과`) + 가짜 후보 주입 `hybrid` 실물 1대(`T1~T4`)·2대(`D1~D4`) 4/4 통과** ([종합 기록](../../../docs/direct_nav2_integration_report_20270102.md), 실물 `YOLOE` 탐지·사람 추적·웹 UI 결합은 미검증)

---

## 1. 현재 관제 패키지 파일 구조 (3파일 구조)

| 구분 | 파일 | 역할 |
|---|---|---|
| 실행 코드 | `trace_coordinator/coordinator_node.py` | 중앙 관제 SSOT 상태머신, UI 서비스 4종, 비전·추적·대기열·순찰·복귀 총괄 |
| 실행 코드 | `trace_coordinator/nav_adapter.py` | AMR Direct-Nav2 어댑터 (`amcl_pose`+`odom` 분리, `/coverage/command`, `navigate_to_pose`+`seq` 가드) |
| 실행 코드 | `trace_coordinator/mission_helpers.py` | `zones.yaml` 로더, `ActiveMission`, `MissionQueue`, `SpotVerifyTarget`, `DockReturnSession`, `PersonTracker`, `SearchStageQueue` |
| 테스트 | `test/test_fakes_integration.py` | 전체 시나리오 가상 통합 테스트 (Direct-Nav2 + 사람 추적 + 대기열 + 순찰 + DB재확인 + 실패복구) |
| 테스트 | `test/test_nav_adapter.py` | `amcl_pose` 공분산·`odom` 생존·`/coverage/command` 단위 테스트 |
| 테스트 | `test/test_mission_helpers.py` | 대기열·DB재확인·순차복귀·사람추적·4단계 탐색 큐 단위 테스트 |

---

## 2. 요청서 1~8번 항목별 구현 현황

| 항목 | 핵심 기능 | 관제 코드 상태 | 비고 |
|---|---|---|---|
| **1. 미션 관리 및 대기열** | 미션 ID/상태, 수행 중 신규 접수·대기열, 순번 전달, 대기 취소, 종료 후 자동 실행·초기화 | ✅ 구현 완료 | 아래 §3-② 대기열별 탐색 계획 보관 보완 권장 |
| **2. 분실물 신고 및 탐색** | Queue 기반 4단계 탐색, 후보 시 2대 PAUSE, 거절 시 `rejected_points`+재개, 완료/미완료 구역 구분, 확대 탐색(`FC-05`), 미발견 DB 기록(`FC-08`) | ✅ 구현 완료 | UI 토픽명 합의 필요 (§4-1) |
| **3. GUARD/GUIDE 역할 전환** | 후보 수락 시 탐색 정지, 발견=GUARD / 나머지=GUIDE, 유실 이벤트 반영, 키오스크 픽업 이동 | ⚠️ 거의 완료 | 아래 §3-① 수령 완료까지 역할 유지 보완 권장 |
| **4. 모바일·키오스크 인증 및 사람 추적 안내** | `TRACE_사람추적_안내_시나리오.drawio` 기준 STEP 1~4 (PIN 인증 → 1명 등록 → 3초/3.5m PAUSE, 1초/2.0m RESUME, 30초 장기 이탈, 카메라 오류, 추적 종료) | ✅ 구현 완료 | Vision 메시지 타입·모드 번호 합의 필요 (§4-2) |
| **5. 정기 순찰** | 유휴 주기 자동 순찰(`FC-02`), `patrol_zones` 순서 관리, 발견 DB 저장, 신규 신고 즉시 선점 | ✅ 구현 완료 | `patrol_interval_sec`(기본 3600s) |
| **6. DB 기반 분실물 탐색** | 신고 시 `PatrolStore` 조회 → `SPOT_VERIFY`(`FC-03`) 우선 재확인 → 성공 시 `FC-06`, 실패 시 `mark_gone` 후 일반 탐색 | ✅ 구현 완료 | `TRACE_PATROL_DB` 및 스키마 계약 일치 |
| **7. 미션 종료 및 로봇 복귀** | 완료/미발견/취소/중단 종료, ABORT→FINISH, 주행 실패 재시도→`ABORTED`, GUIDE 우선 순차 도크 복귀 | ⚠️ 거의 완료 | 아래 §3-①, §3-③ 보완 권장 |
| **8. UI·AMR·Vision·DB 연동** | 기존 `/mission/ui_state`, `/ui/*` 100% 호환 + 신규 Direct-Nav2·추적·대기열 인터페이스 | 🔄 타 파트 합의 대기 | 아래 §4 체크리스트 참조 |

---

## 3. 통합 전 관제 내부에서 추가로 손볼 3가지 (디테일 보완)

요청서 문구와 현재 `coordinator_node.py`를 줄 단위로 대조했을 때 남은 미세한 틈 3가지입니다.

- [ ] **① GUARD/GUIDE 역할 해제 시점 맞추기 (항목 3·4·7)**
  - **현재 위치:** `coordinator_node.py` `_on_nav_pose_result()` (`GUIDE_ESCORT` 도착 시 `ARRIVED_HANDOFF` 전환 부분, 약 L851~L859)
  - **현재 동작:** 안내 목적지 도착 직후 `self.robot_roles`를 모두 `ROLE_IDLE`로 풀고, 양쪽 로봇(`GUARD` 포함) 비전을 모두 `MODE_IDLE`로 전환함.
  - **보완 방향:** 요청서("물품 발견부터 **수령 완료까지** 역할 유지" / "**수령 완료 후** GUARD/GUIDE 역할 해제")에 맞춰, `ARRIVED_HANDOFF` 시점에는 **GUIDE 로봇의 사람 추적만 종료(`MODE_IDLE`)** 하고, **GUARD 감시와 두 로봇의 역할은 `CMD_FINISH`(수령 확인) 수신 시점에 해제**하도록 변경.

- [ ] **② 대기열 미션별 4단계 탐색 계획 보관 (항목 1·2)**
  - **현재 위치:** `coordinator_node.py` `self._pending_search_dict` (약 L120, L411~L412, L662~L671)
  - **현재 동작:** 단일 변수 1개에만 최신 Dictionary를 캐시함.
  - **보완 방향:** 활성 미션 실행 중 미션 2·3이 대기열에 연달아 등록될 때 서로의 탐색 계획을 덮어쓰지 않도록, `_srv_submit()` 시점에 `MissionRequestItem`에 `search_plan_dict` 스냅샷을 함께 묶어 보관하도록 변경.

- [ ] **③ 일반 탐색(`SEARCHING`) 중 무응답 타임아웃 추가 (항목 7)**
  - **현재 위치:** `coordinator_node.py` `_watchdog_tick()` (약 L305~L356)
  - **현재 동작:** 순찰(`patrol_timeout_sec`), 현장 재확인(`spot_verify_timeout_sec`), 도크 복귀(`return_dock_timeout_sec`)에는 타임아웃이 있으나 `SEARCHING` 타임아웃은 없음.
  - **보완 방향:** `search_timeout_sec` 파라미터를 추가해 `coverage_search_node`가 응답 없이 멈춘 경우 `ABORTED`(`FC-09`, `RESULT_ABORTED=3`)로 안전 전환되도록 보완.

---

## 4. 타 파트 합동 통합 시 반드시 확인할 인터페이스 체크리스트

### 4-1. UI / Gateway 파트

- [ ] **기존 필수 서비스 4종 호환 유지 확인**
  - `/ui/submit_request` (`SubmitLostItem`)
  - `/ui/confirm_candidate` (`ConfirmCandidate`)
  - `/ui/confirm_departure` (`ConfirmDeparture` — 4자리 PIN 인증 성공 후 관제 호출)
  - `/ui/control_mission` (`ControlMission` — `CMD_ABORT`는 활성 미션 중단 + **대기열 미션 취소** 모두 지원, `CMD_FINISH`는 수령/미발견/중단 종료 및 순차 복귀 트리거)
- [ ] **4단계 탐색 Dictionary 전달 토픽명 확정**
  - 현재 관제는 `/ui/search_plan` 과 `/ui/zone_order` (`std_msgs/String` JSON) **둘 다 구독** 중.
  - 지원 JSON 형식: `{"1": ["zone_a"], "2": ["zone_b"], ...}` 또는 `{"zone_a": 1, "zone_b": 2, ...}`.
  - UI에서 실제로 발행할 **단일 토픽명**과 JSON 키 형식을 최종 확정할 것.
- [ ] **대기열·탐색 진행 상태 수신 방식 확정**
  - 현재 관제는 기존 `/mission/ui_state` (`MissionUiState`)와 별도로 `/mission/queue_status` (`std_msgs/String` JSON: `active_mission_id`, `state`, `fc_stage`, `queue_size`, `queued`, `search_progress`, `robot_zones`)를 발행 중.
  - UI가 `/mission/queue_status` JSON을 그대로 구독할지, 아니면 `MissionUiState.msg`에 필드를 정식 추가할지 확정할 것.
- [ ] **다중 키오스크 이용객 대기 좌표(`user_wait_pose`) 전달 확인**
  - `SubmitLostItem.Request.user_wait_pose`에 `header.frame_id`와 좌표(`x, y, yaw`)가 채워져 오면 관제가 그대로 `GUIDE_PICKUP` 목표로 사용함 (비어 있으면 `zones.yaml` 첫 번째 `user_wait_zones` 사용).
  - 키오스크별 촬영 정렬 방향(`yaw`)이 `user_wait_pose`에 올바르게 실리는지 확인할 것.

### 4-2. Vision 파트

- [ ] **기존 토픽/서비스 호환 확인**
  - 구독: `/{robot}/perception/detections` (`DetectionEvent`), `/{robot}/perception/guard_alert` (`GuardAlert`), `/{robot}/perception/status` (`PerceptionStatus`)
  - 호출: `/{robot}/set_perception_mode` (`SetPerceptionMode`)
- [ ] **사람 등록·추적 모드 번호 확정**
  - 현재 관제 파라미터 기본값: `perception_mode_register = 6`, `perception_mode_track = 7`.
  - `SetPerceptionMode.srv`에 정식 상수가 추가되면 해당 상수값과 일치시킬 것.
- [ ] **사람 추적 상태 토픽 타입 및 필드명 확정**
  - 현재 구독 토픽: `/{robot}/perception/person_track_status` (`std_msgs/String` JSON).
  - 현재 파서(`parse_person_track_status`)는 `PersonTrackStatus` 필드(`mission_id`, `target_locked`, `person_count`, `detected`, `same_person`, `distance_m`, `camera_ok`, `fault_reason`)와 `GuideTrackingStatus` 초안 필드(`subject_selected`, `subject_visible`, `same_subject`, `stream_ok`, `inference_ok`)를 **모두 호환**함.
  - `trace_interfaces/msg/PersonTrackStatus.msg`가 정식 추가되면 `coordinator_node.py`의 구독 타입만 `String` → `PersonTrackStatus`로 교체하면 됨.
- [ ] **PR #33 임계값 일치 확인**
  - 미탐지 PAUSE: `3.0초` (`track_pause_lost_sec`)
  - 거리 초과 PAUSE: `3.5m` (`track_pause_distance_m`)
  - 동일인 재개(RESUME): `2.0m 이내` + `1.0초 연속` (`track_resume_distance_m`, `track_resume_confirm_sec`)
  - 장기 이탈 알림: `30.0초` (`track_long_lost_sec`)
  - 등록 타임아웃: `15.0초` (`person_register_timeout_sec`)

### 4-3. AMR 파트 (`feat/part1-direct-nav2-optimized` 병합 후)

- [ ] **위치·생존 토픽 분리 확인**
  - `/{ns}/amcl_pose` (`PoseWithCovarianceStamped`, `RELIABLE + TRANSIENT_LOCAL`, depth=1): 마지막 위치·공분산(`max(cov[0], cov[7]) <= 0.5`) 캐시만 유지, **타임아웃 판정 금지**.
  - `/{ns}/odom` (`Odometry`, `BEST_EFFORT + VOLATILE`, depth=10): `3.0초` Heartbeat 생존 감지 및 정지 확인.
  - 실기 환경에서 `/{ns}/odom` 퍼블리셔 QoS가 `BEST_EFFORT`인지 `RELIABLE`인지 `ros2 topic info -v /robot1/odom`으로 최종 확인할 것.
- [ ] **탐색/순찰 제어 토픽 확인**
  - 발행: `/coverage/command` (`std_msgs/String` JSON: `start`/`pause`/`stop`/`resume`/`set_priority`/`reset`), `/coverage/inspect_point` (`PointStamped`)
  - 구독: `/navigation/coverage_status` (`std_msgs/String` JSON: `paused`, `completed`, `grid_ready`, `zones`, `robots`, `completed_inspects`, `failed_inspects`)
- [ ] **안내·도크 복귀 직접 Action 확인**
  - 액션: `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
  - 탐색 → 안내/복귀 전환 시 `stop_coverage_then()`이 `coverage_status.paused == True` 또는 `odom` 정지를 확인한 뒤 목표를 보내 제어권 충돌이 없는지 실기 확인할 것.
  - 공유기 지연 수락 시 세대 번호(`seq`) 취소 가드 정상 동작 확인할 것.
- [ ] **구 인터페이스 제거 확인**
  - `trace_coordinator` 내부에서는 구 `ExecuteRoute`, `NavControl`, `RobotPose`, `ValidatePath`를 100% 제거 완료. (`trace_interfaces` 내 구 파일 정리는 전 파트 전환 완료 후 협의)

### 4-4. DB (`trace_storage`) 파트

- [ ] **공유 DB 경로 일치 확인**
  - 환경변수 `TRACE_PATROL_DB` (기본값 `runtime/logs/trace-ui-verification/patrol.sqlite3`)를 관제·UI/Gateway가 동일하게 바라보는지 확인.
- [ ] **데이터 계약 확인**
  - `record_observation`: 순찰(`PATROLLING`) 및 탐색 후보 발견 시 저장 (`seen_at`은 UTC `datetime`)
  - `mark_gone`: `SPOT_VERIFY` 실패 시 `status = 'GONE'` 마킹
  - `remove_observation`: `ARRIVED_HANDOFF` 상태에서 `CMD_FINISH`(수령 완료) 시에만 삭제
  - `add_unresolved`: `schema.sql`의 `CHECK (reason IN ('NOT_FOUND', 'ABORTED'))` 계약 준수 (`NOT_FOUND` 또는 `ABORTED`만 저장)

---

## 5. 주요 설계 결정 및 4단계 탐색(Dictionary vs Queue) 트레이드오프

### 5-1. 기존 1차 통합 대비 주요 변경 요약

| 영역 | 기존(1차 통합) | 변경 후(`feat/coordinator-final-direct-nav2`) |
|---|---|---|
| **AMR 주행 인터페이스** | 커스텀 `ExecuteRoute` · `NavControl` · `RobotPose` · `ValidatePath` | Direct-Nav2 전환 (`amcl_pose`+`odom` 분리, 탐색 `/coverage/command`, 안내·복귀 `/{ns}/navigate_to_pose` + `seq` 취소 가드 + `stop_coverage_then()`) |
| **패키지 구조** | 기능별 다수 파일 분산 | **3파일 실행 구조** (`coordinator_node.py`, `nav_adapter.py`, `mission_helpers.py`) + **3파일 테스트 구조** |
| **미션·순찰·DB** | 단일 정상 시나리오만 처리 | 다중 미션 대기열(`MissionQueue`), 정기 순찰(`PATROLLING`·`patrol_zones`), DB 우선 현장 재확인(`SPOT_VERIFY`), GUIDE 우선 순차 도크 복귀(`RETURNING_DOCK`) |
| **사람 추적 안내** | 출발 확인 후 단순 직행 | `TRACE_사람추적_안내_시나리오.drawio`(PR #33) 기반 STEP 1~4 (PIN 인증 → 1명 등록 → 3초/3.5m PAUSE, 1초/2.0m RESUME, 30초 장기 이탈, 카메라 오류 분리, 도착·중단 시 추적 종료) |
| **4단계 탐색 & 실패 복구** | `selected_zones` 단발 실행 | `SearchStageQueue` 기반 단계별 확대 탐색(`FC-05`, 완료/미완료 구역 구분) + 안내 주행 실패 재시도 후 `ABORTED` 전환 |

### 5-2. 4단계 탐색에서 "밖은 Dictionary/리스트 겸용 → 안은 Queue" 구조를 쓴 이유

관제 내부 실행은 `collections.deque` 기반 `SearchStageQueue`로 단순화하되, UI 입력 입구(`normalize_search_stages()`)는 Dictionary와 리스트를 모두 받아 Queue로 변환하도록 설계했습니다.

- **단순 1차원 Queue(리스트)만 UI 입력으로 쓸 때의 단점 4가지:**
  1. **단계 묶음(경계) 표현 불가:** 예컨대 1단계에서 두 로봇이 `["zone_a", "zone_b"]`를 동시에 훑고, 미발견 시 2단계 `["zone_c", "lobby"]`로 확대(`FC-05`)해야 할 때, 단순 1차원 리스트 `["zone_a", "zone_b", "zone_c", "lobby"]`만 받으면 어디까지가 1단계이고 어디부터가 2단계 확대인지 경계를 알 수 없음 *(2차원 리스트 또는 단계별 Dictionary로 해결)*.
  2. **단계별 메타데이터 확장 한계:** 단순 Queue는 순서만 담을 수 있어 향후 단계명·가중치·로봇 지정 등 부가 정보를 붙이기 어려움.
  3. **`pop` 이후 전체 진행 맥락 소실:** Queue는 앞에서 꺼내면 지나간 단계가 사라지므로, UI에 전체 진행률·완료 구역을 보여 주려면 보조 상태(`total_stages`, `current_stage`, `verified_zones`, `unverified_zones`)를 별도로 관리해야 함.
  4. **중간 단계 수정·건너뛰기 불편:** Dictionary는 키(`"2"`, `"zone_b"`)로 즉시 수정 가능하지만 Queue는 순차 구조라 중간 삽입·재정렬이 번거로움.

- **현재 구현(`mission_helpers.py` `normalize_search_stages` + `SearchStageQueue`)의 해결 방식:**
  - **외부 입력:** UI가 단계 Dictionary(`{"1": ["zone_a"], "2": ["zone_b"]}`), 구역 우선순위 Dictionary(`{"zone_a": 1, "zone_b": 2}`), 또는 기존 `selected_zones` 리스트 중 어떤 형식으로 보내도 자동 정규화해 수용.
  - **내부 실행:** 정규화된 단계 목록을 `deque` Queue에 적재해 `pop_next_stage()`로 1단계씩 깔끔하게 꺼내 실행하고, `snapshot()`으로 `current_stage / total_stages / verified_zones / unverified_zones`를 `/mission/queue_status`에 그대로 제공.

---

## 6. (선택) 실기·공유기 안정성용 런타임 최적화 메모

기능 구현과는 별개로, 실기 통합 중 CPU/네트워크 부하가 보이면 아래 3가지를 적용할 수 있습니다.

- [ ] `odom` 초당 40회(`2대 × 20Hz`) 수신마다 `BOOT` 이후에도 `self._lock`을 잡는 `_on_nav_signal` 호출 제거 (`if self.state == 'BOOT':` 가드 추가)
- [ ] `WAITING_USER_CONFIRM` 대기 중 4Hz `/mission/ui_state` 타이머가 큰 `pending_candidate.snapshot_jpeg` 바이트를 매초 4번 중복 발행하는 문제 억제
- [ ] `self._lock` 내부의 `PatrolStore` SQLite 쓰기 구간을 Lock 밖으로 분리 (+ `use_health_monitor=False`일 때 `/system/health_status` 구독 생략)

---

## 7. 빌드·가상 테스트·실기 점검 명령어

```bash
# 1) 관제 패키지 단독 빌드 + 격리 도메인(189) 가상 테스트 13건 실행
source /opt/ros/jazzy/setup.bash
cd <저장소 경로>/ros2_ws
colcon build --packages-select trace_coordinator
source install/setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=189 pytest -v src/trace_coordinator/test

# 2) 실기/합동 실행 시 토픽·QoS 빠른 점검
ros2 topic info -v /robot1/amcl_pose
ros2 topic info -v /robot1/odom
ros2 topic echo /mission/queue_status --once
ros2 topic echo /navigation/coverage_status --once
```
