# TRACE 시스템 인터페이스 호환성 상세 분석 (`INTERFACE_COMPATIBILITY.md`)

기준 리비전: `origin/main` (`48e5d2d`) vs `origin/integration/eunjeong-trace-robustness` (`3e8ddc9`).

---

## 1. ROS 2 공통 인터페이스 (14종 IDL) 대조표

`trace_interfaces`의 14종 IDL은 `main`(`48e5d2d`)과 개선 관제(`3e8ddc9`) 간 **100% 동일**하다.

| 종류 | 이름 | 토픽 / 서비스 / 액션 경로 | QoS / 방향 | 생산자 ↔ 소비자 정합성 |
|---|---|---|---|---|
| Msg | `RobotPose` | `/robot{1,2}/robot_pose` | `BEST_EFFORT`, `KEEP_LAST(5)` | `trace_navigation`/`trace_fakes` → `trace_coordinator` (**정합**) |
| Msg | `DetectionEvent` | `/robot{1,2}/perception/detections` | `RELIABLE`, `KEEP_LAST(10)` | `trace_perception`/`trace_fakes` → `trace_coordinator` (**정합**, 실비전 빈 `zone_id`는 관제 `detection_zone.py`가 보정) |
| Msg | `GuardAlert` | `/robot{1,2}/perception/guard_alert` | `RELIABLE`, `KEEP_LAST(10)` | `trace_perception`/`trace_fakes` → `trace_coordinator` (**부분 주의:** 실비전은 `is_missing=false` 복구 미발행) |
| Msg | `PerceptionStatus` | `/robot{1,2}/perception/status` | `RELIABLE`, `KEEP_LAST(5)`, 1Hz | `trace_perception`/`trace_fakes` → `trace_coordinator` (**정합**) |
| Msg | `SystemHealth` | `/system/health_status` | `RELIABLE`, `TRANSIENT_LOCAL(10)` | `trace_monitor`(미구현) → `trace_coordinator`, `trace_ui/ros_bridge` (**IDL 정합, 발행자 미구현**) |
| Msg | `MissionUiState` | `/mission/ui_state` | `RELIABLE`, `TRANSIENT_LOCAL(10)`, 4Hz+이벤트 | `trace_coordinator` → `trace_ui/ros_bridge` (**타입 정합, 의미론 충돌 2건 존재**) |
| Srv | `SubmitLostItem` | `/ui/submit_request` | Request/Response | `trace_ui` → `trace_coordinator` (**주의:** UI가 `selected_zones`에 전 구역을 붙여 확대 탐색 무력화) |
| Srv | `ConfirmCandidate` | `/ui/confirm_candidate` | Request/Response | `trace_ui` → `trace_coordinator` (**정합**) |
| Srv | `ConfirmDeparture` | `/ui/confirm_departure` | Request/Response | `trace_ui` → `trace_coordinator` (**정합**) |
| Srv | `ControlMission` | `/ui/control_mission` | Request/Response (`0:RESUME, 1:ABORT, 2:FINISH`) | `trace_ui` → `trace_coordinator` (**충돌:** 길 막힘 시 UI가 `FINISH` 미전송) |
| Srv | `NavControl` | `/robot{1,2}/nav_control` | Request/Response (`0:PAUSE, 1:RESUME, 2:STOP`) | `trace_coordinator` → `trace_navigation`/`trace_fakes` (**정합**, 12s vs 15s 타임아웃 일치) |
| Srv | `SetPerceptionMode` | `/robot{1,2}/set_perception_mode` | Request/Response (`0~5`) | `trace_coordinator` → `trace_perception`/`trace_fakes` (**주의:** 실패 응답 무검사, 영문 `text_prompts` 계약, `MODE_PATROL_PLUS_RESEARCH=2` 실비전 미지원) |
| Srv | `ValidatePath` | `/navigation/validate_path` | Request/Response (`robot1` 전용) | `trace_navigation` 제공, 관제·UI 현재 미호출 |
| Action | `ExecuteRoute` | `/robot{1,2}/execute_route` | Goal/Feedback/Result (`TASK 0~5`) | `trace_coordinator` → `trace_navigation`/`trace_fakes` (**정합**, `TASK_PATROL=0`·`TASK_RETURN_DOCK=5`는 관제 미호출) |

---

## 2. UI 통합 및 상태 계약 — 핵심 8개 질의 정밀 검증

| # | 핵심 검증 질문 | 코드 근거 및 실제 동작 | 결론 |
|---|---|---|---|
| **1** | UI는 길 막힘 이후 자동 `IDLE` 복귀를 기대하는가? | `UserView.js:25` (`occupied = Boolean(mission?.mission_id) && mission.outcome !== "BLOCKED"`), `UserView.js:195` (`retry-search`가 `FINISH` 없이 즉시 `/api/missions` 재호출), `main.py:409` 주석(`길 막힘은 관제가 자동으로 대기로 돌아가므로`) | **예 (자동 IDLE 가정)** |
| **2** | Coordinator는 `CMD_FINISH`를 기다리는가? | `coordinator_node.py:854-873` (`_end_route_locked('ROUTE_FAILED', ...)`가 `mission_result=3`과 `mission_id`를 유지하고 `CMD_FINISH` 수신 및 양 로봇 정지 확인 후에만 `_reset_to_idle_locked()` 수행) | **예 (`CMD_FINISH` 필수 대기)** |
| **3** | 관리자 종료 버튼이 실제로 활성화되는가? | `AdminView.js:45`: `FINISH: (ended && mission.outcome !== "BLOCKED") || stopped`. 길 막힘(`ROUTE_FAILED`) 시 `mission_result=3` → `ended=true`, `outcome="BLOCKED"` → **`FINISH=false`, `ABORT=false`, `RESUME=false` (3개 버튼 전부 비활성, 영구 데드락)** | **아니오 (길 막힘 시 비활성 결함 `DEF-03`)** |
| **4** | `PAUSED_FAULT` 상태를 UI에서 표시할 수 있는가? | 관제가 `fc_stage="FC-09"`, `mission_result=0`, `has_pending_candidate=false`, `waiting_departure_confirm=false`, `status_message="장애로 일시 중단했습니다..."` 발행. `AdminView.js`는 `FC-09` 알림 배너+메시지 표시 및 `RESUME`/`ABORT`/`FINISH` 모두 활성. `StaffView.js`는 `"로봇 점검 중"` 표시. 단, 이용객 화면은 장애 종료와 일반 종료를 구분하지 않고 `"요청이 종료되었습니다."`만 표시 | **관리자·직원 표시 가능 / 이용객 세부 문구 제한** |
| **5** | `CMD_RESUME`을 올바른 미션 ID로 전달하는가? | `AdminView.js:84-86`: `POST /api/missions/${encodeURIComponent(mission.mission_id)}/control` with `{command: "RESUME"}` → `main.py:438` → `ros_bridge.py` `/ui/control_mission`. `PAUSED_FAULT` 중 `mission.mission_id`가 유지되므로 정확히 일치 | **예 (정상 전달)** |
| **6** | 새 관제 상태를 Gateway가 기존 REST/WS 계약으로 전달할 수 있는가? | `ros_bridge.py`가 `MissionUiState` 전체 필드를 그대로 dict 직렬화해 `/ws/status`로 중계. 새 상태(`PAUSED_FAULT`, `ROUTE_FAILED`, `NOT_FOUND`, `STOP_FAILED`, `FC-03` 현장 재확인, `FC-05` 확대 탐색) 모두 `fc_stage`/`mission_result`/`status_message`로 전달 가능. 단, `ROUTE_FAILED`는 Gateway의 임시 `stopped` 사전에 의해 `BLOCKED`로 매핑되며, `verified_zones`/`unverified_zones` 전용 필드는 `MissionUiState`에 없어 `status_message` 문자열로만 전달 | **전송 가능 (단, `outcome="BLOCKED"` 분기 충돌 존재)** |
| **7** | UI가 최초부터 확대 탐색 구역을 포함하여 관제의 단계별 확대 탐색을 무력화하지 않는가? | `trace_ui/backend/route.py:103-106` (`RoutePlanner.plan`이 `rest = [name for name in self.zones if name not in visited]`를 무조건 뒤에 붙임) + `main.py:371-377` (`values["selected_zones"] = route["sequence"]`). 사용자가 `zone_a`만 선택해도 관제에는 `['zone_a', 'zone_b', 'zone_c']`가 전달되어 `expansion_zones = []`가 됨 | **무력화함 (심각 결함 `DEF-04`)** |
| **8** | 미션 종료 API와 실제 `IDLE` 전환 완료가 구분되는가? | `coordinator_node.py:1873-1874`: `CMD_FINISH` 서비스는 양 로봇 `CMD_STOP`을 비동기 전송하고 즉시 `success=True("종료 요청을 접수했습니다...")`를 반환. 실제 `IDLE` 전환(`mission_id=""`)은 양 로봇 정지 확인 완료 후 비동기로 발생. `UserView.js:206`은 `result.success`만 보고 즉시 `goHome()` 호출 → 직후 신규 신고 시 `이미 진행 중인 미션이 있습니다` 거절 위험 | **관제는 구분하나 UI는 미구분 (레이스 조건 존재)** |

### UI/Gateway 변경 책임 구분표

| 구분 | 대상 항목 | 최소 변경 방향 |
|---|---|---|
| **관제에서 해결 가능한 문제** | ① `SetPerceptionMode` 실패 응답 감시 및 경고/장애 처리 (`DEF-06`)<br>② 향후 `TASK_RETURN_DOCK` 및 `TASK_PATROL` 구현 시 `blocked_retry_count` 관리 | 관제 노드 내부 보강 |
| **Gateway/UI 담당자가 수정해야 하는 문제** | ① `AdminView.js:45`: `FINISH` 조건에서 `mission.outcome !== "BLOCKED"` 예외 제거(활성 미션의 종료 허용)<br>② `UserView.js`: `[다시 찾기]`/`[그만 찾기]` 시 미션이 활성 상태면 `FINISH` 호출 후 `mission_id==""` 확인 뒤 신규 신고<br>③ `main.py:422` `customer_commands`: `"BLOCKED"` 결과에도 고객 `FINISH` 허용 여부 반영<br>④ `UserView.js:206` `finish()`: REST `success` 이후 WS `mission_id==""` 확인 또는 대기 안내<br>⑤ `main.py:371` / `route.py`: 관제 전송 `selected_zones`는 고객 선택 구역(`visited`)만 보내고, 예상 전체 경로는 별도 표시용으로 분리 | UI/Gateway 최소 수정 (기능 전면 재구현 금지) |
| **공통 계약 합의가 필요한 문제** | ① 길 막힘 이후 정책 확정: **자동 도크 복귀 + 자동 IDLE(기존 설계)** vs **안전 정지 + `CMD_FINISH` 수동 종료(현재 관제 `3e8ddc9`)**<br>② `RESULT_ABORTED(3)`의 길 막힘 vs 관리자 중단 구분 방식(`MissionUiState` 확장 여부)<br>③ 한/영 번역 책임: `origin/test-trace-mock-verification`(`7f3f0f0`)의 UI 영문 클래스명 변환을 공식 팀 계약으로 `main`에 확정 병합<br>④ `origin/test-trace-mock-verification`(`9605a86`)의 UI→AMR 직접 순서 전송을 유지할지, 관제 SSOT 경유로 단일화할지 합의 | 파트 1·2·3 합동 계약 확정 |

---

## 3. AMR (`trace_navigation`) vs `trace_fakes` vs 관제 정밀 대조

| 기능 항목 | 실제 `trace_navigation` | 가짜 `trace_fakes` (`fake_navigation_node`) | 개선 관제 (`3e8ddc9`) 가정과 일치 여부 |
|---|---|---|---|
| `ExecuteRoute` Goal 수락/거절 | `reserve_goal()` 원자적 예약, `STATE_IDLE` 아니면 `REJECT`, `frame_id=='map'`·길이 일치·`task_type 0~5` 검사 | 실제 `RouteExecutor.reserve_goal()` 그대로 상속 | **완전 일치** |
| `ExecuteRoute` Feedback | `current_waypoint_index`, `total_waypoints`, `current_zone_id`, `progress` 웨이포인트 시작마다 발행 | 동일 (`RouteExecutor._publish_feedback`) | **완전 일치** (`_on_search_feedback` 활용) |
| `verified_zones` / `unverified_zones` | 동일 `zone_id` 모든 웨이포인트+관찰 완료 시에만 `verified_zones`, 미완료 전부 `unverified_zones` | 동일 (`compute_zone_summary`) | **완전 일치** (`apply_route_zones`가 엄격 검증) |
| `CMD_PAUSE` / `CMD_RESUME` | Nav2 취소 + `odom` 정지 확인 후 `STATE_PAUSED`, 재개 시 멈춘 `current_waypoint_index`부터 재전송 | 직선 보간 즉시 정지(odom 미검증), 재개 동일 | **일치** (단, 실물에서는 `PAUSE`가 최대 12초 소요 가능) |
| `CMD_STOP` 실제 정지 의미 | 실행 중: Cancel 수락 + `STATUS_CANCELED` + `odom` 속도 `<=0.02 m/s, 0.05 rad/s` 확인(최대 12초). IDLE: `is_odom_stopped()` 확인 | 즉시 `OUTCOME_CANCELED`, `is_odom_stopped()` 항상 `True` (`reject_stop` 파라미터로만 실패 주입) | **일치** (관제 `stop_response_timeout_sec=15.0 > 12.0`). **주의:** 실물에서 `/robotX/odom` 미수신 시 `_has_odom=False`로 `True` 반환하므로 실물 검증 시 odom 발행 확인 필수 |
| 웨이포인트 도착 후 스캔 | `TASK_SEARCH`/`PATROL` 구역 최종 지점에서 360° 4단계 `Spin` + 2초 대기(`enable_waypoint_scan=True`, 구역당 16~25초 추가) | `waypoint_dwell_sec=0.0`, `enable_waypoint_scan=False` (즉시 완료) | **시간차 주의:** Fake는 빠르나 실물은 구역당 20초 이상 추가 소요 → `spot_verify_timeout_sec`(90초) 실측 재검증 필요 |
| `TASK_SPOT_VERIFY` (2) | 도착 후 2초 정지 관찰만 수행(360° 회전 없음) | 0초 대기 즉시 완료 | **일치** (관제가 완료 후 `spot_verify_observe_sec=10s` 추가 관찰) |
| `TASK_RETURN_DOCK` (5) / `TASK_PATROL` (0) | 구현 완료 (`TASK_RETURN_DOCK` 실물 T7 통과) | 구현 완료 (`block_return_dock` 지원) | **관제 미호출** (후속 구현 필요) |
| 위치 신호 단절 / `is_localized` | `PoseBridge` 15Hz 발행, `tf_stale_sec=5.0`, `max_amcl_cov=0.5`, TF 실패 시 `is_localized=False` 계속 발행 | 10Hz 발행, `publish_pose`/`is_localized` 파라미터로 주입 | **일치** (관제 `is_localized=False` 즉시 감지 + 3초 타임아웃 감지) |

---

## 4. Vision (`trace_perception`) vs `trace_fakes` vs 관제 정밀 대조

| 항목 | 실제 `trace_perception` (`48e5d2d`) | 가짜 `fake_perception_node` | 관제 (`3e8ddc9`) 호환성 및 조치 |
|---|---|---|---|
| 실행 파일 / 노드명 / 네임스페이스 | `perception_node` / `trace_perception_node` / **로봇별 `/robot1`, `/robot2` 필수** (`/`이면 즉시 `SystemExit`) | `fake_perception_node` / 로봇별 `/robot1`, `/robot2` | **본 브랜치 `central_system.launch.py` 수정으로 정합 확보** |
| 전용 설정 YAML | `trace_perception/config/perception.yaml` (`/**`, 17개 키 필수, 누락 시 `SystemExit`) | `trace_params.yaml` + 시나리오 인자 | **본 브랜치 `central_system.launch.py`에서 `perception.yaml` 자동 로드** |
| 카메라 입력 토픽 | `/{ns}/oakd/rgb/image_raw/compressed`, `/{ns}/oakd/stereo/image_raw/compressedDepth`, 각 `camera_info` (`BEST_EFFORT`) | 카메라 불필요 | `trace_params.yaml` 템플릿과 일치 |
| `SetPerceptionMode` 지원 모드 | `0(IDLE)`, `1(PATROL)`, `3(ACTIVE_SEARCH)`, `4(SPOT_VERIFY)`, `5(GUARD)`. **`2(PATROL_PLUS_RESEARCH)`는 `ValueError` 거부** | `0~5` 모두 수락 | 현재 관제는 `0, 3, 4, 5`만 사용하므로 호환. 단 `SetPerceptionMode` 실패 응답(`success=false`)을 관제가 확인하지 않음(`DEF-06`) |
| 검색어 (`raw_query_ko` vs `text_prompts`) | `raw_query_ko` **무시**, 영문 `text_prompts`만 사용(비어 있으면 거부) | 검색어 무시(파라미터 `item_label` 고정 발행) | **불일치(`DEF-05`):** UI 영문 변환(`7f3f0f0`)을 `main`에 반영해 **UI 변환 → 관제 패스스루 → 비전 영문 추론**으로 책임 확정 |
| `DetectionEvent.zone_id` & `active_zones` | `zone_id=""` 공백 발행, `active_zones` 필터 미적용, `frame_id="map"` | `item_zone` 발행(`omit_zone_id=true` 옵션 지원), `active_zones` 필터 적용 | 관제 `detection_zone.py`가 빈 `zone_id`를 `object_pose` + `zone_areas.yaml` + 피드백으로 보정(**정합**) |
| `rejected_points` / `target_point` | 0.6m 반경 거절 억제 및 재확인/가드 타깃 매칭 구현 | 0.6m 거절 억제 구현 | **일치** |
| `GuardAlert` | 5초 초과 미확인 시 `is_missing=true` 1회 발행. **재발견 시 `is_missing=false` 미발행** | `guard_recover_after_sec` 후 `is_missing=false` 발행 | **차이(`DEF-08`):** 파트 2 보완 권고 |
| 모델·GPU·카메라 미준비 시 안전 | 모델 로드 실패 시 `__init__`에서 5초 무한 재시도(서비스·토픽 미생성). 카메라 끊김 시 3초 후 `ERR_CAMERA_LOST` 발행 | 즉시 기동, `error_code` 주입 가능 | 관제 `require_ready_before_submit=true`가 서비스·토픽·`error_code`를 사전 검사해 **미준비 출발 차단 (`PASS`)** |

---

## 5. Monitor (`trace_monitor`) 연결 및 실행 모드 대조

- **설계 사양:** 노드 `/trace_health_monitor_node`, 구독 `/robot{1,2}/robot_pose`, `/robot{1,2}/perception/status`, 발행 `/system/health_status` (`SystemHealth`, `RELIABLE + TRANSIENT_LOCAL`).
- **현재 구현 상태:** `ros2_ws/src/trace_monitor/`는 `README.md`만 존재(미구현, 선택 기능).
- **Monitor 미사용 모드 (`use_health_monitor:=false`, 기본값):**
  - Coordinator가 `RobotPose`(3초 타임아웃, `is_localized=false`)와 `PerceptionStatus`(3초 타임아웃, 비어 있지 않은 `error_code`)를 직접 감시.
  - `central_system.launch.py`가 관제 `use_health_monitor=false`를 명시 주입.
- **Monitor 사용 모드 (`use_health_monitor:=true`):**
  - 본 브랜치 `central_system.launch.py` 수정으로 `use_health_monitor:=true` 시 관제 `use_health_monitor=true`가 자동 동기화(`coordinator_use_health_monitor:=auto`).
  - Coordinator는 `robot_id==""`의 `is_ready`를 READY 조건에 포함하고, `severity==SEVERITY_CRITICAL` 수신 시 `message`가 아닌 `severity`/`error_code` 기준으로 즉시 `PAUSED_FAULT` 진입 및 신고 거절.
  - **주의:** 현재 `trace_coordinator`는 `/system/health_status` 자체의 heartbeat timeout(모니터 노드 다운)은 감지하지 않음(`README.md` 명시). Monitor 구현 후 실전 적용 시 고려 항목.
