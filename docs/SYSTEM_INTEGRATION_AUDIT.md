# TRACE 전체 시스템 통합 감사 최종 보고서 (`SYSTEM_INTEGRATION_AUDIT.md`)

- **작성일:** 2027-01-01 (KST)
- **작업 위치:** `~/trace-system-integration/` (독립 클론, 브랜치 `audit/system-bringup-integration`)
- **공식 저장소:** `https://github.com/qownsdud/Trace`
- **수행 범위:** 정적 분석, 4개 리비전 비교, Bringup 최소 개선, Preflight·17개 시나리오 하네스 준비, Python 문법·Git 정적 검증 (기존 ROS 회귀 시험 충돌 방지를 위해 ROS/colcon/pytest/Gazebo/실물 주행 미실행)

---

## 1. 작업 보호 및 로컬 자산 확보 현황

본 감사는 기존 작업 디렉터리(`~/Trace` 등)를 수정하지 않고 신규 독립 디렉터리 `~/trace-system-integration/`에서 수행했다.

> [!IMPORTANT]
> **로컬 자산(`~/trace-ai/`, `~/ai-orchestrator/`) 미존재 확인 (`jeong-xps` 호스트)**
> 현재 호스트(`jeong-xps`) 파일시스템을 읽기 전용으로 점검한 결과, `~/trace-ai/` (`complete-runs/20270101-094323/`, `codex-audit/` 로컬 커밋 `202df71`, `night-runs/`, `agy/`, `eval/`, `qa/`) 및 `~/ai-orchestrator/` 디렉터리와 실행 중인 `tmux` 세션이 존재하지 않는다.
> 따라서 **리비전 C(로컬 최종 candidate 스냅샷)**, **리비전 D(Monitor 포함 로컬 통합본)**, **Codex `202df71` 산출물**은 미확보(`UNKNOWN`)로 명시하며 내용을 추정하지 않았다. 대신 공식 원격 저장소의 `origin/main`과 `origin/integration/eunjeong-trace-robustness` 고정 스냅샷, 그리고 관련 팀 브랜치를 전수 대조하고, `tools/integration/` 아래에 Preflight 및 17개 시나리오 하네스를 신규 구축했다.

---

## 2. 비교 대상 4개 리비전 및 SHA 기록

| 구분 | 대상 | 확보 상태 | 고정 SHA / 브랜치 | 비고 |
|---|---|---|---|---|
| **A** | 기존 `main` | **확보 완료** | `48e5d2d15aa88a5b29aca759d32362849ddc57d9` (`origin/main`) | `feat(perception): 비전 노드 1차 통합 (#30)` 포함. 로컬 `~/Trace`의 `main`(`714a91a`)보다 3커밋 앞섬 |
| **B** | 원격 개선 관제 | **확보 완료** | `3e8ddc9c5fed54562d2f4b6b524d67c5a5310cc6` (`origin/integration/eunjeong-trace-robustness`) | `origin/main`(`48e5d2d`) 기준 fast-forward +17커밋 (`01-stop-and-idle` ~ `08-spot-verification`) |
| **C** | 로컬 최종 candidate | **미확보 (`UNKNOWN`)** | N/A (`~/trace-ai/complete-runs/20270101-094323/` 부재) | 해당 PC/스냅샷 반입 후 동일 기준 재감사 필요 |
| **D** | Monitor 포함 로컬 통합본 | **미확보 (`UNKNOWN`)** | N/A (`main`/`B` 모두 `trace_monitor`는 README 스켈레톤) | `trace_monitor` 구현본 확보 후 재감사 필요 |

### 참고: `origin` 미병합 활성 팀 브랜치 (참고 대조용)
- `origin/test-trace-mock-verification` (`dddf449`): UI 다국어/영문 클래스명 번역(`7f3f0f0`), 가로 지도, 도킹 표시, AMR 직접 순서 전송(`9605a86`) 포함. **아직 `main` 미병합.**
- `origin/feat/coverage-exploration` (`fb0fbc0`): 커버리지 격자 탐색 및 1줄 E2E 러너·실물 검증 기록(`20261231-142053`).
- `origin/feat/perception-patrol-v5` (`42a801d`): Dual YOLO 순찰 공간 필터, SigLIP2 분류, SLAM 벽 필터.

---

## 3. 리비전 A(`main`) vs 리비전 B(`integration/eunjeong-trace-robustness`) 구조 비교

`git diff --stat 48e5d2d..3e8ddc9` 결과: **30개 파일 변경 (+4,740 / -301줄)** — 변경 범위는 `trace_coordinator`, `trace_fakes`, `docs/04_detailed_design.md`, `docs/05_integration_guide.md`로 한정된다.

| 비교 항목 | A. `origin/main` (`48e5d2d`) | B. `integration/eunjeong-trace-robustness` (`3e8ddc9`) | 계약 영향 분류 |
|---|---|---|---|
| ROS 패키지 수 | 8개 빌드 패키지 + 1개 스켈레톤(`trace_monitor`) + 비-ROS 웹(`trace_ui`) | 동일 (패키지 추가/삭제 없음) | 내부 확장 |
| 패키지/노드/실행 파일명 | `trace_coordinator` / `coordinator_node` / `trace_coordinator_node` 등 | 동일 | 계약 유지 |
| `trace_interfaces` IDL (14종) | msg 6, srv 7, action 1 | **변경 없음 (100% 동일)** | 계약 유지 |
| `trace_coordinator/package.xml` | `rclpy`, `trace_interfaces`, `trace_storage`, `trace_bringup` 등 | `+ action_msgs`, `+ python3-yaml` 추가 | 정상 의존성 보강 |
| `trace_coordinator/setup.py` | `coordinator_node` entry_point | `+ package_data={'trace_coordinator': ['zone_areas.yaml']}` 추가 | **SSOT 사본 분리 주의** |
| 관제 내부 모듈 | `coordinator_node.py`, `zone_loader.py` | `+ detection_zone.py`, `fault_recovery.py`, `readiness.py`, `search_plan.py`, `spot_verify.py`, `zone_areas.yaml` | 내부 확장 (+ SSOT 사본) |
| 관제 신규 파라미터 (6종) | 없음 | `stop_response_timeout_sec`, `recovery_stable_sec`, `spot_verify_max_age_sec`, `spot_verify_timeout_sec`, `spot_verify_observe_sec`, `use_health_monitor` | **`trace_bringup/config/trace_params.yaml` 미반영 → 본 브랜치에서 보완** |
| `trace_bringup` launch/config | `central_system.launch.py`, `robots_bringup.launch.py`, `robot_nav_stack.launch.py` | 변경 없음 (실제 비전 실행·Monitor 동기화 결함 잔존) | **본 브랜치에서 최소 개선 적용** |
| `trace_fakes` | 기본 가짜 주행·비전 노드 | 장애 주입 파라미터(`is_localized`, `reject_stop`, `omit_zone_id`, `error_code`) 추가 | 시험용 확장 |
| `trace_ui` REST/WS 스키마 | FastAPI + WebSocket `/ws/status`, `ROS_MODE=mock|real` | 변경 없음 (**길 막힘 `CMD_FINISH` 데드락 및 확대 탐색 무력화 충돌 존재**) | **팀 계약 충돌 (CONDITIONAL/BLOCKED)** |
| DB 경로 | `TRACE_PATROL_DB` 또는 상대 경로 `runtime/logs/trace-ui-verification/patrol.sqlite3` | 동일 (실행 CWD 분리 시 DB 분기 위험 지속) | 운영 주의 (`patrol_db_path` 옵션 보강) |

---

## 4. 기존 `main` 통합 검증 수준 확인 (실물 vs 가짜 엄격 구분)

`experiments/traceability.md`, `experiments/system_hybrid_check/20261231-154822-4b09/README.md`, `docs/05_integration_guide.md`와 소스코드를 대조한 결과다. **미검증 항목을 완료로 표기하지 않는다.**

| 시험 기록 | AMR | Vision | UI | Coordinator | Monitor | 실제 확인된 범위 | 미확인 범위 |
|---|---|---|---|---|---|---|---|
| `p1_06_navigation_ut` | **가짜 Nav2** + 실제 `trace_navigation` | 없음 | 없음 | 없음 | 없음 | 단위 시험 43/43 통과 | 실물 주행, 도크 복귀 |
| `p1_08_part1_integration` (`20261230-215335-dual-scan`) | **실물 TB4 2대** + 실제 `trace_navigation` | 없음 | 없음 | 없음 (CLI 시험 도구 직접 호출) | 없음 | T0~T7 8/8 통과 (위치 발행 ~11Hz, 2대 동시 탐색, 안내 이동 T5, 도크 앞 복귀 T7, 최소 거리 1.337m) | 관제 연동, 실제 장애물 차단(T5b/T7b), 실제 도킹 |
| `trace_ui_contract` / `trace_ui_mock` | 없음 | 없음 | **실제 UI/Gateway** | 가짜(Mock/Fake DDS) | 가짜 | REST/WS 계약 및 화면 흐름 | 실제 관제·로봇 연동 |
| `system_hybrid_check` (`20261231-154822-4b09`, `main cf8f6c5`) | **실물 TB4 2대** + 실제 `trace_navigation` | **가짜 Vision** (`fake_perception_node`) | **실제 UI/Gateway** | **실제 Coordinator** (`cf8f6c5`) | **미실행** | ① `fix_pose.py` 후 관제 신고 → 로봇 1 구역 C 이동, ② 웹 신고 → 관제 → 실물 로봇 이동 육안 확인 (**예비 시험, 판정 보류**) | **후보 수락 → 안내 → 도착 → 종료 전체 시나리오 미검증**, 후보 거절 재개, 2대 동시 이동·거리 기록, 반복 성공률, 도크 복귀, 미발견·길 막힘·신호 끊김, 실제 카메라/비전 |
| `trace_coordinator/test` (리비전 B) | **가짜 주행** / Unit mock | **가짜 비전** / Unit mock | 없음 | **실제 Coordinator** (`3e8ddc9`) | Unit mock | 단위/Fake 통합 테스트 코드 11종 작성 | 실물 로봇/실제 UI/실제 비전/실제 Monitor 검증 기록 없음 |
| `trace_perception` (`48e5d2d`) | 없음 | **실제 노드 코드** (`#30`) | 없음 | 없음 | 없음 | 단위·가짜 카메라 테스트 코드 존재 | **관제·실물 로봇과의 통합 시험 0회** |

### 기존 `main`에서 성공한 동작 중 새 관제 적용 후 반드시 유지해야 할 회귀 기준
1. **R1:** `trace_navigation` 2대 실물 기동 및 `/robot{1,2}/robot_pose` 10~20Hz 발행 (`is_localized=true`)
2. **R2:** `BOOT -> IDLE` READY 달성 (`FC-01 READY 달성`) 및 미준비 상태 신고 거절
3. **R3:** CLI(`/ui/submit_request`) 단일 구역(`zone_c`) 신고 → 로봇 1 해당 구역 이동
4. **R4:** Web UI(`ROS_MODE=real`) 신고 → Gateway → Coordinator → 실물 로봇 이동 출발
5. **R5:** `CMD_STOP` 수동/비상 정지 및 `CMD_ABORT -> CMD_FINISH` 연속 종료 후 신규 신고 접수
6. **R6:** `trace_navigation` 단독 `TASK_RETURN_DOCK=5` 도크 앞 복귀(T7) 동작 호환성 유지

---

## 5. 통합 가능성 최종 평가표 (리비전 B `3e8ddc9` → `main` `48e5d2d` 반영 기준)

> 판정 기준: `MERGE_READY` (계약 유지 + 필수 시험 통과) / `STATIC_COMPATIBLE` (정적 계약 정합, 통합 시험 필요) / `CONDITIONAL` (UI/AMR/Vision 수정 또는 설정 조정 필요) / `BLOCKED` (핵심 인터페이스 불일치 또는 안전 문제) / `UNKNOWN` (구현 또는 시험 근거 부족)

| 평가 영역 | 기존 `main` (`48e5d2d`) 상태 | 현재 Candidate (`3e8ddc9` + 본 브랜치 Bringup 보완) | 판정 | 변경 필요 여부 및 실물 검증 조건 |
|---|---|---|---|---|
| **관제 ↔ UI** | 정상 흐름만 1차 구현(길 막힘·미발견·장애 미구현) | ① 길 막힘(`ROUTE_FAILED`, `result=3`) 시 AdminView `FINISH` 버튼 비활성 & UserView 자동 IDLE 가정으로 **UI 영구 데드락 발생**. ② Gateway가 미선택 구역까지 `selected_zones`에 붙여 보내 **관제 2단계 확대 탐색(`FC-05`) 무력화**. ③ `FINISH` API 접수 응답과 실제 `IDLE` 전환(`mission_id==""`) 비동기 시차 존재. ④ `PAUSED_FAULT` 재개/종료는 AdminView와 정합 | **`CONDITIONAL`** *(길 막힘 경로 UI 조작 기준 `BLOCKED`)* | UI/Gateway 수정(`AdminView.js` BLOCKED 종료 허용, `UserView.js` FINISH 후 재신고, `main.py` 지정 구역만 전달 또는 계약 합의) 필수. 수정 후 Fake/Hybrid UI E2E 검증 필요 |
| **관제 ↔ AMR** | `TASK_SEARCH`, `PICKUP`, `ESCORT`, `PAUSE/RESUME/STOP` 1차 연결 | `CMD_STOP` 12초(AMR) vs 15초(관제) 정지 확인 규약 정합. `STATUS_BLOCKED`/`FAILED`, `verified_zones`/`unverified_zones`, `TASK_SPOT_VERIFY` 정합. 단, `TASK_RETURN_DOCK`·`TASK_PATROL` 관제 미구현, `/navigation/validate_path` 미호출 | **`STATIC_COMPATIBLE`** *(도크 복귀·순찰 제외)* | 실물 2대 환경에서 `CMD_STOP` odom 정지 확인, `enable_waypoint_scan=true` 체류 시간 대비 `spot_verify_timeout_sec` 실측, 길 막힘 차단 시험 필수 |
| **관제 ↔ Vision** | `central_system.launch.py`가 단일 `/` 네임스페이스로 비전 실행 시도 → 즉시 크래시 | 본 브랜치에서 `central_system.launch.py` 로봇별 네임스페이스 + `perception.yaml` 수정 완료. `detection_zone.py`로 빈 `zone_id` 보완. **단, ① `main` UI 한글 신고 → 관제 그대로 `text_prompts` 전달 → Vision 영문 전용 불일치, ② `SetPerceptionMode` 실패 응답(`success=false`) 관제 무검사, ③ 실제 Vision `GuardBranch` 회복 시 `is_missing=false` 미발행** | **`CONDITIONAL`** | `origin/test-trace-mock-verification`(`7f3f0f0`) 영문 클래스 번역 병합 또는 영문 입력 합의, 관제 `SetPerceptionMode` 실패 콜백 처리 권장, 실물 카메라/GPU 통합 시험 필수 |
| **관제 ↔ Monitor** | `trace_monitor` 미구현, `central_system.launch.py` 파라미터 미동기화 | 본 브랜치에서 `use_health_monitor` ↔ `trace_coordinator_node` 자동 동기화 반영. Monitor 미사용 모드 정적 정합. **공식 `trace_monitor` 노드 미구현 및 로컬 Monitor 통합본(D) 미확보** | **미사용: `STATIC_COMPATIBLE` / 사용: `UNKNOWN` (`BLOCKED`)** | Monitor 미사용은 즉시 시험 가능. Monitor 사용은 `trace_monitor` 구현본 확보 및 S16 통합 시험 후 판정 |
| **관제 ↔ Storage** | `record_observation`, `remove_observation`, `add_unresolved` 1차 연동 | 현장 재확인(`find_observations`) 및 인계 시 원본+재검출 동시 삭제 추가. 스키마 100% 정합. 단, `TRACE_PATROL_DB` 미통일 시 CWD별 DB 분리 위험, `image_uri`는 Gateway 스냅샷 저장에 의존 | **`STATIC_COMPATIBLE`** | 실행 시 `TRACE_PATROL_DB` 절대 경로 통일(`patrol_db_path` 옵션 활용) 및 실제 관제+Gateway 동시 실행 DB 검증 필요 |
| **전체 Bringup** | `use_perception` 즉시 크래시, `use_health_monitor` 미동기화, `trace_params.yaml` 신규 6파라미터 누락 | 본 브랜치(`audit/system-bringup-integration`)에서 `central_system.launch.py`, `trace_params.yaml`, `package.xml` 최소 개선 완료, 기존 CLI 호환성 100% 유지 | **`STATIC_COMPATIBLE`** | `colcon build` 및 `FAKE`/`HYBRID`/`REAL` 실제 기동 검증 필요 |
| **Fake 통합** | `test_fakes_integration.py` 존재(실행 기록 미첨부) | 단위/Fake 통합 테스트 11종 + `tools/integration/` Preflight·17개 시나리오 하네스 준비 완료 | **`STATIC_COMPATIBLE`** | 기존 AI 회귀 시험 종료 후 격리 `ROS_DOMAIN_ID`에서 `pytest` 및 하네스 실행 필요 |
| **Hybrid 통합** | 예비 시험 1회(`20261231-154822-4b09`): 이동 출발만 확인 | 관제 안전 정지·장애 복구·미발견·확대 탐색 로직 보강되었으나 실물 미검증. UI 길 막힘 데드락 주의 | **`CONDITIONAL`** | UI 길 막힘/확대 탐색 조치 후 실물 2대 + `record_run.py` 전체 시나리오(S01~S10, S15, S17) 검증 필요 |
| **Real 통합** | 실제 비전 노드 통합 시험 0회 | Bringup 실행 크래시 해소됐으나 한/영 프롬프트 계약(`main` 미병합), 실물 카메라·TF·GPU 추론·정지 확인 전부 미검증 | **`CONDITIONAL` → 미검증** | 영문 검색어 계약 반영 + GPU/가중치/카메라 Preflight 통과 + 실물 2대 전체 시나리오 검증 필수 |

---

## 6. 핵심 결함 등록표 (Defect Register)

| ID | 심각도 | 영역 | 결함 요약 | 근거 파일 | 해결 상태 / 담당 |
|---|---|---|---|---|---|
| **DEF-01** | **CRITICAL** | Bringup ↔ Vision | `central_system.launch.py use_perception:=true`가 `/` 네임스페이스 단일 노드 + `trace_params.yaml`로 실행해 즉시 `SystemExit` 크래시 | `trace_bringup/launch/central_system.launch.py`, `trace_perception/perception_node.py:48-76` | **본 브랜치에서 수정 완료** |
| **DEF-02** | **HIGH** | Bringup ↔ Monitor | `central_system.launch.py use_health_monitor:=true`가 `trace_coordinator_node`의 `use_health_monitor` 파라미터를 `true`로 설정하지 않아 Monitor 무력화 | `trace_bringup/launch/central_system.launch.py` | **본 브랜치에서 수정 완료** (`auto` 자동 동기화) |
| **DEF-03** | **HIGH** | UI ↔ Coordinator | 길 막힘(`STATUS_BLOCKED` → `ROUTE_FAILED`, `mission_result=3`) 시 UI가 자동 IDLE을 가정해 `AdminView` `FINISH` 버튼 비활성 & `UserView` `[다시 찾기]` 실패 → **UI 영구 데드락** | `trace_ui/frontend/src/pages/AdminView.js:45`, `UserView.js:25,195`, `trace_ui/backend/main.py:422`, `coordinator_node.py:854` | **미해결 (UI/관제 계약 합의 및 UI 수정 필요)** |
| **DEF-04** | **HIGH** | UI ↔ Coordinator | Gateway `RoutePlanner.plan()`이 미선택 구역까지 모두 `selected_zones`에 붙여 보내 관제 2단계 확대 탐색(`FC-04 -> FC-05`)이 완전 무력화되고 `spot_verify` 허용 구역도 과확장됨 | `trace_ui/backend/main.py:371-377`, `trace_ui/backend/route.py:103-106`, `coordinator_node.py:1666` | **미해결 (Gateway 수정 또는 계약 합의 필요)** |
| **DEF-05** | **HIGH** | UI ↔ Coordinator ↔ Vision | `main` 기준 UI는 한글 신고 전송, 관제는 번역 없이 `text_prompts` 그대로 전달, 실제 Vision은 영문 `text_prompts`만 처리(`raw_query_ko` 무시) | `trace_perception/perception_node.py:124-136`, `coordinator_node.py:1091` | **UI 브랜치(`7f3f0f0`) `main` 병합으로 해소 예정** |
| **DEF-06** | **MEDIUM** | Coordinator ↔ Vision | `_call_set_perception_mode`가 `cli.call_async(req)` 응답(`success=false`)을 확인하지 않아 비전 모드 전환 실패 시 맹목 주행 위험 | `trace_coordinator/coordinator_node.py:798` | 관제 담당 후속 보완 권고 |
| **DEF-07** | **MEDIUM** | SSOT / Config | `trace_params.yaml`에 신규 관제 파라미터 6종 누락 및 `trace_common:` 미적용 키, `trace_perception_node:` 구형 키 잔존, `zone_areas.yaml` 2곳 중복 | `trace_bringup/config/trace_params.yaml`, `trace_ui/config/zone_areas.yaml`, `trace_coordinator/zone_areas.yaml` | **신규 6파라미터 본 브랜치 반영 완료**, 나머지는 팀 합의 항목 |
| **DEF-08** | **MEDIUM** | Vision ↔ Coordinator | 실제 `trace_perception` `GuardBranch`가 물품 재발견 시 `GuardAlert(is_missing=false)`를 발행하지 않아 UI 가림 배너가 자동 해제되지 않음 | `trace_perception/mode_logic.py:88-105` | 파트 2(Vision) 개선 권고 |
| **DEF-09** | **MEDIUM** | Bringup (AMR) | `wait_initial_pose.py`가 Discovery Server + `ROS_SUPER_CLIENT=False` 환경에서 `count_subscribers < 2`에 `[1/3]` 고착 | `trace_bringup/scripts/wait_initial_pose.py:87` | Preflight 경고 추가 + 파트 1 확인 필요 |
| **DEF-10** | **LOW** | Coordinator 미구현 범위 | 정기 순찰(`TASK_PATROL`), 자동 도크 복귀(`TASK_RETURN_DOCK`), `/navigation/validate_path` 연동, `trace_monitor` 구현 본체 미구현 | `trace_coordinator/README.md`, `trace_monitor/README.md` | 설계 단계별 후속 구현 항목 (완료 표시 금지) |

---

## 7. 현재 미검증 및 차단 항목 요약

1. **미확보 자산:** `~/trace-ai/` (리비전 C 로컬 최종 candidate, 리비전 D Monitor 통합본, Codex `202df71` 감사 도구) — 본 호스트(`jeong-xps`)에 부재하여 재검토 대기.
2. **실행 보류:** 기존 AI 회귀 시험 충돌 방지 원칙에 따라 `colcon build`, `pytest`, ROS 2 실행, 실물 이동 시험 미수행.
3. **최종 병합(`main` 반영) 전 필수 게이트:**
   - [ ] `DEF-03` (길 막힘 `CMD_FINISH` UI 데드락) 및 `DEF-04` (확대 탐색 무력화) 해결
   - [ ] `DEF-05` (영문 클래스명 번역 UI 브랜치 `7f3f0f0` 병합 또는 운영 규약 확정)
   - [ ] 격리 도메인에서 `preflight.py` + `pytest` + 17개 시나리오 중 구현 범위(S01~S10, S15, S17) Fake 통합 통과
   - [ ] 실물 2대 Hybrid/Real `record_run.py` E2E 검증 및 안전 정지 실측 완료
