# TRACE 팀원별 인수인계 및 추가 요청 목록 (`TEAM_HANDOFF.md`)

- **기준 브랜치:** `audit/system-bringup-integration` (`~/trace-system-integration/`, 로컬 전용 — 원격 push 및 `main` 병합 미수행)
- **목적:** 개선 관제(`integration/eunjeong-trace-robustness`, `3e8ddc9`)를 `main`(`48e5d2d`)에 통합하기 전에 각 파트별 최소 수정 요청과 공통 계약 합의 사항을 정리한다.

---

## 1. 파트 3 (UI / Gateway 담당) 요청 목록 — **최우선 (병합 선행 조건)**

1. **[CRITICAL / `DEF-03`] 길 막힘(`outcome === "BLOCKED"`) 종료 데드락 해소**
   - **현상:** 개선 관제는 경로 차단(`STATUS_BLOCKED`) 시 자동 `IDLE`로 돌아가지 않고 `ROUTE_FAILED`(`mission_result=3`, `fc_stage="FC-09"`) 상태에서 `CMD_FINISH`를 기다린다. 현재 `AdminView.js:45`는 `mission.outcome !== "BLOCKED"` 조건 때문에 관리자 `종료` 버튼을 비활성화하고, `UserView.js:195`는 `FINISH` 없이 바로 `/api/missions`를 다시 호출해 거절된다.
   - **최소 수정안:**
     - `ros2_ws/src/trace_ui/frontend/src/pages/AdminView.js:45`: `FINISH` 활성 조건에서 `mission.outcome !== "BLOCKED"` 예외 제거 (`ended || stopped`).
     - `ros2_ws/src/trace_ui/backend/main.py:422` (`customer_commands`): `"BLOCKED"` 결과에서도 이용객의 `"FINISH"` 허용(또는 관리자 종료 전용으로 정책 확정).
     - `ros2_ws/src/trace_ui/frontend/src/pages/UserView.js`: `[다시 찾기]`/`[그만 찾기]` 클릭 시 활성 미션이면 먼저 `FINISH` 전송 후 WS에서 `mission_id === ""` 확인 뒤 신규 신고 전송.
2. **[HIGH / `DEF-04`] 관제 단계별 확대 탐색(`FC-04 -> FC-05`) 무력화 해소**
   - **현상:** `trace_ui/backend/route.py:103-106`과 `main.py:371-377`이 고객이 선택하지 않은 잔여 구역까지 모두 `selected_zones`에 붙여 관제에 보낸다. 이로 인해 관제의 `expansion_zones`가 항상 비어 2단계 확대 탐색(`FC-05`)이 실행되지 않으며, `spot_verify`도 미선택 구역 기록을 매칭한다.
   - **최소 수정안:** 관제 `/ui/submit_request`의 `selected_zones`에는 고객이 선택한 `visited` 순서만 전달하고, 전체 예상 동선(`route["sequence"]`)은 UI 표시/참고용으로 분리(또는 팀 합의로 관제 확대 탐색 대신 Gateway 전 구역 배정 정책으로 공식 전환).
3. **[HIGH / `DEF-05`] 한/영 물품명 변환 브랜치 `main` 병합**
   - `origin/test-trace-mock-verification`의 커밋 `7f3f0f0`(6개 언어→영문 비전 클래스명 변환)을 `main`에 반영해 실제 `trace_perception`과의 언어 계약 정합을 맞춰야 한다.
   - 단, 같은 브랜치의 `9605a86`(UI→AMR 직접 순서 딕셔너리 전송)은 관제 SSOT 구조와 중복될 수 있으므로 통합 시 관제 경유 여부를 함께 합의해야 한다.
4. **[MEDIUM] `FINISH` API 접수 응답 vs 실제 `IDLE` 전환 시차 처리**
   - 관제 `/ui/control_mission(CMD_FINISH)`는 요청 접수 즉시 `success=true`를 반환하고 양 로봇 정지 확인 후 비동기로 `mission_id=""`을 발행한다. `UserView.js:206`이 `result.success` 직후 즉시 새 신고 폼을 열지 않도록 `mission_id === ""` 확인을 권장한다.

---

## 2. 파트 2 (Vision 담당) 요청 목록

1. **[MEDIUM / `DEF-08`] `GuardBranch` 물품 재발견 시 `GuardAlert(is_missing=false)` 발행 추가**
   - `ros2_ws/src/trace_perception/trace_perception/mode_logic.py:88-105`에서 물품이 5초 초과 미확인 후 다시 화면에 잡혔을 때 `self.alerted = False` 초기화 및 `is_missing=False` 알림 발행을 추가하면 관제·UI 가림 배너가 자동 해제된다(현재 `fake_perception_node`는 지원).
2. **[MEDIUM] `ERR_DETECTOR_FAILURE` 쉬기 모드 복구 정책 검토**
   - 현재 `perception_node.py`는 `MODE_IDLE`에서 추론을 실행하지 않으므로, 예외 직후 `MODE_IDLE`로 전환되면 `ERR_DETECTOR_FAILURE`가 영구 잔존해 관제의 다음 신고를 계속 거절한다(`trace_coordinator/README.md` 명시). 쉬기 전환 시 오류 해제 또는 헬스 체크 전략을 확정해 달라.
3. **[LOW] `trace_params.yaml` ↔ `perception.yaml` 파라미터 키 정리**
   - 본 브랜치에서 `central_system.launch.py`가 실제 비전 노드를 로봇별 네임스페이스(`/robot1`, `/robot2`) + `trace_perception/config/perception.yaml`로 실행하도록 수정했다(`DEF-01` 해소). 향후 `trace_params.yaml`의 구형 `trace_perception_node` 섹션 정리 방식을 합의한다.
4. **[INFO] `MODE_PATROL_PLUS_RESEARCH` (`mode=2`) 및 `active_zones` 필터**
   - 향후 FC-08(순찰+재탐색) 연동 시 `mode=2` 지원 여부와 벽 너머 오탐 억제를 위한 `active_zones` 활용 계획 확인.

---

## 3. 파트 1 (AMR / Navigation 담당) 요청 목록

1. **[MEDIUM / `DEF-09`] `wait_initial_pose.py` Discovery Server `[1/3]` 고착 원인 확인**
   - `ROS_SUPER_CLIENT=False` 환경에서 `count_subscribers(topic_name) < 2`가 AMCL 구독자를 보지 못해 무한 대기한 이력이 있다. `ROS_SUPER_CLIENT=True` 필수 문서화 외에 구독자 카운트 대신 `/robotX/amcl_pose` 또는 노드 그래프 폴백 검토 요청.
2. **[LOW] `zones.yaml` 실측값 확정 및 `zone_areas.yaml` 통합 합의**
   - 현재 `user_wait_zones(wait_desk)`는 도크 두 지점의 중간 계산값이며, `zone_areas.yaml`(UI/관제 임시 사본 2곳)은 파트 1 실측 검증 전 값이다. 실측 후 `trace_bringup/config/zones.yaml`로 단일화할지 합의 필요.
3. **[INFO] 실물 시간 파라미터 공동 실측**
   - `enable_waypoint_scan=True`(구역 최종 지점 360° 4단계 회전 스캔) 활성 상태에서 구역당 소요 시간, `CMD_STOP` 실제 odom 정지 시간(최대 12초 대비), `spot_verify_timeout_sec`(90초) 실측 협조.
   - 실물 주행 시 `/robot{1,2}/odom` 토픽 정상 발행 여부를 사전 확인해야 `NavClientWrapper.is_odom_stopped()`가 실제 정지를 검증한다.

---

## 4. 파트 3 (관제 / Monitor 담당) 요청 목록

1. **[MEDIUM / `DEF-06`] `SetPerceptionMode` 응답 실패(`success=false`) 감시 추가**
   - `coordinator_node.py:798`의 `cli.call_async(req)`에 완료 콜백을 연결해 비전 모드 변경 거절/실패 시 경고 로그 및 상태 표시(또는 장애 처리)를 추가할 것을 권고한다.
2. **[INFO] 미구현 설계 범위 추적 (완료 표기 금지)**
   - 정기 순찰(`TASK_PATROL`, S13/S14), 도크 복귀(`TASK_RETURN_DOCK`, S11/S12), `/navigation/validate_path` 연동은 `3e8ddc9` 기준 미구현 상태다.
3. **[INFO] `trace_monitor` 구현 및 로컬 스냅샷(C/D) 반입 후 재검증**
   - 본 호스트(`jeong-xps`)에는 `~/trace-ai/`(`complete-runs/20270101-094323/`, `codex-audit/` 커밋 `202df71`, Monitor 통합본 D)가 존재하지 않아 미확보(`UNKNOWN`)로 기록됐다.
   - 해당 스냅샷이 확보되면:
     1) 리비전 C·D의 실제 SHA 및 diff를 `SYSTEM_INTEGRATION_AUDIT.md`에 추가 대조
     2) 기존 회귀 시험 종료 확인 후 `python3 tools/integration/preflight.py --mode fake --monitor off` 및 `tools/integration/integration_harness.py run --mode fake --confirm-no-active-ros-test` 실행
     3) `trace_monitor` 구현본 반입 시 `central_system.launch.py use_coordinator:=true use_health_monitor:=true`로 S16 검증

---

## 5. 공통 계약 합의 필요 안건 (팀 전체 15분 싱크 권장)

| 안건 | 선택지 A | 선택지 B |
|---|---|---|
| 1. 길 막힘(`STATUS_BLOCKED`) 종료 방식 | 관제 유지(`CMD_FINISH` 수동 종료) + UI `FINISH` 허용 수정 **(단기 최소 변경 권장)** | 관제에 자동 `TASK_RETURN_DOCK` + 자동 `IDLE` 구현 후 UI 현행 유지 |
| 2. 구역 탐색 순서 및 확대 탐색 | Gateway는 선택 구역만 전송 + 관제가 `FC-04 -> FC-05` 2단계 확대 수행 **(설계 일치 권장)** | Gateway가 항상 전 구역 순서 배정 + 관제 `FC-05` 확대 비활성 명문화 |
| 3. 한/영 검색어 변환 위치 | UI/Gateway가 영문 클래스명 변환(`7f3f0f0`) + 관제 패스스루 + Vision 영문 추론 **(구현 진척 일치 권장)** | Vision 노드 내 OPUS-MT 한글→영문 번역 구현 |
| 4. `zone_areas.yaml` SSOT 통합 | 파트 1 실측 후 `trace_bringup/config/zones.yaml`로 단일 통합(UI·관제 사본 삭제) | 임시 기간 동안 현행 유지 + `preflight.py`로 드리프트 자동 감시 |
| 5. `trace_params.yaml`의 `trace_common:` | `/**`로 변경해 전 노드 공통 주입 | 참조 템플릿으로 유지(또는 삭제)하고 노드별 섹션만 사용 |
