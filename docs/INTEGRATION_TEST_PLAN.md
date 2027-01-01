# TRACE 전체 시스템 통합 시험 계획 및 실물 검증 체크리스트 (`INTEGRATION_TEST_PLAN.md`)
> **2027-01-01 갱신:** 아래 표의 `후보 상태`와 "미구현" 표기는 구현 전 계획 시점의 것이다. 현재 조건별 판정은 [추가 검증 시험 매트릭스](../experiments/additional_validation/TEST_MATRIX.md)를 본다.

- **도구 위치:**
  - Preflight 검증기: `tools/integration/preflight.py`
  - 표준 실행 래퍼: `tools/integration/run_mode.sh`
  - 17개 시나리오 하네스: `tools/integration/integration_harness.py`
  - 기존 토픽 녹화·지표 계산기 재사용: `experiments/tools/record_run.py`
  - 기존 초기 위치 보정기 재사용: `experiments/tools/fix_pose.py`

> [!WARNING]
> **현재 실행 보류 상태:** 다른 AI의 ROS 회귀 시험과의 충돌을 막기 위해 본 계획서와 도구는 **준비·정적 검증 단계**까지 완료했으며, 실제 ROS 통합 시험은 기존 시험 종료 및 승인 이후에 실행한다.

---

## 1. Preflight 검증 절차 (정적 vs 라이브 ROS 그래프 분리)

### 1-1. 정적 Preflight (ROS 미실행, 언제든 안전하게 수행)
```bash
python3 tools/integration/preflight.py --mode fake --monitor off
python3 tools/integration/preflight.py --mode hybrid --monitor off
python3 tools/integration/preflight.py --mode real --monitor off
```
- 검사 항목: 필수 ROS 패키지·실행 파일 등록, `trace_interfaces` 14종 IDL 및 노드 인터페이스 계약, `map.yaml`+`.pgm`, `zones.yaml`, `trace_params.yaml` 신규 6파라미터 및 안전 하한(`stop_response_timeout_sec > 12.0`), `zone_areas.yaml` UI↔관제 좌표 일치, `perception.yaml` 17개 키, `nav2.yaml`+BT XML, `central_system.launch.py` 개선 반영, `ROS_DOMAIN_ID`/`TRACE_PATROL_DB`/디스크 여유(>=2GB), REAL 모드 GPU·`torch`·`ultralytics`·가중치 존재.

### 1-2. 라이브 ROS 그래프 Preflight (모든 노드 기동 후, 신고 전 1회)
```bash
python3 tools/integration/preflight.py --mode <fake|hybrid|real> --monitor <on|off> --check-graph
```
- 추가 검사 항목: 동일 노드 중복 실행(AMCL/Nav2/주행 노드 이중 기동 차단), 실제↔가짜 노드 혼입, 필수 토픽·서비스·액션 이름 및 메시지 타입(`trace_interfaces/*`) 일치.

---

## 2. 기존 `main` 회귀 시험 목록 (개선 관제 반영 후 필수 유지)

| 회귀 ID | 대상 동작 (`main` 기존 확보 근거) | 적용 모드 | 통과 기준 |
|---|---|---|---|
| **REG-01** | `trace_navigation` 2대 `/robot{1,2}/robot_pose` 10~20Hz 발행 (`p1_08` T1) | HYBRID, REAL | 두 로봇 `is_localized=true`, 발행 주기 >= 10Hz |
| **REG-02** | `trace_coordinator` `BOOT -> IDLE` READY 달성 (`system_hybrid_check`) | FAKE, HYBRID, REAL | 기동 후 15초 내 `FC-01 READY 달성` 로그 및 `/mission/ui_state` `FC-01` |
| **REG-03** | CLI `/ui/submit_request` 단일 구역(`zone_c`) 신고 → 로봇 1 구역 이동 (`system_hybrid_check`) | HYBRID, REAL | `accepted=true`, 로봇 1 `zone_c` 웨이포인트 정상 이동 |
| **REG-04** | Web UI(`ROS_MODE=real`) 신고 → Gateway → 관제 → 실물 이동 (`system_hybrid_check`) | HYBRID, REAL | 웹 신고 접수번호 발급, WS 상태 `SEARCHING` 갱신, 로봇 이동 출발 |
| **REG-05** | `CMD_ABORT -> CMD_FINISH` 연속 종료 및 신규 신고 재접수 (`trace_coordinator` 기본 계약) | FAKE, HYBRID, REAL | 양 로봇 정지 확인 후 `mission_id==""`, 다음 신고 `accepted=true` |
| **REG-06** | `trace_navigation` 단독 `TASK_RETURN_DOCK=5` 도크 앞 복귀 (`p1_08` T7) | HYBRID, REAL | 1대씩 전송 시 회전 스캔 없이 `dock_approach_poses` 도착(`STATUS_COMPLETED`) |

---

## 3. 17개 필수 시스템 통합 시나리오 명세 (`S01` ~ `S17`)

모든 시나리오는 `python3 tools/integration/integration_harness.py list` 및 `describe <S01..S17>`로 조회할 수 있다.

| ID | 시나리오 | 대상 기능 | 사전 조건 | 입력 | 기대 결과 | 관측 토픽/API | PASS 조건 | FAIL 조건 | 모드 | 후보 상태 | 로그 기록 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **S01** | 전체 bringup 및 READY | FC-01 기동·READY 전환 | Preflight PASS, 격리 도메인, 2대 주행·비전·관제·UI 기동 | 양 로봇 `robot_pose`(localized) + `perception/status`(정상) | `FC-01 READY 달성`, `IDLE` 진입, UI WS 연결 | `/robot{1,2}/robot_pose`, `perception/status`, `/mission/ui_state`, `/ws/status` | 15초 내 IDLE, 서버 각 1개, 중복 0 | BOOT 고착, 중복 노드, 미준비 접수 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + Preflight JSON |
| **S02** | 정상 신고→탐색→발견→안내→종료 | FC-04/06/07/09 전체 E2E | S01 완료, `zone_a` 물품 준비(HYBRID `detect_after_sec>=60`) | 신고(`zone_a,zone_b`) → 후보 수락 → 출발 확인 → `FINISH` | 비겹침 배정→PAUSE→STOP 확인 후 GUARD/GUIDE→픽업→에스코트(`result=1`)→DB 삭제→IDLE | `/ui/*`, `/robot{1,2}/execute_route`, `nav_control`, `set_perception_mode`, `detections`, `ui_state`, SQLite | STOP 양쪽 확인 후 픽업, `mission_id==""`, DB 삭제 | STOP 전 픽업, 오구역 안내, IDLE 미복귀 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` (`metrics.csv` T0~T6) + JSONL |
| **S03** | 후보 거절→탐색 재개 | FC-06 거절, 60cm 억제, `CMD_RESUME` | S01 완료, `WAITING_USER_CONFIRM` 진입 | `/ui/confirm_candidate(accept=false)` | 거절 좌표 `rejected_points` 전달, 미완료 로봇만 `CMD_RESUME`+`ACTIVE_SEARCH`, DB 유지 | `/ui/confirm_candidate`, `nav_control(1)`, `set_perception_mode`, `ui_state` | `processed=true`, `SEARCHING` 복귀, 60cm 재알림 0 | 멈춤 고착, 완료 로봇 재개, 동일 후보 반복 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + 모드 요청 로그 |
| **S04** | 지정 구역 미발견→확대 탐색 | FC-04 완료 후 FC-05 잔여 구역 1회 확대 | S01 완료, `zone_a` 없음 / `zone_b` 있음 | `/ui/submit_request(selected_zones=["zone_a"])` | `zone_a` 완료 후 `FC-05` 자동 전환, `zone_b/c` 비겹침 배정 및 발견 | `/ui/submit_request`, `execute_route`, `ui_state` | 조기 확대 없음, `zone_a` 재방문 없음, 중복 Goal 0 | Gateway가 전 구역 일괄 전송(`DEF-04`), 미확대 | FAKE, HYBRID, REAL | `CONDITIONAL_UI` (CLI 가능) | `record_run.py` + Goal 배정 로그 |
| **S05** | 확대 탐색 후 미발견 종료 | FC-05 완료 후 `RESULT_NOT_FOUND` 및 DB 저장 | S01 완료, 전 구역 물품 없음(`not_found`) | 신고(`zone_a`) → `result=2` 확인 → `CMD_FINISH` | `FC-04→FC-05→FC-09(result=2)`, 양 로봇 STOP+IDLE, `unresolved_requests(NOT_FOUND)` 저장, `FINISH` 후 IDLE | `ui_state`, `/ui/control_mission`, `/api/missions/{id}/contact`, SQLite | `result=2`, DB 저장, `FINISH` 후 신규 신고 가능 | `SEARCHING` 고착, DB 미저장, `FINISH` 실패 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + DB 스냅샷 |
| **S06** | 길 막힘→안전 정지 | `STATUS_BLOCKED` 시 확대 차단·양 로봇 STOP | S01 완료, FAKE `robot1_blocked` / 실물 통로 차단 | 신고(`zone_a,zone_b`) → 차단 보고 → `CMD_FINISH` | 확대 금지, `ROUTE_FAILED`(`result=3`), 미확인 구역 표시, 양 로봇 STOP+IDLE, `FINISH` 후 IDLE | `execute_route(status=2)`, `nav_control(2)`, `ui_state`, `/ui/control_mission` | 즉시 양 로봇 STOP, 미확인 구역 표시, `FINISH` 후 IDLE | 차단 후 확대, 반대 로봇 주행 지속, UI 데드락(`DEF-03`) | FAKE, HYBRID, REAL | `CONDITIONAL_UI` (CLI 가능) | `record_run.py` + Result/NavControl 로그 |
| **S07** | 정지 명령 실패 | `CMD_STOP` 실패/15초 초과 시 `STOP_FAILED` 이동 금지 | S01 완료, `/robot2/fake_navigation_node reject_stop:=true` | 후보 수락 또는 종료 시도 → 실패 확인 → `reject_stop:=false` → `ABORT`+`FINISH` | 픽업/IDLE 전환 차단, `"정지 확인 실패. 이동을 금지합니다"` 표시, 복구 재시도 후 IDLE | `nav_control`, `execute_route`, `ui_state`, `/ui/control_mission` | 정지 실패 중 신규 Goal 0건, 복구 후 정상 종료 | 정지 실패에도 픽업 출발 또는 IDLE 조기 전환 | FAKE | `READY_FOR_TEST` | Coordinator stdout + NavControl 로그 |
| **S08** | 카메라 끊김→장애 일시 정지→재개 | FC-09 `ERR_CAMERA_LOST`/3초 타임아웃 → `PAUSED_FAULT` → 안정화 → `CMD_RESUME` | 활성 미션 진행 중 | `error_code:="ERR_CAMERA_LOST"` 또는 스트림 차단 → 복구 3초 후 `CMD_RESUME` | <=3.5초 내 `PAUSED_FAULT`+양 로봇 STOP+Goal 취소, 버튼 숨김, 3초 안정화 전 재개 거절, 이후 미확인 구역 재개 | `perception/status`, `ui_state`, `/ui/control_mission`, `nav_control`, `execute_route` | 자동 재개 없음, 안정화 전 거절, `[장애기록]` 4단계 완비 | 장애 무시, 정지 미확인 재개, 완료 구역 중복 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + `[장애기록]` 추출 |
| **S09** | 위치 신호 끊김→장애 일시 정지→재개 | FC-09 `RobotPose` 3초 타임아웃 / `is_localized=false` → `PAUSED_FAULT` → 재개 | 활성 미션 진행 중 | `publish_pose:=false` 또는 `is_localized:=false` → 복구 3초 후 `CMD_RESUME` | `PAUSED_FAULT`+STOP+Goal 취소, 정지 미확인 시 복귀 때 STOP 1회 자동 재확인, 안정화 후 재개 | `robot_pose`, `ui_state`, `/ui/control_mission`, `nav_control` | <=3.5초 감지 및 STOP, 안정화 후 직전 단계 복귀 | 위치 단절 중 주행 지속, 미확인 재개 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + `[장애기록]` 로그 |
| **S10** | 과거 기록 조회 및 현장 재확인 | FC-03 `find_observations` → 1대 `TASK_SPOT_VERIFY` → 성공/폴백 | DB 유효 시간(3600초) 내 `zone_a` PRESENT 관측 존재 | A: 일치 신고→재검출→수락→안내→FINISH / B: 재검출 실패→일반 탐색 | A: `FC-03` 1대 출동, 인계 후 원본+재검출 DB 동시 삭제. B: 양 로봇 정지 후 구역 스왑 일반 탐색, 원본 유지 | SQLite, `execute_route(2)`, `set_perception_mode(4)`, `ui_state` | 범위/시각 필터 정상, A 삭제·B 원본 유지 및 스왑 | 범위 밖 출동, 실패 시 `mark_gone` 오호출, 정지 전 전환 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + DB 전후 비교 |
| **S11** | 도크 복귀 | 종료/차단 후 `TASK_RETURN_DOCK=5` 복귀 | `zones.yaml` `dock_approach_poses` 등록 | 관제 자동 도크 복귀 트리거(미구현; 현재 AMR 단독 수동 전송만 가능) | 관찰·회전 없이 `dock_approach_poses` 도착(`STATUS_COMPLETED`) | `execute_route(5)`, `robot_pose` | 충돌 없이 2대 도크 앞 도착 | 360° 스캔 수행, 좌표 오차, 로봇 교차 충돌 | FAKE, HYBRID, REAL | `NOT_IMPLEMENTED` (관제 미구현) | `record_run.py` + Result 로그 |
| **S12** | 도크 복귀 중 신규 신고 | `TASK_RETURN_DOCK` 중 신규 신고 안전 취소→탐색 | S11 관제 도크 복귀 구현 선행 | 도크 복귀 중 `/ui/submit_request` | 도크 복귀 안전 취소·정지 확인 후 신규 `FC-04` 즉시 시작 | `/ui/submit_request`, `execute_route`, `nav_control`, `ui_state` | 잔여 Goal 없이 신규 탐색 정상 출발 | 중복 Goal 거절, 도크 복귀와 경합 | FAKE, HYBRID, REAL | `NOT_IMPLEMENTED` | `record_run.py` + Goal 시퀀스 로그 |
| **S13** | 정기 순찰 | FC-02 `TASK_PATROL=0` + `MODE_PATROL=1` + DB 누적 | 관제 정기 순찰 스케줄러 구현 선행 | IDLE 대기 → 순찰 주기 트리거 | `ROLE_PATROL`, `mission_id=""` 탐지 결과 `observations` 자동 저장/갱신 후 IDLE | `execute_route(0)`, `set_perception_mode(1)`, `detections`, SQLite | 순찰 완료 후 IDLE, 50cm 내 중복 행 미생성 | 팝업 오표시, DB 중복 적재, `ROLE_PATROL` 고착 | FAKE, HYBRID, REAL | `NOT_IMPLEMENTED` | `record_run.py` + DB 스냅샷 |
| **S14** | 순찰 중 신규 신고 | FC-02 순찰 중 신고 시 안전 중단→FC-03/04 전환 | S13 정기 순찰 구현 선행 | `ROLE_PATROL` 주행 중 `/ui/submit_request` | 순찰 안전 정지 확인 후 사용자 탐색 즉시 전환, 수집 관측 보존 | `/ui/submit_request`, `nav_control`, `execute_route`, `ui_state` | `accepted=true`, 순찰 잔여 콜백이 신규 미션 오염 0 | 순찰 중 신고 거절, 순찰 콜백으로 미션 오종료 | FAKE, HYBRID, REAL | `NOT_IMPLEMENTED` | `record_run.py` + 상태 전이 로그 |
| **S15** | Monitor 미사용 정상 동작 | 선택 기능 원칙 검증 (`use_health_monitor=false`) | `use_health_monitor:=false`, `/system/health_status` 발행자 0 | S01 READY → S02 정상 완료 → S08/S09 직접 장애 감지 | Monitor 없이 READY·미션·직접 장애 감지 정상, AdminView `"정보 없음"` 표시 | `ui_state`, `/system/health_status`(0 pub), `/ws/status` | Monitor 부재 오류 0건, 직접 장애 감지 통과 | Monitor 부재로 BOOT 고착 또는 신고 거절 | FAKE, HYBRID, REAL | `READY_FOR_TEST` | `record_run.py` + Preflight JSON |
| **S16** | Monitor 사용 CRITICAL 장애 처리 | `use_health_monitor=true` 동기화 + `SystemHealth` CRITICAL 처리 | `use_health_monitor:=true` (공식 Monitor 구현 전엔 stub publisher) | `is_ready=true` → 미션 중 `CRITICAL(ERR_COMM_LOST)` → `OK` 3초 안정화 → `CMD_RESUME` | launch↔관제 자동 동기화, CRITICAL 즉시 `PAUSED_FAULT`+STOP, OK+안정화 후 재개, IDLE CRITICAL 시 신고 거절 | `/system/health_status`, `ui_state`, `/ui/control_mission`, `/ws/status` | `severity`/`error_code` 기준 동작(`message` 무관), `UNKNOWN` 유지 | 파라미터 불일치, CRITICAL 무시, 미안정 재개 | FAKE, HYBRID, REAL | `BLOCKED_MONITOR` (공식 노드 미구현) | `record_run.py` + `health_status` CSV |
| **S17** | UI 관리자 종료·재개 실제 상태 반영 | AdminView/Gateway 제어 명령 ↔ 실제 관제 상태 일치성 | 실제 Gateway(`ROS_MODE=real`) + 관제 + 로봇, `/admin` 로그인 | A: `PAUSED_FAULT` 재개 / B: `PAUSED_FAULT` 종료 / C: 중단→종료→IDLE 확인 후 재신고 / D: `BLOCKED` 종료 버튼 확인 | A: 활성 `mission_id`로 재개 / B: `result=0` 유지 후 IDLE / C: REST 접수와 WS `mission_id==""` 구분 / D: UI 수정 후 활성 확인 | `POST /api/missions/{id}/control`, `WS /ws/status`, `/ui/control_mission`, `ui_state` | A/B/C 실제 상태 일치, D는 UI 수정 후 PASS | 잘못된 `mission_id`, 성급한 재신고 실패, D 영구 데드락 | FAKE, HYBRID, REAL | `CONDITIONAL_UI` | Gateway HTTP/WS 로그 + `record_run.py` |

---

## 4. 실물 검증 체크리스트 (HYBRID / REAL 현장 필수)

- [ ] **현장 안전:** 로봇 2대 옆에 즉시 물리 정지 가능한 안전요원 배치, 비상 정지 터미널(`nav_control command: 2`) 사전 오픈
- [ ] **환경 격리:** 모든 터미널에 동일 `ROS_DOMAIN_ID`, `ROS_DISCOVERY_SERVER`, `ROS_SUPER_CLIENT=True`, 절대 경로 `TRACE_PATROL_DB` 적용
- [ ] **도크 해제:** 두 로봇을 손으로 도크 앞에 빼 놓고 `/robot{1,2}/scan` 수신 확인
- [ ] **중복 방지:** `preflight.py --check-graph`로 `Action servers: 1`, `AMCL/Nav2` 1세트/로봇, `fake_navigation_node` 0건 확인
- [ ] **초기 위치:** RViz 2D Pose 또는 `fix_pose.py`로 겹침 >= 75% (실제 위치 육안 대조) 확인 후 global/local costmap 초기화
- [ ] **odom 확인:** `/robot{1,2}/odom` 실제 수신 확인 (`_has_odom=True`여야 `CMD_STOP` 실제 정지 확인 유효)
- [ ] **카메라·GPU 확인 (REAL):** `/robot{1,2}/oakd/rgb/image_raw/compressed` & `compressedDepth` 수신, GPU 메모리 및 YOLOE 가중치 로드 완료, `/robot{1,2}/perception/status` `error_code=""` 1Hz 확인
- [ ] **녹화 시작:** 미션 신고 **전에** `record_run.py record --mode <hybrid|real>` 실행 및 관제 터미널 stdout 파일 저장
- [ ] **종료 후 복귀:** 미션 완료/종료 후 로봇 1대씩 `TASK_RETURN_DOCK=5` 복귀, 터미널 역순(UI → 관제 → 비전 → 주행 → Nav2) 종료
