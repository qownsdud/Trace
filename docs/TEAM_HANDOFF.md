# TRACE 팀원별 인수인계 및 추가 요청 목록 (`TEAM_HANDOFF.md`)

> **2027-01-02 갱신:** 최신 상태는 [최종 통합 보고서](FINAL_INTEGRATION_REPORT.md)와 [결함 등록부](DEFECT_REGISTER.csv)를 따른다. 1절 1번(`DEF-03`)의 관리자 종료 버튼은 `829af34`에서 고쳤고, 이용객 종료 허용 여부는 아직 합의가 필요하다.

- **기준:** `integration/eunjeong-trace-robustness`. 시험한 코드는 `55f5df6`, 비교 기준은 `main`(`48e5d2d`)이다. 2027-01-01에 갱신했다.
- **목적:** 이 브랜치를 `main`에 합치기 전에 파트별 수정 요청과 합의 사항을 정리한다.
- **검증 범위:** 자동 시험과 가짜 노드(FAKE) 통합 시험까지다. 실물 로봇에서는 확인하지 않았다. 근거는 [검증 기록](../experiments/final_integration_verification/20270101-133938-05a9/README.md)에 있다.
- 이 브랜치는 `trace_ui`, `trace_perception`, `trace_navigation`, `trace_interfaces` 코드를 바꾸지 않았다.

---

## 1. 파트 3 (UI / Gateway 담당) 요청 목록 — **최우선 (병합 선행 조건)**

1. **[HIGH / `DEF-03` = `ISS-B02`] 도크 복귀까지 실패한 길 막힘 미션을 웹 버튼으로 종료할 수 없음**
   - **현재 동작:** 길 막힘(`STATUS_BLOCKED`) 뒤 관제는 두 로봇을 정지시키고 한 대씩 도크 앞으로 보낸다. **복귀에 성공하면 자동으로 `IDLE`이 된다**(FAKE S06 확인). 복귀에 실패하면 `mission_result=3`을 유지하고 `CMD_FINISH`를 기다린다.
   - **남은 문제:** `AdminView.js:47`은 `mission.outcome !== "BLOCKED"` 조건으로 관리자 `종료` 버튼을 막고, `backend/main.py`의 `customer_commands`도 `BLOCKED`에서 `FINISH`를 허용하지 않는다. `UserView.js:208`은 `FINISH` 없이 첫 화면으로 돌아간다.
   - **임시 방법:** 관리자 권한의 `POST /api/missions/{mission_id}/control`(`FINISH`)은 동작한다(FAKE S17-D에서 API만 확인).
   - **최소 수정안:** `AdminView.js:47`의 `BLOCKED` 예외를 없앤다. 이용객에게도 종료를 허용할지는 정책을 정한 뒤 `customer_commands`와 `UserView.js`에 반영한다.
2. **[HIGH / `DEF-04` = `ISS-B01`] 관제 단계별 확대 탐색(`FC-04 -> FC-05`) 무력화 해소**
   - **현상:** `trace_ui/backend/route.py`의 `plan()`과 `main.py:432`(`values["selected_zones"] = route["sequence"]`)가 고객이 선택하지 않은 잔여 구역까지 모두 `selected_zones`에 붙여 관제에 보낸다. 이로 인해 관제의 `expansion_zones`가 항상 비어 2단계 확대 탐색(`FC-05`)이 실행되지 않으며, `spot_verify`도 미선택 구역 기록을 매칭한다. 관제의 확대 탐색 자체는 `/ui/submit_request`를 직접 호출한 FAKE S04에서 동작했다.
   - **최소 수정안:** 관제 `/ui/submit_request`의 `selected_zones`에는 고객이 선택한 `visited` 순서만 전달하고, 전체 예상 동선(`route["sequence"]`)은 UI 표시/참고용으로 분리(또는 팀 합의로 관제 확대 탐색 대신 Gateway 전 구역 배정 정책으로 공식 전환).
3. **[HIGH / `DEF-05`] 한/영 물품명 변환 브랜치 `main` 병합**
   - `origin/test-trace-mock-verification`의 커밋 `7f3f0f0`(6개 언어→영문 비전 클래스명 변환)을 `main`에 반영해 실제 `trace_perception`과의 언어 계약 정합을 맞춰야 한다.
   - 단, 같은 브랜치의 `9605a86`(UI→AMR 직접 순서 딕셔너리 전송)은 관제 SSOT 구조와 중복될 수 있으므로 통합 시 관제 경유 여부를 함께 합의해야 한다.
4. **[MEDIUM] `FINISH` API 접수 응답 vs 실제 `IDLE` 전환 시차 처리**
   - 관제 `/ui/control_mission(CMD_FINISH)`는 요청 접수 즉시 `success=true`를 반환하고 양 로봇 정지 확인 후 비동기로 `mission_id=""`을 발행한다. `UserView.js:206`이 `result.success` 직후 즉시 새 신고 폼을 열지 않도록 `mission_id === ""` 확인을 권장한다.

---

## 2. 파트 2 (Vision 담당) 요청 목록

1. **[MEDIUM / `DEF-08`] `GuardBranch` 물품 재발견 시 `GuardAlert(is_missing=false)` 발행 추가**
   - `ros2_ws/src/trace_perception/trace_perception/mode_logic.py`의 `GuardBranch.handle`에서 물품이 5초 초과 미확인 후 다시 화면에 잡혔을 때 `self.alerted = False` 초기화 및 `is_missing=False` 알림 발행을 추가하면 관제·UI 가림 배너가 자동 해제된다(현재 `fake_perception_node`는 지원).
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

1. **[MEDIUM / `DEF-06`] `SetPerceptionMode` 응답 실패(`success=false`) 감시**
   - 정기 순찰을 시작할 때는 응답을 확인하고 실패하면 순찰을 중단한다. 탐색·재확인·지키기에서는 아직 응답을 확인하지 않으므로 경고나 장애 처리를 추가할지 정해야 한다.
2. **[INFO] 이전 목록에서 구현된 항목 (FAKE 확인, 실물 미검증)**
   - 정기 순찰(S13, S14), 도크 앞 복귀(S11, S12), 과거 기록 현장 재확인(S10), `trace_monitor`와 관제 연동(S16)
   - `INTEGRATION_TEST_PLAN.md`의 `후보 상태` 열은 구현 전 상태이므로 이 항목들은 검증 기록을 기준으로 본다.
3. **[INFO] 아직 구현하지 않은 항목**
   - `/navigation/validate_path` 연동(`NAV-F05`), 직원 승인(`ADR-04`), `blocked_retry_count` 제한
4. **[해결: 원인 확인] 시험용 `fake_navigation_node` 잔류** — 아래 7절 `N-1`.
5. **[INFO] Monitor 사용 여부 결정**
   - FAKE 장애 5종(각 3회)에서 Monitor를 켜도 감지·정지·복구 성공 횟수는 같았고, 카메라·위치 장애의 복구는 평균 약 1.7~2.1초 길었다.
   - 관제가 직접 보지 않는 AMCL 공분산과 멈춘 영상·추론 시각은 Monitor만 감시한다. 이 부분은 단위 시험만 했다.
   - Monitor를 켜면 Monitor 자체가 멈춰도 미션이 일시 중단된다.

---

## 5. 공통 계약 합의 필요 안건 (팀 전체 15분 싱크 권장)

| 안건 | 선택지 A | 선택지 B |
|---|---|---|
| 1. 도크 복귀까지 실패한 길 막힘의 종료 방식 (복귀 성공 시 자동 `IDLE`은 구현됨) | 관제 유지(직원이 로봇을 확인하고 `CMD_FINISH`) + UI `FINISH` 허용 수정 **(권장)** | 복귀에 실패해도 관제가 자동 `IDLE`로 전환하고 UI 현행 유지 |
| 2. 구역 탐색 순서 및 확대 탐색 | Gateway는 선택 구역만 전송 + 관제가 `FC-04 -> FC-05` 2단계 확대 수행 **(설계 일치 권장)** | Gateway가 항상 전 구역 순서 배정 + 관제 `FC-05` 확대 비활성 명문화 |
| 3. 한/영 검색어 변환 위치 | UI/Gateway가 영문 클래스명 변환(`7f3f0f0`) + 관제 패스스루 + Vision 영문 추론 **(구현 진척 일치 권장)** | Vision 노드 내 OPUS-MT 한글→영문 번역 구현 |
| 4. `zone_areas.yaml` SSOT 통합 | 파트 1 실측 후 `trace_bringup/config/zones.yaml`로 단일 통합(UI·관제 사본 삭제) | 임시 기간 동안 현행 유지 + `preflight.py`로 드리프트 자동 감시 |
| 5. `trace_params.yaml`의 `trace_common:` | `/**`로 변경해 전 노드 공통 주입 | 참조 템플릿으로 유지(또는 삭제)하고 노드별 섹션만 사용 |

---

## 6. 현장 시험에서 확인할 것

[실물 인수 시험 체크리스트](REAL_ROBOT_ACCEPTANCE.md)를 따른다. 가짜 노드 통과는 아래 항목의 통과를 뜻하지 않는다.

- 두 로봇의 실제 정지 시간, 도크 앞 순차 복귀와 로봇 간 간격
- 실제 비전의 탐지, 거절 위치 억제, 현장 재확인, 지킴이 알림
- 무선 통신에서의 신호 끊김 감지와 재개
- 임시값(`return_timeout_sec`, `spot_verify_timeout_sec`, `recovery_stable_sec`, `health_timeout_sec` 등)의 실측 확정

---

## 7. 추가 검증에서 확인한 문제 (2027-01-01, FAKE)

근거와 원본은 [추가 검증](../experiments/additional_validation/FINAL_VALIDATION_REPORT.md)에 있다. 팀원 담당 코드는 바꾸지 않았다.

| ID | 영역 | 우선 | 재현 | 원인 | 필요한 수정 | 영향 |
|---|---|---|---|---|---|---|
| `N-1` | AMR | 높음 | 경로 실행 중 `CMD_PAUSE` 뒤 노드에 SIGINT 또는 SIGTERM(9/9 멈춤) | `route_executor.py` `_wait_while_paused`가 ROS 종료를 확인하지 않음 | 대기 조건에 `context.ok()` 확인, 종료 시 정지 | 실물 주행 노드도 같은 클래스. 재기동 때 중복 서버 위험. 실물 미재현 |
| `V-1` | Vision·관제·UI | 높음 | `검은색 지갑` 신고 → `text_prompts`가 한글 원문 | 번역 단계 없음, 비전은 마지막 낱말로 모델 선택 | 검색어 언어와 형식 합의 뒤 한 곳에서 변환 | 실물 탐지 실패 가능 |
| `U-1` | UI | 높음 | 길 막힘 뒤 AdminView `종료` 비활성(두 UI 버전) | `outcome !== "BLOCKED"` 조건 | 1절 1번 | 복귀 실패 미션을 화면에서 못 끝냄 |
| `U-2` | UI·관제 | 높음 | 웹에서 zone_a만 선택 → 전 구역 전달 | Gateway가 남은 구역을 붙이는 의도된 설계 | 계약 합의(5절 안건 2) | FC-05 생략 |
| `U-3` | UI | 낮음 | `/ui/zone_order` 구독자 없음, 4단계 스키마 없음 | 계약 미확정 | 필요하면 필드·순서·빈 값 정의 | 현재 동작에는 영향 없음 |
| `C-1` | 관제 | 중간 | 거절한 `candidate_id`가 다른 좌표로 오면 다시 팝업 | 좌표로만 억제 | ID도 기억할지 결정 | 재알림 |
| `I-1` | 공통 인터페이스·관제 | 중간 | 1시간 전 탐지, 순서가 뒤바뀐 GuardAlert·SystemHealth가 적용됨 | 시각·순서 검사 없음 | 허용 지연과 순서 규칙 합의 | 무선망 지연 시 오판 |
| `M-1` | Monitor | 중간 | 30회 실행에서 CPU 약 21%(관제 4.9%) | 조사하지 않음 | 프로파일링 | 관제 PC 부하 |
| `M-2` | Monitor·UI | 낮음 | 재개 요청이 약 5초 동안 "3초 필요"로 거절 | 안정화 2초 + 3초 | 안내 문구 | 운영자 혼동 |
| `B-1` | Bringup | 낮음 | 일시정지 중 `ros2 launch` 종료가 SIGKILL 단계까지 감 | `N-1` | `N-1` 수정 | 종료에 약 15초 |

### GUIDE 사용자 추적 (후보 브랜치 `integration/local-trace-final-guide`)

관제 쪽 정지·재개는 구현했고 FAKE 17건을 확인했다. **팀 미합의 계약이며 기본 꺼짐**이다. [계약 초안](GUIDE_USER_TRACKING.md)

| 항목 | 현재 | 필요한 것 | 영향 영역 |
|---|---|---|---|
| 후방 USB 웹캠 영상 전달(SSH·MJPEG) | 없음 | 장치, 전송 방식, 권한 | Bringup, Vision |
| 사용자 추적 생산자 | 가짜 노드만 있음 | `GuideTrackingStatus` 발행, 동일인 판단 | Vision |
| 키오스크 인증 | 제안 토픽 `GuideKioskAuthorized`만 있음 | QR·PIN 검증, 발행자 권한 | UI·Gateway |
| 유실 시 PAUSE, 재발견 시 RESUME | 관제에 구현(FAKE) | 실물 odom·정지 거리 측정 | 관제, AMR |
| `/odom`이 없을 때의 정지 판정 | `is_odom_stopped`가 참을 돌려줌 | odom 수신 확인 | AMR |
