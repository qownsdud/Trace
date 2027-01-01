# TRACE 관제·AMR·Monitor 기능 감사표 (`FEATURE_MATRIX.md`)

- **감사 ID:** `audit-control` (P1-A/B/E), 2027-01-01
- **기준 코드:** `6e03a2d` (브랜치 `ai-orch/task/audit-control`, `origin/main`의 PR #32·#33 병합 포함)
- **대상:** `ros2_ws/src`의 `trace_coordinator`, `trace_navigation`, `trace_monitor`, `trace_fakes`
- **방법:** 읽기 전용 코드 감사와 저장소에 남은 시험 기록 대조. 제품 코드는 바꾸지 않았다.
- **이번 감사에서 실행한 시험은 없다.** ROS 없는 단위 시험(`test_health_evaluator.py`, `test_guide_tracking.py`) 실행을 시도했으나 권한이 거부됐다. 실물 로봇 확인도 없다.

## 1. 읽는 법

### 판정

| 판정 | 뜻 |
|---|---|
| `PASS` | 현재 코드에서 동작 경로를 확인했고, **과거** 자동 시험·FAKE 기록이 이를 통과로 남겼다. 이번에 재실행한 것이 아니며 실물 통과도 아니다. |
| `PARTIAL` | 일부 경로만 구현됐거나, 확인된 빈틈이 있다. |
| `FAIL` | 코드에서 요구와 어긋나는 동작을 확인했다. `(코드 분석)`은 재현 시험을 하지 않았다는 뜻이다. |
| `UNKNOWN` | 판정할 시험 기록이 없거나 실물에서만 알 수 있다. |

### 시험 기록의 기준 커밋

| 기호 | 기록 | 시험한 코드 |
|---|---|---|
| `R1` | [최종 통합 검증](../experiments/final_integration_verification/20270101-133938-05a9/README.md): 자동 452개, S01~S17, B/C 장애 | `55f5df6` |
| `R2` | [추가 검증 매트릭스](../experiments/additional_validation/TEST_MATRIX.md) | `55f5df6` |
| `R3` | [GUIDE 통합 검증](../experiments/final_guide_integration/20270101-160646-a0a7/README.md): 전체 회귀 462개, GUIDE FAKE 17건 | `6a4bfe4` (coordinator 일부 `b0dbd2b`) |

`R1`~`R3`는 모두 `6e03a2d` 병합 **이전** 코드다. 병합 결과에 대한 시험 기록은 확인하지 못했다.

### 구분 (`main` 기존 / 관제 추가)

| 표기 | 뜻 | 대표 커밋 |
|---|---|---|
| `기존` | `main`에 이미 있던 기능 | 관제 1차 `cf8f6c5`(#27), 주행 `b5491a9`(#14), 커버리지 `557f2f1`·`80f579d`(PR #32) |
| `추가` | `48e5d2d` 이후 CHOI-510이 넣은 관제·Monitor 기능 | `0f50fc6`~`b0dbd2b`, Monitor `6fcef79` |
| `기존+보강` | `main` 기능에 CHOI-510이 안전 처리를 더한 것 | 항목별 표기 |

구분은 `git log -S`, `git log`, `git diff --stat 48e5d2d HEAD`로 했다. 줄 단위 `blame`은 권한 거부로 하지 못했다.

아래 표에서 `관제`는 `trace_coordinator/trace_coordinator/coordinator_node.py`다. 줄 번호는 `6e03a2d` 기준이다.

## 2. 우선 확인할 결함

이번 코드 분석에서 찾은 것으로, `F-1`~`F-3`은 기존 인수인계 목록에 없다. 모두 **재현 시험 전**이다.

| ID | 우선 | 내용 | 근거 | 영향 |
|---|---|---|---|---|
| `F-1` | 높음 | **Monitor ON + 실제 비전이면 미션이 장애 정지에서 못 벗어날 수 있다.** 실제 비전은 쉬기 모드에서 추론하지 않아 `last_infer_stamp`가 마지막 추론 시각에 멈춘다. Monitor는 모드를 보지 않고 5초가 지나면 `CRITICAL`로 판정한다. 후보 확인 대기(두 로봇 IDLE)나 안내(GUIDE 로봇 IDLE)에서 걸리고, 쉬는 로봇은 추론하지 않으므로 풀리지 않는다. 첫 추론 뒤의 신규 신고도 거절될 수 있다. 가짜 비전은 추론 시각을 계속 갱신해 FAKE에서는 드러나지 않는다. | `health_evaluator.py` `_evaluate_raw_robot` L380-389, `perception_node.py` `find` L193·`on_pair` L157·`publish_status` L245, `fake_perception_node.py` `_publish_status` L298 | Monitor를 켠 실물 운영. 기본값은 OFF |
| `F-2` | 높음 | **후보를 빨리 거절하면 로봇이 일시정지에 남을 수 있다.** 주행 노드가 `PAUSING`인 동안 온 `RESUME`은 거절되고, 이후 `PAUSED`로 들어간다. 관제는 `RESUME` 실패를 로그만 남긴다. 탐색 전체 시간 제한이 없어 미션이 `SEARCHING`에 머문다. | `route_executor.py` `handle_nav_control` L189-196·L198-209, `관제` `_call_nav_control.report` L1296-1300, `_srv_confirm_candidate` L2706-2712 | 실물·FAKE 공통. 중단(ABORT)으로는 벗어날 수 있음 |
| `F-3` | 높음 | **커버리지 탐색은 정지를 확인하지 못해도 새 경로를 보낸다.** `CMD_STOP` 응답의 `success`를 보지 않고, 제한 시간(10초)이 지나도 경고만 남긴 뒤 다음 배정을 한다. | `coverage_coordinator_node.py` `_try_finish_preempt` L393-414 | `coverage_search_node`를 실행할 때. `main` 기존 코드 |
| `F-4` | 높음 | `/odom`을 한 번도 받지 못하면 `is_odom_stopped()`가 `True`다. 오래된 `odom`도 거르지 않는다. (기존 인수인계 항목 재확인) | `nav_client_wrapper.py` L134-142 | 실물에서 정지 미확인이 정지 성공이 될 수 있음 |
| `F-5` | 중간 | 후보 확인의 `CMD_PAUSE` 실패·시간 초과를 관제가 처리하지 않는다. 로봇이 움직이는 채 후보 팝업이 뜰 수 있다. | `관제` `_on_detection` L2242-2247, `_call_nav_control` L1274-1300 | 정지 확인 |

## 3. 지정 항목 재확인

| ID | 판정 | 현재 코드에서 확인한 것 | 근거 파일·함수 | 커밋 | 구분 |
|---|---|---|---|---|---|
| `N-1` PAUSE 중 종료 멈춤 | `FAIL` | **그대로다.** 대기 반복이 `context.ok()`를 확인하지 않는다. 기록: 가짜 주행 노드 9/9 멈춤(`R2` P1-05). 실물 미재현. | `route_executor.py` `_wait_while_paused` L442-456 | `b5491a9` | 기존 |
| `C-1` 거절 ID 재알림 | `PARTIAL` | **그대로다.** 거절은 좌표 반경 0.6 m로만 거른다. `candidate_id`는 기억하지 않는다. `R2` M5는 `HOLD`(기준 미정). | `관제` `_on_detection` L2188-2197 | `cf8f6c5`, `09f0024`, `55f5df6` | 기존+보강 |
| `I-1` 시각·순서 검사 | `PARTIAL` | `SystemHealth`는 6초보다 오래되면 버린다. 그 안의 **역순은 적용**된다. `DetectionEvent`(순찰 제외)·`GuardAlert`는 시각·순서 검사가 없다. `RobotPose`·`PerceptionStatus`는 수신 시각만 쓴다. `R2` M6·M8·H2는 `HOLD`. | `관제` `_on_system_health` L2139-2160, `_on_detection` L2165-2181, `_on_guard_alert` L2254-2267 | `09f0024` | 기존+보강 |
| `DEF-06` 비전 모드 응답 미확인 | `PARTIAL` | 순찰만 응답을 확인한다. 탐색·재확인·GUARD·IDLE은 `success=false`를 보지 않고, 서비스가 미준비면 경고만 남긴다. 비전이 안 켜진 채 주행해 `NOT_FOUND`가 될 수 있다. | `관제` `_call_set_perception_mode` L1227-1256, `_advance_patrol_locked` L682-691 | 순찰 확인 `d184373` | 기존+보강 |
| `/odom` 없을 때 정지 판정 | `FAIL` | **참을 돌려준다.** 경로 없는 `CMD_STOP`, 취소 뒤 확인, 전송 전 취소가 모두 이 값을 쓴다. | `nav_client_wrapper.py` `is_odom_stopped` L134-142, `route_executor.py` L223-226·L301-305 | `b5491a9` | 기존 |

## 4. FSM: 신고부터 IDLE 복귀까지

| 항목 | 판정 | 확인 내용과 한계 | 함수 (`관제`) | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| 준비 확인(BOOT→IDLE)·접수 | `PASS` | 두 로봇의 서버·위치·비전을 접수 때 다시 확인한다. | `_check_ready_locked`, `_srv_submit` | `cf8f6c5`, `04-ready` `c12c40d` | 기존+보강 | `R2` S01, `R3` |
| 구역 분배·탐색(FC-04) | `PASS` | 두 로봇에 겹치지 않게 나눈다. | `_srv_submit`, `_start_search_locked` | `cf8f6c5` | 기존+보강 | `R2` S01~S03 |
| 후보 확인·거절·재개(FC-06) | `PARTIAL` | 정상 경로는 통과 기록이 있다. `F-2`, `F-5` 경쟁이 남는다. | `_on_detection`, `_srv_confirm_candidate` | `cf8f6c5` | 기존+보강 | `R2` S03, R2 |
| 발견 구역 판정 | `PASS` | 보고 구역 → 지도 좌표 → 탐색 피드백 순이다. 구역을 모르면 수락을 거절한다. 범위(`zone_areas.yaml`)는 **실측 전 임시값**이다. | `detection_zone.py` `resolve_detection_zone` | `02-zone` `1c9bcf6` | 추가 | `R1` 자동 시험 |
| 수락 → STOP 확인 → GUIDE_PICKUP | `PASS` | 두 로봇의 STOP 성공 응답 뒤에만 픽업을 보낸다. 실제 정지는 `F-4`의 한계를 받는다. | `_complete_stop_locked`, `_start_pickup` | `cf8f6c5`, `0f50fc6` | 기존+보강 | `R2` S02 |
| 출발 확인 → GUIDE_ESCORT | `PASS` | 실패하면 성공으로 응답하지 않는다. | `_srv_confirm_departure`, `_start_escort_move` | `cf8f6c5`, `0f50fc6` | 기존+보강 | `R2` S02 |
| 도착·인계·FINISH | `PASS` | 정지 확인 뒤 관측 삭제, IDLE 전환, 복귀 시작. | `_on_route_result`, `_finish_mission_locked` | `cf8f6c5`, `0f50fc6` | 기존+보강 | `R2` S02 |
| ABORT → FINISH | `PASS` | 미해결 기록을 남기고 두 로봇을 정지한다. | `_srv_control_mission`, `_abort_mission_locked` | `cf8f6c5`, `0f50fc6` | 기존+보강 | `R2` S17, R2 |
| GUARD 미확인 알림 | `PARTIAL` | 관제는 `is_missing` 참·거짓을 반영한다. 실제 비전은 해제 알림을 보내지 않는다(`DEF-08`). 순서 검사 없음(`I-1`). | `_on_guard_alert` | `cf8f6c5` | 기존 | `R2` M8 `HOLD` |

## 5. 탐색 실패·확대·재확인·순찰·복귀

| 항목 | 판정 | 확인 내용과 한계 | 함수 | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| 미발견(NOT_FOUND) | `PASS` | 배정 경로가 모두 완료돼야 확정한다. "확인"은 웨이포인트 완료 기준이며 카메라가 실제로 봤다는 뜻은 아니다. | `_check_search_complete_locked` | `03-stuck` `0bfc43d` | 기존+보강 | `R2` S05 |
| 경로 막힘(BLOCKED) | `PASS` | 확대하지 않고 두 로봇을 정지한 뒤 복귀를 시도한다. 복귀까지 실패한 미션의 웹 종료는 UI 결함(`DEF-03`, 이번 대상 밖). | `_end_route_locked`, `_on_route_result` | `0bfc43d` | 추가 | `R2` S06 |
| verified/unverified(관제) | `PASS` | 배정하지 않은 구역은 확인으로 치지 않는다. 화면에는 실패 문구로만 전달한다. | `search_plan.py` `apply_route_zones` | `06-expanded` `8138933` | 추가 | `R1` 자동 시험 |
| 확대 탐색(FC-05) | `PARTIAL` | 관제 직접 호출에서는 통과. 웹 Gateway가 전 구역을 보내 확대가 생략된다(`DEF-04`, `R2` S04 `FAIL`). | `_expand_search_locked` | `8138933`, `69afdd2` | 추가 | `R2` S04 |
| 현장 재확인(FC-03) | `PASS` | 로봇 1대, 실패·거절·시간 초과 때 정지 확인 후 일반 탐색. | `_plan_spot_check_locked`, `_fallback_to_search_locked` | `3e8ddc9` | 추가 | `R2` S10 |
| 정기 순찰(FC-02) | `PASS` | 신고가 오면 두 로봇 STOP 확인 뒤 탐색한다. 후보 팝업은 만들지 않는다. | `_patrol_tick_locked`, `_stop_patrol_locked` | `d184373` | 추가 | `R2` S13·S14 |
| 도크 앞 복귀 | `PASS` | 한 대씩 보낸다. 도킹은 하지 않는다. 로봇 간 간격·충돌은 실물 미확인. | `_start_return_locked`, `_on_return_result` | `07-return-dock` `20ecc82`~`af2edee`, 순서 `6a4bfe4` | 추가 | `R2` S11·S12, `R3` |

## 6. 장애·복구·통신

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| 카메라·비전 장애와 복구 | `PASS` | 3초 단절 또는 오류 코드면 `PAUSED_FAULT`. 안정 3초 뒤 수동 RESUME. 실제 카메라 미확인. | `관제` `_evaluate_faults_locked`, `_adjust_paused_vision_locked` | `05-runtime-recovery` `1fe0dbd` | 추가 | `R2` S08 |
| 위치 장애와 복구 | `PASS` | 단절·`is_localized=false`를 정지로 처리한다. | `fault_recovery.py` `runtime_issues` | `1fe0dbd` | 추가 | `R2` S09 |
| 통신 장애(관제가 로봇을 잃음) | `PASS` | STOP 응답이 없으면 실패로 확정하고 이동을 막는다. | `관제` `_expire_stop_locked` | `0f50fc6`, `1fe0dbd` | 추가 | `R2` F1·F2 |
| 통신 장애(로봇이 관제를 잃음) | `FAIL` (코드 분석) | 주행 노드에 관제 생존 감시가 없다. 관제가 죽거나 끊기면 진행 중인 경로를 계속 달린다. 요구 여부는 합의 필요. | `navigation_node.py`, `route_executor.py` `execute` | `b5491a9` | 기존 | 없음 |
| heartbeat(위치·비전·Monitor) | `PARTIAL` | 위치·비전 3초, Monitor 6초. 미션·순찰·복귀 중에만 정지한다. 헤더 시각은 보지 않는다. 실제 무선망 미확인. | `readiness.py` `robot_signal_issues`, `관제` `_monitor_stale_locked` | `c12c40d`, `09f0024` | 추가 | `R2` P1-03, `R1` |
| 모니터 CRITICAL / STABLE | `PASS` | CRITICAL이면 정지·접수 거절, UNKNOWN은 이전 판단 유지. STABLE 기록 누락은 `b0dbd2b`에서 수정. S16은 Monitor 대신 시험 드라이버가 발행했다. | `관제` `_on_system_health`, `_resume_from_fault_locked` | `1fe0dbd`, `09f0024`, `b0dbd2b` | 추가 | `R2` S16, `R3` |
| Monitor OFF | `PASS` | 관제가 위치·비전 신호를 직접 감시한다. AMCL 공분산·멈춘 영상은 감시하지 않는다. | `관제` `_runtime_issues_locked` | `1fe0dbd` | 추가 | `R1` B 조건 15회 |
| Monitor ON (FAKE) | `PASS` | FAKE 5종 감지·정지·복구 15/15. | `health_monitor_node.py`, `health_evaluator.py` | `6fcef79` | 추가 | `R1` C 조건 |
| Monitor ON (실제 비전) | `FAIL` (코드 분석) | `F-1`. | `health_evaluator.py` L380-389 | `6fcef79` | 추가 | 없음 |

## 7. 주행 제어와 정지

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| `CMD_STOP` | `PARTIAL` | 취소·정지 확인·실패 보고 경로가 있다. `F-4`의 한계가 있다. 실제 정지 시간·거리 미측정. | `route_executor.py` `handle_nav_control` | `b5491a9` | 기존 | `R1` 자동 시험(FAKE Nav2) |
| `CMD_PAUSE` / `CMD_RESUME` | `PARTIAL` | 정상 순서는 웨이포인트를 유지해 재개한다. `F-2`, `F-5`, `N-1`. | 위와 같음, `_wait_while_paused` | `b5491a9`, `cf8f6c5` | 기존 | `R2` S03 |
| 정지 미확인 중 신규 이동 차단(관제 STOP 경로) | `PASS` | 수락·종료·순찰 인계·복귀에서 실패면 Goal을 보내지 않는다. 늦게 수락된 Goal은 취소한다. | `관제` `_complete_stop_locked`, `_on_goal_response` | `0f50fc6`~`4ab4057`, `1fe0dbd` | 추가 | `R2` S07 |
| 정지 미확인 중 신규 이동 차단(시스템 전체) | `PARTIAL` | `F-3`(커버리지), `F-4`(odom), `F-5`(PAUSE)가 예외다. | 2절 | — | — | 없음 |

## 8. 경쟁 조건·중복·지연 응답

| 항목 | 판정 | 확인 내용 | 근거 | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| 중복 신고·중복 탐지·동시 후보 | `PASS` | 잠금 안에서 후보 1건만 받는다. | `관제` `_srv_submit`, `_on_detection` | `cf8f6c5`, `55f5df6` | 기존+보강 | `R2` M1~M4 |
| 이전 미션·경로의 늦은 결과 | `PASS` | 경로 토큰과 미션 ID로 거른다. | `_is_current_route_locked`, `_on_stop_reply` | `0f50fc6` | 추가 | `R2` R4, M7 |
| 후보 수락·중단·장애의 동시 발생 | `PASS` | 시차를 바꾼 FAKE에서 새 Goal 0. | `_pause_for_fault_locked` | `1fe0dbd` | 추가 | `R2` R2, R3, R3b |
| 후보 거절과 PAUSE 완료의 겹침 | `FAIL` (코드 분석) | `F-2`. 위 시험들은 이 시점을 다루지 않은 것으로 보인다. | 2절 | `b5491a9`, `cf8f6c5` | 기존 | 없음 |
| 지연·역순 메시지 | `PARTIAL` | `I-1`, `C-1`. | 3절 | — | — | `R2` `HOLD` |

## 9. GUIDE 사용자 추적 (기본 OFF, 팀 미합의 계약)

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 시험 근거 |
|---|---|---|---|---|---|---|
| 유실 PAUSE·재발견 RESUME | `PASS` | 정지 응답 뒤의 최신 odom과 안정 추적이 있어야 재개한다. FAKE만. | `guide_tracking.py`, `관제` `_guide_tick_locked` | `e86ca5d`, `6a4bfe4` | 추가 | `R3` G01~G15 |
| 실제 추적 생산자·키오스크 인증 | `UNKNOWN` | 생산자는 가짜 노드뿐이다. 켜면 실물에서는 안내가 시작되지 않는다. | `fake_guide_tracking_node.py` | `e86ca5d` | 추가 | 없음 |

## 10. 커버리지 탐색 (`main` PR #32)

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 |
|---|---|---|---|---|---|
| 격자 배정·긴급 확인·선점 | `UNKNOWN` | `test_coverage_grid.py`가 있으나 `6e03a2d`에서 실행한 기록을 확인하지 못했다. 실물 기록(`experiments/p1_coverage_e2e/`)은 이번 판정에 쓰지 않았다. | `coverage_coordinator_node.py` | `557f2f1`, `80f579d` | 기존 |
| 선점 정지 확인 | `FAIL` (코드 분석) | `F-3`. | `_try_finish_preempt` | `557f2f1` | 기존 |
| 커버리지의 verified/unverified | `PARTIAL` | 위치·자세·속도로 "본 칸"을 계산한다. 비전이 꺼져 있거나 고장이어도 누적된다. 주행 결과의 `unverified_zones`는 읽지 않고 격자 비율만 낸다. | `_on_pose`, `_on_result`, `build_status_dict` | `557f2f1` | 기존 |
| 관제와의 연동 | `FAIL` (코드 분석) | 관제 FSM·장애 정지·`MissionUiState`와 연결돼 있지 않고 `central_system.launch.py`에도 없다. 함께 실행하면 같은 `execute_route`를 두고 다투며, 관제의 `CMD_STOP` 뒤에도 새 경로를 보낼 수 있다. | `coverage_coordinator_node.py`, `trace_navigation/setup.py` | `557f2f1` | 기존 |

## 11. 남은 확인

1. `6e03a2d` 병합 결과의 빌드와 전체 자동 시험.
2. `F-1`: 실제 비전(또는 쉬기 모드에서 추론 시각을 멈추는 가짜 비전) + Monitor ON으로 후보 대기 5초 이상 재현.
3. `F-2`: 주행 노드의 `PAUSING` 구간에 `RESUME`을 보내는 재현.
4. `F-3`: `CMD_STOP` 실패를 주입한 커버리지 선점 시험.
5. 실물: odom 발행과 정지 시간, 무선 끊김, 도크 복귀, 실제 비전 ([실물 체크리스트](REAL_ROBOT_ACCEPTANCE.md)).
