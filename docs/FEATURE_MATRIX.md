# TRACE 관제·AMR·Monitor 기능 감사표 (`FEATURE_MATRIX.md`)

- **감사 ID:** `audit-control` (P1-A/B/E), 2027-01-01 작성, 2027-01-02 리뷰 반영
- **기준 코드:** `6e03a2d` (브랜치 `ai-orch/task/audit-control`, `origin/main`의 PR #32·#33 병합 포함)
- **대상:** `ros2_ws/src`의 `trace_coordinator`, `trace_navigation`, `trace_monitor`, `trace_fakes`
- **방법:** 읽기 전용 코드 감사와 저장소에 남은 시험 기록 대조. 제품 코드는 바꾸지 않았다.
- **실행한 시험:** 감사 작업자가 직접 실행한 것은 ROS 없는 단위 시험 두 파일이다. 2027-01-02, `ros2_ws/src`가 `6e03a2d`와 같은 상태에서 `test_health_evaluator.py` 7개와 `test_guide_tracking.py` 5개, 합계 12/12 통과했다. 그 밖에 오케스트레이터가 같은 날 실행한 자동 시험(`R4`, 1절)이 있다. FAKE 동작 시험(`fake_integration`)은 **실패**로 끝났다. 어느 것도 `F-1`~`F-6`, `N-1`의 재현 절차를 실행한 것이 아니며 실물 로봇 확인은 없다.
  - 실행 명령(`<저장소>`는 저장소의 절대 경로): `python3 -m pytest -p no:cacheprovider --rootdir=. -o "pythonpath=<저장소>/ros2_ws/src/trace_monitor <저장소>/ros2_ws/src/trace_coordinator" ros2_ws/src/trace_monitor/test/test_health_evaluator.py ros2_ws/src/trace_coordinator/test/test_guide_tracking.py -q`

## 1. 읽는 법

### 판정

| 판정 | 뜻 |
|---|---|
| `PASS` | 감사 대상 코드(`6e03a2d`)에서 시험해 통과를 확인했다. **이번 감사에는 해당 항목이 없다.** |
| `PARTIAL` | 일부 경로만 구현됐거나, 확인된 빈틈이 있다. |
| `FAIL` | 코드에서 요구와 어긋나는 동작을 확인했다. `(코드 분석)`은 재현 시험을 하지 않았다는 뜻이다. |
| `UNKNOWN` | 감사 대상 코드에서 시험하지 않았거나, FAKE에서만 시험했고 실물 동작은 알 수 없다. 과거 또는 FAKE에서 통과한 기록이 있어도 여기에 둔다. |

### 과거 시험 이력의 기준 커밋

| 기호 | 기록 | 시험한 코드 |
|---|---|---|
| `R1` | [최종 통합 검증](../experiments/final_integration_verification/20270101-133938-05a9/README.md): 자동 452개, S01~S17, B/C 장애 | `55f5df6` |
| `R2` | [추가 검증 매트릭스](../experiments/additional_validation/TEST_MATRIX.md) | `55f5df6` |
| `R3` | [GUIDE 통합 검증](../experiments/final_guide_integration/20270101-160646-a0a7/README.md): 전체 회귀 462개, GUIDE FAKE 17건 | `6a4bfe4` (coordinator 일부 `b0dbd2b`) |

`R1`~`R3`는 모두 `6e03a2d` 병합 **이전** 코드를 시험했다. 그래서 아래 표의 `과거 시험 이력` 열은 참고용이며 **현재 판정의 근거가 아니다.** 병합 이후 코드의 결과는 아래 `R4`다.

### `R4`: 현재 제품 코드의 자동 시험 (2027-01-02, FAKE, 실물 없음)

시험한 커밋은 `c655512`다. `6e03a2d`와 다른 파일은 이 문서뿐이므로 제품 코드는 감사 대상과 같다. 이 문서를 고친 뒤의 커밋은 시험 결과에 포함되지 않는다.

| 시험 | 결과 |
|---|---|
| `static`, `contract`, `build` | 통과 |
| `unit` 274개, `coordinator` 240개, `navigation` 73개 | 통과 (실패 0, 건너뜀 0) |
| `vision` 15개, `ui` 177개, `monitor` 9개, `guide` 22개 | 통과 (실패 0, 건너뜀 0) |
| `fake_integration` | **실패** (818.1초). 아래 표 |
| `fault_injection`, `endurance`, `fault_comparison`, `regression` | 이 문서를 고칠 때 `c655512`의 결과가 없었다. |

묶음별 시험 수는 같은 시험이 겹칠 수 있어 합산하지 않았다.

| `fake_integration` 구성 | 결과 |
|---|---|
| 동적 1차: S01, S02, S11, S12, S16, S17-B | 통과 |
| 동적 2차: S03, S05~S14, S16, S17 | 통과 |
| 동적 2차: S04 | **실패.** 신고 전 설정 단계에서 `ros2 param set`이 `Node not found`를 돌려줬다. 확대 탐색은 시험되지 않았다. |
| 동적 2차: S15 | **실패.** Monitor OFF 미션은 종료까지 진행했고 health 발행자는 0이었으나, 실행 중 점검에서 `/robot2/fake_perception_node` 중복(`GRAPH-DUP`)이 나왔다. 뒤이은 Monitor OFF 카메라 장애 확인은 실행되지 않았다. |
| 시나리오 10개 | 문제 0건. `P1-02-H2`, `M5`, `M6`, `M8`은 판정 기준이 없어 **미판정**이다. 관제를 직접 호출하는 확대 탐색(`S04-1`, `S04-2`)은 통과했다. |

- `S04`, `S15` 실패 원인은 확정하지 못했다. `S04`는 실패 전에 관제가 READY에 도달했고, `S15`의 launch 로그에는 robot2 가짜 비전 프로세스가 하나만 시작됐다. 그래서 `ros2` CLI의 노드 탐색(daemon) 지연·잔여 정보로 **추정**한다. 재실행으로 확인하지 않았으며 통과로 바꾸지 않는다.
- 원본은 시험 PC의 `<시험 결과 폴더>/20270102-<시각>-c655512c3c6f-<시험 이름>-<번호>/`에 있다. `fake_integration`은 `20270102-005039-c655512c3c6f-fake_integration-1078740`이다. **Git에는 올리지 않았다.**
- FAKE 통과는 실물 통과가 아니므로 표의 `UNKNOWN`은 그대로 둔다.

`git diff --stat`으로 확인한 `ros2_ws/src`의 차이는 다음과 같다.

- `55f5df6`(`R1`, `R2`) 이후: 관제(`coordinator_node.py`, 새 `guide_tracking.py`), 가짜 노드, 인터페이스, 커버리지, UI 등이 바뀌었다.
- `6a4bfe4`(`R3`) 이후: `coordinator_node.py` 3줄, 커버리지와 E2E 도구, UI 등이 바뀌었다.
- `route_executor.py`, `nav_client_wrapper.py`와 `trace_monitor`의 Python 코드는 `55f5df6` 이후 바뀌지 않았다.

### 구분 (`main` 기존 / 관제 추가)

| 표기 | 뜻 | 대표 커밋 |
|---|---|---|
| `기존` | `main`에 이미 있던 기능 | 관제 1차 `cf8f6c5`(#27), 주행 `b5491a9`(#14), 커버리지 `557f2f1`·`80f579d`(PR #32) |
| `추가` | `48e5d2d` 이후 CHOI-510이 넣은 관제·Monitor 기능 | `0f50fc6`~`b0dbd2b`, Monitor `6fcef79` |
| `기존+보강` | `main` 기능에 CHOI-510이 안전 처리를 더한 것 | 항목별 표기 |

구분은 `git log -S`, `git log`, `git diff --stat 48e5d2d HEAD`로 했다. 줄 단위 `blame`은 권한 거부로 하지 못했다.

아래 표에서 `관제`는 `trace_coordinator/trace_coordinator/coordinator_node.py`다. 줄 번호는 `6e03a2d` 기준이다.

## 2. 우선 확인할 결함

이번 감사에서 확인한 것이다. `F-4`는 기존 인수인계 항목의 재확인이다. 모두 **재현 시험 전**이고 **수정되지 않았다.**

| ID | 우선 | 내용 | 근거 | 영향 |
|---|---|---|---|---|
| `F-1` | 높음 | **Monitor ON + 실제 비전이면 미션이 장애 정지에서 못 벗어날 수 있다.** 실제 비전은 쉬기 모드에서 추론하지 않아 `last_infer_stamp`가 마지막 추론 시각에 멈춘다. Monitor는 모드를 보지 않고 5초가 지나면 `CRITICAL`로 판정한다. 후보 확인 대기(두 로봇 IDLE)나 안내(GUIDE 로봇 IDLE)에서 걸리고, 쉬는 로봇은 추론하지 않으므로 풀리지 않는다. 첫 추론 뒤의 신규 신고도 거절될 수 있다. 가짜 비전은 추론 시각을 계속 갱신해 FAKE에서는 드러나지 않는다. | `health_evaluator.py` `_evaluate_raw_robot` L380-389, `perception_node.py` `find` L193·`on_pair` L157·`publish_status` L245, `fake_perception_node.py` `_publish_status` L298 | Monitor를 켠 실물 운영. 기본값은 OFF |
| `F-2` | 높음 | **후보를 빨리 거절하면 로봇이 일시정지에 남을 수 있다.** 주행 노드가 `PAUSING`인 동안 온 `RESUME`은 거절되고, 이후 `PAUSED`로 들어간다. 관제는 `RESUME` 실패를 로그만 남기고 재시도하지 않는다. 탐색 전체 시간 제한이 없어 미션이 `SEARCHING`에 머문다. | `route_executor.py` `handle_nav_control` L189-196·L198-209, `관제` `_call_nav_control.report` L1296-1300, `_srv_confirm_candidate` L2706-2712 | 실물·FAKE 공통. 중단(ABORT)으로는 벗어날 수 있음 |
| `F-3` | 높음 | **커버리지 탐색은 정지를 확인하지 못해도 새 경로를 보낸다.** `CMD_STOP` 응답의 `success`를 보지 않고, 제한 시간(10초)이 지나도 경고만 남긴 뒤 다음 배정을 한다. `nav_control` 서비스가 미준비면 `CMD_STOP` 없이 Goal 취소만 하고, 기존 Goal이 끝나면 다음 경로를 보낸다. 위치 수신이 끊기면 정지·취소 완료를 확인하지 않고 `IDLE`로 되돌린다. | `coverage_coordinator_node.py` `_request_preempt` L369-391, `_try_finish_preempt` L393-414, `_on_stale` L674-691 | `coverage_search_node`를 실행할 때. `main` 기존 코드 |
| `F-4` | 높음 | **`/odom`을 한 번도 받지 못하면 `is_odom_stopped()`가 `True`다.** 활성 경로가 없는 `CMD_STOP`은 정지를 관측하지 않고 성공 응답을 준다. 오래된 `odom`도 거르지 않는다. (기존 인수인계 항목 재확인) | `nav_client_wrapper.py` L134-142, `route_executor.py` L223-226 | 실물에서 정지 미확인이 정지 성공이 될 수 있음 |
| `F-5` | 중간 | 후보 확인의 `CMD_PAUSE` 실패·시간 초과를 관제가 처리하지 않는다. 로봇이 움직이는 채 후보 팝업이 뜰 수 있다. | `관제` `_on_detection` L2242-2247, `_call_nav_control` L1274-1300 | 정지 확인 |
| `F-6` | 높음 | **GUIDE 추적을 켠 상태에서 `CMD_PAUSE`/`CMD_RESUME` 응답이 끝내 오지 않으면 관제를 재시작할 때까지 잠긴다.** 시간 초과 때 장애 정지로 넘어가지만 `_guide_request`를 비우지 않는다. | `관제` `_guide_tick_locked` L1030-1040, `_on_guide_nav_reply` L1090-1093 | `guide_tracking_enabled=true`일 때(기본 `false`). 신규 신고, 안내 재개, 새 경로, 복귀, 순찰이 막힘 |

### `F-1`, `F-5`, `F-6` 재현 조건·수정안·검증 방법

`N-1`은 3절 아래에 있다. 세 건 모두 소스를 읽어 확인했고 **재현 시험과 수정 검증은 실행하지 않았다.** 수정안은 제안이며 제품 코드에 넣지 않았다.

| ID | 재현 조건·절차 | 권장 수정안 | 수정 검증 방법 |
|---|---|---|---|
| `F-1` | 조건: Monitor ON(`use_health_monitor=true`), 실제 비전, **추론을 최소 1회 마쳐 `last_infer_stamp > 0`**. 그 뒤 `MODE_IDLE`로 바꾸고 영상은 계속 받는다. 마지막 추론 시각부터 `infer_timeout_sec + clock_skew_tolerance_sec`(기본 5.0 + 0.5 = 5.5초)를 넘겨 기다린다. `SystemHealth`가 `CRITICAL`, 관제가 `PAUSED_FAULT`가 되는지 본다. 추론을 한 번도 안 했으면 이 검사를 건너뛰어 재현되지 않는다. | `health_monitor_node.py` `_on_perception_status`가 `msg.mode`를 `HealthEvaluator.update_perception_status`에 넘기고, `_evaluate_raw_robot`은 `MODE_IDLE`에서 `infer_timeout_sec` 판정을 건너뛴다. 쉬기에서 추론 모드로 돌아온 직후에는 예전 추론 시각이 남아 있으므로, 추론 경과 시간은 모드 전환 시각과 마지막 추론 중 늦은 쪽부터 센다. 카메라·통신 검사는 그대로 둔다. | `test_health_evaluator.py`에 추가: (1) 추론 후 IDLE, 5.5초 초과 → `OK`, (2) 추론 모드에서 5.5초 초과 → `CRITICAL`, (3) IDLE → 추론 모드 직후 → `OK`, 추론 없이 5.5초 초과 → `CRITICAL`. 이어서 실제 비전 + Monitor ON으로 후보 대기와 안내를 5.5초 넘게 유지한다. |
| `F-5` | 탐색 중인 가짜 주행 노드에 `reject_pause:=true`를 설정하고 현재 미션의 후보를 보낸다. 관제가 `WAITING_USER_CONFIRM`인데 로봇 위치가 계속 바뀌는지 본다. 응답 지연·무응답은 지연 파라미터가 없어 `nav_control` 시험 대역이 필요하다. | `_call_nav_control`이 `CMD_PAUSE`마다 응답 기한을 두고, 실패·예외·미전송·시간 초과면 `_pause_for_fault_locked`로 `CMD_STOP`을 보낸다. 늦거나 지난 미션의 응답은 무시한다. 장애 정지 뒤에는 후보 확인으로 돌아갈 수 있고, 거절하면 `routes_stopped` 경로(`_resend_search_locked`)로 다시 보내는지 확인한다. | 거절 응답·전송 예외·무응답 각각에서 `PAUSED_FAULT`와 `CMD_STOP` 호출을 확인한다. STOP도 실패하면 재개와 새 Goal이 막히는지, 정상 PAUSE 응답은 기존 흐름대로인지 본다. |
| `F-6` | `guide_tracking_enabled=true`로 안내 중 추적 유실을 만들어 `CMD_PAUSE`를 보내게 한다. 응답을 보내기 전에 주행 노드를 종료하거나 응답을 계속 보류한다. `stop_response_timeout_sec`(기본 15초) 뒤 `PAUSED_FAULT`를 확인하고, 신호를 복구한 다음 RESUME, ABORT → FINISH, 신규 신고를 차례로 시도한다. STOP·종료는 되더라도 "이전 안내 제어의 응답을 기다립니다"로 접수가 거절되는지 본다. | 시간 초과로 장애 정지에 들어간 뒤 **STOP 성공을 확인하면** `nav_ctrl_cli[robot].remove_pending_request(future)`를 호출하고 `_guide_request`를 비운다(로봇 ID도 함께 보관). STOP 확인 전에는 지금처럼 새 Goal을 막는다. 늦은 PAUSE/RESUME이 새 경로에 적용되지 않는지는 주행 노드의 명령 도착 순서까지 확인한다. | 무응답·주행 노드 사망·늦은 응답을 각각 시험한다. STOP 확인 뒤 재개·신고가 다시 되는지, STOP 미확인이면 새 Goal이 없는지, 늦은 응답이 새 미션의 상태를 바꾸지 않는지 본다. |

`F-6`에서 막히는 곳은 `_resume_from_fault_locked` L1149(안내 단계 재개), `_send_route_goal_locked` L1947, `_send_return_goal_locked` L1728, `_patrol_tick_locked` L638, `_srv_submit` L2433이다. `_abort_mission_locked`와 `_reset_to_idle_locked`도 `_guide_request`를 지우지 않는다. `_guide_request = None`은 초기화와 `_on_guide_nav_reply`에만 있으므로, 응답 콜백이 실행되면 풀리고 주행 노드가 죽어 Future가 끝나지 않으면 남는다.

### `F-2`~`F-4` 재현 절차와 고칠 곳

세 건 모두 2027-01-02 2차 리뷰 반영 때 현재 소스를 다시 읽어 확인했고 **재현 시험은 실행하지 않았다.** `F-2`는 주행 노드가 `nav_control`을 `ReentrantCallbackGroup`과 4스레드 실행기로 처리하므로(`navigation_node.py`), PAUSE 응답을 기다리는 동안에도 `RESUME`이 처리되어 거절될 수 있다. `F-3`의 시간 초과 경로에서 주행 노드가 이전 경로를 아직 실행 중이면 새 Goal은 `reserve_goal`에서 거절된다. 그래도 커버리지 노드는 정지 확인 없이 Goal을 보낸다. 이번 작업은 감사표만 바꿀 수 있어 **제품 코드는 고치지 않았다.** 별도 수정 작업이 필요하다.

| ID | 소스에서 확인한 것 | 재현 절차 | 고칠 때 만족해야 할 동작 |
|---|---|---|---|
| `F-2` | `RESUME`은 `STATE_PAUSED`가 아니면 거절된다. `PAUSING`에서 거절한 뒤에도 `_pause_requested`가 남아 `_wait_while_paused`가 `PAUSED`로 바꾼다. | 탐색 중 PAUSE 완료(Nav2 취소 응답 또는 odom 정지)를 늦춘다 → 후보를 띄운다 → 완료 전에 거절한다. 주행 `PAUSED`, 관제 `SEARCHING`이 남는지 본다. | 거절 뒤의 재개가 유실되지 않는다. 주행 노드가 `PAUSING` 중 `RESUME`을 받아 두거나, 관제가 실패를 재시도하거나 장애로 처리한다(`handle_nav_control`, `_call_nav_control`). |
| `F-3` | `_try_finish_preempt`는 `future.done()`만 보고 응답의 `success`를 읽지 않는다. 마감(`preempt_stop_timeout_sec`)이 지나면 경고 후 다음 배정으로 넘어간다. `_request_preempt`는 서비스가 미준비면 `preempt_future=None`으로 두고, 이 값은 정지 응답을 받은 것처럼 처리된다. `_on_stale`은 취소를 요청만 하고 `_reset_track`을 부른다. | (1) 커버리지 주행 중 긴급 확인을 요청한다 → STOP에 `success=false`를 돌려주거나 응답을 보류한다. (2) `nav_control` 서비스가 미준비인 상태에서 긴급 확인을 요청하고 기존 Goal을 끝낸다. (3) `robot_pose`를 `robot_stale_sec`보다 오래 끊었다가 복구한다. 각각 정지 확인 없이 새 `ExecuteRoute` Goal이 오는지 본다. | 정지 성공을 확인하기 전에는 새 Goal을 보내지 않는다. 서비스 미준비와 위치 두절 복구도 같은 조건을 따른다(`_request_preempt`, `_try_finish_preempt`, `_on_stale`). |
| `F-4` | `_has_odom`이 거짓이면 `is_odom_stopped()`가 `True`다. 경로가 없는 `CMD_STOP`은 이 값만으로 성공한다. | `/odom` 발행 없이 주행 노드를 시작한다 → 활성 경로 없이 `CMD_STOP`을 호출한다 → `success=true`인지 본다. | 정지를 관측하지 못하면 `정지 미확인`으로 답한다(`is_odom_stopped`). 오래된 odom의 허용 시간은 정해야 한다. |

## 3. 지정 항목 재확인

2차 리뷰 반영 때 `_wait_while_paused`, `_on_detection`, `_on_system_health`, `_on_guard_alert`, `_call_set_perception_mode`, `is_odom_stopped`의 소스를 다시 읽었다. 아래 설명과 어긋나는 점은 없었다. 재현 시험은 하지 않았다.

| ID | 판정 | 현재 코드에서 확인한 것 | 근거 파일·함수 | 커밋 | 구분 |
|---|---|---|---|---|---|
| `N-1` PAUSE 중 종료 멈춤 | `FAIL` (코드 분석) | **그대로다.** 대기 반복이 `context.ok()`를 확인하지 않는다. 과거 기록: 가짜 주행 노드 9/9 멈춤(`R2` P1-05). 실물 미재현. | `route_executor.py` `_wait_while_paused` L442-456 | `b5491a9` | 기존 |
| `C-1` 거절 ID 재알림 | `PARTIAL` | **그대로다.** 거절은 좌표 반경 0.6 m로만 거른다. `candidate_id`는 기억하지 않는다. `R2` M5는 `HOLD`(기준 미정). | `관제` `_on_detection` L2188-2197 | `cf8f6c5`, `09f0024`, `55f5df6` | 기존+보강 |
| `I-1` 시각·순서 검사 | `PARTIAL` | `SystemHealth`는 6초보다 오래되면 버린다. 그 안의 **역순은 적용**된다. `DetectionEvent`(순찰 제외)·`GuardAlert`는 시각·순서 검사가 없다. `RobotPose`·`PerceptionStatus`는 수신 시각만 쓴다. `R2` M6·M8·H2는 `HOLD`. | `관제` `_on_system_health` L2139-2160, `_on_detection` L2165-2181, `_on_guard_alert` L2254-2267 | `09f0024` | 기존+보강 |
| `DEF-06` 비전 모드 응답 미확인 | `PARTIAL` | 순찰만 응답을 확인한다. 탐색·재확인·GUARD·IDLE은 `success=false`를 보지 않고, 서비스가 미준비면 경고만 남긴다. 비전이 안 켜진 채 주행해 `NOT_FOUND`가 될 수 있다. | `관제` `_call_set_perception_mode` L1227-1256, `_advance_patrol_locked` L682-691 | 순찰 확인 `d184373` | 기존+보강 |
| `/odom` 없을 때 정지 판정 | `FAIL` (코드 분석) | **참을 돌려준다.** 경로 없는 `CMD_STOP`, 취소 뒤 확인, 전송 전 취소가 모두 이 값을 쓴다. | `nav_client_wrapper.py` `is_odom_stopped` L134-142, `route_executor.py` L223-226·L301-305 | `b5491a9` | 기존 |

### `N-1` 재현 조건·위험·수정안·검증 방법

- **재현 조건:** 경로 실행 중 `CMD_PAUSE`가 성공해 `PAUSED`가 된 상태에서 주행 노드에 SIGINT 또는 SIGTERM을 보낸다. 프로세스가 끝나는지 본다.
- **위험(높음):** 노드가 끝나지 않아 SIGKILL이 필요할 수 있다. 남은 채로 다시 띄우면 같은 서버가 중복될 수 있다. `ros2 launch` 종료는 SIGKILL 단계까지 간 기록이 있다(`R2`, `B-1`). 실물에서는 재현하지 않았다.
- **권장 수정안:** `_wait_while_paused`의 대기 조건에 `self._node.context.ok()` 검사를 넣고, 종료 중이면 `False`를 돌려준다. `execute`는 지금 이 반환값을 읽지 않고 `continue`하므로(L308-310), 조건만 넣으면 바깥 반복에서 다시 대기 함수로 들어간다. 종료 중이면 `execute`도 정지 확인 결과를 남기고 경로를 끝내야 한다. 종료 중 액션 결과 전송이 실패할 수 있는 점도 처리한다.
- **수정 검증 방법:** 일시정지 중 SIGINT·SIGTERM을 반복해(이전 기록과 같은 9회) SIGKILL 없이 끝나고 남은 프로세스가 없는지 본다. 정상 PAUSE → RESUME과 PAUSE → STOP 회귀 시험도 돌린다.

### `F-2`~`F-5`의 위험·수정 검증 방법

재현 조건과 수정 방향은 2절에 있다. 아래 검증은 **실행하지 않았다.**

| ID | 위험 | 수정 검증 방법 |
|---|---|---|
| `F-2` | 높음. 미션이 `SEARCHING`에 머물고 로봇은 서 있어, 직원이 중단해야 한다. | PAUSE 완료를 늦춘 상태에서 완료 전·후에 각각 거절한다. 두 경우 모두 남은 웨이포인트를 이어 가거나 명시적인 장애 상태가 되는지 본다. |
| `F-3` | 높음. 이전 경로의 정지를 모른 채 새 이동을 요청한다. | STOP 실패·무응답·서비스 미준비·위치 두절 복구 각각에서 새 Goal이 0건인지, 정지 성공 뒤에는 배정이 재개되는지 본다. |
| `F-4` | 높음. 움직이는 로봇을 정지한 것으로 보고 역할 전환과 새 이동을 허용할 수 있다. | `test_nav_client_wrapper.py`에 odom 미수신·오래된 odom·속도 0·속도 있음 네 경우를 추가한다. 실물에서는 odom을 끊고 `CMD_STOP`이 실패로 답하는지 본다. |
| `F-5` | 중간. 이용객이 후보를 확인하는 동안 로봇이 계속 움직인다. | 2절의 `F-5` 행. |

### 그 밖의 `FAIL`·`PARTIAL` 항목

줄 번호는 `6e03a2d` 기준이다. 모두 소스를 읽어 확인했고 **재현 시험과 수정 검증은 실행하지 않았다.** 수정안은 제안이며, 시간 한계값처럼 근거가 없는 수치는 정하지 않았다.

| ID·항목 | 근거 (파일·함수·줄) | 재현 조건 | 위험 | 권장 수정안 | 수정 검증 방법 |
|---|---|---|---|---|---|
| `LINK` 로봇이 관제를 잃음 | `navigation_node.py` L163-176: 액션 서버와 `nav_control` 서비스만 열고 관제 생존 신호를 구독하지 않는다. `route_executor.py` `execute` L298-351 | 탐색 주행 중 `coordinator_node`를 종료하거나 관제 PC의 통신을 끊는다. `robot_pose`가 경로 끝까지 계속 바뀌는지 본다. | 높음. 원격에서 STOP을 보낼 수 없는 로봇이 계속 달린다. | 관제 heartbeat를 두고 기한을 넘기면 주행 노드가 정지한다. `trace_interfaces`와 허용 시간은 팀 합의가 필요하다. | 관제 종료·통신 차단에서 합의한 시간 안에 정지하는지, 정상 지연에서는 멈추지 않는지 본다. |
| `HB` heartbeat | `관제` `_on_robot_pose` L2113-2121, `_on_perception_status` L2125-2134 | Monitor OFF 미션 중, 헤더 시각이 60초 전인 `RobotPose`·`PerceptionStatus`를 계속 보낸다. `PAUSED_FAULT`가 되지 않는지 본다. | 중간. 밀려 도착한 과거 상태를 현재 상태로 믿는다. | 수신 시각과 함께 헤더 시각의 나이도 검사한다. 로봇·관제 PC 시계 동기화를 먼저 확인한다. | 오래된 시각은 장애, 최신 시각은 정상, 복구 뒤에는 수동 RESUME이 되는지 본다. |
| `I-1` 지연·역순 | `관제` `_on_system_health` L2139-2160, `_on_detection` L2165-2181, `_on_guard_alert` L2254-2267 | (1) 현재 미션 ID에 1시간 전 시각의 탐지를 보낸다. (2) `is_missing=false` 뒤에 더 이른 시각의 `true`를 보낸다. (3) `CRITICAL` 뒤에 6초 안쪽이지만 더 이른 시각의 `OK`를 보낸다. | 중간. 과거 후보가 팝업되거나, 현재 장애가 해제된 것으로 보인다. | 발신자별 마지막 시각보다 이른 메시지를 버린다. 탐지의 허용 지연은 합의해 정한다. | 세 경우가 상태를 바꾸지 않고, 정상 순서의 메시지는 반영되는지 본다. |
| `C-1` 거절 ID 재알림 | `관제` `_srv_confirm_candidate` L2619-2621: 좌표만 저장. `_on_detection` L2188-2197 | 후보를 거절한 뒤 같은 `candidate_id`를 0.6 m보다 먼 좌표로 다시 보낸다. | 중간. 이용객에게 거절한 후보가 다시 뜬다. | 미션별 거절 ID를 함께 기억하고 새 미션에서 지운다. ID 기준 억제를 채택할지는 합의한다. | 같은 ID는 좌표와 무관하게 무시하고, 다른 ID의 먼 후보는 팝업되는지 본다. |
| `DEF-06` 비전 모드 응답 | `관제` `_call_set_perception_mode` L1227-1256. 응답을 읽지 않는 호출: L834, L1212, L1456, L1522, L2648, L2684. 확인하는 곳은 순찰 L682-691뿐 | `set_perception_mode`가 `success=false`를 돌려주거나 응답하지 않는 시험 대역을 두고 신고한다. 주행이 시작되는지 본다. | 중간. 비전이 꺼진 채 지나간 구역을 확인한 것으로 보고 `NOT_FOUND`가 될 수 있다. GUARD 실패면 지키지 않는다. | 탐색·재확인·GUARD 요청의 Future를 확인하고 거절·예외·시간 초과면 장애 정지로 넘긴다. IDLE 실패는 기록한다. | 모드별로 거절·무응답·미준비를 주입해 주행이 멈추거나 시작되지 않는지, 지난 미션의 응답은 무시하는지 본다. |
| `DEF-04` 확대 탐색 | `trace_ui/backend/main.py` L535·L544, `route.py` `plan` L102-104, `관제` `_srv_submit` L2515-2517 | 웹에서 구역 하나만 골라 신고하고 물품이 없게 한다. 첫 요청의 구역 목록이 전체이고 `FC-05` 없이 끝나는지 본다. | 높음. 선택 구역 우선 탐색 뒤 확대라는 2단계가 없어지고, 재확인 허용 구역도 넓어진다. | Gateway가 `selected_zones`에는 방문 구역만 순서대로 보낸다(`route['visited']`). 화면의 전체 경로와 관제 계약은 UI 담당과 합의한다. | 웹 경로에서 `FC-04` → `FC-05` 전환, 방문 순서 유지, 좌표만 누른 신고를 확인한다. |
| `DEF-08` GUARD 해제 | `trace_perception/mode_logic.py` `GuardBranch.handle` L91-105, `perception_node.py` `publish_guard_alert` L225-235 (`is_missing=True`만 발행) | 실제 비전으로 GUARD 중 물품을 가려 알림을 받은 뒤 다시 보이게 한다. 해제 알림이 오는지 본다. | 중간. 물품이 보이는데도 미확인 배너가 남고, 다시 사라져도 새 알림이 없다. | 알림 뒤 물품을 다시 보면 `is_missing=false`를 한 번 보내고 `alerted`를 초기화한다(비전 담당). | 가림 → 해제 → 재가림에서 `true`, `false`, `true`가 순서대로 오는지 `test_mode_logic.py`와 실제 영상으로 본다. |
| `COV-V` 커버리지 verified | `coverage_coordinator_node.py` `_on_pose` L266-283, `_on_result` L505-564, `build_status_dict` L706-733. 비전 상태를 구독하지 않는다(L194-211). | 비전 노드를 끄거나 오류 상태로 두고 커버리지를 실행한다. `coverage_ratio`가 오르는지 본다. | 높음. 카메라가 보지 못한 곳을 탐색 완료로 표시한다. | 추론 모드이고 오류가 없으며 추론 시각이 최신일 때만 `mark_visible`을 부른다. | 비전 OFF·오류·단절에서는 비율이 그대로이고, 정상일 때만 오르는지 본다. |
| `COV-I` 커버리지 연동 | `coverage_coordinator_node.py` `_on_result` L558-559, `_on_control_tick` L667-672. `central_system.launch.py`에 없음 | 관제와 `coverage_search_node`를 함께 실행한다. 관제에서 ABORT한 뒤 `robot_stale_sec`(기본 5초)가 지나 새 Goal이 오는지 본다. | 높음. 관제가 정지시킨 로봇이 다시 움직인다. | 두 노드를 함께 켜지 못하게 하거나, 관제가 커버리지의 일시정지·재개를 소유한다. 방식은 합의한다. | 관제의 STOP·장애 정지 뒤 RESUME 전까지 어느 노드도 새 Goal을 보내지 않는지 본다. |
| `FAKE-ODOM` | `fake_navigation_node.py` `FakeMover.is_odom_stopped` L174-175 | 가짜 주행 노드에 경로 없이 `CMD_STOP`을 보내면 항상 성공한다. | 중간. FAKE 통과를 정지 확인 검증으로 오해한다. | odom 미수신·움직임을 주입하는 파라미터를 더하고 기본값은 지금과 같게 둔다. | 주입 시 STOP 실패, 기본값에서는 기존 `test_fake_navigation.py` 통과를 본다. |
| `FAKE-PAUSE` | 같은 파일 `FakeMover.send_goal` L135-158 | PAUSE 직후 거절을 보내도 `PAUSING` 구간이 짧아 `F-2`를 안정적으로 만들 수 없다. | 낮음. 경쟁 결함이 FAKE 회귀에서 빠진다. | 취소 확인 뒤 반환을 늦추는 파라미터를 더한다(기본 0). | 지연 중 `RESUME`을 보내 수정 전 코드는 실패하고 수정 후는 통과하는지 본다. |
| `FAKE-VISION` | `fake_perception_node.py` `_on_set_mode` L157-167, `_publish_status` L294-299 | IDLE에서도 `last_infer_stamp`가 갱신되고, 정상 모드 요청을 거절시킬 방법이 없다. | 중간. `F-1`, `DEF-06`이 FAKE에서 드러나지 않는다. | IDLE에서는 추론 시각을 멈추고, 모드 거절 주입 파라미터를 더한다. | Monitor ON + IDLE 유지로 `F-1`이 재현되는지, 거절 주입으로 `DEF-06`이 재현되는지 본다. |

## 4. FSM: 신고부터 IDLE 복귀까지

| 항목 | 판정 | 확인 내용과 한계 | 함수 (`관제`) | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| 준비 확인(BOOT→IDLE)·접수 | `UNKNOWN` | 두 로봇의 서버·위치·비전을 접수 때 다시 확인한다. | `_check_ready_locked`, `_srv_submit` | `cf8f6c5`, `04-ready` `c12c40d` | 기존+보강 | 통과: `R2` S01, `R3` |
| 구역 분배·탐색(FC-04) | `UNKNOWN` | 두 로봇에 겹치지 않게 나눈다. | `_srv_submit`, `_start_search_locked` | `cf8f6c5` | 기존+보강 | 통과: `R2` S01~S03 |
| 후보 확인·거절·재개(FC-06) | `FAIL` (코드 분석) | 빠른 거절이 일시정지로 남는다(`F-2`). `F-5` 경쟁도 있다. | `_on_detection`, `_srv_confirm_candidate` | `cf8f6c5` | 기존+보강 | 정상 순서 통과: `R2` S03, R2 |
| 발견 구역 판정 | `UNKNOWN` | 보고 구역 → 지도 좌표 → 탐색 피드백 순이다. 구역을 모르면 수락을 거절한다. 범위(`zone_areas.yaml`)는 **실측 전 임시값**이다. | `detection_zone.py` `resolve_detection_zone` | `02-zone` `1c9bcf6` | 추가 | 통과: `R1` 자동 시험 |
| 수락 → STOP 확인 → GUIDE_PICKUP | `UNKNOWN` | 두 로봇의 STOP 성공 응답 뒤에만 픽업을 보낸다. 실제 정지는 `F-4`의 한계를 받는다. | `_complete_stop_locked`, `_start_pickup` | `cf8f6c5`, `0f50fc6` | 기존+보강 | 통과: `R2` S02 |
| 출발 확인 → GUIDE_ESCORT | `UNKNOWN` | 실패하면 성공으로 응답하지 않는다. | `_srv_confirm_departure`, `_start_escort_move` | `cf8f6c5`, `0f50fc6` | 기존+보강 | 통과: `R2` S02 |
| 도착·인계·FINISH | `UNKNOWN` | 정지 확인 뒤 관측 삭제, IDLE 전환, 복귀 시작. | `_on_route_result`, `_finish_mission_locked` | `cf8f6c5`, `0f50fc6` | 기존+보강 | 통과: `R2` S02 |
| ABORT → FINISH | `UNKNOWN` | 미해결 기록을 남기고 두 로봇을 정지한다. | `_srv_control_mission`, `_abort_mission_locked` | `cf8f6c5`, `0f50fc6` | 기존+보강 | 통과: `R2` S17, R2 |
| GUARD 미확인 알림 | `PARTIAL` | 관제는 `is_missing` 참·거짓을 반영한다. 실제 비전은 해제 알림을 보내지 않는다(`DEF-08`). 순서 검사 없음(`I-1`). | `_on_guard_alert` | `cf8f6c5` | 기존 | `R2` M8 `HOLD` |

## 5. 탐색 실패·확대·재확인·순찰·복귀

| 항목 | 판정 | 확인 내용과 한계 | 함수 (`관제`, 다른 파일은 따로 표기) | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| 미발견(NOT_FOUND) | `UNKNOWN` | 배정 경로가 모두 완료돼야 확정한다. "확인"은 웨이포인트 완료 기준이며 카메라가 실제로 봤다는 뜻은 아니다. | `_check_search_complete_locked` | `03-stuck` `0bfc43d` | 기존+보강 | 통과: `R2` S05 |
| 경로 막힘(BLOCKED) | `UNKNOWN` | 확대하지 않고 두 로봇을 정지한 뒤 복귀를 시도한다. 복귀까지 실패한 미션의 웹 종료는 UI 결함(`DEF-03`, 이번 대상 밖). | `_end_route_locked`, `_on_route_result` | `0bfc43d` | 추가 | 통과: `R2` S06 |
| verified/unverified(관제) | `UNKNOWN` | 배정하지 않은 구역은 확인으로 치지 않는다. 화면에는 실패 문구로만 전달한다. | `search_plan.py` `apply_route_zones` | `06-expanded` `8138933` | 추가 | 통과: `R1` 자동 시험 |
| 확대 탐색(FC-05) | `PARTIAL` | 웹 Gateway가 전 구역을 보내 확대가 생략된다(`DEF-04`). | `_expand_search_locked` | `8138933`, `69afdd2` | 추가 | 관제 직접 호출 통과, 웹 경로 `R2` S04 `FAIL` |
| 현장 재확인(FC-03) | `UNKNOWN` | 로봇 1대, 실패·거절·시간 초과 때 정지 확인 후 일반 탐색. | `_plan_spot_check_locked`, `_fallback_to_search_locked` | `3e8ddc9` | 추가 | 통과: `R2` S10 |
| 정기 순찰(FC-02) | `UNKNOWN` | 신고가 오면 두 로봇 STOP 확인 뒤 탐색한다. 후보 팝업은 만들지 않는다. | `_patrol_tick_locked`, `_stop_patrol_locked` | `d184373` | 추가 | 통과: `R2` S13·S14 |
| 도크 앞 복귀 | `UNKNOWN` | 한 대씩 보낸다. 도킹은 하지 않는다. 로봇 간 간격·충돌은 실물 미확인. | `_start_return_locked`, `_on_return_result` | `07-return-dock` `20ecc82`~`af2edee`, 순서 `6a4bfe4` | 추가 | 통과: `R2` S11·S12, `R3` |

## 6. 장애·복구·통신

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| 카메라·비전 장애와 복구 | `UNKNOWN` | 3초 단절 또는 오류 코드면 `PAUSED_FAULT`. 안정 3초 뒤 수동 RESUME. 실제 카메라 미확인. | `관제` `_evaluate_faults_locked`, `_adjust_paused_vision_locked` | `05-runtime-recovery` `1fe0dbd` | 추가 | 통과: `R2` S08 |
| 위치 장애와 복구 | `UNKNOWN` | 단절·`is_localized=false`를 정지로 처리한다. | `fault_recovery.py` `runtime_issues` | `1fe0dbd` | 추가 | 통과: `R2` S09 |
| 통신 장애(관제가 로봇을 잃음) | `UNKNOWN` | STOP 응답이 없으면 실패로 확정하고 이동을 막는다. | `관제` `_expire_stop_locked` | `0f50fc6`, `1fe0dbd` | 추가 | 통과: `R2` F1·F2 |
| 통신 장애(로봇이 관제를 잃음) | `FAIL` (코드 분석) | 주행 노드에 관제 생존 감시가 없다. 관제가 죽거나 끊기면 진행 중인 경로를 계속 달린다. 요구 여부는 합의 필요. | `navigation_node.py`, `route_executor.py` `execute` | `b5491a9` | 기존 | 없음 |
| heartbeat(위치·비전·Monitor) | `PARTIAL` | 위치·비전 3초, Monitor 6초. 미션·순찰·복귀 중에만 정지한다. 관제의 위치·비전 수신(`_on_robot_pose` L2113-2121, `_on_perception_status` L2125-2134)은 헤더 시각을 보지 않고 수신 시각만 쓴다. 관제 `_on_system_health`는 `header.stamp`가 `health_timeout_sec`(6초)보다 오래된 메시지를 버리고(시각 0은 검사 안 함), Monitor의 `_evaluate_raw_robot`은 위치·비전의 헤더 시각 경과(`pose_stamp_age`, `perc_stamp_age`)도 검사한다. 실제 무선망 미확인. | `readiness.py` `robot_signal_issues`, `관제` `_monitor_stale_locked`·`_on_system_health` L2139-2145, `health_evaluator.py` L273-281·L334-340 | `c12c40d`, `09f0024` | 추가 | `R2` P1-03, `R1` |
| 모니터 CRITICAL / STABLE | `UNKNOWN` | CRITICAL이면 정지·접수 거절, UNKNOWN은 이전 판단 유지. STABLE 기록 누락은 `b0dbd2b`에서 수정. S16은 Monitor 대신 시험 드라이버가 발행했다. | `관제` `_on_system_health`, `_resume_from_fault_locked` | `1fe0dbd`, `09f0024`, `b0dbd2b` | 추가 | 통과: `R2` S16, `R3` |
| Monitor OFF | `UNKNOWN` | 관제가 위치·비전 신호를 직접 감시한다. AMCL 공분산·멈춘 영상은 감시하지 않는다. | `관제` `_runtime_issues_locked` | `1fe0dbd` | 추가 | 통과: `R1` B 조건 15회 |
| Monitor ON (FAKE) | `UNKNOWN` | Monitor 판정을 받아 정지·복구하는 경로가 있다. | `health_monitor_node.py`, `health_evaluator.py` | `6fcef79` | 추가 | 통과: `R1` C 조건, FAKE 5종 15/15 |
| Monitor ON (실제 비전) | `FAIL` (코드 분석) | `F-1`. | `health_evaluator.py` L380-389 | `6fcef79` | 추가 | 없음 |

## 7. 주행 제어와 정지

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| `CMD_STOP` | `FAIL` (코드 분석) | 취소·정지 확인·실패 보고 경로는 있으나, odom이 없으면 관측 없이 성공한다(`F-4`). 실제 정지 시간·거리 미측정. | `route_executor.py` `handle_nav_control` | `b5491a9` | 기존 | `R1` 자동 시험(FAKE Nav2) |
| `CMD_PAUSE` / `CMD_RESUME` | `FAIL` (코드 분석) | 정상 순서는 웨이포인트를 유지해 재개한다. `PAUSING` 중 재개는 유실된다(`F-2`). `F-5`, `N-1`도 있다. | 위와 같음, `_wait_while_paused` | `b5491a9`, `cf8f6c5` | 기존 | 정상 순서 통과: `R2` S03 |
| 정지 미확인 중 신규 이동 차단(관제 STOP 경로) | `UNKNOWN` | 수락·종료·순찰 인계·복귀에서 STOP 응답이 실패면 Goal을 보내지 않는다. 늦게 수락된 Goal은 취소한다. 응답 자체가 틀리는 경우는 아래 행이다. | `관제` `_complete_stop_locked`, `_on_goal_response` | `0f50fc6`~`4ab4057`, `1fe0dbd` | 추가 | 통과: `R2` S07 |
| 정지 미확인 중 신규 이동 차단(시스템 전체) | `FAIL` (코드 분석) | `F-3`(커버리지), `F-4`(odom), `F-5`(PAUSE)에서 차단되지 않는다. | 2절 | `557f2f1`, `b5491a9`, `cf8f6c5` | 기존 | 없음 |

## 8. 경쟁 조건·중복·지연 응답

| 항목 | 판정 | 확인 내용 | 근거 | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| 중복 신고·중복 탐지·동시 후보 | `UNKNOWN` | 잠금 안에서 후보 1건만 받는다. | `관제` `_srv_submit`, `_on_detection` | `cf8f6c5`, `55f5df6` | 기존+보강 | 통과: `R2` M1~M4 |
| 이전 미션·경로의 늦은 결과 | `UNKNOWN` | 경로 토큰과 미션 ID로 거른다. | `_is_current_route_locked`, `_on_stop_reply` | `0f50fc6` | 추가 | 통과: `R2` R4, M7 |
| 후보 수락·중단·장애의 동시 발생 | `UNKNOWN` | 장애 정지 중에는 새 Goal을 막는 경로가 있다. | `_pause_for_fault_locked` | `1fe0dbd` | 추가 | 통과: `R2` R2, R3, R3b (시차를 바꾼 FAKE에서 새 Goal 0) |
| 후보 거절과 PAUSE 완료의 겹침 | `FAIL` (코드 분석) | `F-2`. 위 시험들은 이 시점을 다루지 않은 것으로 보인다. | 2절 | `b5491a9`, `cf8f6c5` | 기존 | 없음 |
| 지연·역순 메시지 | `PARTIAL` | `I-1`, `C-1`. | 3절 | `cf8f6c5`, `09f0024`, `55f5df6` | 기존+보강 | `R2` `HOLD` |

## 9. GUIDE 사용자 추적 (기본 OFF, 팀 미합의 계약)

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 | 과거 시험 이력 (현재 판정 아님) |
|---|---|---|---|---|---|---|
| 유실 PAUSE·재발견 RESUME | `UNKNOWN` | 정지 응답 뒤의 최신 odom과 안정 추적이 있어야 재개한다. | `guide_tracking.py`, `관제` `_guide_tick_locked` | `e86ca5d`, `6a4bfe4` | 추가 | FAKE 통과: `R3` G01~G15 |
| PAUSE/RESUME 응답 없음 | `FAIL` (코드 분석) | 장애 정지 뒤에도 `_guide_request`가 남아 관제를 재시작할 때까지 접수·재개·이동이 막힐 수 있다(`F-6`). | `관제` `_guide_tick_locked`, `_on_guide_nav_reply` | `e86ca5d`, `6a4bfe4` | 추가 | 없음 |
| 실제 추적 생산자·키오스크 인증 | `UNKNOWN` | 생산자는 가짜 노드뿐이다. 켜면 실물에서는 안내가 시작되지 않는다. | `fake_guide_tracking_node.py` | `e86ca5d` | 추가 | 없음 |

## 10. 커버리지 탐색 (`main` PR #32)

| 항목 | 판정 | 확인 내용과 한계 | 근거 | 커밋 | 구분 |
|---|---|---|---|---|---|
| 격자 배정·긴급 확인·선점 | `UNKNOWN` | `test_coverage_grid.py`는 `R4`에서 통과했다. 격자 계산 시험과 함께, 시나리오 9(`test_coordinator_node_dynamic_inspect_and_priority_with_fake_harness`)는 `CoverageCoordinatorNode`를 `FakePart1Harness`(실제 주행 노드 2개와 가짜 Nav2)에 연결해 `/clicked_point` 긴급 확인과 `set_priority`(`preempt: true`)를 정상 FAKE 경로로 시험한다. 확인하는 것은 긴급 확인 완료, 우선 구역 배정, 이후 경로 완료다. 선점 코드는 그 시점에 로봇이 주행 중일 때만 타며, 시험은 선점이나 `CMD_STOP`·Goal 취소가 실제로 일어났는지 단언하지 않는다. STOP `success=false`·무응답, `nav_control` 미준비, 위치 두절 복구(`F-3`)와 실물 정지는 시험하지 않았다. 실물 기록(`experiments/p1_coverage_e2e/`)은 이번 판정에 쓰지 않았다. | `coverage_coordinator_node.py` `_assign_coverage`, `_dispatch_inspects`, `_request_preempt` | `557f2f1`, `80f579d` | 기존 |
| 선점 정지 확인 | `FAIL` (코드 분석) | `F-3`. | `_request_preempt`, `_try_finish_preempt`, `_on_stale` | `557f2f1` | 기존 |
| 커버리지의 verified/unverified | `PARTIAL` | 위치·자세·속도로 "본 칸"을 계산한다. 비전이 꺼져 있거나 고장이어도 누적된다. 주행 결과의 `unverified_zones`는 읽지 않고 격자 비율만 낸다. | `_on_pose`, `_on_result`, `build_status_dict` | `557f2f1` | 기존 |
| 관제와의 연동 | `FAIL` (코드 분석) | 관제 FSM·장애 정지·`MissionUiState`와 연결돼 있지 않고 `central_system.launch.py`에도 없다. 함께 실행하면 같은 `execute_route`를 두고 다투며, 관제의 `CMD_STOP` 뒤에도 새 경로를 보낼 수 있다. | `coverage_coordinator_node.py`, `trace_navigation/setup.py` | `557f2f1` | 기존 |

## 11. 가짜 노드 (`trace_fakes`)가 재현할 수 있는 범위

위 표의 `과거 시험 이력`과 `R4`의 FAKE 결과를 읽을 때의 한계다. 아래 한계는 소스를 읽어 확인했다. 기본 가짜 노드는 `main`의 `f03998e`(#20)에서 왔고, 이후 `1c9bcf6`, `1fe0dbd`, `d184373`, `e86ca5d`에서 보강됐다 (`기존+보강`).

| 항목 | 판정 | 확인 내용과 한계 | 근거 파일·함수 | 관련 결함 |
|---|---|---|---|---|
| 주행 규칙 재사용 | `UNKNOWN` | 실제 `RouteExecutor`를 그대로 쓰고 Nav2 이동만 직선 이동으로 바꾼다. 감사 대상 코드에서 `test_fake_navigation.py`를 실행한 기록은 확인하지 못했다. | `fake_navigation_node.py` `FakeRouteExecutor`, `FakeMover.send_goal` | `N-1`, `F-2`의 상태 전이는 같은 코드다. |
| odom 정지 확인 재현 | `PARTIAL` | 경로가 없을 때의 정지 판정이 항상 `True`다. 가짜 노드로는 `F-4`를 검증할 수 없다. | `fake_navigation_node.py` `FakeMover.is_odom_stopped` | `F-4` |
| PAUSE 지연 재현 | `PARTIAL` | PAUSE 요청을 받으면 이동 반복(0.05초 간격)이 바로 끝난다. 정지에 걸리는 시간을 늘리는 파라미터가 없어 `F-2`의 시점을 만들기 어렵다. 재현하려면 지연 주입이 필요하다. | `fake_navigation_node.py` `FakeMover.send_goal` | `F-2` |
| 정지 실패 주입 | `UNKNOWN` | `reject_stop`, `reject_pause`가 실패 응답을 돌려준다. `F-3`, `F-5` 재현에 쓸 수 있다. `reject_stop`은 `R4`의 S07에서 썼다. 결함 재현에는 아직 쓰지 않았다. | `fake_navigation_node.py` `_on_nav_control` | `F-3`, `F-5` |
| 비전 상태·모드 응답 재현 | `PARTIAL` | 쉬기 모드에서도 `last_infer_stamp`를 현재 시각으로 갱신해 실제 비전과 다르다. 모드 요청은 알 수 없는 모드만 거부하므로 정상 모드의 실패(`DEF-06`)를 주입할 수 없다. | `fake_perception_node.py` `_publish_status`, `_on_set_mode` | `F-1`, `DEF-06` |

## 12. 남은 확인

1. `R4`의 `fake_integration` S04·S15 재실행과 실패 원인 확인, 결과가 없는 `fault_injection`·`endurance`·`fault_comparison`·`regression` 실행. `R4` 원본을 팀 공유 위치에 보존한다.
2. `F-1`: 실제 비전(또는 쉬기 모드에서 추론 시각을 멈추는 가짜 비전) + Monitor ON으로 재현. 추론을 최소 1회 마쳐 `last_infer_stamp > 0`이 된 뒤 `MODE_IDLE`로 바꾸고, 마지막 추론부터 5.5초(`infer_timeout_sec + clock_skew_tolerance_sec`)를 넘겨야 한다.
3. `F-2`~`F-6`, `N-1`: 2절·3절의 재현 절차 실행과 제품 코드 수정(별도 작업).
4. 실물: odom 발행과 정지 시간, 무선 끊김, 도크 복귀, 실제 비전 ([실물 체크리스트](REAL_ROBOT_ACCEPTANCE.md)).
