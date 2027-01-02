# 안전 결함 수정 검증 보고서

작성일: 2027-01-02. 모든 동적 시험은 한 PC에서 **가짜 노드(FAKE)** 로 실행했다. 실물 로봇, 실제 Nav2, 무선망은 쓰지 않았다.

## 1. 결론

- 안전 결함 F-4, LINK, N-1, F-3과 P1 항목을 고쳤고, 결함별 FAKE 시험은 통과했다.
- **전체 시험은 모두 통과하지 못했다.** 최종 코드에서 FAKE 통합 시험이 1건(S04) 실패했다. 범위를 동결해 다시 실행하지 않았으며, 이번 수정의 영향인지도 확인하지 않았다.
- **BLOCKED 2건이 남았다.** PAUSE 무응답 때의 정지 지연과, 관제가 잠깐 멈춘 뒤의 불필요한 정지다. 안전 시간의 의미를 바꿔야 하므로 팀 합의가 필요하다.
- **Codex 독립 리뷰는 아직 하지 않았다.** 이 보고서와 리뷰 번들은 코드를 작성한 Claude가 정리했다.
- 따라서 개인 통합 후보의 안전성 검증은 완료 상태가 아니다. Push, PR, 팀 `main` 변경은 하지 않았다.

| 구분 | 커밋 |
|---|---|
| 기준 | `5e547411d01529995ea1c34b8e728073d2d1df02` |
| 시험한 제품 코드 | `5a9300b35bd8d5e2bf491be923b08e96f168d3af` |
| 브랜치 | `fix/safety-p0-20270102` (위 커밋에 문서와 증거만 추가) |

## 2. 결함별 결과

| 결함 | 원인 | 수정 | 수정 전 재현 | FAKE 판정 |
|---|---|---|---|---|
| F-4 | odom을 받지 못했거나 오래돼도 정지로 판단 | 확인을 시작한 뒤에 받은 새 odom이 정지일 때만 성공. 미확인이면 `CMD_STOP`이 성공할 때까지 새 Goal 거부 | 새 시험 19건 중 11건 실패 | PASS |
| LINK | 로봇이 관제의 생존을 확인하지 않음 | 기존 `/mission/ui_state`가 3.0초 끊기면 정지. 신호가 돌아와도 자동 재개하지 않음. 구독은 전용 스레드에서 처리(3.1절) | 관제를 끄거나 멈춰도 계속 주행 | PASS (짧은 끊김 시나리오는 5.2절) |
| N-1 | 종료 신호를 받으면 통신부터 닫힘. 일시 정지 중에는 끝나지 않음 | 통신을 유지한 채 정지를 확인하고 종료. 미확인이면 종료 코드 3 | 일시 정지 중 10초 안에 끝나지 않음 | PASS |
| F-3 | 커버리지 노드가 STOP 거부·무응답 뒤에도 다음 Goal 전송 | STOP 성공과 이전 Goal 종료를 모두 확인한 뒤에만 전송 | 새 시험 13건 중 10건 실패 | PASS (가짜 응답 시험. 장애 상황의 전체 스택 시험은 하지 않음) |
| R-1 | RESUME 응답 전에 PAUSE를 보내 순서가 뒤바뀔 수 있음 | RESUME 응답을 받은 뒤 PAUSE 전송 | 3건 실패 | PASS |
| H2 | 늦게 온 과거 정상 상태가 중대 장애를 해제 | 대상별 발행 시각 순서로 적용 | 5건 실패 | PASS |
| 재개 기한 | 기한에 닿은 뒤 온 응답도 성공 처리 | STOP과 같이 시간 초과로 처리 | 4건 실패 | PASS |
| PAUSE·STOP 거부 | - | 기존 처리 유지. 성공 응답에 새 odom 근거 추가 | - | PASS |
| PAUSE·STOP 무응답 | - | STOP 무응답은 이동 금지로 처리됨 | 5.1절 | STOP은 PASS, PAUSE는 **BLOCKED** |
| 늦은 후보 | 재개 확인 중 온 완료 로봇의 후보가 사라짐 | 첫 후보를 보관했다가 재개 뒤 처리 | 전체 스택 2회 중 2회 유실 | PASS |

"새 시험 실패 수"는 기준 커밋의 제품 코드에 새 시험을 적용한 결과다. 통신 계약(IDL, QoS, 이름)과 기존 시간값은 바꾸지 않았다.

## 3. 시험 결과

### 최종 코드 결과 (`5a9300b`)

| 시험 | 판정 | 결과 |
|---|---|---|
| `static`, `contract`, `build` | PASS | 모두 통과 |
| `regression` | PASS | 667/667 |
| `guide` | PASS | 22/22 |
| `fake_integration` | **FAIL** | 판정 38 통과, 0 실패, 4 결정 안 함. 별도 동적 시험 S03~S17은 15개 중 **S04 실패** |
| `fault_injection` | PASS | 66/66, 시나리오 13개 문제 0건 |
| `endurance` | PASS | 연속 미션 30/30, 안전 위반 0건 |
| `fault_comparison` | PASS | 팀 main보다 나빠진 항목 0건 |
| 종료 시험 | PASS | 단일 노드 27/27 정상 종료, launch 6회 모두 남은 프로세스 0개 |
| P0 시나리오 | PASS | 9/9, 안전 위반 0건 (`link_short_gap`은 간헐 실패 항목이라 5.2절에서 BLOCKED) |

묶음끼리 겹치는 시험이 있으므로 합계를 더하지 않는다.

**S04 실패:** 시험 도구의 `ros2 param set`이 `/robot1/fake_perception_node`를 찾지 못했다(`Node not found`). 신고를 보내기 전이라 로봇 동작은 시험하지 못했다. 이번 수정 전인 2027-01-01 기록에도 S13에서 같은 오류가 있다. 같은 시험은 `fbd6a45`와 `5c01775`에서 통과했다.

| 구분 | 항목 |
|---|---|
| PASS | 위 표의 PASS 항목 |
| FAIL | `fake_integration` (S04) |
| BLOCKED | PAUSE 무응답, `link_short_gap`, 기존 결정 안 함 4건(`P1-02-H2`, `M5`, `M6`, `M8`) |
| 미실행 | 실물 로봇, 실제 Nav2, 무선망, Hybrid, 장애 상황의 커버리지 노드 전체 스택, `unit` 묶음, Codex 독립 리뷰 |

### 중간 커밋 결과 (최종 결과가 아님)

| 시험 | `fbd6a45` | `5c01775` |
|---|---|---|
| `static`, `contract`, `build` | PASS | PASS |
| `regression` | **FAIL** 659/661 | PASS 666/666 |
| `guide` | PASS 22/22 | PASS 22/22 |
| `fake_integration` | PASS (38 통과, 4 결정 안 함) | PASS (38 통과, 4 결정 안 함) |
| `fault_injection` | **FAIL** (`S06-1`) | **FAIL** (`S06-1`) |
| `endurance` | PASS 30/30 | 중단 |
| `fault_comparison` | PASS | 미실행 |
| 종료 시험 | PASS | 미실행 |
| P0 시나리오 | 7/8 (`link_short_gap` 실패) | 9/9 |

첫 커밋 `8688498`은 P0 시나리오 8개를 통과했고, `regression`은 코드를 보완하려고 중단했다.

- **`fbd6a45` 회귀 실패 2건:** `test_navigation_process.py`에서 주행 노드가 Goal을 받았지만 응답이 유실돼 시험을 시작하지 못했다(ROS 로그 `client will not receive response`). 시작 직후 응답 통로가 연결되지 않은 것으로 보고 시험 준비를 보강했다. 판정 조건은 바꾸지 않았다. 이전 준비 코드로 다시 돌렸을 때 재현되지 않아 원인을 확정하지는 못했다.
- **장애 주입 실패 (`fbd6a45`, `5c01775` 각 1건):** 이번 수정이 만든 회귀였다. 3.1절에 적었다.
- **`5c01775` 중단:** 위 회귀를 고치기 위해 `endurance` 도중 중단했다. `fault_comparison`과 종료 시험은 실행하지 않았다.

### 3.1 시험 중 찾아 고친 회귀: STOP 수신 지연

LINK 수정에서 추가한 `/mission/ui_state` 구독이 주행 노드의 실행기를 함께 썼다. 관제는 상태를 발행한 직후 STOP을 보내므로 두 메시지가 겹치면 `NavControl` 처리가 밀렸다. 기존 시험 `S06-1`은 화면에 길 막힘이 표시되는 즉시 기록을 읽기 때문에, 늦게 온 STOP을 찾지 못해 실패했다.

| 명령 왕복 시간 (FAKE, 각 600회) | 20 ms 초과 | 최대 |
|---|---:|---:|
| 기준 `5e54741` | 0 | 2.1 ms |
| `5c01775` | 37 | 133.5 ms |
| `5a9300b` | 0 | 2.6 ms |

구독을 빼면 지연이 없어지고, 콜백 묶음만 나누면 남는 것을 확인한 뒤 전용 노드와 스레드로 분리했다. 수정 뒤 `s06_blocked`는 따로 5회 반복해 모두 통과했다. 전체 시험 기록에서 명령 수신이 20 ms를 넘은 횟수도 `fbd6a45` 20/294, `5c01775` 27/293에서 `5a9300b` 0/295로 줄었다. 기존 시험은 바꾸지 않았다.

### 기존 결과 (`829af34`, 이번에 실행하지 않음)

`regression` 582/582, `guide` 22/22, FAKE 통합 38 통과·4 결정 안 함, `fault_injection` 66/66, 연속 미션 30/30. 출처는 [최종 통합 보고서](FINAL_INTEGRATION_REPORT.md)다. 비교용으로만 적으며 새 코드의 결과가 아니다.

### 정지 관련 측정 (FAKE)

| 항목 | 값 | 출처 |
|---|---|---|
| 관제 단절 뒤 정지 | 2.95~3.00초 (로봇 4회) | P0 시나리오, `5a9300b` |
| PAUSE 무응답 뒤 추가 주행 | 15.15초 | 같음 |
| PAUSE 거부 뒤 추가 주행 | 0.90초 | 같음 |

## 4. 변경 파일

| 파일 (`ros2_ws/src/`) | 추가 | 삭제 |
|---|---:|---:|
| `trace_coordinator/README.md` | 1 | 1 |
| `trace_coordinator/test/test_safety_races.py` | 280 | 0 |
| `trace_coordinator/trace_coordinator/coordinator_node.py` | 72 | 6 |
| `trace_coordinator/trace_coordinator/fault_recovery.py` | 2 | 0 |
| `trace_fakes/README.md` | 4 | 0 |
| `trace_fakes/trace_fakes/common.py` | 17 | 10 |
| `trace_fakes/trace_fakes/fake_navigation_node.py` | 31 | 5 |
| `trace_navigation/README.md` | 7 | 0 |
| `trace_navigation/test/fake_nav2_server.py` | 24 | 1 |
| `trace_navigation/test/test_control_link.py` | 145 | 0 |
| `trace_navigation/test/test_coverage_stop_gate.py` | 220 | 0 |
| `trace_navigation/test/test_navigation_process.py` | 238 | 0 |
| `trace_navigation/test/test_stop_evidence.py` | 173 | 0 |
| `trace_navigation/trace_navigation/control_link.py` | 108 | 0 |
| `trace_navigation/trace_navigation/coverage_coordinator_node.py` | 87 | 25 |
| `trace_navigation/trace_navigation/nav_client_wrapper.py` | 131 | 34 |
| `trace_navigation/trace_navigation/navigation_node.py` | 31 | 9 |
| `trace_navigation/trace_navigation/route_executor.py` | 138 | 31 |
| `trace_navigation/trace_navigation/safe_shutdown.py` | 86 | 0 |

기존 시험의 판정 조건은 바꾸지 않았다. `fake_nav2_server.py`는 실제 로봇처럼 odom을 계속 발행하도록 바꿨다. 시험 래퍼는 사본에 이 파일의 정확한 버전만 예외로 추가했고, 차이는 실험 폴더의 `raw/wrapper.diff`에 있다.

## 5. 추가 조사 3건

### 5.1 PAUSE 무응답 뒤 STOP까지의 시간: BLOCKED

**경로:** `_on_detection` → `_call_nav_control(CMD_PAUSE)` → 로봇 `handle_nav_control` → `_wait_while_paused`. 관제는 0.5초마다 `_watchdog_tick` → `_advance_holds_locked`에서 응답 기한을 확인하고, 넘기면 `_pause_for_fault_locked`로 두 로봇에 STOP을 보낸다.

**원인:** 기한 15초는 `stop_response_timeout_sec`이다. 주행 노드의 정지 대기 상한 12초에 여유 3초를 더한 값이며, 12초 이하로는 설정할 수 없다. PAUSE 응답은 "명령을 받았다"가 아니라 "정지를 확인했다"를 뜻한다. 그래서 관제는 무응답이 유실인지, 정지 중인지 구분하지 못한다.

| 조건 | STOP 전송까지 | 확인 방법 |
|---|---:|---|
| PAUSE 무응답 | 15.0초 | 가짜 시계. 전체 스택에서는 로봇이 15.15~15.47초 더 주행 |
| 12.0초에 거부, 재시도 무응답 | 27.0초 | 가짜 시계 |
| 14.9초에 거부, 재시도 무응답 | **29.9초** | 가짜 시계 |
| PAUSE 즉시 거부 2회 | 약 1초 | 전체 스택 0.89~0.97초 |

**영향:** 화면은 후보 확인 중인데 로봇은 계속 달린다. 설정 최고 속도 0.26 m/s로 계산하면 15.5초에 약 4.0 m, 29.9초에 약 7.8 m다. 계산값이며 실측이 아니다. 그동안 로봇은 정해진 경로를 따르므로 Nav2의 장애물 회피는 계속 동작해야 하지만, 이번에 확인하지는 않았다. 관리자가 중단하면 기한을 기다리지 않고 STOP을 보낸다(기존 시험 `test_abort_clears_pending_hold_requests`). 로봇 쪽 서비스가 없으면 15초를 기다리지 않는다.

**고치지 않은 이유:** 기한을 줄이면 정상적으로 멈추는 중인 로봇을 장애로 처리할 수 있다. 재시도에 새 기한을 주는 동작은 기존 시험 `test_pause_retry_after_near_deadline_gets_fresh_deadline`이 고정하고 있다.

**결정할 것:** 다음 중 하나를 관제와 AMR 담당이 정해야 한다.
1. (권장) PAUSE 뒤에도 `RobotPose`가 계속 움직이면 일찍 STOP을 보낸다. 통신 계약은 그대로지만 거리와 시간 기준을 실측해야 한다.
2. 재시도까지 합친 전체 기한을 둔다. 29.9초는 줄지만 15초는 남고, 위의 기존 시험을 바꿔야 한다.
3. 명령 접수와 정지 확인을 나눠 응답한다. 통신 계약 변경이 필요하다.

### 5.2 `link_short_gap`: BLOCKED

**로봇의 연결 단절 판정은 원인이 아니다.** 실패한 실행의 사건 순서는 관제의 비전 장애 판정 → STOP 전송 → 경로 종료다. 로봇의 3.0초 감시는 작동하지 않았다.

**경로:** 비전 1Hz 상태 → 관제 `_on_perception_status`가 **처리한 시각**을 저장 → 위치·비전 수신이나 감시 주기마다 `_evaluate_faults_locked` → `robot_signal_issues`에서 3.0초 초과 여부 확인.

**재현:** 관제를 1.0초 멈췄다 1.0초 깨우기를 3회 반복한다(SIGSTOP/SIGCONT).

| 코드 | 실패/실행 |
|---|---:|
| 기준 커밋 | 1/3 |
| `fbd6a45` | 2/4 |
| `fbd6a45`, 수신 시각 기록 추가 | 1/12 |
| `5c01775` | 0/1 |
| `5a9300b` | 0/1 |

**원인:** 기록을 추가해 잡은 실패에서 robot1의 비전 상태는 아래처럼 처리됐다(시험 시작 기준 초).

| 시각 | 사건 |
|---:|---|
| 1.737 | 마지막으로 처리한 비전 상태 |
| 약 2.73 | 비전이 발행. 관제는 멈춰 있음 |
| 3.02 | 관제가 깨어났지만 이 메시지를 처리하지 않음 |
| 약 3.73 | 비전이 발행. 관제가 깨어 있는데도 처리하지 않음 |
| 5.041 | 관제가 다시 깨어나 3.30초 경과로 장애 판정, STOP 전송 |
| 5.052 | 밀린 비전 상태 3건을 한꺼번에 처리 |

비전은 1초마다 정상 발행했다. 늦은 것은 관제의 수신이며, 관제는 밀린 메시지를 처리하기 전에 장애를 판정했다. 멈춘 동안 온 메시지의 전달이 밀리는 이유는 DDS의 재전송 방식으로 추정하지만 확인하지 못했다.

**영향:** 로봇은 멈추는 쪽으로 동작하므로 충돌 위험을 늘리지 않는다. 대신 미션이 불필요하게 중단되고 사람이 재개해야 한다. 이번 수정으로 생긴 동작은 아니다.

**고치지 않은 이유:** 깨어난 직후 판정을 미루거나 발행 시각을 쓰면 실제 비전 장애의 정지도 늦어질 수 있다. 3.0초의 의미가 바뀌므로 합의가 필요하다.

**결정할 것:** 관제가 스스로 멈췄던 것을 감지했을 때 밀린 메시지를 처리할 유예를 줄지, 준다면 최대 몇 초인지 정해야 한다. 시나리오는 완화하지 않고 실패할 수 있는 상태로 남겼다.

### 5.3 완료 로봇의 늦은 후보: 수정함

**경로:** 후보 거절 → `_srv_confirm_candidate`가 남은 로봇만 재개 확인(`CandidateHold`) → 그동안 온 완료 로봇의 후보는 `_on_detection`에서 버려짐. 실제 비전은 후보를 하나 보내면 대기로 바뀌므로 다시 보내지 않는다. 남은 경로도 끝나면 물품을 보고도 미발견으로 끝날 수 있었다.

**발생 조건:** 후보를 띄울 때 두 비전을 대기로 바꾸므로 실제로는 드물다. 대기 명령이 늦거나 실패했을 때, 또는 메시지가 늦게 왔을 때 생긴다.

**수정(`5c01775`):** 재개 확인 중에는 지금처럼 받지 않고 첫 후보만 보관한다. 모든 재개가 끝나 `SEARCHING`이 된 다음 감시 주기에 방금 받은 후보처럼 처리한다. 미션, 모드, 거절 반경 검사와 두 로봇 PAUSE를 그대로 거친다. 장애, 중단, 새 후보가 생기면 보관한 후보를 버린다. 보관한 후보가 있으면 처리가 끝날 때까지 미발견 판정을 미룬다.

**기존 동작 유지:** 기존 시험 `test_finished_robot_late_detection_ignored_while_resuming`과 `CandidateHold` 시험은 바꾸지 않았고 모두 통과한다. 아직 재개하지 않은 로봇의 후보를 버리는 기존 규칙도 그대로다.

## 6. 남은 위험

- 시간값 1.0초(odom), 3.0초(관제 단절), 7초(종료)는 기존 설정에서 가져온 값이며 실측이 아니다. 실제 제동 거리도 재지 않았다.
- `/mission/ui_state`를 생존 신호로 쓰는 해석은 팀 확인이 필요하다.
- 커버리지 노드의 경로와, 관제 신호를 한 번도 받지 못한 순찰 경로는 단절을 감시하지 않는다.
- Goal 수락 여부를 끝까지 알 수 없으면 커버리지 노드는 새 경로를 보내지 않고 계속 기다린다.
- 관제 재시작 뒤에는 `CMD_STOP`으로 정지를 확인해야 새 경로를 받는다. 방법은 `trace_navigation/README.md`에 있다.
- `verify_odom_stop=False`는 정지 확인을 끄는 시험용 설정이다. 실제 운용에서 쓰면 안 된다.

## 7. 재현과 기록

실행 방법과 원본은 [실험 기록](../experiments/safety_p0_20270102/20270102-162047-90d4/README.md)에 있다.

**기존 기록 정정:** 작업 지시에는 P0 4건을 Codex 독립 리뷰에서 확인했다고 적혀 있다. 그러나 `5e54741`을 대상으로 한 Codex 실행은 파일을 읽지 못해 `BLOCKED_INSUFFICIENT_EVIDENCE`로 끝났다. 네 결함의 출처는 결함 등록부와 코드 분석이며, 이번에 수정 전 코드에서 재현했다.
