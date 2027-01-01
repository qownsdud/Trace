# TRACE 최종 로컬 GUIDE 통합 검증

## 기준과 인수

- 실행 ID `20270101-160646-a0a7`, 독립 후보 `integration/local-trace-final-guide`, 작업 폴더 `~/trace-ai/local-trace-final-guide`.
- Claude 관제 인수 SHA `85df8c48c75add0300706ac7ac0e262804ff698f`와 증거 커밋 `506c2bb`. `e6d44e5` 이후 운영 코드 차이는 없었으며 ROS 패키지 내 차이는 관제·Monitor README였습니다. GUIDE `0554f86`은 `e86ca5d`로 가져왔고 `6a4bfe4`에서 구독 기동과 정상 인계 복귀 순서를 보완했습니다.
- P0~P2의 [90개 개별 판정과 근거](../../additional_validation/test_results.csv), [측정값](../../additional_validation/metrics.csv), [최종 보고서](../../additional_validation/FINAL_VALIDATION_REPORT.md), [호환성](../../additional_validation/COMPATIBILITY_REPORT.md)을 해당 시험의 원본으로 유지합니다. 비식별 처리 전 원본 위치는 `~/trace-ai/qa/additional_validation_raw_original/`입니다. 기준 452개와 S01~S17은 `55f5df6`의 이전 [검증 기록](../../final_integration_verification/20270101-133938-05a9/README.md) 및 `qa/final-system-integration-report.md`에 보존되어 있습니다.
- 인수 결과는 PASS 74, FAIL 6, HOLD 10입니다. FAIL은 UI main과 `dddf449` 각각에서 검색어 영문 계약 위반(관제·Vision·Gateway 책임 경계), 전체 구역 전달(UI↔관제 확대 탐색 계약), 막힌 복귀 뒤 웹 FINISH 불가(Gateway/UI 정책)로 각각 재현됐습니다. 후보 UI가 종류를 영문화해도 관제가 특징 원문을 결합하므로 최신 분기의 실패도 유효합니다. 기존 실패를 수정하거나 재분류하지 않았습니다.
- HOLD 10건은 GuardAlert·SystemHealth 역순(각 1건), 거절 ID 재사용·오래된 탐지 시각(각 1건), UI 두 버전 각각의 순서 발행 계약·실카메라·관리자 작업 기록(각 3건)입니다. 원인 및 실물 확인은 [시험 매트릭스](../../additional_validation/TEST_MATRIX.md)와 [실물 체크리스트](../../additional_validation/REAL_ROBOT_CHECKLIST.md)를 따릅니다. 반복 미션은 이전 26/30 및 제한된 재개 재요청을 적용한 30/30 모두 원본 판정으로 유지합니다.
- 요청하신 `handoff_part3_coordinator_1st_integration.md`는 기준 커밋 트리와 홈 작업 영역에서 찾지 못했습니다. GUIDE 우선 권고는 제공된 인수 설명을 근거로 구현했습니다. 로봇 배치에 따른 실물 검증은 별도입니다.

## 기능 및 호환성

- `trace_coordinator`의 에스코트는 신고 키오스크 인증 성공과 그 뒤 신선한 동일 대상의 연속 관측이 필요합니다. 로봇별 GUIDE 추적만 사용하며 GUARD는 기존 물품 모드입니다. 사용자 유실에는 PAUSE, 정지 응답·최신 정지 odom·기존 건강 게이트를 만족하면 RESUME을 사용합니다. [인터페이스와 Vision 연동](../../../docs/GUIDE_USER_TRACKING.md)에 제안 계약과 기본 OFF 설정을 기록했습니다.
- `_finish_mission_locked`에서 정상 인계일 때 역할 순서를 보관한 뒤 미션을 초기화하고 기존 `ReturnJob`에 전달합니다. 두 로봇 STOP이 확인되면 GUIDE를 먼저 보내고, 성공 뒤 기존 안전 조건을 확인해 GUARD를 보냅니다. GUIDE 복귀 실패, 위치 지연, 복구 조건, 재시도와 타임아웃에는 기존 분기를 씁니다. 일반 복귀에는 기존 순서를 유지합니다.
- 새 IDL은 `GuideTrackingStatus`, `GuideKioskAuthorized` 두 타입입니다. 기존 14개 IDL은 변경이 없습니다. 운영 UI·Vision·AMR·Storage·Monitor 코드는 그대로입니다. Bringup 설정과 FAKE 발행기 및 odom 시험 설정은 기본 비활성 정책을 유지합니다. 새 미션 큐와 순찰 발견 자동 통보는 후속 항목입니다.
- 전체 변경 파일은 `git diff --name-status 85df8c4 HEAD`로 확인합니다. 실행 코드의 고정 시험 SHA는 검증 표에 기록하고, 최종 보고서 커밋과 구분합니다.

## 검증 결과

시험 대상 운영 코드 `6a4bfe4`. 독립 Jazzy 빌드 8패키지 성공. 기존 IDL 14종은 파일 변경 없이 빌드됐습니다. 정적 FAKE preflight는 PASS 20, WARN 5, FAIL 0, SKIP 2였습니다. 선별 회귀는 120/120 통과했습니다.

첫 GUIDE 동적 실행은 구독 인자 오류로 READY에 도달하지 못했습니다. `6a4bfe4`에서 수정한 뒤 G01~G15 기능과 GUIDE 우선 복귀 FAKE 2건이 **17/17 통과**했습니다. G10의 위치·유실 동시 보류는 확인했으나 실제 주행 FAILED까지 겹치는 조건은 HOLD입니다. 양쪽 역할 배치의 순서는 robot1→robot2 및 robot2→robot1이었습니다. GUIDE 첫 복귀 실패 시 GUARD 미출발은 단위 시험에서 확인했습니다.

- 유실 판정→PAUSE 0.763004~1.077348초, 관측 8건. PAUSE→긍정 응답 0.012820~0.041510초, 관측 10건.
- G03 합성 재획득 입력 전환→RESUME 0.977527초. 정상 자동 복구 1/1, 다른 사례의 RESUME 발행 0건. 이 값은 합성 입력에서 관제 요청까지의 호스트 단조 시계이며 실제 정지나 촬영 지연이 아닙니다.
- PAUSED 상태 종료 시 7개 사례에서 FAKE 주행 노드가 SIGKILL로 정리됐습니다. 기능 시험 결과와 별개로 **정상 종료 실패**입니다. 그대로 강제 정리된 사실을 보존했습니다.
- 전체 회귀는 아래 표로 마쳤습니다. 1차의 setup error는 pytest 임시 디렉터리의 부모가 없던 시험 환경 오류입니다.
- `evidence/`는 경로 치환한 보존본, `raw/`는 동일 폴더의 로컬 원본입니다. 추가 S16 실행은 사용자 요청 범위 축소에 따라 시작 전에 취소했습니다.

### 전체 회귀 최종 집계 (2027-01-01, Claude 인수)

| 패키지 | 통과 | 대상 코드 | 근거(`evidence/`) |
|---|---:|---|---|
| `trace_coordinator` | 240 | `6a4bfe4`에서 238, 실패 1건과 새 시험 1건은 `b0dbd2b` | `regression_retry/`, `takeover_claude/` |
| `trace_fakes` | 34 | `6a4bfe4` | `regression/` |
| `trace_monitor` | 9 | `6a4bfe4` | `regression/` |
| `trace_perception` | 15 | `6a4bfe4` | `regression/` |
| `trace_storage` | 14 | `6a4bfe4` | `regression_retry/` |
| `trace_ui` | 83 | `6a4bfe4` | `regression_retry/` |
| `trace_navigation` | 67 | `6a4bfe4` (66 + 저장소 밖 임시 경로에서 1) | `regression_retry/`, `takeover_claude/` |
| 합계 | **462** | 미해결 실패 0 | GUIDE 동적 17건은 위 별도 결과 |

- **Navigation 1건:** 시험 환경 오류입니다. `--basetemp`가 저장소 안이라 "`zones.yaml`이 없는 위치"에서 실제 파일이 발견됐습니다. 저장소 밖에서 통과했고 코드는 바꾸지 않았습니다.
- **Coordinator 1건:** 제품 결함입니다. 안정화 시간 직후의 `CMD_RESUME`이 감시 주기보다 먼저 처리되면 `STABLE` 장애 기록이 빠졌습니다. 재개 판단은 정상이었습니다. 기준 `85df8c4`에서도 3회 중 1회 실패해 GUIDE 변경 전부터 있던 문제입니다. `b0dbd2b`에서 기록만 추가했습니다. 새 단위 시험은 수정 전 실패, 수정 후 통과했고, 관련 파일 94개와 장애 통합 시험 5/5(`STABLE` 3/3)가 통과했습니다.
- 수정 뒤 GUIDE 동적 17건은 다시 실행하지 않았습니다. 수정은 수동 재개의 로그 기록 3줄이며 명령과 상태 전이는 같습니다.
- `final-integration`(`85df8c4`)에는 이 수정이 없습니다.

## 최종 실행 방법과 월요일 주의사항

- 기본 실행은 [실행 매뉴얼](../../../docs/FINAL_RUNBOOK.md)과 같고, 작업 폴더만 이 후보를 씁니다.
- GUIDE 추적은 기본 꺼짐입니다. 켜려면 `trace_params.yaml` 사본에서 `guide_tracking_enabled: true`로 바꿔 `params_file:=<사본>`으로 넘깁니다. **실제 Vision 생산자와 키오스크 인증 발행자가 없으면 켜지 않습니다.** 켜면 안내가 시작되지 않습니다.
- 월요일 순서와 중단 기준은 [실물 체크리스트](../../additional_validation/REAL_ROBOT_CHECKLIST.md)를 따릅니다. GUIDE 실물 자동 재개는 정지·제동 거리를 측정하기 전에 켜지 않습니다.
- 계약 초안(Vision·Gateway)은 [GUIDE 사용자 추적](../../../docs/GUIDE_USER_TRACKING.md), 검색어·구역 계약은 [호환성 보고서](../../additional_validation/COMPATIBILITY_REPORT.md)에 있습니다.

- **원격 `main` 변경(2027-01-01 확인):** `48e5d2d` → `7e67b33`(PR #32, 주행 커버리지 탐색·E2E 러너). 후보 `c71588e`와 `git merge-tree` 충돌은 없습니다. 병합 결과의 빌드와 시험은 하지 않았으므로, 월요일에 새 `main`과 합치려면 먼저 빌드와 `trace_navigation` 시험을 해야 합니다.

## 잔여 결함과 협의

- **AMR 종료 결함.** 인수 시험의 PAUSED 상태 SIGINT/SIGTERM 정상 종료 실패(9/9) 및 [스택 덤프](../../additional_validation/raw/p2/nodes/hangdump.nodes.log)를 확인했습니다. `RouteExecutor._wait_while_paused`가 ROS context 종료를 검사하지 않아 하위 Goal이 없는 PAUSED 루프가 남을 수 있습니다. GUIDE 취소/FINISH는 STOP으로 이 대기를 푸는 경로입니다. PAUSED 상태에서 노드를 바로 닫는 시험은 별개로 판정합니다. 정상 종료 결함은 AMR 담당에게 전달하며 해당 운영 코드를 수정하지 않았습니다.
- **Gateway/UI.** 키오스크의 미션 귀속 및 QR/PIN 검증, 인증 성공 발행자 권한과 재시도, 컨펌 순서 및 종료 완료 표시를 합의합니다. 제안 토픽은 자체적으로 발행자 인증을 하지 않습니다. 해외 언어 검색어 정규화, 선택 구역에 따른 확대 탐색, 복귀 실패 UI 종료도 기존 FAIL로 인계합니다.
- **Vision·실물.** 영상 원본 시각과 clock skew, SSH 복구와 카메라 단절, 서로 다른 이용객의 확실한 구분, 가림·교차, 실물 odom·정지/제동 거리, 양방향 GUIDE 배치에서 Collision Monitor와 순차 복귀 공간 여유, GUARD 지속 동작을 검증합니다. 후방 모델과 실제 USB 송수신은 범위 밖입니다.
- **동시 장애 경계.** G10은 후방 유실과 위치 장애를 겹치게 합니다. PAUSED에서 `fail_at`을 설정하는 것만으로 실제 주행 FAILED 결과까지 발생하지 않아 세 원인의 정확한 동시 주입 근거는 HOLD입니다. 그 밖의 주행 terminal/fault 분기는 기존 선별·전체 회귀 범위로 기록합니다.

## 재현과 원본

기존 실행과 중복되지 않는 시점에 `night.lock`을 확보합니다. 이 후보에서 Jazzy를 source하고 `ros2_ws`의 독립 build/install을 사용합니다. 기존 실물 환경과 격리하도록 discovery override를 제거하고 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`와 전용 DDS 도메인을 사용합니다. GUIDE 동적 pytest 내부는 기존 전용 도메인 임대 도우미를 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --executor sequential)
source ros2_ws/install/setup.bash
python3 -m pytest -q ros2_ws/src/trace_coordinator/test/test_guide_tracking_integration.py \
  --basetemp "$TRACE_EVIDENCE/guide" --junitxml "$TRACE_EVIDENCE/guide.xml"
bash experiments/final_guide_integration/20270101-160646-a0a7/run_regression.sh \
  "$TRACE_EVIDENCE/regression" "$TRACE_UI_PYTHON"
python3 experiments/final_guide_integration/20270101-160646-a0a7/summarize_guide.py \
  "$TRACE_EVIDENCE/guide" > "$TRACE_EVIDENCE/guide_metrics.csv"
```

`TRACE_EVIDENCE`는 새 실행 폴더의 절대 경로, `TRACE_UI_PYTHON`은 UI 의존성이 설치된 Python입니다. 원본 출력은 `raw/`의 독립 파일과 pytest 사례 하위 폴더에 보관합니다. 로컬 보존이며 원격 업로드하지 않습니다.
