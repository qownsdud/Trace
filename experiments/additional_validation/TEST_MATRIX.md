# 시험 매트릭스

판정의 뜻:

- `PASS` / `FAIL`: 적힌 합격 조건으로 판정
- `HOLD`: 측정했지만 합격 기준이 정해지지 않음
- `SKIPPED`: 의도적으로 실행하지 않음(기존 증거 재사용 또는 금지 범위)
- `NOT_TESTED`: 이 환경에서 확인하지 못함
- 분류: **기존** = 이전 검증으로 충분, **추가** = 이번에 시험, **실물** = 로봇 필요, **미확정** = 계약 필요

증거 경로는 이 폴더 기준이다. `이전`은 [final_integration_verification](../final_integration_verification/20270101-133938-05a9/)이다.

## P0-03. S01~S17 합격 조건 ([시험 계획](../../docs/INTEGRATION_TEST_PLAN.md))

| ID | 합격 조건 | 분류 | 판정 | 증거 / 남은 것 |
|---|---|---|---|---|
| S01 | 15초 안에 IDLE, 서버 각 1개 | 추가 | PASS | 7.5초. `raw/scenarios_run1/s01_s02_order.json`. 실물 DDS 발견 시간은 실물 |
| S02 | STOP 확인 뒤 픽업, 종료 뒤 DB 삭제·IDLE | 추가 | PASS | 같은 파일. 오구역 안내는 실물 |
| S03 | 미완료 로봇만 재개, 거절 좌표 전달, 재알림 0 | 추가 | PASS | `raw/scenarios_run1/s03_resume.json` |
| S04 | 조기 확대 없음, 재방문·중복 Goal 0 | 추가 | PASS(ROS 서비스 직접 호출) | `.../s04_s05_expand.json` |
| S04 | 웹 신고에서 선택 구역만 먼저 탐색 | 미확정 | FAIL | `raw/uicompat_run2/` UI-3. Gateway가 전 구역을 보냄 |
| S05 | NOT_FOUND 저장, FINISH 뒤 새 신고 | 추가 | PASS | `.../s04_s05_expand.json` |
| S05 | 연락처 저장 | 추가 | PASS | `raw/uicompat_run2/` S05-web(합성 번호) |
| S06 | 즉시 STOP, 미확인 구역 표시, 확대 없음, IDLE | 추가 | PASS | `.../s06_blocked.json`. "즉시"는 1초 이내로 판정 |
| S07 | 정지 실패 중 새 Goal 0, IDLE 안 됨, 해제 뒤 종료 | 추가 | PASS | `.../s07_stopfail.json` |
| S08 | 3.5초 안 정지, 조기 재개 거절, 자동 재개 없음, 완료 구역 재탐색 없음, 기록 4단계 | 추가 | PASS | `.../s08_camera.json` |
| S09 | 3.5초 안 감지·STOP | 추가 | PASS | 위치 끊김 3회 3.00~3.05초, 추정 해제 3회 0.07초 이하. `.../s09_pose.json` |
| S10 | 1대 출동, 성공 시 원본·재검출 삭제, 실패 시 원본 유지·일반 탐색 | 추가 | PASS | `raw/scenarios_run4/s10_spot.json`. 앞 3회 실패는 시험 스크립트 기대값 오류 |
| S11 | 두 로봇 도크 앞 도착 | 기존 | PASS(좌표) | 이전. 충돌·교차는 실물 |
| S12 | 복귀 중 신고, 복귀 정지 후 탐색 | 기존 | PASS | 이전. 이번 30회 연속에서도 위반 0 |
| S13 | 순찰 뒤 IDLE, 50 cm 안 중복 행 없음, 팝업 없음 | 추가 | PASS | `.../s13_s14_patrol.json` |
| S14 | 순찰 중 신고 접수, 관측 보존, 이전 콜백 오염 없음 | 추가 | PASS | 같은 파일 |
| S15 | Monitor 없이 정상·직접 감지 | 기존 | PASS | 이전, 이번 S08·S09 |
| S15 | AdminView `정보 없음` 표시 | 추가 | NOT_TESTED | 브라우저 조작 |
| S16 | CRITICAL 정지, IDLE 신고 거절, UNKNOWN 유지 | 추가 | PASS | `.../s15_s16_health.json`. Monitor 대신 시험 드라이버가 발행 |
| S17 | A 재개, B 장애 중 종료, C 중단→종료→재신고 | 기존 | PASS(API) | 이전. 웹 화면 클릭은 NOT_TESTED |
| S17-D | 막힌 미션의 웹 종료 버튼 | 추가 | **FAIL** | `raw/uicompat_run2/` S17-D. 두 UI 버전 모두 `AdminView.js` 조건이 그대로 |

## P0-01, P0-02

| ID | 항목 | 판정 | 증거 |
|---|---|---|---|
| P0-01 | 최신 `main`과 충돌·계약 | PASS | [호환성 보고서](COMPATIBILITY_REPORT.md) |
| P0-01 | 최신 UI 브랜치의 HTTP 신고~종료 | PASS | `raw/uicompat_run2/ui_branch_dddf449.json` UI-1, 5~7 |
| P0-01 | 비전 검색어가 영문 | **FAIL** | UI-2. 두 UI 버전 모두 한글 포함 |
| P0-02 | 4단계 탐색 딕셔너리 계약 | 미확정 | 코드와 문서에서 4단계 스키마를 찾지 못함 |

## P1-01. 경쟁 조건 / P1-02. 메시지 이상

| ID | 조건 | 판정 | 결과 |
|---|---|---|---|
| R1 | 순찰 탐지와 신규 신고 동시(5개 시차) | PASS | 접수 1건, 팝업 0, 로봇별 Goal 1개 |
| R2 | 후보 발견과 중단 동시(7개 시차) | PASS | 팝업 잔류·새 주행·RESUME 0 |
| R3 | 후보 수락 직후 장애(5개 시차) | PASS | 장애 중 새 Goal 0, 재개 후 완료 |
| R3b | 장애가 먼저, 그 뒤 수락 | PASS | 수락 거절, 재개 후 같은 후보 표시 |
| R4 | 이전 미션 ID의 탐지·수락·중단·출발·GuardAlert | PASS | 모두 거절 또는 무시 |
| M1~M3 | 중복 신고, 탐지 3번, 거절 2번 | PASS | 한 번만 반영 |
| M4 | 거절한 후보의 지연 재전송(같은 좌표) | PASS | 무시 |
| M7 | 취소된 Action의 늦은 결과 | PASS | 상태 변화 없음 |
| P1-02-H1 | 6초보다 오래된 SystemHealth OK | PASS | CRITICAL 유지 |
| M5 | 거절한 `candidate_id`가 다른 좌표로 옴 | HOLD | 다시 팝업. 좌표(0.6 m)로만 거름 |
| M6 | 1시간 전 시각의 현재 미션 탐지 | HOLD | 받아들임. 탐지 시각 검사 없음 |
| M8 | 더 오래된 GuardAlert가 나중에 도착 | HOLD | 적용됨. 순서 검사 없음 |
| P1-02-H2 | CRITICAL보다 이전 시각의 OK(6초 이내) | HOLD | CRITICAL이 풀림. 순서 검사 없음 |
| - | `RobotPose`·`PerceptionStatus` 지연 도착 | NOT_TESTED | 코드상 수신 시각만 사용 |
| - | 실제 무선망의 지연·손실·역순 | NOT_TESTED | 실물 |

## P1-03. 부분 장애

| ID | 장애 | 판정 | 감지 / 정지 판정(초) | 증거 |
|---|---|---|---|---|
| F1 | robot1 주행 노드 멈춤 | PASS | 2.98 / 18.01(실패 판정, 이동 금지) | `raw/scenarios_run4/freeze_nav1.json` |
| F2 | robot2 주행 노드 멈춤 | PASS | 2.98 / 18.01(실패 판정) | `.../freeze_nav2.json` |
| F3 | robot1 비전 멈춤 | PASS | 2.90 / 2.91(확인) | `.../freeze_perc1.json` |
| F3b | robot2 비전 멈춤 | PASS | 2.98 / 3.00(확인) | `.../freeze_perc2.json` |
| F4 | 한 로봇 STOP 거절 | PASS | 재개 거절, 해제 뒤 재개 | `raw/scenarios_run1/fault_with_stopfail.json` |
| F5 | 도크 앞 복귀 실패 | PASS | 다른 로봇 출발 안 함 | `.../dock_return_fail.json` |
| F6 | 대기 중 주행 노드 사망 | PASS | 신고 거절 | `.../action_server_gone.json` |
| - | 위치 유실 | PASS | S09 | |
| - | 실제 물리 정지 확인 | NOT_TESTED | FAKE 응답은 물리 정지가 아님 | 실물 |

## P1-04, P1-05, P2

| ID | 항목 | 판정 | 결과 |
|---|---|---|---|
| P1-04 | 30회 연속 미션 | PASS(2차) | 2차 30/30, 1차 26/30. 불변식 위반 0. `raw/endurance_run*/` |
| P1-05 | 대기·주행 중 SIGINT·SIGTERM 종료 | PASS | 가짜 주행 노드 18/18 |
| P1-05 | **일시정지 중** 종료 | **FAIL** | 9/9 멈춤, SIGTERM 무시, SIGKILL 필요. `raw/shutdown/`, `raw/p2/nodes/hangdump.nodes.log` |
| P1-05 | `ros2 launch` SIGINT(대기·일시정지) | PASS | 25초 뒤 남은 프로세스 0(6/6). 일시정지는 SIGKILL 단계까지 감 |
| P2-01 | Monitor 제한 시간 2·3·4초 | HOLD | 감지 18/18, 60초 정상 구간 CRITICAL 0. 채택 기준 없음 |
| P2-02 | CPU·RSS·통신량·계측 부하 | HOLD | [보고서](FINAL_VALIDATION_REPORT.md#6-cpu-ram-통신) |

## 실행하지 않은 것

| 항목 | 판정 | 이유 |
|---|---|---|
| 자동 시험 452개 | SKIPPED | 제품 코드가 `55f5df6`과 같아 이전 결과를 인용 |
| A/B/C 45회 | SKIPPED | 같은 이유 |
| 실물 로봇·카메라·Nav2 | SKIPPED | 이번 범위에서 금지 |
| GUIDE 사용자 추적·후방 웹캠 | NOT_TESTED | 구현 없음 |
