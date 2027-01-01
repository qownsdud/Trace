# 요구사항·시험 추적표

요구사항 원문은 [시스템 요구사항](../docs/02_system_requirements.md), `IT`는 [기본 설계 6-1절](../docs/03_high_level_design.md), `UT`는 [상세 설계 8절](../docs/04_detailed_design.md)에 있습니다. 세부 시험은 [기준 문서](README.md)에서 찾습니다.

## 1. 요구사항

| 요구사항 | 기존 검증 ID | 세부 시험 | 담당 | 기준 상태 | 최근 결과·근거 |
|---|---|---|---|---|---|
| `SR-01` (`BR-01`, `BR-06`) | `ST-01`, `IT-01`, `UT-02` | `PER-F01`, `UIG-F01`, `UIG-F02`, `UIG-Q01`, `UIG-Q02`, `SYS-Q01` | 파트 2, 파트 3 웹 | 초안 | 미실행 |
| `SR-02` (`BR-01`, `BR-03`) | `ST-02`, `IT-07` | `NAV-F01`, `NAV-Q01`, `COO-F11`, `SYS-Q01` | 파트 1, 파트 3 관제 | 초안 | 위치 발행: 실물 2대 11.3Hz, 11.05Hz(T1, [파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 관제의 준비 판단: 실물 위치와 가짜 비전으로 신고 접수까지 확인([실물 주행 + 가짜 비전](system_hybrid_check/20261231-154822-4b09/README.md)) |
| `SR-03` (`BR-01`, `BR-03`) | `ST-03`, `IT-06`, `UT-01` | `NAV-F02`, `NAV-F03`, `NAV-F04`, `NAV-F05`, `NAV-Q01`, `COO-F01`, `COO-F02`, `COO-F09`, `COO-F10`, `SYS-Q01`, `SYS-Q02` | 파트 1, 파트 3 관제 | 초안 | 주행 노드: 가상 43/43 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)). 주행 설정: 로봇 1 실물 7/7회 도착, 줄자 실측 전 ([RPP](rpp_tuning/README.md)). 단일 구역, 2대 동시 탐색: 실물 각 1회 완료(T3, T6, [파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 관제 신고로 실물 이동: 예비 확인([실물 주행 + 가짜 비전](system_hybrid_check/20261231-154822-4b09/README.md)) |
| `SR-04` (`BR-01`) | `ST-04`, `IT-03`, `IT-04`, `IT-05`, `UT-02`, `UT-03`, `UT-10` | `PER-F02`, `PER-F03`, `PER-F05`, `PER-F06`, `PER-F08`, `PER-Q01`, `COO-F09`, `SYS-Q01` | 파트 2, 파트 3 관제 | 초안 | 미실행 |
| `SR-05` (`BR-02`, `BR-06`) | `ST-05`, `IT-02`, `IT-04`, `IT-05`, `UT-04` | `PER-F04`, `COO-F03`, `COO-F04`, `UIG-F03`, `SYS-Q01` | 파트 2, 파트 3 관제·웹 | 초안 | 미실행 |
| `SR-06` (`BR-03`) | `ST-06`, `IT-02`, `IT-05`, `IT-06`, `UT-05` | `COO-Q01`, `SYS-Q01` | 파트 3 관제 | 초안 | 미실행 |
| `SR-07` (`BR-04`) | `ST-07`, `IT-02`, `IT-06`, `UT-05` | `NAV-F07`, `COO-F05`, `UIG-F04`, `SYS-Q01` | 파트 1, 파트 3 관제·웹 | 초안 | 안내 이동: 실물 1회 완료(T5, 시험 도구가 명령, [파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 관제와 웹을 거친 실물 안내: 확인 기록 없음 |
| `SR-08` (`BR-03`, `BR-06`) | `ST-08`, `IT-03`, `IT-04`, `IT-05`, `UT-06`, `UT-07` | `PER-F07`, `UIG-F08` | 파트 2, 파트 3 웹 | 초안 | 미실행 |
| `SR-09` (`BR-06`, `BR-07`) | `ST-09`, `IT-01`, `IT-02`, `IT-08`, `UT-08`, `UT-09` | `NAV-F08`, `COO-F06`, `COO-F07`, `COO-F08`, `COO-F10`, `COO-F11`, `COO-Q02`, `UIG-F05`, `UIG-F06`, `UIG-F07`, `UIG-F09`, `UIG-Q02` | 파트 3 관제·웹, 파트 1 | 초안 | 도크 앞 복귀: 실물 2대 각 1회 완료(T7, [파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 관제의 길 막힘, 미발견, 신호 끊김 처리: 구현, FAKE 확인(아래 표) |
| `SR-NFR-01` (`BR-01`, `BR-06`) | `ST-NFR-01`, `IT-03` | `PER-Q02` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-02` (`BR-01`, `BR-02`) | `ST-NFR-02`, `UT-03` | `PER-Q01` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-03` (`BR-03`, `BR-05`) | `ST-NFR-03` | `COO-Q01`, `SYS-Q02` | 파트 3 관제, 통합 담당 | 초안 | 미실행 |
| `SR-NFR-04` (`BR-07`) | `ST-NFR-04`, `IT-06`, `IT-08`, `UT-08` | `NAV-F06`, `NAV-F08`, `NAV-Q02`, `COO-F07`, `COO-Q02`, `UIG-F09` | 파트 1, 파트 3 관제·웹 | 초안 | 재시도 후 차단 보고: 가상 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)). 막힌 통로가 열린 뒤 도착: 가상 4/4회 ([RPP](rpp_tuning/README.md)). 도크 앞 복귀: 실물 2대 각 1회 완료(T7, [파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 실물 차단 시험(T5b, T7b): 미실행. 관제의 차단 처리: 구현, FAKE 확인 |
| `SR-NFR-05` (`BR-07`) | `ST-NFR-05`, `IT-07`, `IT-08`, `UT-09` | `COO-F08`, `COO-Q02` | 파트 3 관제 | 초안 | 미실행 |

기준이 모두 초안이므로 `PASS`로 적지 않습니다.

### 구현 파일과 현재 검증 결과

2027-01-01 `integration/eunjeong-trace-robustness`(코드 `55f5df6`) 기준입니다. "FAKE 통과"는 실물 통과가 아니며, 위 초안 기준의 `PASS`가 아닙니다. 시험 ID의 판정은 [추가](additional_validation/TEST_MATRIX.md)에 있습니다.

| 요구사항 | 구현 | 시험 ID | 상태 | 남은 것 |
|---|---|---|---|---|
| `SR-01` | `trace_ui/backend/main.py`, `trace_coordinator/coordinator_node.py` | UI-1, S02 | 부분 | 신고 접수 FAKE 통과. **영문 검색 프롬프트 변환 미충족**(UI-2 FAIL) |
| `SR-02` | `trace_navigation`, `trace_coordinator/coordinator_node.py` | S01, S09 | 부분 | FAKE 통과. 실물 위치 발행은 아래 표 |
| `SR-03` | `trace_coordinator/coordinator_node.py`, `trace_navigation/route_executor.py` | S04, S10, S13, S14, R1 | 부분 | FAKE 통과. **웹 신고의 선택 구역 우선 탐색 미충족**(UI-3) |
| `SR-04` | `trace_perception` | 비전 단위 15개 | 미검증 | 실제 영상·모델 시험 없음 |
| `SR-05` | `trace_coordinator/coordinator_node.py`, `trace_ui` | S02, S03, R2~R4, M1~M4 | FAKE 통과 | 브라우저 클릭 미시험 |
| `SR-06` | `trace_coordinator/coordinator_node.py` | S02, R3 | FAKE 통과 | 실물 역할 교대 전 |
| `SR-07` | `trace_coordinator/coordinator_node.py`, `trace_navigation` | S02, 30회 연속 | FAKE 통과 | 이용객 추적은 관제 연동만 FAKE 확인(GUIDE 17건, 기본 꺼짐). 실제 Vision 없음 |
| `SR-08` | `trace_perception/mode_logic.py`, `trace_coordinator/coordinator_node.py` | M8, 비전 단위 | 부분 | 실제 비전의 재발견 해제 알림 없음(`DEF-08`), 실물 전 |
| `SR-09` | `trace_coordinator/coordinator_node.py`, `fault_recovery.py`, `trace_monitor` | S05~S09, S15~S17, F1~F6 | 부분 | FAKE 통과, **웹 종료(S17-D) 미충족** |
| `SR-NFR-01` | `trace_perception` | - | 미검증 | 추론 속도 측정 없음 |
| `SR-NFR-02` | `trace_perception` | - | 미검증 | 탐지 안정성 실측 없음 |
| `SR-NFR-03` | `trace_coordinator/coordinator_node.py` | 30회 연속(FAKE) | 부분 | FAKE 30/30. 실물 반복 시연 전 |
| `SR-NFR-04` | `trace_coordinator/coordinator_node.py`, `trace_navigation` | S06, S07, S11 | 부분 | 실물 충돌 회피·차단 시험 전 |
| `SR-NFR-05` | `trace_coordinator/coordinator_node.py`, `trace_monitor` | F1~F3, Monitor 민감도 | 부분 | FAKE 감지 약 3초. 실제 무선망 전. 시간 기준 `TBD` |

`BR`과의 대응은 1절 첫 열을 따릅니다. 별도의 `SA` 식별자는 문서에 없어 인터페이스(`IF`)와 모듈(`MOD`) 계약으로 대조했습니다.

| 인터페이스 계약 | 상태 |
|---|---|
| `IF-01`, `IF-02` (웹 ↔ 관제) | FAKE 통과. `selected_zones`의 의미와 검색어 언어는 미확정·미충족 |
| `IF-03` (카메라 → 비전) | 실물 전. 설정의 토픽 이름은 실제 로봇 이름으로 바꿈 |
| `IF-04`, `IF-05` (비전 ↔ 관제) | 가짜 비전으로 통과. 실제 비전 연동 전 |
| `IF-06` (관제 ↔ 주행) | 가짜 주행으로 통과. `/navigation/validate_path` 미구현·미사용 |
| `IF-07` (위치) | FAKE 통과, 실물 발행은 파트 1 기록 |
| `IF-08` (Monitor) | FAKE 통과. 메시지 순서 규칙 없음 |

### 구현과 시험 상태

| 부분 | 구현 | 시험 |
|---|---|---|
| 주행 `trace_navigation` | `main`에 있음 | 단위 67개. 실물 2대 T0~T7 8/8([파트 1 실물 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md)). 실물 차단 시험 미실행. 일시정지 중 종료 결함(FAKE) |
| 가짜 노드 `trace_fakes` | 시험용 | 34개 통과 |
| 관제 `trace_coordinator` | 01~09 구현(이 브랜치) | 230개 통과, FAKE 통합. 실물은 이전 1차 구현의 예비 확인만 |
| 비전 `trace_perception` | 실행 노드 있음 | 단위 15개. 실제 통합 미실행 |
| 웹 `trace_ui` | `main`에 있음 | 83개 통과, FAKE 관제와 HTTP 연동. 브라우저 조작 미시험 |
| 순찰 DB `trace_storage` | `main`에 있음 | 14개 통과 |
| Monitor `trace_monitor` | 구현(이 브랜치, 선택 기능) | 9개 통과, FAKE 통합. 실물 전 |

자동 시험 합계 452개 통과([기록](final_integration_verification/20270101-133938-05a9/reports/system-integration.md)).

## 2. 기존 실험 자료

새 기준으로 판정한 결과가 아니므로 `PASS`로 적지 않습니다.

| 자료 | 확인된 내용 | 확인하지 않은 것 |
|---|---|---|
| [RViz 목표 주행](nav2_rviz_goal/20261229-194712/README.md) | 실물 로봇 1, Nav2 도착 보고 11/11회. 마지막 목표만 AMCL 기준 약 12cm 차이 | 도착 위치 실측, 장애물 회피, 주행 중 정지 |
| [구역 지점 측정](zone_points/20261229-211120/) | 바닥 표시 9곳의 지도 좌표. AMCL과 LiDAR 맞춤 차이 2~10cm | 이 좌표로 자율 주행 |
| [도킹 전 위치 측정](zone_points/20261230-112746/README.md) | 로봇 1로 잰 바닥 표시 2곳의 지도 좌표 | 로봇 2로 확인, 이 위치로 자율 주행, 도킹 |
| [주행 노드 단위 시험](p1_06_navigation_ut/20261230-180622/README.md) | **가상** Nav2에서 43/43 통과 | 실물 주행, 도크 앞 복귀 |
| [RPP 주행 개선](rpp_tuning/README.md) | **가상** 비교: 속도 출렁임 평균 0.6 → 0.1회, 막힌 통로가 열린 뒤 도착 2/4 → 4/4. **실물** 로봇 1: 7/7회 도착, 목표와 차이 평균 0.17m, 최대 0.27m(로봇 추정값) | 줄자 실측, 실물 전후 비교, 로봇 2. 7번째 주행은 중간에 멈췄다가 66.2초에 도착했고 원인 미확인 |
| [등록 좌표 주행](waypoint_check/20261230-123838/README.md) | **실물** 로봇 2, 옛 설정. 10곳 중 9곳 Nav2 도착. 25cm 임시 기준 통과 6곳, 주행만 통과 2곳, 미측정 1곳, 실패 1곳 | 현재 RPP 설정의 결과. 줄자 값은 0 또는 10cm로만 적혔고 재는 방법이 없음 |
| [1↔3 주행](waypoint_check/20261230-142309/README.md) | **실물** 로봇 2, 옛 설정과 시험용 설정으로 주행 | 일부 주행에 실제 적용된 설정값, 현재 RPP 설정의 결과 |
| [문 통과 설정 비교](inflation_compare/README.md) | **실물** 로봇 2, 1→3 문 통과: 변경 전 1/3회, 넓은 inflation 2/3회, Rotation Shim 1/1회 성공 | 시도 횟수가 적어 우열을 정할 수 없음. 이후 RPP로 바뀜 |
| [파트 1 실물 통합 시험](p1_08_part1_integration/20261230-215335-dual-scan/README.md) | **실물** 2대, T0~T7 8/8 통과. 두 로봇 사이 최소 1.337m(T6) | 관제 연동, 실제 장애물로 막는 시험, 도킹 |
| [실물 주행 + 가짜 비전](system_hybrid_check/20261231-154822-4b09/README.md) | **실물** 주행과 가짜 비전. 관제 신고로 로봇 1이 구역 C까지 이동, 웹 신고로 로봇 이동 | 후보 수락 뒤의 안내, 미발견, 길 막힘. 반복 횟수와 시간 |
| [물품 사진](../ros2_ws/src/trace_perception/test/photos/) | 물품 4종의 거리별 촬영 사진 | 탐지 성능 |

## 3. 확인 필요

문서와 코드가 다르거나 아직 정해지지 않은 내용입니다. 이 표에서는 어느 쪽이 맞는지 정하지 않습니다.

| 내용 | 관련 파일 | 확인할 파트 |
|---|---|---|
| `trace_common`은 노드 이름이 아니라서 값이 어느 노드에도 전달되지 않는다. `/**`로 바꿀지 정해야 한다 | `trace_params.yaml` | 파트 3 관제 |
| `robot_nav_stack.launch.py`의 초기 위치 대기가 `[1/3]`에서 넘어가지 않는 일이 있었다. Discovery Server 환경에서 `ROS_SUPER_CLIENT`를 끈 상태였고, 원인은 확정하지 않았다 | `trace_bringup/scripts/wait_initial_pose.py` | 파트 1 |
| 사용자 대기 지점이 도킹 전 위치 두 곳의 중간값 `(-0.660, -0.583)`이다. 계산으로 정했고 현장에서 재지 않았다 | `zones.yaml` | 파트 1, 통합 담당 |
| 제자리로 돌며 살피는 기능(`enable_waypoint_scan`)을 `robots_bringup.launch.py`로 켜면 기본으로 켜지고, 노드를 직접 켜면 꺼져 있다 | `robots_bringup.launch.py`, `trace_navigation/navigation_node.py` | 파트 1, 파트 2 |
| [다시 찾기]를 정확히 3회 했을 때 한 번 더 허용하는지, 같은 이용객을 어떻게 구분하는지 정해지지 않았다 | `docs/04_detailed_design.md` | 파트 3 관제·웹 |
| 자동 `IDLE` 전환 뒤 `mission_result`와 `blocked_retry_count`를 언제까지 유지하는지 정해지지 않았다 | `docs/04_detailed_design.md`, `MissionUiState.msg` | 파트 3 관제·웹 |
| `RESULT_ABORTED`가 길 막힘인지 직원 중단인지 구분하는 방법이 없다 | `MissionUiState.msg` | 파트 3 관제·웹 |
| 비전 PC, 후보 검증, 모델, DB 구조는 설계도와 `docs`를 맞추는 중이다 | `docs/03_high_level_design.md`, `docs/04_detailed_design.md` | 파트 3 관제, 파트 2 |

## 4. 후속 확장

- GUIDE 사용자 추적의 실제 Vision 생산자, 후방 USB 웹캠, 키오스크 인증 발행: 미구현([인수인계 7절](../docs/TEAM_HANDOFF.md))
- 재탐색(`FC-08`), 직원 승인: 미구현
