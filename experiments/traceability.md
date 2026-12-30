# 요구사항·시험 추적표

요구사항 원문은 [시스템 요구사항](../docs/02_system_requirements.md), `IT`는 [기본 설계 6-1절](../docs/03_high_level_design.md), `UT`는 [상세 설계 8절](../docs/04_detailed_design.md)에 있습니다. 세부 시험은 [기준 문서](README.md)에서 찾습니다.

## 1. 요구사항

| 요구사항 | 기존 검증 ID | 세부 시험 | 담당 | 기준 상태 | 최근 결과·근거 |
|---|---|---|---|---|---|
| `SR-01` (`BR-01`, `BR-06`) | `ST-01`, `IT-01`, `UT-02` | `PER-F01`, `UIG-F01`, `UIG-F02`, `UIG-Q01`, `UIG-Q02`, `SYS-Q01` | 파트 2, 파트 3 웹 | 초안 | 미실행 |
| `SR-02` (`BR-01`, `BR-03`) | `ST-02`, `IT-07` | `NAV-F01`, `NAV-Q01`, `COO-F11`, `SYS-Q01` | 파트 1, 파트 3 관제 | 초안 | 위치 발행: 가상 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)) |
| `SR-03` (`BR-01`, `BR-03`) | `ST-03`, `IT-06`, `UT-01` | `NAV-F02`, `NAV-F03`, `NAV-F04`, `NAV-F05`, `NAV-Q01`, `COO-F01`, `COO-F02`, `COO-F09`, `COO-F10`, `SYS-Q01`, `SYS-Q02` | 파트 1, 파트 3 관제 | 초안 | 주행 노드: 가상 43/43 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)). 주행 설정: 로봇 1 실물 7/7회 도착, 줄자 실측 전 ([RPP](rpp_tuning/README.md)). 관제: 미실행 |
| `SR-04` (`BR-01`) | `ST-04`, `IT-03`, `IT-04`, `IT-05`, `UT-02`, `UT-03`, `UT-10` | `PER-F02`, `PER-F03`, `PER-F05`, `PER-F06`, `PER-F08`, `PER-Q01`, `COO-F09`, `SYS-Q01` | 파트 2, 파트 3 관제 | 초안 | 미실행 |
| `SR-05` (`BR-02`, `BR-06`) | `ST-05`, `IT-02`, `IT-04`, `IT-05`, `UT-04` | `PER-F04`, `COO-F03`, `COO-F04`, `UIG-F03`, `SYS-Q01` | 파트 2, 파트 3 관제·웹 | 초안 | 미실행 |
| `SR-06` (`BR-03`) | `ST-06`, `IT-02`, `IT-05`, `IT-06`, `UT-05` | `COO-Q01`, `SYS-Q01` | 파트 3 관제 | 초안 | 미실행 |
| `SR-07` (`BR-04`) | `ST-07`, `IT-02`, `IT-06`, `UT-05` | `NAV-F07`, `COO-F05`, `UIG-F04`, `SYS-Q01` | 파트 1, 파트 3 관제·웹 | 초안 | 안내 이동: 가상 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)). 관제·웹: 미실행 |
| `SR-08` (`BR-03`, `BR-06`) | `ST-08`, `IT-03`, `IT-04`, `IT-05`, `UT-06`, `UT-07` | `PER-F07`, `UIG-F08` | 파트 2, 파트 3 웹 | 초안 | 미실행 |
| `SR-09` (`BR-06`, `BR-07`) | `ST-09`, `IT-01`, `IT-02`, `IT-08`, `UT-08`, `UT-09` | `NAV-F08`, `COO-F06`, `COO-F07`, `COO-F08`, `COO-F10`, `COO-F11`, `COO-Q02`, `UIG-F05`, `UIG-F06`, `UIG-F07`, `UIG-F09`, `UIG-Q02` | 파트 3 관제·웹, 파트 1 | 초안 | 도크 앞 복귀: 구현됨, 가상 시험 통과([파트 1 기록](p1_08_part1_integration_fake/20261230-201811/README.md)), 실물 전. 관제·웹: 미실행 |
| `SR-NFR-01` (`BR-01`, `BR-06`) | `ST-NFR-01`, `IT-03` | `PER-Q02` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-02` (`BR-01`, `BR-02`) | `ST-NFR-02`, `UT-03` | `PER-Q01` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-03` (`BR-03`, `BR-05`) | `ST-NFR-03` | `COO-Q01`, `SYS-Q02` | 파트 3 관제, 통합 담당 | 초안 | 미실행 |
| `SR-NFR-04` (`BR-07`) | `ST-NFR-04`, `IT-06`, `IT-08`, `UT-08` | `NAV-F06`, `NAV-F08`, `NAV-Q02`, `COO-F07`, `COO-Q02`, `UIG-F09` | 파트 1, 파트 3 관제·웹 | 초안 | 재시도 후 차단 보고: 가상 통과, 실물 전 ([P1-06](p1_06_navigation_ut/20261230-180622/README.md)). 막힌 통로가 열린 뒤 도착: 가상 4/4회 ([RPP](rpp_tuning/README.md)). 도크 앞 복귀: 구현됨, 가상 시험 통과([파트 1 기록](p1_08_part1_integration_fake/20261230-201811/README.md)), 실물 전 |
| `SR-NFR-05` (`BR-07`) | `ST-NFR-05`, `IT-07`, `IT-08`, `UT-09` | `COO-F08`, `COO-Q02` | 파트 3 관제 | 초안 | 미실행 |

기준이 모두 초안이므로 `PASS`로 적지 않습니다.

### 구현과 시험 상태

2026-12-30 main `5668bf7` 기준입니다.

| 부분 | 구현 | 시험 |
|---|---|---|
| 주행 노드 `trace_navigation` | main에 있음. `TASK_RETURN_DOCK`도 구현됨 | 가상 Nav2 43/43 통과(파트 1 기록), 실물 전. 도크 앞 복귀: 가상 시험 통과([파트 1 기록](p1_08_part1_integration_fake/20261230-201811/README.md)), 실물 전 |
| 주행 설정 `nav2.yaml` | RPP로 바뀜 | 로봇 1 실물 7/7회 도착. 로봇 2는 이 설정으로 시험 전 |
| 가짜 주행·비전 노드 `trace_fakes` | main에 있음. 시험용이며 실제 노드를 대신하지 않음 | 노드 자체 시험 32/32 통과. 관제와 함께 돌린 시험은 미실행. 이 통과는 실제 주행·비전의 통과가 아님 |
| 관제 `trace_coordinator` | main에 없음 | 미실행 |
| 비전 `trace_perception` | 실행 노드가 main에 없음. 시험용 코드와 사진만 있음 | 미실행 |
| 웹 `trace_ui` | main에 없음. PR #15 작업 중, 병합 후 연결 | 미실행 |
| Monitor `trace_monitor` | 선택 기능, 구현 전 | 미실행 |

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
| [물품 사진](../ros2_ws/src/trace_perception/test/photos/) | 물품 4종의 거리별 촬영 사진 | 탐지 성능 |

## 3. 확인 필요

문서와 코드가 다르거나 아직 정해지지 않은 내용입니다. 이 표에서는 어느 쪽이 맞는지 정하지 않습니다.

| 내용 | 관련 파일 | 확인할 파트 |
|---|---|---|
| 길 막힘 뒤 도크 앞 복귀(`TASK_RETURN_DOCK`)는 구현됨, 가상 시험 통과([파트 1 기록](p1_08_part1_integration_fake/20261230-201811/README.md)), 실물 전이다. 실물 확인이 남아 있다 | `trace_navigation/route_executor.py` | 파트 1 |
| 설정 파일의 탐지 모델이 Grounding DINO다. 설계는 YOLOE다 | `trace_params.yaml`, `docs/04_detailed_design.md` | 파트 2, 파트 3 관제 |
| 설정 파일의 카메라 토픽이 `/{ns}/camera/image_raw/compressed`다. 설계는 `/{ns}/camera/rgb/compressed`이고 실제 로봇의 이름으로 맞춰야 한다 | `trace_params.yaml`, `docs/04_detailed_design.md` | 파트 2, 파트 3 관제 |
| 사용자 대기 지점이 `(0, 0)` 임시 좌표다. 확정 전에는 실물 안내 시험을 할 수 없다 | `zones.yaml` | 파트 1, 통합 담당 |
| 도착 지점에서 제자리로 돌며 살피는 기능의 기본값이 설계는 켜짐, 주행 노드는 꺼짐이다(`enable_waypoint_scan`) | `docs/04_detailed_design.md`, `trace_navigation/navigation_node.py` | 파트 1, 파트 2 |
| [다시 찾기]를 정확히 3회 했을 때 한 번 더 허용하는지, 같은 이용객을 어떻게 구분하는지 정해지지 않았다 | `docs/04_detailed_design.md` | 파트 3 관제·웹 |
| 자동 `IDLE` 전환 뒤 `mission_result`와 `blocked_retry_count`를 언제까지 유지하는지 정해지지 않았다 | `docs/04_detailed_design.md`, `MissionUiState.msg` | 파트 3 관제·웹 |
| `RESULT_ABORTED`가 길 막힘인지 직원 중단인지 구분하는 방법이 없다 | `MissionUiState.msg` | 파트 3 관제·웹 |
| 비전 PC, 후보 검증, 모델, DB 구조는 설계도와 `docs`를 맞추는 중이다 | `docs/03_high_level_design.md`, `docs/04_detailed_design.md` | 파트 3 관제, 파트 2 |

## 4. 후속 확장

- 독립 Monitor 노드: 선택 기능. 설계와 IDL은 유지하며 기본 기능 이후 구현 예정. 현재 미구현, 시험 미실행
