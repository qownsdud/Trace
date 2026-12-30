# 요구사항·시험 추적표

요구사항 원문은 [시스템 요구사항](../docs/02_system_requirements.md), `IT`는 [기본 설계 6-1절](../docs/03_high_level_design.md), `UT`는 [상세 설계 8절](../docs/04_detailed_design.md)에 있습니다. 세부 시험은 [기준 문서](README.md)에서 찾습니다.

## 1. 요구사항

| 요구사항 | 기존 검증 ID | 세부 시험 | 담당 | 기준 상태 | 최근 결과·근거 |
|---|---|---|---|---|---|
| `SR-01` (`BR-01`, `BR-06`) | `ST-01`, `IT-01`, `UT-02` | `PER-F01`, `UIG-F01`, `UIG-Q01`, `UIG-Q02`, `SYS-Q01` | 파트 2, 파트 3 웹 | 초안 | 미실행 |
| `SR-02` (`BR-01`, `BR-03`) | `ST-02`, `IT-07` | `NAV-F01`, `NAV-Q01`, `SYS-Q01` | 파트 1 | 초안 | 미실행 |
| `SR-03` (`BR-01`, `BR-03`) | `ST-03`, `IT-06`, `UT-01` | `NAV-F02`, `NAV-Q01`, `COO-F01`, `SYS-Q01`, `SYS-Q02` | 파트 1, 파트 3 관제 | 초안 | 미실행. 참고 자료는 2절 |
| `SR-04` (`BR-01`) | `ST-04`, `IT-03`, `IT-04`, `IT-05`, `UT-02`, `UT-03`, `UT-10` | `PER-F02`, `PER-F03`, `PER-F05`, `PER-Q01`, `SYS-Q01` | 파트 2 | 초안 | 미실행 |
| `SR-05` (`BR-02`, `BR-06`) | `ST-05`, `IT-02`, `IT-04`, `IT-05`, `UT-04` | `PER-F04`, `COO-F04`, `UIG-F03`, `SYS-Q01` | 파트 2, 파트 3 관제·웹 | 초안 | 미실행 |
| `SR-06` (`BR-03`) | `ST-06`, `IT-02`, `IT-05`, `IT-06`, `UT-05` | `COO-Q01`, `SYS-Q01` | 파트 3 관제 | 초안 | 미실행 |
| `SR-07` (`BR-04`) | `ST-07`, `IT-02`, `IT-06`, `UT-05` | `NAV-F07`, `COO-F05`, `UIG-F04`, `SYS-Q01` | 파트 1, 파트 3 관제·웹 | 초안 | 미실행 |
| `SR-08` (`BR-03`, `BR-06`) | `ST-08`, `IT-03`, `IT-04`, `IT-05`, `UT-06`, `UT-07` | `PER-F07` | 파트 2 | 초안 | 미실행 |
| `SR-09` (`BR-06`, `BR-07`) | `ST-09`, `IT-01`, `IT-02`, `IT-08`, `UT-08`, `UT-09` | `COO-Q02`, `COO-F06`, `COO-F07`, `UIG-F05`, `UIG-F06`, `UIG-Q02` | Coordinator (파트 3 관제) | 초안 | 미실행 |
| `SR-NFR-01` (`BR-01`, `BR-06`) | `ST-NFR-01`, `IT-03` | `PER-Q02` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-02` (`BR-01`, `BR-02`) | `ST-NFR-02`, `UT-03` | `PER-F03`, `PER-Q01` | 파트 2 | 초안 | 미실행 |
| `SR-NFR-03` (`BR-03`, `BR-05`) | `ST-NFR-03` | `COO-Q01`, `SYS-Q02` | 파트 3 관제, 통합 담당 | 초안 | 미실행 |
| `SR-NFR-04` (`BR-07`) | `ST-NFR-04`, `IT-06`, `IT-08`, `UT-08` | `NAV-F06`, `NAV-Q02`, `COO-Q02` | 파트 1, 파트 3 관제 | 초안 | 미실행 |
| `SR-NFR-05` (`BR-07`) | `ST-NFR-05`, `IT-07`, `IT-08`, `UT-09` | `COO-Q02` | Coordinator (파트 3 관제) | 초안 | 미실행 |

## 2. 기존 실험 자료

새 기준으로 판정한 결과가 아니므로 `PASS`로 적지 않습니다.

| 자료 | 확인된 내용 | 확인하지 않은 것 |
|---|---|---|
| [RViz 목표 주행](nav2_rviz_goal/20261229-194712/README.md) | 실물 로봇 1, Nav2 도착 보고 11/11회. 마지막 목표만 AMCL 기준 약 12cm 차이 | 도착 위치 실측, 장애물 회피, 주행 중 정지 |
| [구역 지점 측정](zone_points/20261229-211120/) | 바닥 표시 9곳의 지도 좌표. AMCL과 LiDAR 맞춤 차이 2~10cm | 이 좌표로 자율 주행 |
| [도킹 전 위치 측정](zone_points/20261230-112746/README.md) | 로봇 1로 잰 바닥 표시 2곳의 지도 좌표 | 로봇 2로 확인, 이 위치로 자율 주행, 도킹 |
| [물품 사진](../ros2_ws/src/trace_perception/test/photos/) | 물품 4종의 거리별 촬영 사진 | 탐지 성능 |

## 3. 확인 필요

문서 사이에 다르게 적힌 내용입니다. 이 표에서는 어느 쪽이 맞는지 정하지 않습니다.

| 내용 | 관련 파일 | 확인할 파트 |
|---|---|---|
| `UT-02`, `UT-10`과 설정 파일은 Grounding DINO 기준이고, 요구사항과 IDL 주석은 YOLOE 기준이다 | `docs/04_detailed_design.md`, `docs/02_system_requirements.md`, `trace_params.yaml` | 파트 2 |
| 상세 설계의 `NavigateRobot`, `SetDetectionMode`, `MissionStatus`, `MODE_SEARCH`, `MODE_OFF`가 실제 IDL에서는 `ExecuteRoute`, `SetPerceptionMode`, `MissionUiState`, `MODE_ACTIVE_SEARCH`, `MODE_IDLE`이다 | `docs/04_detailed_design.md`, `trace_interfaces` | 파트 3 관제, 전체 |
| `UT-01`은 구역 4개를 입력으로 쓰고 `zones.yaml`에는 3개가 있다. 단위 시험용 입력일 수 있다 | `docs/04_detailed_design.md`, `zones.yaml` | 파트 3 관제, 파트 1 |
| 카메라 토픽이 기본 설계는 `/robot{1,2}/camera/rgb/compressed`, 설정은 `/{ns}/camera/image_raw/compressed`이다 | `docs/03_high_level_design.md`, `trace_params.yaml` | 파트 2 |
| 사용자 대기 지점이 `(0, 0)` 임시 좌표다. 확정 전에는 실물 안내 시험을 할 수 없다 | `zones.yaml` | 파트 1, 통합 담당 |
| 설계는 Monitor가 `SystemHealth`로 장애를 알리는 구조다. Monitor를 빼면 발행할 노드가 없으므로 준비 완료 판단(`is_ready`)과 직원 화면의 오류 표시를 대신할 방법이 필요하다 | `docs/03_high_level_design.md`, `docs/04_detailed_design.md`, `SystemHealth.msg` | 파트 3 관제·웹 |
| 가림 알림 시간이 요구사항(`SR-08`)은 `T_occl (TBD)`인데, 기본 설계 `IT-04`와 IDL 주석은 5초로 적혀 있다 | `docs/02_system_requirements.md`, `docs/03_high_level_design.md`, `GuardAlert.msg`, `SetPerceptionMode.srv` | 파트 2, 파트 3 관제 |
| 추론 속도가 `SR-NFR-01`은 `TBD FPS`인데, 같은 문서 4절은 로봇당 목표 3fps 이상으로 적혀 있다 | `docs/02_system_requirements.md` | 파트 2 |

## 4. 후속 확장

- 독립 Monitor 노드: 설계와 IDL만 있음, 이번 구현·시험 범위에서 제외
