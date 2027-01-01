# Trace
두산 로보틱스 로키 부트캠프 지능-1 프로젝트 진행을 위한 깃허브입니다.

## 프로젝트 개요

**TRACE (`Terminal Robot-Assisted Cooperative Exploration`)**는 **인천국제공항 여객터미널 일반구역 중 대기·휴게 공간**에서 분실 위치를 모르는 이용객의 현장 탐색을 보조하는 다중 로봇 협력 시스템입니다. 부트캠프에서는 실내 미로와 허가된 모형 물품으로 축소해 검증하며, 실제 공항에 도입된 시스템이 아닙니다.

- **운용 구성:** TurtleBot 4 **2대 확정 운용** (`/robot1`, `/robot2` 네임스페이스 분리, 공통 `map` 프레임)
- **핵심 흐름:** 1시간 주기 정기 순찰·DB 축적(`FC-02`) 및 단일 분실물(1개) 신고 → DB 우선 조회(`FC-03`) → UI 장소 선택 비겹침 분할 탐색(`FC-04~05`) → 후보 사진 원격 확인(`맞아요`/`아니요`, `FC-06`) → **발견 로봇 현장 관찰(`GUARD`) / 타 로봇 이용객 안내(`GUIDE`)** 대칭 역할 전환(`FC-07`)
- **객체 탐지 기준 (확정):** **`YOLOE-26n / 26s`** + **OPUS-MT 한→영 검색어 변환**(단어표 병용) + 6중 후보 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇·거절 위치 제외). 2m 탐지 목표(80%) 미달 시 도메인 파인튜닝 적용.
- **보조(Assisted) 원칙:** 로봇 탐지·사진 확인만으로 소유권·안전성·도난 여부를 단정하지 않습니다. 실제 공항 적용 시 보안 확인·본인 확인·최종 인계는 공항 직원과 시설 절차를 우선합니다.

---

## V-모델 설계 문서

| 단계 | 문서 | 주요 내용 | 대응 검증 |
| --- | --- | --- | --- |
| BR | [docs/01_business_requirements.md](./docs/01_business_requirements.md) | 적용 범위, 이해관계자·보안 경계, `BR-01`~`BR-07`, 운용 시나리오, 배경 근거·가설 | `AT-01` ~ `AT-07` |
| SR | [docs/02_system_requirements.md](./docs/02_system_requirements.md) | `SR-01`~`SR-09`, `SR-NFR-01`~`SR-NFR-05`, `YOLOE-26n/26s` 탐지 및 파인튜닝 전략, RTM | `ST-01` ~ `ST-09`, `ST-NFR-01` ~ `ST-NFR-05` |
| HLD | [docs/03_high_level_design.md](./docs/03_high_level_design.md) | `ADR-01`~`ADR-05`, 중앙·분산 노드 구조, **SSOT 7대 원칙**, 시퀀스도, 통신 인터페이스(`trace_interfaces` 14종)·REST/WS API | `IT-01` ~ `IT-08` |
| DD | [docs/04_detailed_design.md](./docs/04_detailed_design.md) | 전체 폴더구조, `trace_interfaces` IDL 14종, 코드·데이터 흐름(`Phase 0`~`4`), FSM, 의사코드, `trace_params.yaml` | `UT-01` ~ `UT-10` |
| 통합 실행 | [docs/05_integration_guide.md](./docs/05_integration_guide.md) | 관제·주행·비전·웹을 함께 켜는 순서, RViz 없이 위치 맞추기, 문제 해결 | `IT-01`, `IT-06` 예비 확인 |

---

## 파트별 업무 분배 및 수정 권한 (`3 : 3 : 3`)

공통 계약(폴더·노드 경계·IDL·SSOT·REST/WS JSON 스키마)을 기준으로 병렬 개발하며, 각 노드·화면 내부 구현 기술은 담당 파트 자율로 선택합니다.

| 파트 | 인원 | 쓰기 권한 패키지 / 디렉터리 | 담당 노드 / 모듈 |
| --- | :---: | --- | --- |
| **파트 1. 플랫폼·맵핑·주행** | 3명 | `trace_navigation/`, `trace_bringup/maps/`, `trace_bringup/config/zones.yaml`, `robots_bringup.launch.py` | `/robot{1,2}/trace_navigation_node` (`MOD-04`, PC A·PC B 분산) |
| **파트 2. 비전·필터링·파인튜닝** | 3명 | `trace_perception/` | `/trace_perception_node` (`MOD-03`) |
| **파트 3. 코디네이터·안전 감시·UI·통합** | 3명 | `trace_coordinator/`, `trace_monitor/`, `trace_ui/`, `trace_interfaces/`, `trace_fakes/`, `trace_storage/`, `central_system.launch.py`, `trace_params.yaml` | `/trace_coordinator_node` (`MOD-02`), `/trace_health_monitor_node` (`MOD-05`), `/trace_gateway_node`·`UserView`·`StaffView` (`MOD-01`) |

`experiments/`는 모든 파트가 함께 쓰며, 각자 자기 실험 폴더만 수정합니다.

> **실행 위치 구분:** 관제 PC(Central PC)는 중앙 4개 노드(`/trace_gateway_node`, `/trace_coordinator_node`, `/trace_perception_node`, `/trace_health_monitor_node`)와 `trace_bringup` 공용 브링업을 실행합니다. 파트 1 주행 노드(`/robot1/trace_navigation_node`, `/robot2/trace_navigation_node`)와 각 로봇 AMCL·Nav2 스택은 PC A(`/robot1`)와 PC B(`/robot2`)에 대칭 분산 배치합니다.

---

## 핵심 SSOT (Single Source of Truth) 원칙

1. **지도·구역:** `trace_bringup/maps/map.yaml` + `trace_bringup/config/zones.yaml` (좌표 하드코딩 금지, UI는 `GET /api/zones` 조회만)
2. **파라미터:** `trace_bringup/config/trace_params.yaml` (관제 PC 및 PC A/B 런치 일괄 주입, 코드 상수 중복 금지)
3. **미션·로봇 상태:** `/trace_coordinator_node` 단독 갱신 → `/mission/ui_state` (`MissionUiState.msg`, `TransientLocal`)
4. **거절 좌표(`rejected_points`):** `/trace_coordinator_node` 단독 보유 → `SetPerceptionMode.srv` 호출 시마다 전달
5. **후보 이미지 / 승인 상태:** 비전 노드가 6중 검증 통과 후보의 가장 선명한 JPEG 1장을 `DetectionEvent.msg` (`CompressedImage`)로 전송; 승인 상태는 Coordinator 단독 전이
6. **실시간 위치:** `TF(map -> base_link)`(AMCL 보정 + 실시간 Odom 결합) 기반 `/robot{1,2}/robot_pose` (`RobotPose.msg`, 10~20Hz)
7. **건전성·비전 상태:** `/trace_health_monitor_node` → `/system/health_status` (`SystemHealth.msg`), 비전 생존 감시 `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz). Monitor는 선택 기능이며, 없을 때는 `/trace_coordinator_node`가 `RobotPose`와 `PerceptionStatus`를 직접 받아 판단

---

## 저장소 폴더구조

```text
Trace/
├── docs/                                # V-모델 기준 설계 문서 (01~04), 통합 실행 안내 (05)
├── experiments/                         # 시험 기준, 기록 도구, 실험 결과 (모든 파트)
├── runtime/                             # 런타임 생성물 (Git ignore)
│   ├── snapshots/                       # 후보 BBox JPEG 이미지
│   └── logs/                            # 시연·실험·오류 로그
└── ros2_ws/src/
    ├── trace_interfaces/                # msg / srv / action 공통 계약 (14종)
    ├── trace_bringup/                   # maps, config(SSOT YAML), launch
    ├── trace_navigation/                # Nav2·Costmap 래핑 액션 서버 (파트 1)
    ├── trace_perception/                # YOLOE-26n/26s·6중 검증·가림 감시 (파트 2)
    ├── trace_coordinator/               # 미션/로봇 FSM 단일 SSOT (파트 3)
    ├── trace_monitor/                   # 건전성·타임아웃 감시 (파트 3)
    ├── trace_fakes/                     # 시험용 가짜 주행·비전 노드 (파트 3)
    ├── trace_storage/                   # 순찰 관측·미해결 요청 SQLite 라이브러리 (파트 3)
    └── trace_ui/                        # backend · frontend (파트 3)
```

## 현재 상태

2027-01-01 기준, `integration/eunjeong-trace-robustness` 브랜치의 상태입니다. `main`에는 아직 합치지 않았습니다.

- **이 브랜치에 있는 것:** 주행 노드, 비전 노드, 관제(순찰, 과거 기록 현장 확인, 확대 탐색, 미발견 처리, 길 막힘 뒤 도크 앞 복귀, 신호 끊김 정지와 재개), Monitor(선택 기능), 웹, 순찰 DB, 가짜 노드, 통합 Preflight
- **확인한 것:** 자동 시험 452개 통과, 가짜 노드로 통합 시나리오 S01~S17의 핵심 흐름 확인(2027-01-01). 막힌 미션의 웹 종료(S17-D)는 UI 수정이 필요해 통과하지 못했습니다([기록](./experiments/final_integration_verification/20270101-133938-05a9/README.md)). **실물 로봇 통과가 아닙니다.**
- **실물로 함께 돌려 본 것:** 실물 로봇 + 관제 + 웹 + **가짜 비전**. 신고를 넣으면 실물 로봇이 구역으로 움직이는 것까지 확인했습니다([기록](./experiments/system_hybrid_check/20261231-154822-4b09/README.md)). 그 뒤에 추가한 관제 기능은 실물에서 확인하지 않았습니다.
- **추가 검증(2027-01-01, FAKE):** 30회 연속 미션 30/30, 경쟁 조건·부분 장애·Monitor 민감도 확인([보고서](./experiments/additional_validation/FINAL_VALIDATION_REPORT.md), [실물 시험 순서](./experiments/additional_validation/REAL_ROBOT_CHECKLIST.md))
- **알려진 문제:** 비전에 보내는 검색어가 영문이 아닙니다. 일시정지 중인 주행 노드는 SIGINT·SIGTERM으로 끝나지 않습니다. 웹에서 일부 구역만 골라도 전 구역이 관제에 전달돼 확대 탐색이 생략됩니다. 도크 앞 복귀까지 실패한 미션은 웹 버튼으로 종료할 수 없습니다(관리자 API로는 가능).
- **구현과 시험의 자세한 상태:** [trace_coordinator README](./ros2_ws/src/trace_coordinator/README.md#구현-범위), [요구사항·시험 추적표](./experiments/traceability.md)

빌드와 실행 방법은 각 README에 있습니다. 시험·가짜·실물 모드별 명령은 [실행 매뉴얼](./docs/FINAL_RUNBOOK.md)에 모았습니다.

- [통합 실행 안내](./docs/05_integration_guide.md): 전체를 함께 켜는 순서
- [trace_bringup](./ros2_ws/src/trace_bringup/README.md): 관제 PC launch
- [trace_navigation](./ros2_ws/src/trace_navigation/README.md): 로봇 launch와 주행 노드
- [trace_coordinator](./ros2_ws/src/trace_coordinator/README.md): 관제 노드와 구현 범위
- [trace_ui](./ros2_ws/src/trace_ui/README.md): 웹 화면과 Gateway
- [trace_fakes](./ros2_ws/src/trace_fakes/README.md): 로봇 없이 시험하기
