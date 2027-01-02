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
| **파트 1. 플랫폼·맵핑·주행** | 3명 | `trace_navigation/`, `trace_bringup/maps/`, `trace_bringup/config/zones.yaml`, `trace_bringup/config/nav2.yaml`, `trace_bringup/config/coverage_params.yaml`, `robot_nav_stack.launch.py` | PC A·B: 순정 `localization_container` + `nav2_container` / 관제 PC: `/coverage_search_node` (`Direct-Nav2`) |
| **파트 2. 비전·필터링·파인튜닝** | 3명 | `trace_perception/` | `/trace_perception_node` (`MOD-03`) |
| **파트 3. 코디네이터·안전 감시·UI·통합** | 3명 | `trace_coordinator/`, `trace_monitor/`, `trace_ui/`, `trace_interfaces/`, `trace_fakes/`, `trace_storage/`, `central_system.launch.py`, `trace_params.yaml` | `/trace_coordinator_node` (`MOD-02`), `/trace_health_monitor_node` (`MOD-05`), `/trace_gateway_node`·`UserView`·`StaffView` (`MOD-01`) |

`experiments/`는 모든 파트가 함께 쓰며, 각자 자기 실험 폴더만 수정합니다.

> **실행 위치 구분:** 관제 PC(Central PC)는 중앙 노드(`/trace_gateway_node`, `/trace_coordinator_node`, `/coverage_search_node`, 선택 `/trace_health_monitor_node`)를 실행하며, 비전 노드(`/trace_perception_node`)는 관제 PC 또는 별도 GPU PC에서 실행합니다. PC A(`/robot1`)와 PC B(`/robot2`)에는 커스텀 상주 노드 없이 `robot_nav_stack.launch.py`로 순정 `localization_container`와 `nav2_container`만 대칭 분산 실행합니다(`robots_bringup.launch.py`·`trace_navigation_node`는 폐기됨).

---

## 핵심 SSOT (Single Source of Truth) 원칙

1. **지도·구역:** `trace_bringup/maps/map.yaml` + `trace_bringup/config/zones.yaml` (좌표 하드코딩 금지, UI는 `GET /api/zones` 조회만)
2. **파라미터:** `trace_bringup/config/trace_params.yaml`, `coverage_params.yaml`, `nav2.yaml` (런치·노드 일괄 주입, 코드 상수 중복 금지)
3. **미션·로봇 상태:** `/trace_coordinator_node` 단독 갱신 → `/mission/ui_state` (`MissionUiState.msg`, `TransientLocal`) 및 `/mission/queue_status` (`std_msgs/String` JSON)
4. **거절 좌표(`rejected_points`):** `/trace_coordinator_node` 단독 보유 → `SetPerceptionMode.srv` 호출 시마다 전달
5. **후보 이미지 / 승인 상태:** 비전 노드가 6중 검증 통과 후보의 가장 선명한 JPEG 1장을 `DetectionEvent.msg` (`CompressedImage`)로 전송; 승인 상태는 Coordinator 단독 전이
6. **실시간 위치·생존 감지 (Direct-Nav2 분리):** 위치·정합은 순정 `/{ns}/amcl_pose` (`RELIABLE + TRANSIENT_LOCAL`)와 로봇별 `/{ns}/tf`·`/{ns}/tf_static`을 사용하고, 상시 생존 감지는 도킹 중에도 유지되는 `/{ns}/odom` (`BEST_EFFORT`)만 사용합니다(도킹 중 `/{ns}/scan`은 `0 Hz`, 구형 `RobotPose.msg`는 폐기 예정)
7. **건전성·비전 상태:** `/trace_health_monitor_node` → `/system/health_status` (`SystemHealth.msg`), 비전 생존 감시 `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz). Monitor는 선택 기능이며, 없을 때는 `/trace_coordinator_node`가 `/{ns}/amcl_pose`·`/{ns}/odom`·`PerceptionStatus`를 직접 받아 판단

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
    ├── trace_navigation/                # 동적 바닥 커버리지 탐색 노드 (Direct-Nav2, 파트 1)
    ├── trace_perception/                # YOLOE-26n/26s·6중 검증·가림 감시 (파트 2)
    ├── trace_coordinator/               # 미션/로봇 FSM 단일 SSOT (파트 3)
    ├── trace_monitor/                   # 건전성·타임아웃 감시 (파트 3)
    ├── trace_fakes/                     # 시험용 가짜 주행·비전 노드 (파트 3)
    ├── trace_storage/                   # 순찰 관측·미해결 요청 SQLite 라이브러리 (파트 3)
    └── trace_ui/                        # backend · frontend (파트 3)
```

## 현재 상태

2027-01-02 (`integration/direct-amr` 브랜치) 기준입니다.

- **구현·검증 완료:**
  - **파트 1 (`trace_bringup`, `trace_navigation`):** `localization_container` + `nav2_container` 단일 컨테이너 브링업, `auto_undock`·LiDAR 스캔 정합 보정, 동적 탐색 노드(`coverage_search_node`) 및 실물 `NAV-Q01~Q03` 검증 완료([리포트](./docs/part1_real_test_report_20270102.md), 협업 탐색 중 순간 최소 이격 `0.513 m` 미달 및 미측정 항목 명시).
  - **파트 2 (`trace_perception`):** 1차 비전 노드 및 로봇별 `/{ns}/tf` 직접 구독 구현 완료(실물 `YOLOE` 탐지·사람 추적 통합 검증 전).
  - **파트 3 (`trace_coordinator`):** Direct-Nav2 3모듈 전환(대기열·4단계 탐색·사람 추적·정기 순찰·`SPOT_VERIFY` DB 재확인·순차 도크 복귀) 완료. 가짜 후보 주입 기반 실물 `hybrid` 통합 검증에서 **1대 `T1~T4` 4/4, 2대 `D1~D4` 4/4 통과**([종합 기록](./docs/direct_nav2_integration_report_20270102.md), 거절 후보 DB 잔존 등 후속 보완 이슈 5건 포함).
- **남은 작업:** `trace_monitor`(선택 기능, 미구현 골격), `trace_fakes/fake_navigation_node.py`(Direct-Nav2 전환 대기), 실물 `YOLOE` 탐지·사람 추적·웹 UI 결합 검증, `trace_interfaces` 구형 4종 정리(전 파트 전환 완료 후).
- **관제의 구현 범위:** [trace_coordinator README](./ros2_ws/src/trace_coordinator/README.md) 및 [통합 체크리스트](./ros2_ws/src/trace_coordinator/INTEGRATION_CHECKLIST.md).
- **구현과 시험의 자세한 상태:** [요구사항·시험 추적표](./experiments/traceability.md)

빌드와 실행 방법은 각 README에 있습니다.

- [통합 실행 안내](./docs/05_integration_guide.md): Direct-Nav2 기준 전체 실행 순서
- [trace_bringup](./ros2_ws/src/trace_bringup/README.md): 로봇 단일 컨테이너 브링업 launch
- [trace_navigation](./ros2_ws/src/trace_navigation/README.md): 동적 바닥 커버리지 탐색 노드
- [trace_coordinator](./ros2_ws/src/trace_coordinator/README.md): Direct-Nav2 관제 노드와 인터페이스
- [trace_perception](./ros2_ws/src/trace_perception/README.md): 비전 노드와 설정
- [trace_ui](./ros2_ws/src/trace_ui/README.md): 웹 화면과 Gateway
- [trace_fakes](./ros2_ws/src/trace_fakes/README.md): 가짜 비전·주행 노드와 현재 호환 상태
