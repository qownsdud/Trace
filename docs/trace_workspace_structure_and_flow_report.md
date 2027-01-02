# TRACE 저장소 구조 및 실행 흐름 리포트

- 기준 브랜치: `integration/direct-amr` (파트 1 최적화 + 관제 Direct-Nav2 통합 + 한 줄 한글 주석 보강 반영본)
- 집계 범위: `.git`, `build`, `install`, `log`, `__pycache__`, `.pytest_cache` 제외
- 작성 목적: 최적화 이후 시스템 설계도 재작성 전 파일 구조, 패키지 경계, 실행·통신 흐름 확정

## 1. 핵심 요약

현재 `ros2_ws/src/`에는 9개 패키지, 총 240개 파일이 있다. 이 가운데 파트 1 런타임 코드는 4개 파일(`robot_nav_stack.launch.py`, `wait_initial_pose.py`, `coverage_grid.py`, `coverage_node.py`)뿐이다. 로봇 PC A와 B에는 커스텀 상주 파이썬 노드가 없다.

- `ros2_ws/src/` 내부 정적 JSON 설정 파일은 0개다. JSON은 `/coverage/command`, `/navigation/coverage_status`, `/mission/queue_status`, `/ui/search_plan`, `/{ns}/perception/person_track_status` 런타임 토픽 페이로드와 `experiments/` 기록 파일에서만 쓰인다.
- `trace_navigation`은 `trace_interfaces` 의존성을 제거했고, 표준 ROS 2와 Nav2 인터페이스에만 연결된다.
- `trace_monitor`는 README와 `.gitkeep`만 있는 미구현 골격 상태다(코드 0줄).
- `trace_coordinator`는 Direct-Nav2 3모듈 전환과 1·2대 실물 `hybrid` 검증을 마쳤다. `trace_perception`은 로봇별 `/{ns}/tf` 직접 구독을 이미 반영했고, `trace_fakes/fake_navigation_node.py`는 Direct-Nav2 전환 대기 중이다.

## 2. 전체 저장소 폴더 트리

```text
Trace/
├── AGENTS.md                        # 저장소 작업·실험 보존·파트 1 개발 노트 지침
├── CLAUDE.md                        # 보조 작업 안내
├── README.md                        # 저장소 개요
├── docs/                            # 총 54개 (설계 문서, 검증 리포트, 개발 노트, 다이어그램 33개)
├── experiments/                     # 총 1,112개 (기준·도구·실물 시험 원본 기록)
│   ├── criteria/                    # 6개 (파트별 판정 기준)
│   ├── tools/                       # 5개 (create_experiment.py, record_run.py, fix_pose.py 등)
│   ├── p1_nav_verification/         # 36개 (2027-01-02 파트 1 실물 검증 원본)
│   ├── direct_nav2_integration/     # 26개 (2027-01-02 관제-AMR 1·2대 통합 검증 원본)
│   └── rpp_tuning/ 외               # 과거 실험 디렉터리(rpp_tuning 678, virtual_find 92 등)
├── runtime/                         # Git 제외 (로그·스냅샷 임시 보관, 추적 플레이스홀더 2개)
└── ros2_ws/src/                     # 9개 패키지, 총 240개 파일
    ├── trace_bringup/               # 14개 파일 · Python 1,280줄
    │   ├── CMakeLists.txt           # 18줄 · 패키지 설치 규칙
    │   ├── package.xml              # 23줄 · 패키지 메타데이터
    │   ├── README.md                # 56줄 · 브링업 안내
    │   ├── config/
    │   │   ├── coverage_params.yaml # 46줄 · 동적 커버리지 탐색 파라미터 SSOT
    │   │   ├── nav2.yaml            # 323줄 · 순정 Nav2(RPP·voxel_layer·NavfnPlanner) 설정
    │   │   ├── nav2_topdown.rviz    # 209줄 · 2D 상단 RViz 화면(Costmap 표시 활성)
    │   │   ├── replan_2hz_smooth.xml# 80줄 · 2 Hz 경로 재계획·스무딩 BT XML
    │   │   ├── trace_params.yaml    # 41줄 · 중앙 노드 공통 파라미터 템플릿(TBD 포함)
    │   │   └── zones.yaml           # 59줄 · 구역·도킹·언독 실측 좌표 SSOT
    │   ├── launch/
    │   │   ├── central_system.launch.py # 285줄 · 중앙 노드 통합 런치(기본 전체 비활성)
    │   │   └── robot_nav_stack.launch.py# 390줄 · 로봇 단일 컨테이너 합성 런치(인자 15종)
    │   ├── maps/
    │   │   ├── map.pgm              # 16 KB · 점유 격자 원본 지도(이진)
    │   │   └── map.yaml             # 7줄 · 지도 메타정보(0.050 m/cell)
    │   └── scripts/
    │       └── wait_initial_pose.py # 605줄 · 언독·LiDAR 확인·스캔 정합·초기 자세 발행
    ├── trace_navigation/            # 11개 파일 · Python 2,937줄
    │   ├── package.xml              # 32줄 · 표준 ROS 2/Nav2 의존(trace_interfaces 미사용)
    │   ├── setup.cfg                # 4줄 · 스크립트 설치 경로 설정
    │   ├── setup.py                 # 31줄 · 단일 진입점 coverage_search_node
    │   ├── README.md                # 29줄 · 패키지 안내
    │   ├── resource/trace_navigation# 0줄 · ament 색인 마커
    │   ├── trace_navigation/
    │   │   ├── __init__.py          # 6줄 · 패키지 초기화
    │   │   ├── coverage_grid.py     # 932줄 · 순수 Python/NumPy 탐색 격자·할당 알고리즘
    │   │   └── coverage_node.py     # 795줄 · Nav2 직결 ROS 2 노드(coverage_search_node)
    │   └── test/
    │       ├── __init__.py          # 1줄
    │       ├── test_coverage_grid.py# 745줄 · 격자·방 배타·차단·폴백 단위 시험
    │       └── test_robot_nav_stack.py # 427줄 · 브링업·컨테이너·스캔 정합 시험
    ├── trace_coordinator/           # 15개 파일 · Python 3,344줄 (Direct-Nav2 전환·실물 검증 완료)
    │   └── trace_coordinator/       # coordinator_node.py(1,198줄)·mission_helpers.py(702줄)·nav_adapter.py(394줄)
    ├── trace_fakes/                 # 13개 파일 · Python 1,275줄 (구형 import 정리 대기)
    ├── trace_interfaces/            # 20개 파일 · IDL 14종 (action 1, msg 6, srv 7)
    ├── trace_monitor/               # 3개 파일 · Python 0줄 (미구현 골격)
    ├── trace_perception/            # 116개 파일 · Python 1,615줄 · YAML 1개 (/{ns}/tf 적용)
    ├── trace_storage/               # 9개 파일 · Python 330줄 (SQLite 저장소)
    └── trace_ui/                    # 39개 파일 · Python 3,134줄 · YAML 1개 (웹·게이트웨이)
```

## 3. 전체 시스템 구성 및 통신 흐름

전체 시스템은 관제 PC, 표준 ROS 2 계약 계층, 로봇 PC A·B, 실물 로봇 4개 계층으로 나뉜다. 로봇 PC에서는 `localization_container`와 `nav2_container` 두 개의 `component_container_isolated` 프로세스로 순정 Nav2 스택을 합성해 실행한다.

![TRACE 전체 시스템 구성 및 Direct-Nav2 통신 흐름](diagrams/structure_01_trace_end_to_end_flow.png)
*출처: TRACE 저장소 `ros2_ws/src/` 실사(`b9cc4bb`) 및 2027-01-02 실물 검증 결과*

| 패키지 | 파일 수 | Python 줄 수 | 주요 역할 | 현재 연동 상태 |
| :--- | ---: | ---: | :--- | :--- |
| `trace_bringup` | 14 | 1,280 | 지도, 파라미터 SSOT, 로봇 단일 컨테이너 런치, 초기 자세 보정 | 실물 `robot1`·`robot2` 검증 완료 |
| `trace_navigation` | 11 | 2,937 | 동적 바닥 커버리지 알고리즘 및 `coverage_search_node` | 표준 메시지 전용, 실물 협업 검증 완료 |
| `trace_interfaces` | 20 | 0 | 커스텀 IDL 14종(`action` 1, `msg` 6, `srv` 7) | 타 파트 전환 후 4종 폐기 예정 |
| `trace_perception` | 116 | 1,615 | 객체 탐지, 깊이 기반 3D 위치 추정 | `/{ns}/tf` 직접 구독 반영 완료 |
| `trace_coordinator` | 15 | 3,344 | 중앙 관제 상태머신, Direct-Nav2 어댑터, 대기열·탐색·추적 헬퍼 | Direct-Nav2 전환 및 1·2대 실물 검증 완료 |
| `trace_fakes` | 13 | 1,275 | 로봇 없이 시험하는 가짜 주행·인지 노드 | 구형 `trace_navigation` import 제거 대기 |
| `trace_monitor` | 3 | 0 | 시스템 헬스 모니터 예정 패키지 | 미구현 골격(`README.md`, `.gitkeep`만 존재) |
| `trace_storage` | 9 | 330 | SQLite 영구 저장소 모듈 | 독립 모듈 유지 |
| `trace_ui` | 39 | 3,134 | FastAPI 게이트웨이, 프론트엔드 UI | `zone_areas.yaml` 포함, 관제 연동 기준 |

`coverage_search_node`가 내보내는 주행 명령은 표준 액션 `/{ns}/navigate_to_pose`로 로봇 PC의 `nav2_container`에 직접 전달된다. 관제 계층과는 `/coverage/command`, `/coverage/inspect_point`, `/clicked_point`, `/navigation/coverage_status`, `/navigation/coverage_map` 5개 토픽으로만 주고받는다.

## 4. 파트 1 파일 간 실행 및 데이터 흐름

파트 1 실행 경로는 로봇 PC 기동(`trace_bringup`)과 관제 PC 동적 탐색(`trace_navigation`) 두 흐름으로 분리된다. `wait_initial_pose.py`가 종료 코드 0으로 끝나야 `OnProcessExit` 이벤트가 `nav2_container`를 시작한다.

![파트 1 파일 간 실행 및 데이터 흐름](diagrams/structure_02_part1_bringup_and_coverage_flow.png)
*출처: `robot_nav_stack.launch.py`, `wait_initial_pose.py`, `coverage_node.py`, `coverage_grid.py` 소스 코드 대조*

`coverage_grid.py`는 ROS 라이브러리에 의존하지 않는 순수 Python/NumPy 모듈이다. 이 분리 덕분에 `test_coverage_grid.py`(745줄)는 ROS 데몬 없이도 격자 분할, 방 배타 할당, 차단 반경 쿨다운, 문턱 여백 로직을 단독 검증한다.

| SSOT 파일 | 주요 내용 | 읽는 파일 | 비고 |
| :--- | :--- | :--- | :--- |
| `maps/map.yaml`, `map.pgm` | 0.050 m 해상도 정적 지도(origin `[-3.243, -2.387, 0]`) | `localization_container`, `wait_initial_pose.py` | 스캔 정합 보정 기준 지도로 공용 사용 |
| `config/zones.yaml` | `zone_a/b/c`, `dock_poses`, `post_undock_poses` 실측 좌표 | `wait_initial_pose.py`, `coverage_node.py`, `central_system.launch.py` | 2027-01-02 실측 도크·언독 좌표 반영 |
| `config/nav2.yaml` | RPP 컨트롤러, `local_costmap` `voxel_layer`, `NavfnPlanner` | `nav2_container` (`RewrittenYaml` 경유) | `root_key=/ns` 주입 필수 |
| `config/replan_2hz_smooth.xml` | 2 Hz 경로 재계획과 스무딩 BT XML | `nav2.yaml`의 `bt_navigator` | `TRACE_ROOT` 환경 변수 참조 |
| `config/nav2_topdown.rviz` | 2D 상단 RViz 표시 설정 | `robot_nav_stack.launch.py`의 `rviz2` | Local·Global Costmap `Enabled`·`Value` 활성 |
| `config/coverage_params.yaml` | 격자 `0.20 m`, 카메라 `60°`/`0.70~1.60 m`, `SEEN 1.5 s`, 이격 `0.80 m` | `coverage_search_node` | `auto_start: true` 기본(관제 연동 시 `false`) |
| `config/trace_params.yaml` | 중앙 노드 공통 파라미터 템플릿 | `central_system.launch.py` | 인지·헬스 모니터 항목 다수 `TBD` 상태 |

## 5. 시스템 설계도 개편 시 반영할 경계 사항

기존 시스템 설계도(`docs/diagrams/archive/part1_system_architecture.pdf`)에는 폐기 예정 래퍼와 미구현 노드가 구현 완료처럼 섞여 있다. 새 설계도를 그릴 때 아래 네 가지 경계를 반드시 구분해야 한다.

| 경계 항목 | 현재 사실 | 설계도 반영 기준 |
| :--- | :--- | :--- |
| `trace_interfaces` 14종 | 파트 1은 미사용, 타 파트 전환 전이라 저장소에는 14종 모두 존치 | 폐기 예정 4종(`ExecuteRoute.action`, `NavControl.srv`, `RobotPose.msg`, `ValidatePath.srv`)과 유지 10종을 시각적으로 분리 |
| `trace_monitor` | README와 `.gitkeep`만 있으며 실행 코드 0줄 | 구현 완료 모듈로 표기하지 않고 `미구현 골격` 점선으로 표시 |
| `central_system.launch.py` | `coordinator_node`·`perception_node`는 각 `setup.py`와 일치 확정. `health_monitor_node`(`trace_monitor`)만 미구현 골격이며 `coverage_search_node`는 별도 실행 | 기본 전체 비활성 런치임을 명시하고, 미구현·별도 실행 노드 분리 표기 |
| 로봇 생존 감시(Heartbeat) | `robot1`·`robot2` 모두 도킹 중 RPLIDAR 모터가 정지해 `/{ns}/scan`이 0 Hz | 감시 기준 토픽을 `/{ns}/odom`(`BEST_EFFORT`)으로 표기하고 `/{ns}/scan` 사용 금지 명시 |

이 문서는 저장소 실사와 기존 검증 기록을 바탕으로 작성했으며, 2027-01-02 `integration/direct-amr` 기준 수치로 갱신했다.
