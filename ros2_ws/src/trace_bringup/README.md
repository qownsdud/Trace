# `trace_bringup`

- **담당 파트:**
  - 파트 1: `maps/`, `config/zones.yaml`, `config/nav2_topdown.rviz`, `scripts/wait_initial_pose.py`, `launch/robot_nav_stack.launch.py`, `launch/robots_bringup.launch.py`
  - 파트 3: `config/trace_params.yaml`, `launch/central_system.launch.py`
- **실행 위치:** 공용 브링업(`trace_bringup`, `central_system.launch.py` 등)은 **관제 PC(Central PC)**에서 실행하며, 각 로봇의 AMCL·Nav2 및 `/robot{1,2}/trace_navigation_node`는 파트 1 **PC A(`/robot1`) · PC B(`/robot2`)**에서 분산 실행
- **역할:** 공통 SLAM 지도(`map.yaml`), 구역 정의(`zones.yaml`), 전체 노드 파라미터(`trace_params.yaml`)의 **SSOT** 및 시스템 실행 런치 관리
- **현재 포함 파일:**
  - `config/zones.yaml`: 사전 등록 구역·웨이포인트·안전 도착점·이용객 대기 지점 템플릿
  - `config/trace_params.yaml`: 관제 PC 4개 노드 및 PC A/B 분산 주행 노드 공통/개별 파라미터 템플릿 (`# TBD` 자리값은 PoC·실장비 시험 후 확정)
  - `config/nav2.yaml`: 두 로봇이 함께 쓰는 Nav2 설정
  - `config/replan_2hz_smooth.xml`: `nav2.yaml`이 쓰는 행동 트리
  - `config/nav2_topdown.rviz`: 로봇별 기본 `TopDownOrtho` 2D RViz 설정 (`map`, `scan`, `amcl_pose`, `plan`, `footprint`, `Global/Local Costmap` 토글, `Publish Point`)
  - `scripts/wait_initial_pose.py`: RViz `2D Pose Estimate` 수신 및 AMCL 안정화 대기 헬퍼
  - `maps/`: 공통 지도 `map.yaml`, `map.pgm`
  - `launch/central_system.launch.py`: 관제 PC의 노드를 옵션으로 골라 켜는 통합 launch
  - `launch/robot_nav_stack.launch.py`: 로봇 PC에서 `Localization → (3s) RViz → 수동 2D Pose 대기 → (2.5s) Nav2`를 원클릭으로 기동하는 launch (주행 노드 제외)
  - `launch/robots_bringup.launch.py`: 로봇별 주행 노드를 켜는 launch. 실행 방법은 [trace_navigation README](../trace_navigation/README.md)에 있음
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#4-ssot-single-source-of-truth-및-데이터-소유권-규약)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md#7-설정-파라미터-스키마-trace_paramsyaml-및-오류-코드-표)

## 실행 방법

### 빌드

저장소 최상위 폴더에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator
source install/setup.bash
```

### 로봇 PC (PC A `/robot1` · PC B `/robot2`)

터틀봇 접속 후 아래 한 줄을 실행하면 `Localization → (3초 대기) → RViz 2D → 수동 2D Pose Estimate 대기 → (2.5초 안정화) → Nav2` 순서로 자동 기동됩니다. 주행 노드는 옵션을 바꿔 실행할 수 있도록 별도 터미널에서 켭니다.

```bash
# 1단계: 내비게이션 스택 원클릭 기동 (PC A는 robot1, PC B는 robot2)
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
# RViz가 뜨면 상단 '2D Pose Estimate'로 로봇 초기 위치를 지정하세요. Nav2가 자동으로 켜집니다.

# 2단계 (별도 터미널): 파트 1 주행 노드 실행 (옵션 변경 가능)
ros2 launch trace_bringup robots_bringup.launch.py mode:=single robot_ns:=robot1
```

| `robot_nav_stack.launch.py` 옵션 | 기본값 | 하는 일 |
|---|---|---|
| `robot_ns` | `robot1` | 로봇 네임스페이스 (`robot1`, `robot2`) |
| `map_file` | `maps/map.yaml` | SLAM 지도 YAML 경로 |
| `nav2_file` | `config/nav2.yaml` | Nav2 파라미터 YAML 경로 |
| `rviz_config` | `config/nav2_topdown.rviz` | TopDownOrtho 2D RViz 설정 경로 |
| `include_rviz` | `true` | RViz2 실행 여부 (`false`면 헤드리스) |
| `rviz_delay_sec` | `3.0` | Localization 기동 후 RViz 실행까지 대기 시간(초) |
| `wait_for_initial_pose` | `true` | `true`면 RViz `2D Pose Estimate` 수신 후 Nav2 기동, `false`면 고정 시간 대기 |
| `post_pose_delay_sec` | `2.5` | `2D Pose Estimate` 수신 후 AMCL TF 안정화 대기 시간(초) |
| `nav2_fixed_delay_sec` | `8.0` | `wait_for_initial_pose:=false`일 때 Localization 이후 Nav2 기동 대기 시간(초) |

### 관제 PC

```bash
# 옵션 목록 보기
ros2 launch trace_bringup central_system.launch.py --show-args

# 관제 노드 켜기
ros2 launch trace_bringup central_system.launch.py use_coordinator:=true
```

| 옵션 | 기본값 | 하는 일 |
|---|---|---|
| `use_coordinator` | `false` | 관제 노드 `/trace_coordinator_node`를 켠다 |
| `use_perception` | `false` | 비전 노드 `/trace_perception_node`를 켠다 |
| `use_health_monitor` | `false` | 선택 기능인 Monitor 노드 `/trace_health_monitor_node`를 켠다 |
| `use_fake_navigation` | `false` | 시험용: 두 로봇의 가짜 주행 노드를 켠다 |
| `use_fake_perception` | `false` | 시험용: 두 로봇의 가짜 비전 노드를 켠다. `use_perception`과 함께 쓸 수 없다 |
| `scenario` | `not_found` | 시험용: 가짜 노드의 상황. `not_found`, `robot1_finds`, `robot2_finds`, `robot1_blocked`, `robot2_blocked` |
| `params_file` | `config/trace_params.yaml` | 켠 노드에 전달할 설정값 파일 |
| `zones_file` | `config/zones.yaml` | 켠 노드에 전달할 구역 좌표 파일. `params_file`에 적힌 `zones_file`보다 우선한다 |

- 옵션 없이 실행하면 켤 노드가 없다고 안내하고 끝납니다.
- 켠 노드의 패키지나 실행 파일, 설정 파일이 없으면 이유를 알려 주고 노드를 하나도 켜지 않습니다.
- `config/`의 파일을 고친 뒤에는 다시 빌드해야 기본값에 반영됩니다.

관제는 두 로봇의 `RobotPose`(`is_localized=true`)와 `PerceptionStatus`가 모두 들어와야 신고를 받습니다. 비전 노드가 아직 없으므로 지금은 가짜 비전을 함께 켭니다.

### 실물 로봇, 관제, 웹을 함께 켤 때

[통합 실행 안내](../../../docs/05_integration_guide.md)의 순서를 따릅니다. SSH처럼 화면이 없는 환경에서 켜는 방법도 그 문서에 있습니다.

### 로봇 없이 시험할 때

가짜 노드를 쓰기 전에 [trace_fakes README](../trace_fakes/README.md)의 안전 설정을 먼저 적용합니다. 시나리오와 실제 노드를 섞어 쓰는 방법도 그 문서에 있습니다.

### 비전을 별도 PC에서 켤 때

관제 PC에서는 `use_perception`을 끈 채로 두고, 비전 PC에서 같은 launch를 실행합니다. 두 PC 모두 이 패키지를 빌드해야 합니다.

```bash
# 비전 PC (trace_perception 패키지가 main에 들어온 뒤 사용)
ros2 launch trace_bringup central_system.launch.py use_perception:=true
```

### 아직 연결하지 않은 것

- 비전과 Monitor는 아직 ROS 패키지가 아니어서 켜면 오류가 납니다. 실행 파일 이름 `perception_node`, `health_monitor_node`는 제안이며, 다르면 launch 파일의 `CENTRAL_NODES`만 고칩니다. 관제 `coordinator_node`는 연결됐습니다.
- 웹 Gateway는 이 launch에 없습니다. 따로 켭니다([통합 실행 안내](../../../docs/05_integration_guide.md#8-웹-켜기)).
- Nav2, 위치 추정, 주행 노드는 주행 PC에서 켜므로 이 launch에 넣지 않습니다.
