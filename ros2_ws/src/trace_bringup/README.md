# `trace_bringup`

- **담당 파트:**
  - 파트 1: `maps/`, `config/zones.yaml`, `config/nav2.yaml`, `config/replan_2hz_smooth.xml`, `config/coverage_params.yaml`, `config/nav2_topdown.rviz`, `scripts/wait_initial_pose.py`, `launch/robot_nav_stack.launch.py`
  - 파트 3: `config/trace_params.yaml`, `launch/central_system.launch.py`
- **역할:** 공통 SLAM 지도(`map.yaml`), 구역 정의(`zones.yaml`), Nav2·커버리지 탐색 설정의 **SSOT** 및 시스템 실행 런치 관리
- **현재 포함 파일 (파트 1 소유):**
  - `maps/`: 공통 지도 `map.yaml`, `map.pgm`
  - `config/zones.yaml`: 사전 등록 구역·안전 도착점·이용객 대기 지점·도크 앞 복귀 좌표·`dock_poses`·`post_undock_poses`
  - `config/nav2.yaml` / `config/replan_2hz_smooth.xml`: 두 로봇 공용 Nav2 설정과 2 Hz 재계획·경로 평활화 행동 트리
  - `config/coverage_params.yaml`: `coverage_search_node` 파라미터 SSOT
  - `config/nav2_topdown.rviz`: `TopDownOrtho` 2D RViz 설정 (`Local`·`Global Costmap` 기본 활성)
  - `scripts/wait_initial_pose.py`: 자동 언독, `scan` 확인, `map.pgm` 기반 2D 스캔 정합 보정, `amcl_pose` 수신 확인 재발행 및 안정화 대기 헬퍼
  - `launch/robot_nav_stack.launch.py`: 단일 컨테이너(`localization_container`, `nav2_container`, `use_composition=True`) 합성으로 `Localization → RViz·(선택: 자동 언독·스캔 정합 초기 위치) → Nav2`를 원클릭 기동하는 launch

## 실행 방법

### 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_bringup trace_navigation
source install/setup.bash
```

### 로봇 PC (PC A `/robot1` · PC B `/robot2`)

2차 통합 Direct-Nav2 전환 이후 **로봇 PC에는 별도 커스텀 주행 노드를 띄우지 않습니다.** 아래 명령 한 줄로 순정 `localization_container`·RViz·`nav2_container`(`navigate_to_pose`, `amcl_pose`, `tf`, `global_costmap/costmap`)가 기동됩니다.

```bash
# 도크 출발 원클릭 실행 (자동 언독 + 스캔 정합 초기 위치 자동 발행)
ros2 launch trace_bringup robot_nav_stack.launch.py \
  robot_ns:=robot1 auto_undock:=true auto_initial_pose:=true

# 수동 지정 실행 (RViz가 뜨면 상단 '2D Pose Estimate'로 초기 위치 지정)
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
# PC B는 robot_ns:=robot2 (화면 없는 SSH 환경은 끝에 include_rviz:=false 추가)
```

| `robot_nav_stack.launch.py` 옵션 | 기본값 | 설명 |
|---|---|---|
| `robot_ns` | `robot1` | 로봇 네임스페이스 (`robot1`, `robot2`) |
| `map_file` | `maps/map.yaml` | SLAM 지도 YAML 경로 |
| `nav2_file` | `config/nav2.yaml` | Nav2 파라미터 YAML 경로 |
| `rviz_config` | `config/nav2_topdown.rviz` | TopDownOrtho 2D RViz 설정 경로 |
| `rviz_delay_sec` | `3.0` | Localization 기동 후 RViz·초기 위치 대기 시작까지 시간(초) |
| `wait_for_initial_pose` | `true` | `true`면 초기 위치 수신 후 Nav2 기동, `false`면 고정 지연 |
| `post_pose_delay_sec` | `2.5` | 초기 위치 수신 후 AMCL TF 안정화 대기 시간(초) |
| `nav2_fixed_delay_sec` | `8.0` | `wait_for_initial_pose:=false`일 때 Nav2 기동 지연(초) |
| `include_rviz` | `true` | RViz2 실행 여부 (`false`면 헤드리스) |
| `auto_undock` | `false` | `true`면 도크 확인·자동 언독 및 `scan` 수신 확인 수행 |
| `auto_initial_pose` | `false` | `true`면 `zones.yaml`·스캔 정합 보정으로 `initialpose` 자동 발행 |
| `zones_file` | `config/zones.yaml` | 자동 초기 위치용 좌표 YAML 경로 |
| `initial_pose_x` | `""` | 직접 지정 초기 `x`(m), `x`/`y`/`yaw` 함께 지정 |
| `initial_pose_y` | `""` | 직접 지정 초기 `y`(m) |
| `initial_pose_yaw` | `""` | 직접 지정 초기 `yaw`(rad) |

### 탐색 노드 (관제 PC)

```bash
ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml
```

- 관제 PC 연동 시에는 `-p auto_start:=false`를 붙입니다. 전체 연동 순서는 [05_integration_guide.md](../../../docs/05_integration_guide.md)와 [handoff_part3_coordinator_2nd_integration.md](../../../docs/handoff_part3_coordinator_2nd_integration.md)를 참고하세요.
- `central_system.launch.py`는 파트 3 소유 파일입니다.
