# `trace_bringup`

- **담당 파트:**
  - 파트 1: `maps/`, `config/zones.yaml`, `config/nav2.yaml`, `config/replan_2hz_smooth.xml`, `config/coverage_params.yaml`, `config/nav2_topdown.rviz`, `scripts/wait_initial_pose.py`, `launch/robot_nav_stack.launch.py`
  - 파트 3: `config/trace_params.yaml`, `launch/central_system.launch.py`
- **역할:** 공통 SLAM 지도(`map.yaml`), 구역 정의(`zones.yaml`), Nav2·커버리지 탐색 설정의 **SSOT** 및 시스템 실행 런치 관리
- **현재 포함 파일 (파트 1 소유):**
  - `maps/`: 공통 지도 `map.yaml`, `map.pgm`
  - `config/zones.yaml`: 사전 등록 구역·안전 도착점·이용객 대기 지점·도크 앞 복귀 좌표
  - `config/nav2.yaml` / `config/replan_2hz_smooth.xml`: 두 로봇 공용 Nav2 설정과 2 Hz 재계획·경로 평활화 행동 트리
  - `config/coverage_params.yaml`: `coverage_search_node` 파라미터 SSOT
  - `config/nav2_topdown.rviz`: `TopDownOrtho` 2D RViz 설정
  - `scripts/wait_initial_pose.py`: RViz `2D Pose Estimate` 수신 및 AMCL 안정화 대기 헬퍼
  - `launch/robot_nav_stack.launch.py`: 로봇 PC에서 `Localization → (3s) RViz → 수동 2D Pose 대기 → (2.5s) Nav2`를 원클릭으로 기동하는 launch

## 실행 방법

### 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_navigation trace_bringup
source install/setup.bash
```

### 로봇 PC (PC A `/robot1` · PC B `/robot2`)

2차 통합 Direct-Nav2 전환 이후 **로봇 PC에는 별도 커스텀 주행 노드를 띄우지 않습니다.** 아래 1줄만 실행하면 순정 Localization·RViz·Nav2(`navigate_to_pose`, `amcl_pose`, `tf`, `global_costmap/costmap`)가 기동됩니다.

```bash
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
# PC B는 robot_ns:=robot2
# RViz가 뜨면 상단 '2D Pose Estimate'로 초기 위치를 지정하세요. Nav2가 자동 기동됩니다.
```

| `robot_nav_stack.launch.py` 옵션 | 기본값 | 설명 |
|---|---|---|
| `robot_ns` | `robot1` | 로봇 네임스페이스 (`robot1`, `robot2`) |
| `map_file` | `maps/map.yaml` | SLAM 지도 YAML 경로 |
| `nav2_file` | `config/nav2.yaml` | Nav2 파라미터 YAML 경로 |
| `rviz_config` | `config/nav2_topdown.rviz` | TopDownOrtho 2D RViz 설정 경로 |
| `include_rviz` | `true` | RViz2 실행 여부 (`false`면 헤드리스) |
| `rviz_delay_sec` | `3.0` | Localization 기동 후 RViz 실행까지 대기 시간(초) |
| `wait_for_initial_pose` | `true` | `true`면 `2D Pose Estimate` 수신 후 Nav2 기동, `false`면 고정 지연 |
| `post_pose_delay_sec` | `2.5` | 초기 위치 수신 후 AMCL TF 안정화 대기 시간(초) |
| `nav2_fixed_delay_sec` | `8.0` | `wait_for_initial_pose:=false`일 때 Nav2 기동 지연(초) |

### 탐색 노드 (관제 PC)

```bash
ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml
```

- 관제 PC 연동·비전 전환 규약은 [handoff_part3_coordinator_2nd_integration.md](../../../docs/handoff_part3_coordinator_2nd_integration.md)와 [handoff_part2_perception_2nd_integration.md](../../../docs/handoff_part2_perception_2nd_integration.md)를 참고하세요.
- `central_system.launch.py`는 파트 3 소유 파일로 파트 1에서 수정하지 않았습니다.
