# `trace_navigation`

- **담당 파트:** 파트 1 (AMR)
- **구조 (2차 통합 Direct-Nav2 전환):** 커스텀 주행 래퍼·위치 브리지·`trace_interfaces` 의존성을 모두 제거하고, **순정 ROS 2 / Nav2 표준 인터페이스**에 직접 연결되는 2개 모듈만 남겼습니다.
  - `coverage_grid.py`: `numpy`·`scipy.ndimage.label` 기반 멀티 로봇 동적 바닥 커버리지·시점 선택 엔진 (관제에서 파이썬 라이브러리로 직접 `import` 가능)
  - `coverage_node.py` (`coverage_search_node`): 로봇별 순정 Nav2(`/{ns}/navigate_to_pose`, `amcl_pose`, `tf`, `tf_static`, `odom`, `global_costmap/costmap`, `map`)에 직접 붙는 단일 탐색 실행 노드
- **PC A (`/robot1`) · PC B (`/robot2`) 실행:** 별도 커스텀 주행 노드 없음. `ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1` 1줄만 실행합니다.
- **ROS 2 인터페이스 (`trace_interfaces` 미사용, 표준 메시지만 사용):**
  - 구독(로봇별): `/{ns}/map`, `/{ns}/global_costmap/costmap`, `/{ns}/amcl_pose`, `/{ns}/tf`, `/{ns}/tf_static`, `/{ns}/odom`
  - 액션 클라이언트(로봇별): `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
  - 명령 구독: `/coverage/command` (`std_msgs/String` JSON: `start`, `pause`, `stop`, `resume`, `set_priority`, `reset`), `/clicked_point`, `/coverage/inspect_point` (`geometry_msgs/PointStamped`)
  - 발행: `/navigation/coverage_map` (`OccupancyGrid`), `/navigation/coverage_status` (`std_msgs/String` JSON)
- **실행 예:**
  ```bash
  # 단독 탐색 (즉시 시작)
  ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml

  # 관제 연동 (start 명령 대기)
  ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml -p auto_start:=false
  ```
- **단위·모의 통합 테스트:**
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ros2_ws/install/setup.bash
  pytest -v ros2_ws/src/trace_navigation/test
  ```
- **타 파트 연동 변경서:**
  - 관제·UI·Fakes: [handoff_part3_coordinator_2nd_integration.md](../../../docs/handoff_part3_coordinator_2nd_integration.md)
  - 비전: [handoff_part2_perception_2nd_integration.md](../../../docs/handoff_part2_perception_2nd_integration.md)
