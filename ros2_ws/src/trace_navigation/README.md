# `trace_navigation`

- **담당 파트:** 파트 1 (3명)
- **대응 노드 / 모듈:** `/trace_navigation_node` (`MOD-04`)
- **역할:** TurtleBot 4 2대(`/robot1`, `/robot2`)의 Nav2 Action 및 `local_costmap` 충돌 회피를 래핑해 순찰·분할 탐색·GUIDE 안전 지점 안내와 실제 확인 구역(`verified_zones`) 기록, `TF(map -> base_link)` 기반 실시간 위치 발행을 담당
- **ROS 2 인터페이스:**
  - Publish: `/robot{1,2}/robot_pose` (`trace_interfaces/msg/RobotPose`, 10~20Hz)
  - Service Server: `/robot{1,2}/nav_control` (`NavControl.srv`), `/navigation/validate_path` (`ValidatePath.srv`)
  - Action Server: `/robot{1,2}/execute_route` (`trace_interfaces/action/ExecuteRoute`)
  - Action Client: `/robot{1,2}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
- **담당자 자율 영역:** DDS 통신 격리(Discovery Server 등), SLAM/AMCL/Nav2 파라미터 튜닝, 코스트맵 복구 플러그인
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
