# `trace_navigation`

- **담당 파트:** 파트 1 (3명)
- **대응 노드 / 모듈:** `/robot1/trace_navigation_node` (PC A), `/robot2/trace_navigation_node` (PC B) (`MOD-04`)
- **실행 위치:** 파트 1 PC A(`/robot1` 전담, `enable_path_validator:=true`) · PC B(`/robot2` 전담, `enable_path_validator:=false` 대기) 대칭 분산 실행. 관제 PC(Central PC)에는 주행 노드를 배치하지 않음.
- **역할:** TurtleBot 4 2대(`/robot1`, `/robot2`)의 Nav2 Action 및 `local_costmap` 충돌 회피를 래핑해 순찰·분할 탐색·GUIDE 안전 지점 안내와 실제 확인 구역(`verified_zones`) 기록, `TF(map -> base_link)` 기반 실시간 위치 발행을 담당
- **ROS 2 인터페이스:**
  - Publish: `/robot{1,2}/robot_pose` (`trace_interfaces/msg/RobotPose`, 10~20Hz)
  - Service Server: `/robot{1,2}/nav_control` (`NavControl.srv`), `/navigation/validate_path` (`ValidatePath.srv`, `enable_path_validator:=true` 인스턴스에서만 단일 전역 서비스 활성)
  - Action Server: `/robot{1,2}/execute_route` (`trace_interfaces/action/ExecuteRoute`)
  - Action Client: `/robot{1,2}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
- **담당자 자율 영역:** DDS 통신 격리(Discovery Server 등), SLAM/AMCL/Nav2 파라미터 튜닝, 코스트맵 복구 플러그인
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
