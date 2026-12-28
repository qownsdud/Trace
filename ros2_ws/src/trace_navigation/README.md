# `trace_navigation`

- **담당 파트:** 파트 1 (3명)
- **대응 노드 / 모듈:** `/trace_navigation_node` (`MOD-04`)
- **역할:** TurtleBot 4 2대(`/robot1`, `/robot2`)의 Nav2 Action을 래핑해 목표 취소·대기·재시도·경로 차단(`STATUS_BLOCKED`, `ERR_PATH_BLOCKED`) 결과를 정규화
- **ROS 2 인터페이스:**
  - Action Server: `/trace/navigate_robot` (`trace_interfaces/action/NavigateRobot`)
  - Action Client: `/robot{1,2}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
- **담당자 자율 영역:** DDS 통신 격리(Discovery Server 등), SLAM/AMCL/Nav2 파라미터 튜닝, 코스트맵 복구 플러그인
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
