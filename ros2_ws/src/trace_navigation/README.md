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
- **센서 경계:** `/robot{1,2}/scan`(2D LiDAR `LaserScan`)은 `amcl`·`local_costmap`·`global_costmap`·`collision_monitor` 전용이며 RGB를 포함하지 않음(주행 노드 자체 미구독). RGB-D(`IF-03`)는 TB4 온보드 OAK-D가 발행하고 관제 PC `/trace_perception_node`가 직접 구독하며(PC A/B 중계 없음), 실제 토픽명은 `trace_params.yaml` 템플릿으로 주입함.
- **주행·관찰·일시정지 규약:** `TASK_SEARCH`/`TASK_PATROL` 웨이포인트 도착 시 정지 관찰(`waypoint_dwell_sec`) 및 옵션 단계별 회전 스캔(`enable_waypoint_scan`, `scan_yaw_steps`, `scan_step_dwell_sec`, 회전·대기 중 `CMD_PAUSE` 즉시 중단)을 수행함. `zone_id` 전수 웨이포인트·관찰 완료 시에만 `verified_zones`에 기록(중단 시 현재·잔여 구역 전부 `unverified_zones`). `CMD_PAUSE`는 하위 Nav2 Goal만 취소하고 상위 `ExecuteRoute`·`current_waypoint_index`를 유지하며, `CMD_RESUME`은 해당 인덱스부터 재개, `CMD_STOP`은 `STATUS_CANCELED`로 종료함.
- **담당자 자율 영역:** DDS 통신 격리(Discovery Server 등), SLAM/AMCL/Nav2 파라미터 튜닝, 코스트맵 복구 플러그인
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
