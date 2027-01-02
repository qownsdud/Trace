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
- **주행·관찰·일시정지 규약:** `TASK_SEARCH`/`TASK_PATROL` 웨이포인트 도착 시 정지 관찰(`waypoint_dwell_sec`) 및 옵션 단계별 회전 스캔(`enable_waypoint_scan`, `scan_yaw_steps`, `scan_step_dwell_sec`, 회전·대기 중 `CMD_PAUSE` 즉시 중단)을 수행함. `TASK_GUIDE_PICKUP(3)`·`TASK_GUIDE_ESCORT(4)`·`TASK_RETURN_DOCK(5, dock_approach_poses 도크 복귀)`는 도착 즉시 대기·회전 없이 완료됨. `zone_id` 전수 웨이포인트·관찰 완료 시에만 `verified_zones`에 기록(중단 시 현재·잔여 구역 전부 `unverified_zones`). `CMD_PAUSE`는 하위 Nav2 Goal만 취소하고 상위 `ExecuteRoute`·`current_waypoint_index`를 유지하며, `CMD_RESUME`은 해당 인덱스부터 재개, `CMD_STOP`은 `STATUS_CANCELED`로 종료함.
- **정지 확인 규칙:** `CMD_PAUSE`·`CMD_STOP`은 요청 뒤 새로 받은 `odom`의 속도가 0일 때만 성공으로 답합니다. 한 번도 받지 못했거나 `odom_fresh_sec`(기본 1.0초)보다 오래된 `odom`은 정지의 근거가 아닙니다. 정지를 확인하지 못한 경로는 `STATUS_FAILED`로 끝나고, `CMD_STOP`이 성공할 때까지 새 Goal을 거부합니다.
- **관제 단절:** 경로 실행 중 `/mission/ui_state`가 `control_link_timeout_sec`(기본 3.0초) 넘게 끊기면 Nav2 목표를 취소하고 경로를 `STATUS_FAILED`로 끝냅니다. 신호가 돌아와도 스스로 다시 출발하지 않습니다. 아래 명령이 `success=True`로 답하면 새 Goal을 받습니다. 관제 없이 경로를 보내는 시험 도구에는 적용하지 않습니다.
  ```bash
  ros2 service call /robot1/nav_control trace_interfaces/srv/NavControl "{command: 2, reason: '관제 복구 확인'}"
  ```
- **종료:** `SIGINT`·`SIGTERM`을 받으면 새 Goal을 막고 정지를 확인한 뒤 끝납니다. 확인하지 못하면 7초 시도 후 오류를 남기고 종료 코드 `3`으로 끝나므로 로봇을 직접 확인해야 합니다.
- **기본값의 근거:** 1.0초는 관제의 `guide_freshness_sec`, 3.0초는 관제의 `READY_FRESH_SEC`, 7초는 `ros2 launch`의 강제 종료(10초) 기준입니다. 실물과 무선망에서 잰 값이 아닙니다.
- **담당자 자율 영역:** DDS 통신 격리(Discovery Server 등), SLAM/AMCL/Nav2 파라미터 튜닝, 코스트맵 복구 플러그인
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
- **실행 방법 (`robots_bringup.launch.py`):**
  > `nav2.yaml`은 `TRACE_ROOT` 환경 변수를 참조합니다. `robots_bringup.launch.py`는 `TRACE_ROOT`가 미설정일 때 저장소 루트를 자동 설정하며, 별도 터미널에서 `nav2.launch.py`를 직접 켤 때는 `export TRACE_ROOT=$(git rev-parse --show-toplevel)`를 먼저 실행하세요.
  ```bash
  # 공용 Discovery Server 연결 (PC A · PC B · 관제 PC 공통; 주소는 현장 서버 주소 사용)
  unset FASTRTPS_DEFAULT_PROFILES_FILE
  export ROS_DOMAIN_ID=6
  export ROS_DISCOVERY_SERVER="<DISCOVERY_SERVER_IP>:11811;"
  # (모니터링 PC 전용: export ROS_SUPER_CLIENT=True)

  # PC A (/robot1, 전역 /navigation/validate_path 자동 활성 — Nav2 별도 기동 시)
  ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py mode:=single robot_ns:=robot1

  # PC A 원클릭 기동 (localization + Nav2 + trace_navigation_node 일괄 기동)
  ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py \
    mode:=single robot_ns:=robot1 include_localization:=true include_nav2:=true

  # PC B (/robot2, 전역 /navigation/validate_path 자동 비활성)
  ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py mode:=single robot_ns:=robot2

  # 개발·통합 테스트용 2대 동시 기동
  ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py mode:=dual
  ```
- **통합 테스트 실행 (`part1_integration_test`, `T0~T7` / `NAV-F01~F08`):**
  ```bash
  # 오프라인 Fake Nav2 사전 검증 (반드시 실물과 분리된 LOCALHOST·별도 ROS_DOMAIN_ID에서 실행)
  unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export ROS_DOMAIN_ID=199
  ros2 run trace_navigation part1_integration_test --fake-harness --preflight
  ros2 run trace_navigation part1_integration_test --fake-harness \
    --output-dir experiments/p1_08_part1_integration_fake/<RUN_ID>

  # 실물 로봇 1단계: 무주행 사전 점검 (이동 명령 0회: T0, T1, T2)
  ros2 run trace_navigation part1_integration_test --preflight --robots robot1,robot2

  # 실물 로봇 2단계: 전체/개별 통합 시험 (T0~T7, T7은 dock_approach_poses 복귀만 수행·도킹 미수행)
  # ※ 차단 시험(T5b, T7b)은 통로에 실제 장애물을 배치한 상태에서만 --test-blocked 옵션을 붙입니다.
  ros2 run trace_navigation part1_integration_test --robots robot1,robot2 \
    --scenarios T0,T1,T2,T3,T4,T5,T6,T7 \
    --output-dir experiments/p1_08_part1_integration/<RUN_ID>
  ```
