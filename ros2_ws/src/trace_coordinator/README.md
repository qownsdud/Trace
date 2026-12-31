# `trace_coordinator`

- **담당 파트:** 파트 3
- **대응 노드 / 모듈:** `/trace_coordinator_node` (`MOD-02`)
- **패키지 / 실행 파일 / 노드 이름:** `trace_coordinator` / `coordinator_node` / `trace_coordinator_node`
- **역할:** 두 로봇(`robot1`, `robot2`) 협업 분실물 탐색·후보 확인(`PAUSE`/`RESUME`/`STOP`)·대칭 역할 전환(`GUARD`/`GUIDE`)·안내·즉시 정지(`ABORT`) 및 `trace_storage.PatrolStore` 관측/미해결 DB 관리
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/perception/detections` (`DetectionEvent`), `/robot{1,2}/perception/guard_alert` (`GuardAlert`), `/robot{1,2}/perception/status` (`PerceptionStatus`), `/system/health_status` (`SystemHealth`), `/robot{1,2}/robot_pose` (`RobotPose`)
  - Publish: `/mission/ui_state` (`MissionUiState.msg`, `RELIABLE + TRANSIENT_LOCAL`)
  - Service Server: `/ui/submit_request` (`SubmitLostItem`), `/ui/confirm_candidate` (`ConfirmCandidate`), `/ui/confirm_departure` (`ConfirmDeparture`), `/ui/control_mission` (`ControlMission`)
  - Service Client: `/robot{1,2}/set_perception_mode` (`SetPerceptionMode`), `/robot{1,2}/nav_control` (`NavControl`)
  - Action Client: `/robot{1,2}/execute_route` (`ExecuteRoute`)
- **주요 파라미터:**
  - `zones_file`: 구역·대기·도크 좌표 파일 경로(기본값: `trace_bringup/config/zones.yaml`)
  - `patrol_db_path`: `PatrolStore` SQLite DB 경로(미지정 시 환경변수 `TRACE_PATROL_DB` 또는 `runtime/logs/trace-ui-verification/patrol.sqlite3`)
  - `require_departure_confirm`: 이용객 출발 확인 대기 여부(기본값 `true`)
  - `ui_state_publish_hz`: 관리자 화면 로봇 실시간 위치 갱신용 `/mission/ui_state` 발행 주기(기본값 `4.0` Hz)

## 빌드 및 가짜 노드 통합 확인

실물 로봇과 분리된 로컬 격리 설정을 먼저 적용합니다.

```bash
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=187

source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator
source install/setup.bash

ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_fake_navigation:=true \
  use_fake_perception:=true \
  scenario:=robot1_finds
```

## 자동 시험

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
pytest ros2_ws/src/trace_coordinator/test -v
```

- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
