# TRACE 통합 실행 안내

2027-01-02 `integration/direct-amr` 브랜치 기준 Direct-Nav2 통합 실행 절차입니다. 로봇 PC A(`/robot1`)와 PC B(`/robot2`)는 커스텀 주행 노드 없이 순정 `localization_container` + `nav2_container`만 기동하고, 관제 PC에서 `coverage_search_node`·비전(실제 또는 가짜)·`trace_coordinator_node`를 실행합니다.

IP, 도메인 번호, 저장소 절대 경로 같은 현장 값은 `<...>`로 적었습니다. 공개 저장소이므로 실제 값은 커밋하지 않습니다.

## 1. 지금까지 확인한 것

| 단계 | 상태 | 근거와 남은 일 |
|---|---|---|
| 파트 1 브링업 단일 컨테이너·`auto_undock`·스캔 정합 | **실물 확인** | `robot1`·`robot2` 타임아웃 0건, 정합 `score=0.94~0.97` ([리포트](./part1_real_test_report_20270102.md)) |
| 파트 1 주행·2대 협업 커버리지(`NAV-Q01~Q03`) | **실물 확인** | `NAV-Q01` 6/6 평균 `0.162 m`, `NAV-Q03` 정지 `0.501 s`·동시 이격 `1.192 m`·커버리지 `97.1%`(협업 순간 이격 `0.513 m` 미달, 줄자·완전 봉쇄 미측정) |
| 관제–AMR Direct-Nav2 통합 1대(`T1~T4`) | **실물 `hybrid` 통과** | `robot2` 실물 + 가짜 비전 + 후보 주입 4/4 통과 ([종합 기록](./direct_nav2_integration_report_20270102.md)) |
| 관제–AMR Direct-Nav2 통합 2대(`D1~D4`) | **실물 `hybrid` 통과** | `robot1`·`robot2` 실물 + `robot1` 실제 비전(`ERR_CAMERA_LOST`) + `robot2` 가짜 비전 + 후보 주입 4/4 통과 (거절 후보 DB 잔존 등 후속 보완 이슈 5건) |
| 실제 카메라 `YOLOE` 탐지·사람 추적·웹 UI 실기 결합 | 미검증 | `trace_perception` 실물 카메라 및 `trace_ui` 결합 후 확인 |

## 2. 안전

- 로봇 옆에 즉시 멈출 사람을 둡니다.
- 실물 로봇이 켜져 있을 때 `use_fake_navigation:=true`를 쓰지 않습니다.
- `trace_fakes/fake_navigation_node.py`는 아직 구형 `ExecuteRoute` 기반이므로 `use_coordinator:=true`와 `use_fake_navigation:=true`를 함께 켜지 않습니다.
- 같은 로봇의 AMCL·Nav2는 한 PC에서만 켭니다.
- 멈추는 명령(8절)을 실행할 터미널을 미리 열어 둡니다.

## 3. 세 PC 공통 준비

### 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd <저장소>/ros2_ws

# 로봇 PC (PC A / PC B)
colcon build --packages-select trace_bringup trace_navigation

# 관제 PC
colcon build --packages-select trace_interfaces trace_storage trace_bringup trace_navigation trace_fakes trace_coordinator
```

**반드시 `ros2_ws`에서 실행합니다.**

### 매 터미널 환경 설정

세 PC의 `ROS_DOMAIN_ID`와 `ROS_DISCOVERY_SERVER`를 동일하게 맞추고, 터미널을 열 때마다 불러옵니다. 환경 변수를 바꿨다면 `ros2 daemon stop`을 한 번 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source <저장소>/ros2_ws/install/setup.bash
export ROS_SUPER_CLIENT=True
export TRACE_PATROL_DB=<저장소 절대 경로>/runtime/logs/patrol.sqlite3
mkdir -p "$(dirname "$TRACE_PATROL_DB")"
```

- `TRACE_PATROL_DB`는 관제와 웹이 반드시 같은 파일을 가리키도록 절대 경로로 고정합니다.

## 4. PC A(`/robot1`) · PC B(`/robot2`) 브링업 및 확인

도크 위에서 시작할 때는 `auto_undock:=true auto_initial_pose:=true`로 자동 언독·LiDAR 스캔 확인·스캔 정합 보정·`amcl_pose` 수신 확인까지 한 번에 수행합니다. 화면 없는 SSH 환경이면 끝에 `include_rviz:=false`를 붙입니다.

```bash
# PC A
ros2 launch trace_bringup robot_nav_stack.launch.py \
  robot_ns:=robot1 auto_undock:=true auto_initial_pose:=true

# PC B
ros2 launch trace_bringup robot_nav_stack.launch.py \
  robot_ns:=robot2 auto_undock:=true auto_initial_pose:=true
```

`Managed nodes are active`가 출력되면 새 터미널에서 각 로봇 준비 상태를 확인합니다.

```bash
# Action servers: 1 확인 (2 이상이면 중복 기동)
ros2 action info /robot1/navigate_to_pose
# covariance[0], covariance[7] 모두 0.5 이하 확인
ros2 topic echo /robot1/amcl_pose --once
# 도킹 중에도 상시 수신 확인 (scan은 도킹 중 0 Hz라 사용하지 않음)
ros2 topic hz /robot1/odom
```

자동 정합이 어긋났거나 도크 밖에서 수동 지정할 때는 `python3 experiments/tools/fix_pose.py robot1 --apply`를 보조 수단으로 쓸 수 있습니다.

## 5. 관제 PC 노드 실행

PC A와 PC B 준비 확인이 끝난 뒤 아래 순서로 별도 터미널에서 실행합니다.

```bash
# 터미널 1: 동적 탐색 노드 (관제 명령으로 제어하므로 auto_start:=false 유지)
cd <저장소>
ros2 run trace_navigation coverage_search_node --ros-args \
  --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml \
  -p auto_start:=false \
  -p "robot_namespaces:=[\"robot1\", \"robot2\"]"

# 터미널 2: 비전 노드 (실제 비전 PC 사용 시 생략)
# 실제 비전: ros2 launch trace_perception perception.launch.py robots:=robot1,robot2
# 가짜 비전:
ros2 launch trace_bringup central_system.launch.py \
  use_fake_perception:=true scenario:=robot1_finds

# 터미널 3: 관제 노드 (zone_a 실측 최대 83.3%에 맞춰 0.80 지정)
cd <저장소>
export TRACE_DIR=$(pwd)
export TRACE_PATROL_DB="$TRACE_DIR/runtime/logs/patrol.sqlite3"
mkdir -p "$(dirname "$TRACE_PATROL_DB")"

ros2 run trace_coordinator coordinator_node --ros-args \
  --params-file "$TRACE_DIR/ros2_ws/src/trace_bringup/config/trace_params.yaml" \
  -p zones_file:="$TRACE_DIR/ros2_ws/src/trace_bringup/config/zones.yaml" \
  -p require_ready_before_submit:=true \
  -p stage_zone_complete_ratio:=0.80
# 가짜 비전을 쓰거나 사람 추적을 끌 때는 -p person_tracking_enabled:=false 추가
```

터미널 3에 `[관제] FC-01 READY 달성`이 출력되면 터미널 4에서 상태를 확인합니다.

```bash
ros2 topic echo /navigation/coverage_status --once   # grid_ready: true, paused: true
ros2 topic echo /mission/queue_status --once         # "state": "IDLE"
```

## 6. 웹 UI 켜기 (선택)

관제와 같은 `TRACE_PATROL_DB`를 지정해 실행합니다.

```bash
cd <저장소>/ros2_ws/src/trace_ui
python3 -m pip install -r backend/requirements.txt    # 처음 한 번
TRACE_PATROL_DB="<저장소 절대 경로>/runtime/logs/patrol.sqlite3" \
  ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

`ROS_MODE=real`을 빼면 가상 관제로 켜져 실물 로봇이 움직이지 않습니다. 직원과 관리자 계정은 [trace_ui README](../ros2_ws/src/trace_ui/README.md#직원관리자-계정)를 봅니다.

## 7. 수동 신고 예시

```bash
ros2 service call /ui/submit_request trace_interfaces/srv/SubmitLostItem \
  "{report_id: 'manual-1', item_type: 'bag', color: 'black', features: '', selected_zones: ['zone_c'],
    user_wait_pose: {header: {frame_id: map}, pose: {position: {x: -0.660, y: -0.583}, orientation: {w: 1.0}}}}"
```

## 8. 비상정지 및 도크 앞 복귀

```bash
# 탐색 즉시 중단 (전 로봇 navigate_to_pose 취소)
ros2 topic pub --once /coverage/command std_msgs/msg/String "{data: '{\"cmd\": \"stop\"}'}"

# 활성 미션 중단(1) 및 종료·순차 도크 앞 복귀(2)
ros2 topic echo /mission/ui_state --once --field mission_id
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission \
  "{mission_id: '<미션 ID>', command: 1, reason: 'emergency stop'}"
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission \
  "{mission_id: '<미션 ID>', command: 2, reason: 'test finish'}"
```

미션을 종료(`command: 2`)하면 관제가 `GUIDE` 우선으로 두 로봇을 `dock_approach_poses`까지 순차 복귀시킵니다. 수동으로 따로 복귀시켜야 하면 `/{ns}/navigate_to_pose`로 [zones.yaml](../ros2_ws/src/trace_bringup/config/zones.yaml)의 `dock_approach_poses` 좌표를 보냅니다.

**안전 종료 순서:** 로봇 완전 정지 확인 → 관제 PC(`UI → 관제 → 비전 → 탐색` 순 `Ctrl+C`) → PC A·PC B(`Ctrl+C`).

## 9. 문제 해결

| 증상 | 원인 | 할 일 |
|---|---|---|
| `colcon` 중복 패키지 오류 | `ros2_ws`가 아닌 폴더에서 빌드 | `<저장소>/ros2_ws`에서 다시 실행 |
| `Managed nodes are active`가 안 뜸 | 이전 프로세스 잔존 또는 Discovery 불일치 | 환경 변수 확인 후 `ros2 daemon stop`, 중복 프로세스 종료 |
| `FC-01 READY 달성`이 안 나옴 | `amcl_pose`·`odom`·비전 상태 중 하나가 빠짐 | `ros2 topic echo /robot1/amcl_pose --once`, `ros2 topic hz /robot1/odom`, `ros2 topic hz /robot1/perception/status` 확인 |
| `Failed to create plan` 반복 | 초기 위치 오차 | `fix_pose.py` 또는 RViz `2D Pose Estimate`로 재보정 후 costmap 초기화 |
| `진행 중인 미션` 때문에 신고 거부 | 앞 미션 미종료 | 8절의 중단(`command: 1`)·종료(`command: 2`) 실행 |
| 웹과 관제의 DB 기록이 다름 | `TRACE_PATROL_DB` 불일치 | 6절처럼 관제와 같은 절대 경로 지정 |
| 웹은 되는데 로봇이 안 움직임 | 가상 관제로 켜짐 | `ROS_MODE=real` 확인 |

## 10. 시험 기록 남기기

통합 시험은 신고하기 **전에** 녹화를 시작합니다. 사용법은 [실험 기록 안내](../experiments/README.md#통합-시험-녹화하기)에 있습니다.

```bash
python3 experiments/tools/record_run.py record --name system_scenario --part integration \
  --author <GitHub ID> --test-id SYS-Q01 --type IT --mode hybrid --criteria-version v0.1
```
