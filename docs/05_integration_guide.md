# TRACE 통합 실행 안내

실물 로봇 2대, 관제, 웹을 함께 켜는 방법입니다. 이 문서는 **가짜 비전**을 쓰는 순서입니다. 실물과 가짜를 섞었으므로 실행 환경은 `hybrid`입니다.

| 모드 | 주행 | 비전 | `central_system.launch.py` 인자 |
| --- | --- | --- | --- |
| FAKE | 가짜 | 가짜 | `use_coordinator:=true use_fake_navigation:=true use_fake_perception:=true` |
| Hybrid | 실물 | 가짜 | `use_coordinator:=true use_fake_perception:=true` |
| Real | 실물 | 실물 | `use_coordinator:=true use_perception:=true` |

Monitor를 쓰려면 `use_health_monitor:=true`를 더합니다(관제 설정은 자동으로 맞춰집니다). FAKE는 실물 로봇과 분리한 환경에서만 실행합니다([trace_fakes README](../ros2_ws/src/trace_fakes/README.md)). 모드별 전체 명령은 [실행 매뉴얼](./FINAL_RUNBOOK.md)에 있습니다.

2026-12-31에 관제 PC 한 대에서 SSH로 실행한 순서를 정리했습니다. IP, 도메인 번호 같은 현장 값은 `<...>`로 적었습니다. 공개 저장소이므로 실제 값은 커밋하지 않습니다.

## 1. 지금까지 확인한 것

| 단계 | 상태 | 근거와 남은 일 |
|---|---|---|
| 관제 → 실물 로봇 이동 | **예비 확인** | 관제에 신고해 로봇 1이 구역 C까지 이동 |
| 웹 신고 → 관제 → 실물 로봇 이동 | **예비 확인** | 웹에서 신고해 로봇이 움직임. 횟수와 시간은 기록하지 않음 |
| 후보 표시 → `맞아요` → 안내 → 도착 → 종료 | 확인 기록 없음 | 관제와 웹에는 구현됨. 실물에서 끝까지 확인해야 함 |
| 후보 거절 뒤 탐색 재개 | 확인 기록 없음 | 관제에는 구현됨 |
| 못 찾음, 길 막힘, 신호 끊김 | 실물 확인 전 | 관제에 구현됨. 길 막힘 뒤 도크 앞 복귀도 구현됨. [구현 범위](../ros2_ws/src/trace_coordinator/README.md#구현-범위) |
| 실제 카메라로 물품 찾기 | 확인 전 | 비전 노드는 있음. 검색어 언어 합의와 GPU 환경이 필요([호환성 보고서](../experiments/additional_validation/COMPATIBILITY_REPORT.md)) |

자세한 조건과 실패한 실행은 [실험 기록](../experiments/system_hybrid_check/20261231-154822-4b09/README.md)에 있습니다. 정식 합격 판정이 아닙니다.

## 2. 안전

- 로봇 옆에 즉시 멈출 사람을 둡니다. 관제는 위치나 비전 신호가 끊기면 STOP을 보내지만, **통신이 끊긴 로봇에는 닿지 않을 수 있고** 실물 정지는 확인 전입니다. 정지 뒤에는 관리자 화면에서 `재개`나 `종료`를 눌러야 합니다([장애 정지와 재개](../ros2_ws/src/trace_coordinator/README.md#장애-정지와-재개)).
- 실물 로봇이 켜져 있을 때 `use_fake_navigation:=true`를 쓰지 않습니다. 가짜 위치와 실제 위치가 섞입니다.
- 같은 로봇의 AMCL, Nav2, 주행 노드는 한 PC에서만 켭니다. 관제 PC에서 켰다면 로봇 PC에서는 끕니다.
- 멈추는 명령(9절)을 실행할 터미널을 미리 열어 둡니다.

## 3. 준비

### 빌드

```bash
cd <저장소>/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator
```

`Finished`가 6개 나오면 됩니다. **반드시 `ros2_ws`에서 실행합니다.** 홈 폴더에서 실행하면 다른 저장소의 같은 패키지까지 찾아 중복 오류가 납니다.

### 모든 터미널에서 불러올 설정

저장소 밖에 `trace_env.sh`로 저장하고, 터미널을 열 때마다 `source trace_env.sh`를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source <저장소>/ros2_ws/install/setup.bash
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=<현장 도메인 번호>
export ROS_DISCOVERY_SERVER="<현장 Discovery Server 주소>"
export ROS_SUPER_CLIENT=True
export TRACE_PATROL_DB=<저장소 절대 경로>/runtime/logs/patrol.sqlite3
mkdir -p "$(dirname "$TRACE_PATROL_DB")"
```

- `ROS_SUPER_CLIENT=True`가 없으면 `ros2 topic list` 같은 명령이 다른 노드를 다 보지 못합니다.
- `TRACE_PATROL_DB`는 관제와 웹이 같은 파일을 봐야 합니다. 기본값은 켠 폴더에 따라 달라지므로 절대 경로로 정합니다.
- 설정을 바꿨다면 `ros2 daemon stop`을 한 번 실행합니다.

### 로봇

TRACE에는 도킹을 풀거나 도킹하는 명령이 아직 없습니다. 도킹 중에는 라이다가 꺼져 있을 수 있으므로, **로봇을 손으로 도크 앞에 빼 놓고** 시작합니다.

```bash
ros2 topic echo /robot1/scan --once --field header   # 두 로봇 모두 나와야 합니다
ros2 topic echo /robot2/scan --once --field header
```

## 4. 터미널 구성

| 터미널 | 켜는 것 | 절 |
|---|---|---|
| 1 | 로봇 1 위치 추정과 Nav2 | 5 |
| 2 | 로봇 2 위치 추정과 Nav2 | 5 |
| 3 | 주행 노드 2대 | 7 |
| 4 | 가짜 비전 2대 | 7 |
| 5 | 관제 | 7 |
| 6 | 웹 | 8 |
| 7 | 확인, 명령, 비상 정지 | 6, 9 |

## 5. 위치 추정과 Nav2 켜기

화면이 있으면 [trace_bringup README](../ros2_ws/src/trace_bringup/README.md)대로 RViz에서 초기 위치를 찍습니다. SSH처럼 화면이 없으면 아래처럼 켭니다.

```bash
# 터미널 1
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1 include_rviz:=false \
  wait_for_initial_pose:=false nav2_fixed_delay_sec:=60.0

# 터미널 2
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2 include_rviz:=false \
  wait_for_initial_pose:=false nav2_fixed_delay_sec:=60.0
```

이 설정은 60초 뒤 Nav2를 켭니다. 그 사이에 6절에서 초기 위치를 넣습니다. `Managed nodes are active`가 나오면 켜진 것입니다.

## 6. 초기 위치 맞추기

초기 위치가 틀리면 로봇이 벽 안에 있는 것으로 계산되어 길을 만들지 못합니다. `fix_pose.py`가 라이다를 지도에 맞춰 위치를 찾아 줍니다. 로봇을 움직이지는 않습니다.

```bash
# 터미널 7, 저장소 루트에서
sudo apt install -y python3-numpy python3-scipy python3-yaml   # 없을 때만
python3 experiments/tools/fix_pose.py robot1            # 확인만
python3 experiments/tools/fix_pose.py robot1 --apply    # AMCL에 적용
python3 experiments/tools/fix_pose.py robot2 --apply
```

- `벽과 겹침`이 75% 이상이고 다른 자리보다 10%p 넘게 높아야 적용합니다(임시 기준). 아니면 적용하지 않고 끝납니다.
- 이 지도에는 비슷한 모양의 자리가 있습니다. **나온 좌표가 로봇이 실제로 선 자리와 맞는지 눈으로 확인합니다.**
- 적용을 거부했지만 나온 좌표가 실제 자리와 맞으면 직접 보냅니다. `z`는 `sin(yaw/2)`, `w`는 `cos(yaw/2)`입니다.

```bash
ros2 topic pub -r 2 -t 10 -w 1 /robot2/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: <x>, y: <y>}, orientation: {z: <z>, w: <w>}}}}"
```

적용한 뒤 다시 확인만 실행해 `지금 로봇이 아는 위치`의 겹침이 높은지 봅니다. 2026-12-31에는 로봇 1이 98%, 로봇 2가 95%일 때 진행했습니다. 그다음 잘못된 위치로 쌓인 장애물 기록을 지웁니다.

```bash
for r in robot1 robot2; do
  for c in global local; do
    ros2 service call /$r/${c}_costmap/clear_entirely_${c}_costmap nav2_msgs/srv/ClearEntireCostmap {}
  done
done
```

## 7. 주행 노드, 가짜 비전, 관제 켜기

```bash
# 터미널 3
ros2 launch trace_bringup robots_bringup.launch.py mode:=dual

# 터미널 4 (로봇 1이 구역 A에서 물품을 찾은 것으로 흉내 냄)
ros2 launch trace_bringup central_system.launch.py use_fake_perception:=true scenario:=robot1_finds
```

터미널 7에서 두 로봇의 주행 준비를 확인합니다. `Action servers: 1`이어야 합니다. `0`이면 주행 노드가 없고, `2` 이상이면 다른 PC에서도 켜진 것입니다.

```bash
ros2 action info /robot1/execute_route
ros2 action info /robot2/execute_route
```

가짜 비전은 로봇의 실제 위치를 보지 않고 **시간으로만** 후보를 보냅니다. 기본값은 탐색을 시작하고 5초 뒤입니다. 실물은 그 안에 구역에 도착하지 못하므로 신고하기 전에 늘립니다.

```bash
ros2 param set /robot1/fake_perception_node detect_after_sec 60.0
```

마지막으로 관제를 켭니다.

```bash
# 터미널 5
ros2 launch trace_bringup central_system.launch.py use_coordinator:=true
```

`FC-01 READY 달성`이 나와야 신고를 받습니다. 두 로봇의 위치(`is_localized=true`)와 비전 상태가 모두 와야 나옵니다.

## 8. 웹 켜기

```bash
# 터미널 6. ROS 설정을 불러온 터미널에서 실행합니다.
cd <저장소>/ros2_ws/src/trace_ui
python3 -m pip install -r backend/requirements.txt    # 처음 한 번
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

`ROS_MODE=real`을 빼면 가상 관제로 켜져 실물 로봇이 움직이지 않습니다. SSH로 접속했다면 **내 PC**에서 포트를 연결한 뒤 `http://127.0.0.1:3106`을 엽니다.

```bash
ssh -L 3106:127.0.0.1:3106 <사용자>@<관제 PC>
```

직원과 관리자 계정은 [trace_ui README](../ros2_ws/src/trace_ui/README.md#직원관리자-계정)를 봅니다.

### 신고해서 움직이기

1. 이용객 화면에서 물건을 적고 **구역 A를 첫 번째로** 고릅니다. 관제가 첫 번째 구역을 로봇 1에 주고, `robot1_finds`는 로봇 1이 구역 A에 있을 때만 후보를 보냅니다.
2. 웹은 고르지 않은 구역도 뒤에 붙여 보내므로 **두 로봇이 함께 움직입니다.**
3. 후보가 나오면 두 로봇이 멈추고 화면에 사진이 나옵니다. `맞아요`를 누르면 로봇 2가 대기 지점으로 갑니다.
4. `출발 확인`을 누르면 로봇 2가 구역 A의 안전 도착 지점까지 갑니다.
5. 도착 뒤 `물건을 찾았어요`를 누르면 끝납니다.

3~5번은 구현돼 있지만 실물에서 확인한 기록이 없습니다. 로봇 한 대만 움직여 보려면 웹 대신 구역 하나로 신고합니다.

```bash
ros2 service call /ui/submit_request trace_interfaces/srv/SubmitLostItem \
  "{report_id: 'manual-1', item_type: 'bag', color: 'black', features: '', selected_zones: ['zone_c'],
    user_wait_pose: {header: {frame_id: map}, pose: {position: {x: -0.660, y: -0.583}, orientation: {w: 1.0}}}}"
```

## 9. 멈추기, 끝내기, 돌아오기

**바로 멈추기:** 가던 경로도 취소됩니다.

```bash
for r in robot1 robot2; do
  ros2 service call /$r/nav_control trace_interfaces/srv/NavControl "{command: 2, reason: 'manual stop'}" &
done; wait
```

**미션 끝내기:** 안내를 마쳤거나 못 찾았으면 종료(`command: 2`)를 보내야 다음 신고를 받습니다. 진행 중인 미션을 그만두려면 중단(`command: 1`)과 종료를 차례로 보냅니다. 길이 막히거나 주행에 실패하면 관제가 스스로 두 로봇을 정지하고 도크 앞으로 복귀시키며, 복귀에 성공하면 종료 없이 대기로 돌아옵니다. **종료를 보내면 로봇이 움직이므로** 주변을 먼저 확인합니다.

```bash
ros2 topic echo /mission/ui_state --once --field mission_id
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission "{mission_id: '<미션 ID>', command: 1, reason: 'test end'}"
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission "{mission_id: '<미션 ID>', command: 2, reason: 'test end'}"
```

**도크 앞으로 돌아오기:** 관제가 두 로봇의 정지를 확인한 뒤 robot1, robot2 순서로 **자동으로** 보냅니다. 도킹은 손으로 합니다. 진행 상황은 화면의 안내 문구나 아래 명령으로 확인합니다.

```bash
ros2 topic echo /mission/ui_state --once --field status_message
```

복귀를 취소하려면 미션이 남아 있을 때는 미션 ID를, 끝난 뒤에는 빈 ID를 넣어 중단(`command: 1`)을 보냅니다. 끝난 미션에서 `정지 확인 실패`가 표시되면 같은 명령을 다시 보내 정지를 재확인합니다.

```bash
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission "{mission_id: '', command: 1, reason: 'cancel return'}"
```

**수동 복귀는 자동 복귀가 차단되거나 실패한 뒤에만** 합니다. 관제가 복귀시키는 동안 직접 보내면 두 로봇이 동시에 움직일 수 있습니다. 먼저 다음을 확인합니다.

- 미션 ID가 비어 있습니다. 남아 있으면 종료를 보냅니다. 처음 복귀가 차단됐던 경로 실패 미션은 조건이 회복된 상태에서 종료하면 자동 복귀가 시작됩니다.
- 안내 문구가 `복귀 중` 또는 `정기 순찰 중`이 아니고, 두 로봇이 멈춰 있습니다.
- `정지 확인 실패`가 남아 있지 않습니다.

그다음 **한 대씩** 보내고, 앞 로봇이 도착한 것을 확인한 뒤 다음 명령을 실행합니다. 좌표는 [zones.yaml](../ros2_ws/src/trace_bringup/config/zones.yaml)의 `dock_approach_poses`입니다.

```bash
ros2 action send_goal /robot1/execute_route trace_interfaces/action/ExecuteRoute \
  "{mission_id: '', task_type: 5, zone_ids: ['dock_approach'], waypoints: [{header: {frame_id: map}, pose: {position: {x: -0.714, y: -0.026}, orientation: {w: 1.0}}}]}"
```

robot1이 도착해 멈춘 것을 확인한 뒤 robot2를 보냅니다.

```bash
ros2 action send_goal /robot2/execute_route trace_interfaces/action/ExecuteRoute \
  "{mission_id: '', task_type: 5, zone_ids: ['dock_approach'], waypoints: [{header: {frame_id: map}, pose: {position: {x: -0.605, y: -1.140}, orientation: {w: 1.0}}}]}"
```

**모두 끄기:** 로봇이 멈춘 것을 보고 터미널 6 → 1 순서로 `Ctrl+C`를 누릅니다.

### 정기 순찰 설정과 확인

관제는 기본 1시간 주기로 대기 중 순찰을 시작합니다. 주기를 바꾸려면 `trace_params.yaml` 사본의 관제 항목에 값을 추가하고 기존 관제 launch에 `params_file:=<사본 절대 경로>`를 넘깁니다. 아래 설정은 기본값입니다. 순찰 없이 운용할 때는 주기를 `0.0`으로 설정합니다.

```yaml
trace_coordinator_node:
  ros__parameters:
    patrol_interval_sec: 3600.0
    patrol_timeout_sec: 900.0
```

`/mission/ui_state`에서 `FC-02`와 `ROLE_PATROL`을 확인합니다. 순찰 관측은 관제와 웹이 공유하는 `TRACE_PATROL_DB`에 기록됩니다. 비전과 관제는 같은 ROS 시간 기준을 써야 합니다. 신고를 보내면 정지를 확인한 뒤 과거 기록 재확인 또는 일반 탐색이 시작됩니다. 순찰을 직접 멈추거나 신고 없이 정지 확인에 실패한 상태에서 STOP을 재시도할 때는 빈 미션 ID로 `CMD_ABORT`를 보냅니다.

가짜 노드 시험은 기존 `launch_central`의 LOCALHOST 및 별도 DDS 도메인 격리를 사용합니다. 시험 설정은 주기를 2초로 줄이고 가짜 비전의 `emit_patrol_detection`을 켭니다. 2초는 다음 순찰 주기를 짧은 시간에 확인하기 위한 시험값입니다. 빌드한 작업공간을 불러온 뒤 저장소 루트에서 실행합니다.

```bash
python3 -m pytest ros2_ws/src/trace_coordinator/test/test_periodic_patrol.py \
  ros2_ws/src/trace_coordinator/test/test_periodic_patrol_integration.py
```

확인 항목은 순찰 완료와 반복, SQLite 관측, 신고 전환 전 양쪽 정지 확인, 늦은 Goal 수락, 중복 신고·관측, 정지 실패와 주행 실패입니다. 이 시험의 합성 좌표·시간은 실제 주행·탐지 측정값과 구분해 기록합니다.

## 10. 문제 해결

| 증상 | 원인 | 할 일 |
|---|---|---|
| `colcon` 중복 패키지 오류 | `ros2_ws`가 아닌 폴더에서 빌드 | `<저장소>/ros2_ws`에서 다시 실행 |
| 가상환경을 끈 뒤 `colcon: command not found` | 셸이 예전 경로를 기억 | `hash -r` 또는 새 터미널 |
| 초기 위치를 보내도 `[1/3]`에서 안 넘어감 | 확정하지 못함. `ROS_SUPER_CLIENT`를 끈 상태에서 발생 | `ROS_SUPER_CLIENT=True`로 다시 켜거나 5절의 `wait_for_initial_pose:=false` 사용 |
| `ros2 topic pub --once`로 보낸 초기 위치가 반영 안 됨 | 연결되기 전에 한 번만 보냄 | 6절처럼 여러 번 보냄 |
| `Failed to create plan` 반복 | 초기 위치가 틀림 | 6절로 위치를 맞추고 costmap을 지움 |
| `FC-01 READY 달성`이 안 나옴 | 위치나 비전 신호가 빠짐 | `ros2 topic echo /robot1/robot_pose --once --field is_localized`, `ros2 topic hz /robot1/perception/status`를 두 로봇에서 확인 |
| 신고는 접수됐는데 안 움직임 | 주행 서버가 없어도 관제는 접수함 | 터미널 5의 `액션 서버 미준비` 경고와 7절의 서버 수 확인 |
| 로봇이 도착하기 전에 멈춤 | 가짜 비전이 시간으로 후보를 보냄 | `detect_after_sec`를 늘림 |
| 끝까지 돌아도 후보가 안 나옴 | 구역 순서가 시나리오와 다름 | 구역 A를 첫 번째로 고름 |
| `진행 중인 미션` 때문에 신고 거부 | 앞 미션이 끝나지 않음 | 9절의 중단과 종료 |
| `No module named uvicorn` | 웹 패키지가 없음 | 8절의 `pip install` |
| 웹은 되는데 로봇이 안 움직임 | 가상 관제로 켜짐 | `ROS_MODE=real` 확인 |

## 11. 시험 기록 남기기

통합 시험은 신고하기 **전에** 녹화를 시작합니다. 사용법은 [실험 기록 안내](../experiments/README.md#통합-시험-녹화하기)에 있습니다.

```bash
python3 experiments/tools/record_run.py record --name system_scenario --part integration \
  --author <GitHub ID> --test-id SYS-Q01 --type IT --mode hybrid --criteria-version v0.1
```
