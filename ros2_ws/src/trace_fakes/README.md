# `trace_fakes`: 가짜 주행·비전 노드

로봇과 카메라 없이 관제 노드를 개발하고 시험하기 위한 노드입니다. 실제 노드와 같은 토픽, 서비스, 액션 이름을 씁니다.

> **실제 로봇과 분리하고 시작하세요.** 같은 이름의 노드가 함께 켜지면 관제 명령이 실제 로봇에도 갈 수 있습니다. ROS를 실행하는 모든 터미널에서 먼저 아래를 실행합니다. `<시험용 번호>`는 팀이 쓰는 번호와 다른 값으로 고릅니다.
>
> ```bash
> unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
> export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
> export ROS_DOMAIN_ID=<시험용 번호>
> ```

**가짜 노드로 통과한 시험은 실제 주행·비전의 통과가 아닙니다.** 결과에는 `가상 통과, 실물 전`처럼 적습니다.

## 바로 실행하기

저장소 최상위 폴더에서 빌드합니다. 실제 주행 노드의 규칙을 함께 쓰므로 `trace_navigation`도 필요합니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_navigation trace_bringup trace_fakes
source install/setup.bash
ros2 launch trace_bringup central_system.launch.py use_fake_navigation:=true use_fake_perception:=true scenario:=robot1_finds
```

같은 이름의 서버가 있는지 6초 동안 확인한 뒤 노드가 켜집니다. `가짜 노드`라는 문구가 4번 나오면 준비된 것입니다. 관제까지 함께 시험하려면 `trace_storage`와 `trace_coordinator`도 빌드하고, 같은 명령에 `use_coordinator:=true`를 더합니다.

### 시나리오별 기대 동작

| `scenario` | 가짜 노드의 동작 | 관제에서 확인할 것 |
|---|---|---|
| `not_found` (기본) | 두 로봇 모두 끝까지 이동하고 후보를 보내지 않음 | 전체 구역 탐색 뒤 미발견으로 끝나는지 |
| `robot1_finds` | 탐색 시작 5초 뒤 로봇 1이 `zone_a`의 후보를 한 번 보냄 | 로봇 1이 지키고 로봇 2가 안내하는지 |
| `robot2_finds` | 탐색 시작 3초 뒤 로봇 2가 `zone_b`의 후보를 한 번 보냄 | 로봇 2가 지키고 로봇 1이 안내하는지 |
| `robot1_blocked` | 로봇 1이 첫 지점으로 가다가 `STATUS_BLOCKED`를 반환 | 로봇 2를 취소하고 두 로봇이 도크 앞으로 가는지 |
| `robot2_blocked` | 로봇 2가 첫 지점으로 가다가 `STATUS_BLOCKED`를 반환 | 로봇 1을 취소하고 두 로봇이 도크 앞으로 가는지 |

- 후보 시나리오는 `use_fake_perception`, 길 막힘 시나리오는 `use_fake_navigation`을 켜야 동작합니다.
- 관제가 보낸 `active_zones`에 물품 구역이 없으면 후보를 보내지 않습니다. 관제는 신고에 적힌 순서대로 로봇 1, 로봇 2, 로봇 1에 번갈아 배정합니다. 그래서 `robot1_finds`는 `zone_a`를 첫 번째로, `robot2_finds`는 `zone_b`를 두 번째로 신고해야 후보가 나옵니다. 다르게 신고하면 `item_zone`을 바꿉니다.
- `not_found`와 길 막힘 시나리오의 `관제에서 확인할 것`은 설계 기준입니다. 관제 1차 구현은 이 결과를 처리하지 않아 `SEARCHING`에 머뭅니다([구현 범위](../trace_coordinator/README.md#구현-범위)).

### 실행 중에 상황 바꾸기

```bash
# 로봇 1의 위치 끊김과 복구
ros2 param set /robot1/fake_navigation_node publish_pose false
ros2 param set /robot1/fake_navigation_node publish_pose true

# 로봇 2의 비전 끊김
ros2 param set /robot2/fake_perception_node publish_status false

# 로봇 1의 카메라 오류, 위치 추정 해제, 정지 실패 (되돌릴 때는 '', true, false)
ros2 param set /robot1/fake_perception_node error_code ERR_CAMERA_LOST
ros2 param set /robot1/fake_navigation_node is_localized false
ros2 param set /robot1/fake_navigation_node reject_stop true

# 길 막힘을 풀어 [다시 찾기]를 시험
ros2 param set /robot1/fake_navigation_node block_at -1

# 로봇 1이 지키기를 시작하고 3초 뒤 물품을 놓치고, 다시 4초 뒤에 찾음
ros2 param set /robot1/fake_perception_node guard_missing_after_sec 3.0
ros2 param set /robot1/fake_perception_node guard_recover_after_sec 4.0
```

### 관제 없이 확인하기

```bash
ros2 action send_goal --feedback /robot1/execute_route trace_interfaces/action/ExecuteRoute \
  "{mission_id: test, task_type: 1, zone_ids: [zone_c], waypoints: [{header: {frame_id: map}, pose: {position: {x: -2.169, y: 0.023}, orientation: {w: 1.0}}}]}"
```

## 실제 노드와 섞어 쓰기

`central_system.launch.py`의 옵션 조합입니다. 실제 주행 노드는 주행 PC에서 따로 켭니다.

| 구분 | 주행 | 비전 | 옵션 |
|---|---|---|---|
| Fake | 가짜 | 가짜 | `use_fake_navigation:=true use_fake_perception:=true` |
| Hybrid | 실제 | 가짜 | `use_fake_perception:=true` |
| Hybrid | 가짜 | 실제 | `use_fake_navigation:=true use_perception:=true` |
| Real | 실제 | 실제 | 가짜 옵션을 모두 끔 |

`use_perception`과 `use_fake_perception`은 함께 켤 수 없습니다.

### Hybrid로 실물 로봇을 쓸 때

실물 로봇과 같은 통신 설정을 쓰므로 맨 위의 분리 설정은 적용하지 않습니다. 관제가 명령을 보내면 **실제 로봇이 움직입니다.** 즉시 정지할 사람을 두고 아래 순서로 확인합니다.

1. 관제를 끈 상태로 실제 노드와 가짜 노드를 켭니다.
2. 서버가 하나씩만 있는지 확인합니다. 로봇 2도 이름만 바꿔 같은 방법으로 봅니다.

   ```bash
   ros2 action info /robot1/execute_route        # Action servers: 1
   ros2 service info /robot1/nav_control         # Services count: 1
   ros2 service info /robot1/set_perception_mode # Services count: 1
   ros2 service info /navigation/validate_path   # Services count: 1
   ```

   명령을 처음 실행하면 노드를 아직 찾지 못해 `Unknown service`나 0이 나올 수 있습니다. 5초쯤 뒤에 다시 실행한 결과를 봅니다.

3. 모두 1일 때만 관제를 켭니다. 2 이상이면 겹치는 노드를 끄고 다시 확인합니다.

가짜 노드는 켜기 전 6초 동안, 켠 뒤에는 1초마다 같은 이름의 서버를 찾고 있으면 종료합니다. launch로 켰다면 관제를 포함한 전체가 함께 종료됩니다. 다만 다른 PC의 노드를 늦게 발견하면 그 사이에 명령이 갈 수 있으므로 위 확인을 생략하지 않습니다.

## 파라미터

아래 값은 모두 시험용 가정값이며 실측값이 아닙니다. `실행 중` 열이 `예`면 `ros2 param set`으로 바꿀 수 있습니다.

### `fake_navigation_node`

| 이름 | 기본값 | 실행 중 | 뜻 |
|---|---|---|---|
| `robot_id` | 네임스페이스 | 아니요 | `robot1`, `robot2` |
| `zones_file` | `trace_bringup`의 `zones.yaml` | 아니요 | 구역과 도킹 전 위치 |
| `start_pose` | 해당 로봇의 `dock_approach_poses` | 아니요 | 시작 위치 `[x, y, yaw]` (m, m, rad) |
| `travel_sec` | `2.0` | 예 | 웨이포인트 하나를 이동하는 시간(초) |
| `block_at` | `-1` | 예 | 이 순번(0부터)으로 가다가 길 막힘 |
| `block_return_dock` | `false` | 예 | 도크 복귀 길도 막힘 |
| `fail_at` | `-1` | 예 | 이 순번(0부터)으로 가다가 주행 실패 |
| `publish_pose` | `true` | 예 | `false`면 위치 발행을 멈춤 |
| `is_localized` | `true` | 예 | `RobotPose.is_localized`에 싣는 값 |
| `reject_stop` | `false` | 예 | `true`면 `CMD_STOP`에 실패로 답하고 경로를 계속 실행 |
| `reject_pause` | `false` | 예 | `true`면 `CMD_PAUSE`에 실패로 답하고 경로를 계속 실행 |
| `hold_command` | `-1` | 예 | 이 번호의 `NavControl` 명령(`0` PAUSE, `1` RESUME, `2` STOP)을 값이 바뀔 때까지 처리도 응답도 하지 않음 |
| `lose_stop_evidence` | `false` | 예 | `true`면 odom이 끊긴 것처럼 정지 확인에 실패 |
| `control_link_timeout_sec` | `3.0` | 아니요 | 관제 신호가 이 시간(초) 넘게 없으면 경로를 끝냄. 실제 주행 노드와 같은 코드 |
| `enable_path_validator` | `false` | 아니요 | 경로 확인 서비스를 열지. launch는 로봇 1만 켬 |

`block_at`과 `fail_at`은 도크 복귀에 적용하지 않습니다. 길 막힘이나 실패 뒤의 복귀를 이어서 시험하기 위해서입니다.

### `fake_perception_node`

| 이름 | 기본값 | 실행 중 | 뜻 |
|---|---|---|---|
| `robot_id` | 네임스페이스 | 아니요 | `robot1`, `robot2` |
| `zones_file` | `trace_bringup`의 `zones.yaml` | 아니요 | 구역 좌표 |
| `has_item` | `false` | 예 | 이 로봇이 물품을 발견하는지 |
| `item_zone` | `zone_a` | 예 | 물품이 있는 구역 |
| `item_position` | 해당 구역의 방 안 지점 | 예 | 물품 위치 `[x, y]` 또는 `[x, y, z]` (m) |
| `item_label` | `black bag` | 예 | 물품 이름 |
| `detect_after_sec` | `5.0` | 예 | 탐색 시작부터 발견까지(초) |
| `guard_missing_after_sec` | `-1.0` | 예 | 지키기 시작부터 물품을 놓칠 때까지(초). 음수면 사용 안 함 |
| `guard_recover_after_sec` | `-1.0` | 예 | 놓친 뒤 다시 찾을 때까지(초). 음수면 사용 안 함 |
| `publish_status` | `true` | 예 | `false`면 상태 발행을 멈춤 |
| `error_code` | `''` | 예 | `PerceptionStatus.error_code`에 싣는 값. 빈 값은 정상 |

## 실제 노드와 다른 점

- **경로 규칙:** 목표 수락 조건, 일시 정지·재개·정지, 구역 집계는 실제 `trace_navigation`의 코드를 그대로 씁니다. 이동만 직선 계산으로 대신하며 벽과 다른 로봇을 피하지 않습니다.
- **도크 복귀:** 실제 주행 노드도 `TASK_RETURN_DOCK`을 받습니다. 실물 2대의 도크 앞 복귀는 파트 1 통합 시험(T7)에서 확인됐지만([기록](../../../experiments/p1_08_part1_integration/20261230-215335-dual-scan/README.md)), 가짜에서 통과한 것이 실제 통과를 뜻하지는 않습니다. 가짜와 실제 모두 도킹 전 위치까지만 이동하고 도킹은 하지 않습니다.
- **시간:** 지점마다 멈춰 살피는 시간과 길 막힘 뒤의 재시도 시간이 없습니다. 실제 차단 보고는 더 늦습니다.
- **경로 확인:** `/navigation/validate_path`는 지도를 검사하지 않고 받은 좌표를 그대로 유효하다고 답합니다.
- **비전:** 영상을 받거나 추론하지 않습니다. 점수는 고정값 0.9이고 사진은 직접 그린 시험용 그림입니다. 로봇이 물품 근처에 있는지도 확인하지 않습니다.
- **비전 상태:** 쉬는 모드에서도 최근 영상·추론 시각을 현재 시각으로 보냅니다.

## 자동 시험

시험은 같은 PC 안에서만 통신하고, 현재 설정과 다른 번호를 골라 씁니다. 약 30초 걸립니다.

```bash
cd ros2_ws/src/trace_fakes
python3 -m pytest test
```
