# TRACE 파트 1 코드 스터디 리포트

- 학습 대상: `robot_nav_stack.launch.py`, `wait_initial_pose.py`, `coverage_grid.py`, `coverage_node.py` 및 연결 설정 파일 6종
- 추적 순서: **흐름 1(브링업·초기 자세·Nav2 기동)** → **흐름 2(커버리지 1틱 루프)** → **흐름 3(예외·복구·안전 가드)**
- 기준 코드: `feat/part1-direct-nav2-optimized` (`b9cc4bb`), 로컬 소스 원문 대조 기준

---

## 1. 전체 구조와 핵심 앵커

파트 1 실행 코드는 4개 파일뿐이다. 로봇 PC A와 B는 `robot_nav_stack.launch.py`로 순정 Nav2 컨테이너 2종(`localization_container`, `nav2_container`)과 일회성 헬퍼 `wait_initial_pose.py`만 실행한다. 관제 PC는 `coverage_node.py`를 상주시키며 ROS 비의존 알고리즘 모듈인 `coverage_grid.py`를 호출해 `/{ns}/navigate_to_pose` 액션을 직접 보낸다.

![파트 1 코드 구조와 파일 간 의존 지도](diagrams/study_01_part1_study_map.png)
*출처: TRACE 저장소 파트 1 런타임 4파일 및 연결 SSOT 설정 6종(`b9cc4bb`)*

| 파일 | 역할 | 주요 위치 |
| :--- | :--- | :--- |
| [robot_nav_stack.launch.py](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L1-L390) | 파일 사전 검증, 단일 컨테이너 합성, 기동 순서 게이트 | `_validate_files` ([L95-L125](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L95-L125)), `_build_localization_include` ([L128-L169](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L128-L169)), `_build_nav2_include` ([L172-L211](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L172-L211)), `_launch_setup` ([L249-L360](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L249-L360)) |
| [wait_initial_pose.py](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L1-L605) | 자동 언독, `scan` 확인, 스캔 정합 보정, `initialpose` 재발행 | `load_occupancy_score_map` ([L77-L128](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L77-L128)), `refine_pose_with_scan` ([L131-L180](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L131-L180)), `_ensure_scan` ([L255-L291](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L255-L291)), `main` ([L468-L601](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L468-L601)) |
| [coverage_grid.py](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L1-L932) | 순수 Python/NumPy 바닥 격자, 방 분할, 시야 누적, 후보 선택 | `from_occupancy_grid` ([L241-L334](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L241-L334)), `update_costmap` ([L528-L558](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L528-L558)), `mark_visible` ([L560-L582](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L560-L582)), `select_next_batch` ([L774-L904](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L774-L904)) |
| [coverage_node.py](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L1-L795) | ROS 2 토픽·TF·액션 연동과 멀티 로봇 상태 관리 | `_on_static_map` ([L326-L350](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L326-L350)), `_send_goal`·`_on_result` ([L511-L609](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L511-L609)), `_on_pose_tick` ([L611-L651](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L611-L651)), `_on_control_tick` ([L653-L716](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L653-L716)) |

---

## 2. 흐름 1: 원클릭 브링업부터 Nav2 기동까지

시나리오: `ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1 auto_undock:=true auto_initial_pose:=true` 실행.

| 단계 | 코드 위치 | 입력 → 처리·출력 | 설계 의도 |
| :---: | :--- | :--- | :--- |
| 1 | [robot_nav_stack.launch.py:L255-L299](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L255-L299) | 런치 인자 15종 문자열 → `_parse_bool`, `_parse_non_negative_float`, `_validate_files` 검증 | `bool('false')`가 `True`로 평가되는 실수와 반쪽 기동을 프로세스 시작 전에 차단한다 |
| 2 | [robot_nav_stack.launch.py:L293-L304](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L293-L304) | `TRACE_ROOT` 미지정 시 `_detect_repo_root()`로 상위 `ros2_ws/` 탐색 후 `replan_2hz_smooth.xml` 존재 확인 | `nav2.yaml` 안의 `$(env TRACE_ROOT ...)` 치환 실패를 막는다 |
| 3 | [robot_nav_stack.launch.py:L128-L169](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L128-L169) | `turtlebot4_navigation/config/localization.yaml` + `map.yaml` → `localization_container` 선기동 | `map_server`와 `amcl`을 별도 프로세스로 띄울 때 생기는 디스커버리 타임아웃을 단일 컨테이너 합성으로 없앤다 |
| 4 | [robot_nav_stack.launch.py:L307-L347](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L307-L347) | `TimerAction(3.0 s)`로 `rviz2`와 `wait_initial_pose.py` 동시 기동, `OnProcessExit` 등록 | 프로세스가 시작되기 전에 종료 감시 핸들러를 걸어 빠른 종료 이벤트를 놓치지 않는다 |
| 5 | [wait_initial_pose.py:L492-L509](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L492-L509) | `_read_dock_status()`(최대 5 s) → 도크 상태면 `_undock()`(45 s) → `_ensure_scan()` | 도킹 중에는 RPLIDAR가 정지하므로 언독 완료 뒤에야 `scan`을 확인한다. `scan`이 없으면 `start_motor`를 1회만 호출한다 |
| 6 | [wait_initial_pose.py:L528-L539](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L528-L539) | `count_subscribers('/robot1/initialpose') >= 2` 대기 | `InitialPoseWaiter` 자신이 1개를 차지하므로 2 이상이어야 AMCL 구독자가 붙은 상태다 |
| 7 | [wait_initial_pose.py:L541-L561](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L541-L561) | `dock_poses` 또는 `post_undock_poses` 로드 → `get_subscription_count() >= 2` 확인 후 `_correct_pose_with_scan()` | 발행자 측에서도 AMCL 발견을 기다려 첫 메시지 유실을 줄인다. 직접 지정 좌표(`initial_x/y/yaw`)일 때는 보정을 건너뛴다 |
| 8 | [wait_initial_pose.py:L131-L180](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L131-L180) | `map.pgm` 점수 격자 + `scan` 1프레임 + `base_link→rplidar_link` TF → 2단계 격자 탐색 | 거친 탐색(`±0.15 m`, `±35°`) 뒤 정밀 탐색(`±0.04 m`, `±6°`)을 NumPy 벡터 연산으로 수행해 실측 각도 오차 `16~17°`를 자동 보정한다 |
| 9 | [wait_initial_pose.py:L378-L402](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L378-L402) | `stamp=0`인 `initialpose`를 `1.0 s` 간격으로 `amcl_pose(VOLATILE)` 수신까지 최대 `15 s` 재발행 → `2.5 s` 안정화 → `return 0` | `VOLATILE` 단발 유실을 막고, `map→odom` TF가 안정된 뒤에만 종료 코드 `0`을 돌려준다 |
| 10 | [robot_nav_stack.launch.py:L172-L211](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L172-L211) | `event.returncode == 0` 확인 → `RewrittenYaml(root_key='/robot1')` 주입 후 `nav2_container` 기동 | 컨테이너 자체에 `root_key`를 넘기지 않으면 내부 `local_costmap`이 `voxel_layer` 대신 기본 `obstacle_layer`로 후퇴한다 |

### 함께 읽히는 설정 파일 포인트
- `load_occupancy_score_map()`([L77-L128](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L77-L128))는 P5 이진 PGM을 직접 파싱하고 `row`를 뒤집어(`height - 1 - floor(...)`) 점유 셀에 `1.0`, 1셀 이웃에 `0.6`, 2셀 이웃에 `0.25` 점수를 입힌다. 매칭 점수가 `SCAN_MATCH_MIN_SCORE = 0.55`([L36](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L36))보다 낮으면 보정을 버리고 `zones.yaml` 원본을 그대로 쓴다.
- `_read_scan_and_laser_tf()`([L294-L342](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L294-L342))는 `TransformListener`의 기본 토픽이 `/tf`, `/tf_static`으로 고정돼 있어 `/<ns>/tf`로 리맵한 보조 노드 `wait_initial_pose_tf`를 임시로 만들어 `SingleThreadedExecutor`에 함께 돌린다.
- `nav2_topdown.rviz`([L104-L145](../ros2_ws/src/trace_bringup/config/nav2_topdown.rviz#L104-L145))는 `Local Costmap`과 `Global Costmap` 모두 `Enabled: true`와 `Value: true`가 켜져 있어 브링업 직후 화면에 바로 표시된다.

---

## 3. 흐름 2: 동적 커버리지 탐색 1틱 루프

시나리오: `coverage_search_node` 실행 중 첫 지도를 받아 `robot1`과 `robot2`에 목표를 배정하고 도착 관찰을 마치는 한 사이클.

| 단계 | 코드 위치 | 입력 → 처리·출력 | 설계 의도 |
| :---: | :--- | :--- | :--- |
| 1 | [coverage_node.py:L255-L306](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L255-L306) | `coverage_params.yaml` 선언값 로드 → 로봇별 `tf_buffer`·구독·`ActionClient`·타이머 3종 등록 | 로봇마다 독립 `tf2_ros.Buffer`를 두어 동일 프레임명(`base_link`, `odom`) 충돌을 막는다 |
| 2 | [coverage_node.py:L326-L350](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L326-L350) | 첫 `/{ns}/map` → `CoverageGrid.from_occupancy_grid()` 호출 및 먼저 도착한 `costmap` 소급 반영 | 지도보다 `costmap`이 먼저 와도 버리지 않고 `_costmaps`에 저장했다가 초기화 직후 덮어쓴다 |
| 3 | [coverage_grid.py:L241-L334](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L241-L334) | `0.05 m` 지도 4×4 축소(`0.20 m` 셀) → `ndimage.label` 최대 성분(또는 로봇 시드) → `d_out - d_in >= 2 * margin_m` 방 분할 | 좌표 다각형을 하드코딩하지 않고 `zones.yaml` 안·밖 기준점의 측지선 거리차만으로 방과 문턱 안쪽을 자동 분리한다 |
| 4 | [coverage_grid.py:L528-L558](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L528-L558) | `global_costmap` 중 `data >= 100`(`COSTMAP_LETHAL_MIN`)만 `blocked_mask` 반영 | 99 이하 팽창 띠까지 막으면 `min_clearance_m`와 이중 팽창되어 문턱이 막히기 때문이다 |
| 5 | [coverage_node.py:L611-L643](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L611-L643) | `10 Hz` `_on_pose_tick`: `lookup_transform(map, base_link, Time())` → 나이·AMCL 분산 검사 → `mark_visible()` | `Time()` 조회는 오래된 TF도 반환하므로 `MIN_TF_AGE_SEC <= age <= tf_stale_sec`와 `0.0 <= amcl_cov <= max_amcl_cov`를 매 틱 직접 확인한다 |
| 6 | [coverage_grid.py:L560-L582](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L560-L582) | 가시 셀마다 `dt` 누적(`seen_time >= 1.5 s` 시 확정) | `abs(linear_vel) > 0.30` 또는 `abs(angular_vel) > 0.60`이면 모션 블러 프레임으로 보고 `0`을 반환해 누적을 막는다 |
| 7 | [coverage_node.py:L653-L716](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L653-L716) | `0.5 s` `_on_control_tick`: 만료 상태 정리 → `IDLE` 로봇에 긴급 대기열 우선 배정, 없으면 `select_next_batch(..., batch_size=1)` | 한 번에 목표 1개씩만 뽑아 최신 관측 결과와 타 로봇 예약을 매 배정마다 즉시 반영한다 |
| 8 | [coverage_grid.py:L774-L904](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L774-L904) | 잠금 방 → `priority_zones` → 전체 순으로 내부 후보 탐색(없으면 로비에서 방 들여다보기) | 점수는 `신규 면적(m²) / 예상 소요 시간(s)`(이동+회전+`dwell_sec`). 신규 셀이 `min_gain_cells(3)` 미만이면 후보에서 탈락시킨다 |
| 9 | [coverage_node.py:L511-L592](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L511-L592) | `_send_goal()`(`SENDING`) → `_on_goal_response()`(`MOVING`) → `_on_result(SUCCEEDED)`(`DWELLING`) | 도착 즉시 이동하지 않고 `dwell_sec(1.5 s)` 동안 정지 관찰해 `3 fps` 기준 약 5장을 확보한다 |
| 10 | [coverage_node.py:L669-L676](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L669-L676) | 관찰 종료 → `mark_viewpoint_visited()` + `_completed_goals += 1` → `_reset_track(keep_zone_lock=True)` | 도착 허용 오차 때문에 미관측 셀이 조금 남아도 같은 시점을 무한 재선택하지 않게 막고, 일반 탐색은 같은 방을 이어서 본다 |
| 11 | [coverage_node.py:L718-L763](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L718-L763) | `1.0 s` `_on_publish_tick`: `/navigation/coverage_map`과 `/navigation/coverage_status` JSON 발행 | `completed`는 `grid_ready`·미정지·빈 대기열·정합 로봇 `IDLE`·`_all_done` 5개 조건이 모두 참일 때만 `True`다 |

### 핵심 설계 포인트: `replan_2hz_smooth.xml`
- `nav2.yaml`이 참조하는 [replan_2hz_smooth.xml](../ros2_ws/src/trace_bringup/config/replan_2hz_smooth.xml#L1-L80)은 Nav2 기본 트리에서 두 곳을 바꿨다. 전역 경로 재계획 주기를 `1 Hz`에서 `2 Hz`(`RateController hz="2.0"`, [L14](../ros2_ws/src/trace_bringup/config/replan_2hz_smooth.xml#L14))로 높였고, `ComputePathToPose` 뒤에 `SmoothPath`(`simple_smoother`, `0.2 s` 제한)와 실패 시 원본을 유지하는 `SetBlackboard` 폴백([L22-L27](../ros2_ws/src/trace_bringup/config/replan_2hz_smooth.xml#L22-L27))을 추가했다.

---

## 4. 흐름 3: 예외·복구·안전 가드

실물 환경에서는 네트워크 지연, 도킹 상태, 동적 장애물로 인해 정상 루프가 자주 끊긴다. 4개 파일에 심어진 방어 장치를 한곳에 모았다.

| 상황 | 처리 위치 | 동작 | 왜 필요한가 |
| :--- | :--- | :--- | :--- |
| `stop` / `pause` 수신 | [coverage_node.py:L443-L450](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L443-L450) | `_paused = True` 먼저 설정 → 작업 중 로봇 `_cancel_robot()`. `pause`만 `_requeue_inspect()` 호출 | 재개 시 긴급 요청을 잃지 않으려 `pause`만 대기열 앞에 되돌린다. `stop`은 진행 중 긴급 확인을 폐기한다 |
| 지연된 Goal 수락·결과 | [coverage_node.py:L557-L561](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L557-L561), [L580-L582](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L580-L582) | `seq != track.seq`이면 무시하고, 뒤늦게 수락된 핸들에는 즉시 `cancel_goal_async()` 호출 | 취소 직후 늦게 도착한 수락 응답 때문에 로봇이 혼자 출발하는 사고를 막는다 |
| `SENDING` 무응답 (`>10 s`) | [coverage_node.py:L663-L668](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L663-L668) | `track.seq += 1`, `retry_after = now + 2.0`, `_requeue_inspect()`, `_reset_track()` | 수락 응답 자체가 유실되어 로봇이 `SENDING`에 영구 고착되는 문제를 푼다 |
| Nav2 `STATUS_ABORTED` | [coverage_node.py:L593-L602](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L593-L602), [coverage_grid.py:L670-L689](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L670-L689) | 긴급 확인은 실패 집계 후 종료. 일반 탐색은 목표 반경 `0.60 m`를 `20 s × 2^(retries-1)` 동안 차단(2회 초과 시 영구 제외) | 막힌 지점을 같은 로봇이나 다른 로봇이 곧바로 다시 찍고 실패하는 루프를 끊는다 |
| 장기 미정합 (`>5.0 s`) | [coverage_node.py:L644-L651](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L644-L651) | 작업 중 두절 시 `_requeue_inspect()` 후 `_cancel_robot(keep_zone_lock=True)` | 정합을 잃은 채 멈춰 있는 방에 다른 로봇이 진입해 충돌하는 상황을 피한다 |
| AMCL 미래 타임스탬프 | [coverage_node.py:L46](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L46), [L634](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L634) | `MIN_TF_AGE_SEC = -2.0` 하한 허용(`-2.0 <= age <= tf_stale_sec`) | 실물 AMCL이 `map→odom` TF를 약 `+1.0 s` 미래 시각으로 발행하므로 `0 <= age`로 막으면 정상 로봇이 미정합 처리된다 |
| 긴급 확인 선점 | [coverage_node.py:L399-L420](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L399-L420) | 유휴 로봇이 없으면 일반 탐색 중인 최근접 로봇을 취소해 다음 틱에 `compute_vantage_pose()` 배정 | `0.70~1.50 m` 거리에서 직선 가림 없는 안전 시점을 찾아 비전 재확인을 우선 수행한다 |
| BT 전역 복구 | [replan_2hz_smooth.xml:L57-L76](../ros2_ws/src/trace_bringup/config/replan_2hz_smooth.xml#L57-L76) | `RoundRobin`으로 코스트맵 초기화 → `Spin(1.57 rad)` → `Wait(5.0 s)` → `BackUp(0.30 m)` 순환 | `GoalUpdated`가 들어오면 `ReactiveFallback`이 복구 동작을 즉시 끊고 새 목표를 실행한다 |

---

## 5. 코드를 읽으며 확인된 특이점과 불변조건

1. **주석과 실제 설정의 불일치:** [nav2_topdown.rviz:L104](../ros2_ws/src/trace_bringup/config/nav2_topdown.rviz#L104), [L131](../ros2_ws/src/trace_bringup/config/nav2_topdown.rviz#L131) 기존 주석에는 `"기본 비활성"`이라고 적혀 있었으나 실제 값은 `Enabled: true`, `Value: true`다. *(2027-01-02 주석 보강 커밋 `1e6126f`에서 정정 완료.)*
2. **의도된 무잠금 콜백:** `_on_odom()`([coverage_node.py:L390-L397](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L390-L397))은 `_lock` 없이 `track.vx`, `track.wz`를 덮어쓴다. 두 값이 잠깐 다른 메시지 쌍이 될 수는 있지만 블러 필터 판정 용도라 락 경합을 피하는 선택이다.
3. **`update_costmap()`이 분모를 바꾸지 않는 이유:** [coverage_grid.py:L528-L558](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L528-L558)은 동적 장애물이 생겨도 `coverable_cells`를 다시 계산하지 않는다. 임시 장애물로 커버리지율 분모가 줄어 완료율이 인위적으로 뛰는 현상을 막는다.
4. **방문 기록 자동 재개방:** 동적 장애물이 치워지면(`unblocked`) 그 셀을 시야에 두던 `_visited_viewpoints` 항목을 지워([coverage_grid.py:L551-L556](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L551-L556)) 가려졌던 구역을 다시 볼 수 있게 한다.
5. **핵심 불변조건:** `CoverageNode`에서 `track.state == 'IDLE'`이면 `goal`과 `goal_handle`은 항상 `None`이다. 모든 목표 폐기 경로(`_cancel_robot`, `_send_goal`, `SENDING` 타임아웃)는 `track.seq`를 증가시켜 과거 콜백을 차단한다.

---

## 6. 셀프 체크 (반사실 질문 5개)

답을 바로 보기 전에 먼저 머릿속으로 예측해 본 뒤 펼쳐 확인하세요.

1. `robot_nav_stack.launch.py`의 `_build_nav2_include()`([L182-L188](../ros2_ws/src/trace_bringup/launch/robot_nav_stack.launch.py#L182-L188))에서 `nav2_container` 노드의 `parameters=[configured_params]`를 지우고 `IncludeLaunchDescription`의 `params_file`만 남기면 어떤 일이 생길까?
2. `wait_initial_pose.py`([L531](../ros2_ws/src/trace_bringup/scripts/wait_initial_pose.py#L531))에서 `count_subscribers(node.topic_name) < 2`를 `< 1`로 바꾸면 어떤 문제가 생길까?
3. `coverage_node.py`의 `_on_goal_response()`([L557-L561](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L557-L561))에서 `if seq != track.seq:` 분기 안의 `goal_handle.cancel_goal_async()` 한 줄을 지우면 어떤 시나리오에서 사고가 날까?
4. `coverage_grid.py`([L19](../ros2_ws/src/trace_navigation/trace_navigation/coverage_grid.py#L19))의 `COSTMAP_LETHAL_MIN = 100`을 `99`(팽창 최대 비용 포함)로 낮추면 좁은 문턱에서 어떤 변화가 생길까?
5. `coverage_node.py`([L645-L648](../ros2_ws/src/trace_navigation/trace_navigation/coverage_node.py#L645-L648))에서 두절 시 `_cancel_robot(track, keep_zone_lock=True)`의 `keep_zone_lock`을 `False`로 바꾸면 어떤 위험이 생길까?

<details>
<summary>정답 및 근거 코드 보기</summary>

1. 합성 컴포넌트 노드가 네임스페이스 키(`/robot1/...`)가 붙은 설정을 받지 못해 `local_costmap` 등 내부 플러그인이 기본값(`obstacle_layer` 등)으로 후퇴한다.
2. `InitialPoseWaiter` 자신이 `/robot1/initialpose`를 이미 구독 중이므로 `count_subscribers()`는 AMCL이 없어도 항상 `1`이다. `< 1`로 바꾸면 AMCL 준비 전에 대기 루프를 통과해 `initialpose`가 유실된다.
3. `stop` 명령이나 `SENDING` 10초 타임아웃으로 로컬 상태는 이미 `IDLE`로 돌아갔는데, 공유기 지연으로 뒤늦게 수락된 이전 목표를 취소하지 못해 로봇이 혼자 움직이는 유령 주행이 발생한다.
4. `global_costmap`의 벽 팽창 띠(`99`)까지 장애물로 취급된 뒤, `CoverageGrid`가 다시 `min_clearance_m(0.40 m)`를 적용해 이중 팽창이 일어나며 문턱이 막힌 것으로 판정될 수 있다.
5. 위치 정합을 잃은 채 방 안에 멈춰 있는 로봇이 `locked_zone` 잠금을 풀어 버리므로, 다른 정상 로봇이 같은 방에 신규 목표를 배정받아 진입하다가 멈춘 로봇과 충돌할 위험이 생긴다.

</details>
