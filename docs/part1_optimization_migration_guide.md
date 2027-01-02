# 파트 1(AMR) 최적화 전후 변경사항 및 타 파트 전환 가이드

최적화본(`feat/part1-direct-nav2-optimized`, `e5ce252`)은 현재 `main`(PR #30 `trace_perception` · PR #33 포함) 기준으로 재정렬된 Direct-Nav2 전환 브랜치다. 커스텀 주행 래퍼와 위치 브리지를 제거하고 순정 Nav2·AMCL 표준 인터페이스와 단일 탐색 노드(`coverage_search_node`)로 단순화했다. 2027-01-02에는 로봇 PC 브링업(`robot_nav_stack.launch.py`)을 단일 컨테이너(`use_composition=True`)로 개선하고, `trace_coordinator` Direct-Nav2 통합본(`integration/direct-amr`)까지 1·2대 실물 `hybrid` 검증을 마쳤다.

> **타 파트 영향 없음 확인:** 2027-01-02에 적용한 `localization_container` + `nav2_container`(`use_composition=True`), `auto_undock`, LiDAR 스캔 정합 보정은 **로봇 PC 내부 프로세스 구성과 기동 절차 개선**일 뿐이다. 타 파트가 연동하는 ROS 2 토픽·액션·서비스·파라미터 이름은 이전 안내와 100% 동일하다. 커스텀 `/{ns}/robot_pose` 래퍼를 폐기하고 표준 `/{ns}/amcl_pose`·`/{ns}/tf`·`/{ns}/odom`을 직접 받아 변환해 쓰는 방향은 강사님 피드백을 반영한 구조다.

## 1. 최적화 전후 변경 요약

`trace_navigation` 실행 코드는 `10모듈 / 5,562 코드줄`에서 `2모듈 / 1,512 코드줄`(`−72.8%`, 주석·공백 제외; 한 줄 한글 주석 보강 후 전체 파일 줄 수는 `coverage_grid.py` `932줄` + `coverage_node.py` `795줄`)로 줄었다. 제어·통신 래퍼 계층은 `4,732줄`에서 `684줄`(`−85.5%`)로 축소됐고, 로봇 PC(`/robot1`, `/robot2`)에 상주하던 커스텀 파이썬 노드는 0개가 됐다. 로봇 PC 스택 프로세스도 Localization 3개 + Nav2 11개(총 14개)에서 공식 컨테이너 2개(`localization_container`, `nav2_container`)로 묶어 원격 Discovery 서비스 응답 타임아웃을 제거했다.

![최적화 전후 ROS 2 통신 구조 비교: 커스텀 래퍼 제거 및 Direct-Nav2 전환](diagrams/migration_01_before_after_architecture.png)
*출처: TRACE 저장소 `origin/main` vs `feat/part1-direct-nav2-optimized`(`b9cc4bb`) diff 비교*

### 폐기 및 대체 인터페이스

| 기존 (`main`) | 변경 (`feat/part1-direct-nav2-optimized`) | 영향 파트 |
| :--- | :--- | :--- |
| `/{ns}/execute_route` (`ExecuteRoute.action`) | 순정 `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) + `/coverage/command` | 관제·UI·fakes·interfaces |
| `/{ns}/nav_control` (`NavControl.srv`) | `navigate_to_pose` 취소(`cancel_goal_async`) + `/coverage/command` (`pause`/`stop`/`resume`) | 관제·interfaces |
| `/{ns}/robot_pose` (`RobotPose.msg`, 15 Hz) | 위치·정합: `/{ns}/amcl_pose` (`RELIABLE + TRANSIENT_LOCAL`) / 생존 감지(Heartbeat): `/{ns}/odom` (`BEST_EFFORT`) | 관제·모니터·UI·통합·비전 |
| `/navigation/validate_path` (`ValidatePath.srv`) | UI/관제 자체 지도 검사 또는 Nav2 `IsPathValid` | 관제·UI·interfaces |
| `robots_bringup.launch.py`, `trace_navigation_node` | 로봇 PC는 `ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot{1,2}` 1줄만 실행 (자동 언독·스캔 정합 초기 위치 옵션: `auto_undock:=true auto_initial_pose:=true`, 기본 `false` 호환) | 로봇 PC 실행 절차 |
| `trace_navigation.{nav_client_wrapper,route_executor,pose_bridge}` | 패키지에서 제거됨 (더 이상 `import` 불가) | `trace_fakes` |

### 변경 없는 항목

`nav2.yaml`, `map.pgm`, `map.yaml`과 `coverage_params.yaml`의 탐색 물리 파라미터는 `main`과 바이트 단위로 동일하다. `zones.yaml`도 타 파트가 읽는 기존 좌표 섹션(`zones`, `user_wait_zones`, `dock_approach_poses`)은 수정하지 않았으며, 자동 브링업 전용 `dock_poses`·`post_undock_poses` 섹션만 하단에 추가했다. `trace_interfaces` IDL 14종과 `trace_storage`(DB)는 변경 0건(무영향)이며, `trace_perception`을 포함한 타 파트 패키지는 건드리지 않았다.

## 2. 전 파트 공통 전환: 위치(`amcl_pose`)와 생존 감지(`odom`) 분리

기존 `/{ns}/robot_pose`(`PoseBridge`)는 15 Hz 주기 토픽이라 위치 수신과 로봇 생존(Heartbeat) 감지를 한 토픽으로 겸했다. 순정 `/{ns}/amcl_pose`는 이동량 임계값(`update_min_d` `0.25 m`, `update_min_a` `0.2 rad` ≈ `11.5°`)을 넘을 때만 발행되므로 정지·대기·도킹 중에는 새 메시지가 오지 않는다. **`amcl_pose` 미수신으로 장애를 판정하면 정상 대기 중인 로봇을 장애로 오판한다.**

또한 2027-01-02 실물 확인 결과 TurtleBot 4는 **도크 위에서 LiDAR 모터가 기본 정지 상태라 `/{ns}/scan`이 `0 Hz`**가 된다. 따라서 생존 감지(Heartbeat)에는 `/{ns}/scan`을 쓰지 말고, 정지·대기·도킹 중에도 상시 발행되는 **`/{ns}/odom`만** 사용한다.

| 역할 | 구독 토픽 및 메시지 타입 | QoS 및 갱신 특성 | 처리 방식 |
| :--- | :--- | :--- | :--- |
| 위치 `(x, y, yaw)` · 정합(`cov`) | `/{ns}/amcl_pose` (`PoseWithCovarianceStamped`) | `RELIABLE + TRANSIENT_LOCAL` (`depth=1`), 이동 임계값 초과 시 갱신 | 마지막 수신값을 메모리에 유지 (`0.0 <= cov <= 0.5` 확인) |
| 생존 감지 · 장애 타임아웃 (Heartbeat) | `/{ns}/odom` (`nav_msgs/Odometry`, **`scan` 사용 금지**) | `BEST_EFFORT` (`depth=10`), 정지·대기·도킹 중에도 상시 발행 (~20 Hz) | 마지막 수신 시각(`last_odom_sec`) 기준 타임아웃(예: `3.0 s`) 초과 시 연결 끊김 판정 |

```python
import math
import time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf_transformations import euler_from_quaternion

amcl_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
odom_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)

robot_state = {'pose': None, 'cov': -1.0, 'localized': False, 'last_odom_sec': 0.0}

def on_amcl_pose(msg: PoseWithCovarianceStamped, max_cov: float = 0.5):
    cx, cy = float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
    if not (math.isfinite(cx) and math.isfinite(cy)):
        return
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
    cov = max(cx, cy)
    robot_state['pose'] = (float(p.x), float(p.y), float(yaw))
    robot_state['cov'] = cov
    robot_state['localized'] = 0.0 <= cov <= max_cov

def on_odom(_msg: Odometry):
    robot_state['last_odom_sec'] = time.monotonic()

def is_robot_alive(timeout_sec: float = 3.0) -> bool:
    return robot_state['last_odom_sec'] > 0.0 and (time.monotonic() - robot_state['last_odom_sec']) <= timeout_sec

node.create_subscription(PoseWithCovarianceStamped, f'/{ns}/amcl_pose', on_amcl_pose, amcl_qos)
node.create_subscription(Odometry, f'/{ns}/odom', on_odom, odom_qos)
```

정지 직전 임계값 미만(`≤0.25 m`, `≤11.5°`)의 미세 이동분은 직전 `amcl_pose` 값에 머물 수 있으나, `safe_arrival_pose` 기반 안내와 Nav2 허용 오차(`0.25 m`) 기준에서는 그대로 사용할 수 있다.

## 3. 파트별 실행 지침 (삭제 · 교체 · 검증)

### 3.1 파트 2 (비전 · `trace_perception`)

현재 `main`의 `trace_perception` 파이썬 코드는 `robot_pose`를 구독하지 않고 이미 로봇별 `/{ns}/tf`·`/{ns}/tf_static`을 직접 쓰고 있다(`depth_localization/localization.py`). 따라서 `trace_perception/README.md`의 `/{ns}/robot_pose` 표기만 제거하고, 기존 3D 역투영 로직은 그대로 유지하면 된다. 별도 로봇 위치 캐시가 필요할 때만 2절의 `/{ns}/amcl_pose` 구독을 추가하고, `coverage_params.yaml`의 아래 탐색 파라미터와 탐지 조건(`N=5, K=3`)이 맞는지 확인한다.

| 파라미터 | 값 | 비전 연동 의미 |
| :--- | :---: | :--- |
| `camera_fov_deg` | `60.0°` | 탐색 시점이 조준하는 유효 수평 화각 |
| `camera_min_range_m` ~ `camera_max_range_m` | `0.70 ~ 1.60 m` | 유효 탐지 거리 창 (`0.70 m` 미만은 탐색 완료 처리 제외) |
| `required_seen_sec` / `dwell_sec` | `1.5 s` | 시점 도착 후 정지 관찰 시간 (`3 fps` 기준 약 5프레임) |
| `max_linear_vel_mps` / `max_angular_vel_radps` | `0.30 m/s` / `0.60 rad/s` | 초과 이동·회전 프레임은 탐색 누적에서 제외 |

선택 연동으로 저신뢰 후보 좌표를 `/coverage/inspect_point`(`geometry_msgs/PointStamped`, `frame_id: 'map'`)에 발행하면 `coverage_search_node`가 가까운 로봇을 안전 관측 거리(`0.70~1.50 m`)로 선점 이동시킨다.

미병합 최신 브랜치(Draft PR #35, `feat/part2-item-model`) 기준 구체 전환 위치는 하단 부록 A 참고.

### 3.2 파트 3 (관제 · `trace_coordinator`)

`integration/direct-amr` 기준으로 `trace_coordinator`는 기존 `zone_loader.py`를 삭제하고 **`coordinator_node.py` + `nav_adapter.py`(`DirectNav2Adapter`) + `mission_helpers.py` 3파일 구조**로 Direct-Nav2 전환을 마쳤다. 탐색은 관제 PC의 `coverage_search_node` 1개로 제어하고, 안내(`GUIDE_PICKUP`, `GUIDE_ESCORT`)와 도크 복귀(`RETURN_DOCK`)는 로봇별 `/{ns}/navigate_to_pose`를 직접 호출한다.

![Direct-Nav2 전환 후 미션 단계별 ROS 2 호출 흐름](diagrams/migration_02_mission_sequence_direct_nav2.png)
*출처: `feat/part1-direct-nav2-optimized` 브랜치 `coverage_node.py` 및 관제 연동 규약*

`ExecuteRoute`, `NavControl`, `RobotPose`, `ValidatePath` import와 호출·구독 코드는 제거 완료했다. 위치·정합(`/{ns}/amcl_pose`)과 생존 타임아웃(`/{ns}/odom`)은 2절 스니펫대로 분리 구독한다. 탐색 제어는 관제 PC에서 `coverage_search_node`를 띄우고 `/coverage/command` JSON과 `/navigation/coverage_status`(1 Hz, `completed == true` 시 미발견 종료)로 연동하며, **후보 발견(`DetectionEvent`) 시 `pause` 발행(`WAITING_USER_CONFIRM`) → 거절 시 `resume` → 수락 또는 중단(`CMD_ABORT`) 시 `stop`(`stop_coverage_then()`)** 흐름으로 동작한다. 추가 연동 인터페이스는 `/mission/queue_status`(JSON 발행), `/ui/search_plan`·`/ui/zone_order`(4단계 탐색 JSON 구독), `/{ns}/perception/person_track_status`(JSON 구독)다.

```bash
ros2 run trace_navigation coverage_search_node --ros-args \
  --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml \
  -p auto_start:=false
```

| 목적 | `/coverage/command` (`std_msgs/String`, JSON) |
| :--- | :--- |
| 탐색 시작 | `{"cmd": "start", "priority_zones": ["zone_a", "zone_b"], "reset": true}` |
| 일시 정지 | `{"cmd": "pause"}` |
| 즉시 중단 | `{"cmd": "stop"}` (전 로봇 `navigate_to_pose` 즉시 취소) |
| 재개 | `{"cmd": "resume"}` |
| 우선순위 변경 | `{"cmd": "set_priority", "zones": ["zone_c"], "preempt": true}` |
| 구역 초기화 | `{"cmd": "reset", "zones": ["zone_b"]}` (`zones` 생략 시 전체) |

안내와 도크 복귀는 `zones.yaml`의 `user_wait_zones[0].pose`(`wait_desk`), `zones[].safe_arrival_pose`, `dock_approach_poses[]` 좌표를 `/{ns}/navigate_to_pose`로 직접 보낸다. 공유기 지연으로 뒤늦게 수락된 목표가 로봇을 움직이지 않도록 `send_goal_async`마다 세대 번호(`seq`)를 올리고, 수락 콜백에서 `seq != current_seq`이면 즉시 `goal_handle.cancel_goal_async()`를 호출한다.

### 3.3 파트 3 (웹/UI · `trace_ui`) 및 상태 감시 (`trace_monitor`)

`trace_ui/backend/ros_bridge.py`(`ROSBridge`)는 로봇 토픽을 직접 구독하지 않고 이미 `/mission/ui_state`, `/system/health_status` 구독과 `/ui/*` 서비스 4종 호출만 사용한다. 따라서 기존 미션 접수·후보 확인·제어 흐름은 관제의 `MissionUiState` 변환을 통해 그대로 동작하며, 2차 통합 확장 시에는 대기열·단계별 진행 표시용 `/mission/queue_status` 구독과 `/ui/search_plan`(또는 `/ui/zone_order`) 발행 합의, 선택 사항인 `/navigation/coverage_map`(`nav_msgs/OccupancyGrid`, `RELIABLE + TRANSIENT_LOCAL`) 오버레이를 반영한다.

`trace_monitor`(`MOD-05`)는 `/system/health_status`의 로봇 연결·장애 판정을 `robot_pose` 대신 `/{ns}/odom` 수신 타임아웃으로 구현한다(정지·도킹 중 오판 방지).

미병합 최신 브랜치(`integration/local-trace-with-ui`) 기준 `trace_monitor`·`trace_ui` 구체 전환 위치는 하단 부록 A 참고.

### 3.4 통합 담당 (`record_run.py` · `trace_fakes` · `trace_interfaces`)

| 대상 | 수정 지침 |
| :--- | :--- |
| `experiments/tools/record_run.py` | `robot_pose` 구독을 `/{ns}/amcl_pose`, `/{ns}/odom`, `/navigation/coverage_status`로 교체 |
| `trace_fakes/fake_navigation_node.py` | 삭제된 `trace_navigation.{nav_client_wrapper,pose_bridge,route_executor}` import와 `package.xml` 의존 제거. 로봇별 `/{ns}/navigate_to_pose` `ActionServer`, `/{ns}/amcl_pose`(`TRANSIENT_LOCAL`, 공분산 `0.05`), 정지 중 상시 `/{ns}/odom`(10~20 Hz, Heartbeat 검증용), 탐색 노드 호환용 `/{ns}/tf` 발행(`test_coverage_grid.py`의 `_MinimalNav2Harness` 참고) |
| `trace_interfaces` | 전 파트 전환과 재검증이 끝난 뒤 `ExecuteRoute.action`, `NavControl.srv`, `RobotPose.msg`, `ValidatePath.srv` 4개 정의 정리 |

## 4. 파트별 전환 체크리스트 및 병합 원칙

| 파트 | 상태 및 병합 전 필수 확인 |
| :--- | :--- |
| 파트 1 (AMR) | **완료 (`e5ce252`):** 단일 컨테이너 브링업(`robot1`·`robot2`), `NAV-Q01` 6/6(평균 `0.162 m`), `NAV-Q03` 정지 `0.501 s` · 동시 주행 이격 `1.192 m` · 2대 협업 커버리지 `97.1%` 실물 확보 (상세: `part1_real_test_report_20270102.md`, 순간 이격 `0.513 m` 미달 및 미측정 항목 명시) |
| `trace_interfaces` · `trace_storage`(DB) | 변경 0건(무영향, `trace_storage` `14 passed`). `trace_interfaces` 구형 4종은 전 파트 전환 후 정리 |
| 파트 2 (비전) | `README.md` `robot_pose` 표기 정리, 기존 `/{ns}/tf` 유지(또는 `amcl_pose` 캐시), 정지 `1.5 s` 내 `N=5, K=3` 확인 (PR #35 전환 위치는 부록 A) |
| 파트 3 (관제·모니터) | **1차 전환·검증 완료 (`integration/direct-amr`):** `amcl_pose` + `odom` 분리, `coverage_search_node` 연동(`pause`/`resume`/`stop`), `navigate_to_pose` 직결 + `seq` 취소 가드 (상세: `direct_nav2_integration_report_20270102.md`) |
| 파트 3 (웹/UI) | `main` `ROSBridge`는 이미 `/mission/ui_state`·`/ui/*` 기반 동작 완료; `/mission/queue_status`·`/ui/search_plan` 확장 합의 및 선택 `/navigation/coverage_map` 오버레이 (`local-trace-with-ui` 전환 위치는 부록 A) |
| 통합·fakes | `record_run.py` 토픽 전환, `fake_navigation_node.py` `trace_navigation` 의존 제거 및 `odom` 상시 발행 |

`main` 병합은 각 파트의 전환 일정과 Heartbeat(`/{ns}/odom`) 반영이 확인된 뒤 진행한다. 일정이 촉박하면 현재 `main`(2차 탐색 적용본) 인터페이스 기준으로 통합을 진행하며, `nav2.yaml`·`map.pgm`·`map.yaml`과 기존 `zones.yaml` 주행 좌표가 동일해 2027-01-02 `NAV-Q01`·`Q02`·`Q03` 실측 데이터는 그대로 활용한다.

## 부록 A. `main` 대비 미병합 작업 브랜치별 실사 및 전환 위치 (2027-01-02 기준)

본문(1~4절)은 공식 `main`(`5ca72b9`) 기준 전환 지침이다. 2027-01-02 시점에 `main`에는 아직 병합되지 않은 작업 브랜치 2곳(`origin/feat/part2-item-model` Draft PR #35, `origin/integration/local-trace-with-ui`)에서 `robot_pose` 구독부가 새로 확인되어 아래에 전환 위치를 정리한다.

### A.1 `main` vs 미병합 브랜치 대조 표

| 패키지 / 대상 | `main` (`5ca72b9`) 상태 | 미병합 브랜치 상태 | 예상 수정 규모 |
| :--- | :--- | :--- | :--- |
| `trace_interfaces` | IDL 14종 유지 | `integration/direct-amr` 대비 변경 0건 | 0줄 (전환 후 4종 정리) |
| `trace_storage` (DB) | 독립 SQLite 모듈 | 변경 0건 (`14 passed`) | 0줄 |
| `trace_coordinator` (관제) | 구형 `ExecuteRoute` | `origin/integration/direct-amr`(`dd7e3fb`)에 전환·실물 1·2대 검증 완료 (`13 passed`, 통합 측 구형 관제본과 기준 합의 필요) | 완료 |
| `trace_perception` (비전) | `/{ns}/tf` 직접 사용 (`robot_pose` 미사용) | Draft PR #35(`origin/feat/part2-item-model`, `43c35be`)의 `OtherRobots`가 `/{robot}/robot_pose` 신규 구독 | ~15줄 |
| `trace_monitor` | 미구현 골격 (코드 0줄) | `origin/integration/local-trace-with-ui`(`51b46eb`)에 구현됨 (`health_monitor_node.py`가 `/{r}/robot_pose` 구독, `health_evaluator.py`는 메시지 비의존) | ~25줄 |
| `trace_ui` | `/mission/ui_state`·`/ui/*`만 사용 | `origin/integration/local-trace-with-ui`(`51b46eb`)의 `ros_bridge.py`가 `/{ns}/robot_pose`·`execute_route` 읽기 전용 구독 추가 | ~20줄 |
| `trace_fakes` | `fake_navigation_node.py`가 삭제된 `trace_navigation` 모듈 import | 클린 빌드 시 `ModuleNotFoundError` | 파트 1·공통에서 정리 |
| `tools/integration` | `main`에 없음 | `origin/integration/local-trace-with-ui`의 `integration_harness.py`가 `robot_pose`·`execute_route`·`nav_control` 기준 | 시나리오 갱신 대상 |

### A.2 미병합 브랜치 3곳 전환 포인트

공통 구독 스니펫과 QoS(`TRANSIENT_LOCAL` / `BEST_EFFORT`)는 본문 2절을 그대로 사용한다.

1. 비전 Draft PR #35 (`origin/feat/part2-item-model`, `43c35be`): `ros2_ws/src/trace_perception/trace_perception/item/perception_node.py`(`L24`, `L141`)와 `item/patrol_filter.py`(`L243-276`, `OtherRobots.update`)의 `RobotPose` 구독을 `/{robot}/amcl_pose`(`PoseWithCovarianceStamped`, `RELIABLE + TRANSIENT_LOCAL`) 및 로봇별 `/{robot}/tf` 활용으로 교체한다. 순정 `amcl_pose`는 이동량 임계값(`0.25 m` / `0.2 rad`) 초과 시에만 발행되므로, 정지한 상대 로봇을 거를 때 `robot_pose_max_age_sec`(`0.5 s`) 검사로 누락되지 않도록 `/{robot}/tf`(`map→base_link`) 최신 변환이나 `odom` 연동 신선도 검사를 함께 둔다.
2. 모니터 (`origin/integration/local-trace-with-ui`, `51b46eb`): `ros2_ws/src/trace_monitor/trace_monitor/health_evaluator.py`는 메시지 타입 비의존이라 수정하지 않는다. `health_monitor_node.py`(`L31`, `L149-155`, `L183-196`)의 `/{robot_id}/robot_pose` 단일 구독만 `/{robot_id}/amcl_pose`(`RELIABLE + TRANSIENT_LOCAL`, 정합·공분산 캐시)와 `/{robot_id}/odom`(`BEST_EFFORT`, 상시 생존 시각 갱신) 2개 구독으로 나눠 `_evaluator.update_robot_pose(...)`에 전달한다.
3. 웹/UI (`origin/integration/local-trace-with-ui`, `51b46eb`): `ros2_ws/src/trace_ui/backend/contract.py`(`L24`, `L29-30`)와 `ros_bridge.py`(`L20-21`, `L55-61`, `L143-147`)에서 `pose` 토픽을 `/{ns}/amcl_pose`(`PoseWithCovarianceStamped`)로 교체한다. `pose_value()`에서는 `cov = max(covariance[0], covariance[7])`, `is_localized = (0.0 <= cov <= 0.5)`로 계산하고 `zone_id`는 기존 `config/zone_areas.yaml`의 `zone_at(x, y)`로 산출한다. 읽기 전용 `nav_feedback`·`nav_status`는 `/{ns}/navigate_to_pose/_action/status` 및 `/navigation/coverage_status`로 대체할 수 있다(미전환 시에도 `trace_interfaces`에 `ExecuteRoute.action`이 남아 있어 import 오류는 없다).
