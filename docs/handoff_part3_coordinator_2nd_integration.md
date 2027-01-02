> **AI 에이전트 투입 안내:** 이 문서 전체를 Part 3(`trace_coordinator`, `trace_ui`, `trace_fakes`, `trace_interfaces`) 담당 AI 에이전트에게 그대로 입력해 코드를 전환하세요.
> 사람도 바로 이해할 수 있도록 변경 전·후 인터페이스, 복사해 쓸 수 있는 코드 스니펫, 실물 주의사항을 함께 정리했습니다.

# Part 1 → Part 3 연동 변경 전달서 (2차 통합 · Direct-Nav2 전환)

- **작성 기준:** 2026-12-31, Part 1(`trace_navigation`, `trace_bringup`) Direct-Nav2 극한 최적화 반영본
- **2027-01-02 반영 상태 (`integration/direct-amr`):** `trace_coordinator` 3모듈 전환 및 1대(`T1~T4`)·2대(`D1~D4`) 실물 `hybrid` 검증 완료([종합 기록](./direct_nav2_integration_report_20270102.md)). `trace_fakes/fake_navigation_node.py` 전환과 `trace_interfaces` 구형 4종 정리는 대기 중입니다.
- **핵심 변경 한 줄 요약:** 커스텀 주행 래퍼·위치 브리지(`trace_navigation_node`, `ExecuteRoute`, `NavControl`, `RobotPose`, `ValidatePath`)를 **전면 폐기**하고, **순정 Nav2·AMCL 표준 인터페이스** + **단일 동적 탐색 노드(`coverage_search_node`)** 구조로 전환했습니다.

---

## 1. 폐기된 인터페이스 및 파일 (Part 3에서 제거·교체 대상)

| 폐기 항목 | 대체 수단 | 비고 |
| :--- | :--- | :--- |
| `ExecuteRoute.action` (`/{ns}/execute_route`) | 순정 `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) + `/coverage/command` | `trace_interfaces/action/ExecuteRoute.action` 삭제 권장 |
| `NavControl.srv` (`/{ns}/nav_control`) | `navigate_to_pose` Goal 취소(`cancel_goal_async`) + `/coverage/command` (`pause`/`stop`/`resume`) | `trace_interfaces/srv/NavControl.srv` 삭제 권장 |
| `RobotPose.msg` (`/{ns}/robot_pose`) | `/{ns}/amcl_pose` (`RELIABLE + TRANSIENT_LOCAL`) + 로봇별 `/{ns}/tf`, `/{ns}/tf_static` | `trace_interfaces/msg/RobotPose.msg` 삭제 권장 |
| `ValidatePath.srv` (`/navigation/validate_path`) | UI/관제 자체 지도 검사 또는 Nav2 `IsPathValid` | `trace_interfaces/srv/ValidatePath.srv` 삭제 권장 |
| `robots_bringup.launch.py` / `trace_navigation_node` | 로봇 PC는 `ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot{1,2}` 1줄만 실행 (선택: `auto_undock:=true auto_initial_pose:=true`, 내부는 단일 컨테이너 2개로 기동하며 외부 인터페이스 변경 없음) | PC A/B에 커스텀 파이썬 노드 **0개** |
| `trace_navigation.{nav_client_wrapper,route_executor,pose_bridge}` | `trace_fakes` 내부에서 더 이상 `import` 불가 | 아래 5절대로 `trace_fakes` 전환 |

---

## 2. Part 1이 유지하는 최종 인터페이스 (100% 표준 메시지)

`trace_navigation`은 이제 **`trace_interfaces`에 의존하지 않으며** 생산 코드가 2개 파일뿐입니다.

- **로봇 PC (PC A `/robot1`, PC B `/robot2`):** 순정 Nav2 스택만 기동
  - `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
  - `/{ns}/amcl_pose` (`geometry_msgs/PoseWithCovarianceStamped`, `RELIABLE + TRANSIENT_LOCAL`)
  - `/{ns}/tf` (`tf2_msgs/TFMessage`, `VOLATILE`, depth 100), `/{ns}/tf_static` (`TRANSIENT_LOCAL`, depth 100)
  - `/{ns}/map`, `/{ns}/global_costmap/costmap` (`nav_msgs/OccupancyGrid`, `RELIABLE + TRANSIENT_LOCAL`)
  - `/{ns}/odom` (`nav_msgs/Odometry`, `BEST_EFFORT`)
- **동적 바닥 탐색 노드 (관제 PC에서 1개 실행):**
  ```bash
  ros2 run trace_navigation coverage_search_node --ros-args \
    --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml \
    -p auto_start:=false
  ```
  - **명령 구독 `/coverage/command` (`std_msgs/String`, JSON):**
    - 탐색 시작: `{"cmd": "start", "priority_zones": ["zone_a", "zone_b"], "reset": true}`
    - 일시정지 / 즉시 중단: `{"cmd": "pause"}` / `{"cmd": "stop"}` (전 로봇 `navigate_to_pose` 즉시 취소)
    - 재개: `{"cmd": "resume"}`
    - 우선순위 변경: `{"cmd": "set_priority", "zones": ["zone_c"], "preempt": true}`
    - 구역 초기화: `{"cmd": "reset", "zones": ["zone_b"]}` (`zones` 생략 시 전체)
  - **긴급 스팟 확인 구독:** `/coverage/inspect_point` 또는 `/clicked_point` (`geometry_msgs/PointStamped`)
  - **상태 발행 `/navigation/coverage_status` (`std_msgs/String`, JSON, 1 Hz):**
    ```json
    {
      "paused": false,
      "grid_ready": true,
      "completed": false,
      "overall_ratio": 0.642,
      "zones": { "zone_a": { "total_cells": 64, "visible_cells": 60, "seen_cells": 45, "ratio": 0.75, "allow_multi_robot": false } },
      "priority_zones": ["zone_a", "zone_b"],
      "completed_goals": 5,
      "completed_inspects": 0,
      "failed_inspects": 0,
      "pending_inspects": 0,
      "robots": {
        "robot1": { "state": "MOVING", "localized": true, "pose": [-2.1, 3.8, 1.5], "goal": [-2.0, 4.1, -2.9, "zone_a"], "locked_zone": "zone_a", "is_inspect": false }
      }
    }
    ```
  - **시각화 지도 발행 `/navigation/coverage_map` (`nav_msgs/OccupancyGrid`, `RELIABLE + TRANSIENT_LOCAL`, 1 Hz):** 벽/미지 `-1`, 미탐색 `0`, 예약 `50`, 완료 `100`

*(선택 대안: `coverage_search_node`를 따로 띄우지 않고 관제 안에서 `from trace_navigation.coverage_grid import CoverageGrid`를 직접 `import`해 `select_next_batch(..., batch_size=1)`로 다음 좌표 `(x, y, yaw, zone_id)`만 받아 `navigate_to_pose`로 직접 보내는 방식도 가능합니다.)*

---

## 3. `trace_coordinator` 수정 지침

### 3-1. 위치·정합 감시 (`FC-01 READY`) — `RobotPose` 대체 스니펫

실물 TurtleBot 4는 전역 `/tf`가 아니라 **`/robot1/tf`, `/robot2/tf`를 분리 사용**하며, `amcl_pose`는 정지 중 새 메시지를 보내지 않습니다. 또한 AMCL은 `map -> odom` TF를 **약 `+1.0초` 미래 타임스탬프**로 발행하므로 `tf_age >= -2.0` 하한을 반드시 지켜야 합니다.

```python
import math
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
import tf2_ros
from tf_transformations import euler_from_quaternion

latched_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
tf_qos = QoSProfile(depth=100, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
tf_static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)

# 로봇별 독립 버퍼 구성
buf = tf2_ros.Buffer()
node.create_subscription(TFMessage, f'/{ns}/tf', lambda m: [buf.set_transform(t, ns) for t in m.transforms], tf_qos)
node.create_subscription(TFMessage, f'/{ns}/tf_static', lambda m: [buf.set_transform_static(t, ns) for t in m.transforms], tf_static_qos)

amcl_state = {'has': False, 'cov': -1.0}
def on_amcl(msg: PoseWithCovarianceStamped):
    cx, cy = float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
    if math.isfinite(cx) and math.isfinite(cy):
        amcl_state['has'] = True
        amcl_state['cov'] = max(cx, cy)
node.create_subscription(PoseWithCovarianceStamped, f'/{ns}/amcl_pose', on_amcl, latched_qos)

# 주기 조회 (10 Hz 권장)
def lookup_pose(now_sec: float, tf_stale_sec: float = 5.0, max_cov: float = 0.5):
    try:
        tr = buf.lookup_transform('map', 'base_link', Time())
    except Exception:
        return None, False
    stamp = tr.header.stamp
    tf_age = now_sec - (stamp.sec + stamp.nanosec * 1e-9)
    localized = (-2.0 <= tf_age <= tf_stale_sec) and amcl_state['has'] and (0.0 <= amcl_state['cov'] <= max_cov)
    q = tr.transform.rotation
    yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
    return (tr.transform.translation.x, tr.transform.translation.y, yaw), localized
```

### 3-2. 탐색(`SEARCHING`) 흐름
1. 신고 접수 → `/coverage/command`에 `{"cmd": "start", "priority_zones": selected_zones, "reset": true}` 발행.
2. `/navigation/coverage_status` 구독:
   - `status["completed"] == True`이면 **전 구역 탐색 완료(미발견)**로 전환.
3. 후보 발견(`DetectionEvent`) 시:
   - `/coverage/command`에 `{"cmd": "pause"}` 발행해 두 로봇을 일시 정지(`WAITING_USER_CONFIRM`)합니다.
   - 후보 거절 시 `{"cmd": "resume"}` 발행해 중단 지점부터 재탐색합니다.
   - 후보 수락 또는 미션 중단(`CMD_ABORT`) 시 `{"cmd": "stop"}`(`stop_coverage_then()`) 발행 후 안내·복귀 목표로 전환합니다.

### 3-3. 안내(`GUIDE_PICKUP`, `GUIDE_ESCORT`) 및 도크 복귀(`RETURN_DOCK`) — `NavigateToPose` 직접 호출
- 목표 좌표는 기존과 동일하게 `ros2_ws/src/trace_bringup/config/zones.yaml`을 읽습니다:
  - 이용객 대기 지점: `user_wait_zones[0].pose` (`wait_desk`: `(-0.660, -0.583, 0.0)`)
  - 구역별 안전 도착 지점: `zones[].safe_arrival_pose`
  - 도크 앞 복귀 지점: `dock_approach_poses[]`
- **반드시 지켜야 할 취소 안전 규칙(공유기 지연 대비):**
  - `send_goal_async` 호출 시 세대 번호(`seq`)를 증가시키고, 수락 콜백에서 `seq != current_seq`이면 뒤늦게 수락된 `goal_handle.cancel_goal_async()`를 즉시 호출해 로봇이 혼자 움직이지 않도록 차단합니다.
  - 중단(`STOP`)·비상정지 시 `goal_handle.cancel_goal_async()` 요청 후 `STATUS_CANCELED` 또는 `odom` 정지 수렴까지 확인합니다.

---

## 4. `trace_ui` 실제 구조 및 확장 지침

- `trace_ui/backend/ros_bridge.py`(`ROSBridge`)는 로봇 토픽(`/robot{1,2}/robot_pose`, `/robot{1,2}/execute_route`)을 직접 구독하지 않고 이미 `/mission/ui_state`, `/system/health_status` 구독과 `/ui/*` 서비스 4종 호출만 사용합니다.
- 따라서 기존 미션 접수·후보 확인·제어 흐름은 관제의 `MissionUiState` 변환을 통해 그대로 동작합니다.
- 2차 통합 확장 시에는 대기열·단계별 진행 표시용 `/mission/queue_status` 구독 및 `/ui/search_plan`(또는 `/ui/zone_order`) 발행 합의, 선택 사항인 `/navigation/coverage_map` 지도 오버레이를 반영합니다.
- `trace_storage`(DB)와 `trace_interfaces` IDL 14종은 변경 0건(무영향)입니다.

---

## 5. `trace_fakes` 수정 지침

현재 `trace_fakes/trace_fakes/fake_navigation_node.py`는 삭제된 `trace_navigation.{nav_client_wrapper,pose_bridge,route_executor}`를 `import`하고 있습니다. 아래처럼 순정 Nav2 모의 노드로 교체하세요:
- `trace_navigation` import 및 `package.xml`의 `<exec_depend>trace_navigation</exec_depend>` 제거.
- 로봇별 `/{ns}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose` `ActionServer`)만 제공(취소 즉시 `canceled()`).
- 이동 중·정지 중 `/{ns}/tf`(`map->odom`, `odom->base_link`), `/{ns}/amcl_pose`(`RELIABLE + TRANSIENT_LOCAL`, 공분산 `0.05`), 생존 감지용 `/{ns}/odom`(`BEST_EFFORT`, 정지·도킹 중 상시 발행)을 발행.
- 참고 구현: `ros2_ws/src/trace_navigation/test/test_coverage_grid.py` 안의 `_MinimalNav2Harness`를 그대로 복사·확장하면 됩니다.

---

## 6. 통합 점검 체크리스트

- [ ] `trace_interfaces`: `ExecuteRoute.action`, `NavControl.srv`, `RobotPose.msg`, `ValidatePath.srv` 사용처 0건 확인 후 정리
- [ ] `trace_coordinator`: `amcl_pose` + 로봇별 `tf` 기반 `FC-01 READY`, `/coverage/command` `start`/`stop`/`resume`, `NavigateToPose` 안내·복귀 + 취소 `seq` 가드
- [ ] `trace_ui`: `amcl_pose`/`tf` 전환 + `zone_at()` 단일 사용 + `/navigation/coverage_status` 표시
- [ ] `trace_fakes`: 순정 `NavigateToPose` + `amcl_pose` + `tf` 모의 노드로 교체 및 테스트 통과
- [ ] `ros2_ws` 전체 클린 빌드 + `hybrid` 실물 2대 연동 E2E 재검증

---

## 부록. 미병합 브랜치(`origin/integration/local-trace-with-ui`, `51b46eb`) 전환 위치 (2027-01-02 실사)

커스텀 `robot_pose` 폐기와 표준 `amcl_pose`·`tf`·`odom` 직결 전환은 강사님 피드백을 반영한 방향입니다. `main`에는 아직 없는 `trace_monitor`와 확장 `trace_ui`가 `origin/integration/local-trace-with-ui`(`51b46eb`)에 들어 있으므로 해당 브랜치 기준 전환 위치를 정리합니다.

- `trace_monitor` (약 25줄): `ros2_ws/src/trace_monitor/trace_monitor/health_evaluator.py`는 메시지 비의존이라 수정하지 않습니다. `health_monitor_node.py`(`L31`, `L149-155`, `L183-196`)의 `/{robot_id}/robot_pose` 단일 구독만 `/{robot_id}/amcl_pose`(`RELIABLE + TRANSIENT_LOCAL`, 정합·공분산 캐시)와 `/{robot_id}/odom`(`BEST_EFFORT`, 상시 생존 시각 갱신) 2개 구독으로 분리해 `_evaluator.update_robot_pose(...)`에 전달합니다.
- `trace_ui` (약 20줄): `ros2_ws/src/trace_ui/backend/contract.py`(`L24`, `L29-30`)와 `ros_bridge.py`(`L20-21`, `L55-61`, `L143-147`)에서 `pose` 토픽을 `/{ns}/amcl_pose`(`PoseWithCovarianceStamped`)로 바꾸고 `pose_value()`에서 `cov = max(covariance[0], covariance[7])`, `is_localized = (0.0 <= cov <= 0.5)`, `zone_id`는 기존 `config/zone_areas.yaml`의 `zone_at(x, y)`로 계산합니다. 읽기 전용 `nav_feedback`·`nav_status`는 `/{ns}/navigate_to_pose/_action/status` 및 `/navigation/coverage_status`로 대체할 수 있습니다(미전환 시에도 `trace_interfaces`에 `ExecuteRoute.action`이 존치되어 import 오류 없음).
- `tools/integration/integration_harness.py`: `robot_pose`·`execute_route`·`nav_control` 기반 시나리오는 전환 일정에 맞춰 갱신합니다. 전체 `main` vs 미병합 브랜치 대조 표는 [part1_optimization_migration_guide.md](./part1_optimization_migration_guide.md) 부록 A 참고.
