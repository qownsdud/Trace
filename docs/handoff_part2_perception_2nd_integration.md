> **AI 에이전트 투입 안내:** 이 문서 전체를 Part 2(`trace_perception`) 담당 AI 에이전트에게 그대로 입력해 로봇 위치 구독 및 탐색 정합 규약을 전환하세요.
> 사람도 바로 이해할 수 있도록 변경 이유, 복사해 쓸 수 있는 코드 스니펫, 수치 기준을 간결히 정리했습니다.

# Part 1 → Part 2 연동 변경 전달서 (2차 통합 · Direct-Nav2 전환)

- **작성 기준:** 2026-12-31, Part 1(`trace_navigation`, `trace_bringup`) Direct-Nav2 극한 최적화 반영본
- **핵심 변경 한 줄 요약:** 커스텀 `/{ns}/robot_pose`(`RobotPose.msg`) 발행기(`PoseBridge`)가 **완전 폐기**됐습니다. Part 2는 이제 로봇별 **순정 `/{ns}/amcl_pose` + `/{ns}/tf`**를 직접 구독합니다.

---

## 1. 폐기 및 대체 인터페이스

| 기존 (폐기) | 변경 (표준) | QoS 주의사항 |
| :--- | :--- | :--- |
| `/{ns}/robot_pose` (`trace_interfaces/msg/RobotPose`, 15 Hz) | `/{ns}/amcl_pose` (`geometry_msgs/PoseWithCovarianceStamped`) | `RELIABLE` + `TRANSIENT_LOCAL` (`depth=1`) — 정지 중 새 메시지가 안 오므로 필수 |
| (동일) | `/{ns}/tf` (`tf2_msgs/TFMessage`), `/{ns}/tf_static` (`tf2_msgs/TFMessage`) | `/tf`: `VOLATILE`, `depth=100` / `/tf_static`: `TRANSIENT_LOCAL`, `depth=100` |
| `zone_id` (1.2 m 원형 추정) | 필요 시 `zones.yaml` 또는 UI `zone_at()` 다각형 판정 | 비전 3D 위치 추정은 `map` 좌표 `(x, y)`만 있으면 충분 |

- **장점:** 기존 15 Hz 비동기 `RobotPose` 토픽을 기다리지 않고, **카메라 이미지 타임스탬프에 맞춘 `tf_buffer.lookup_transform('map', 'base_link', stamp)`**이 가능해져 Depth 3D 역투영 정밀도가 올라갑니다.
- **실물 로봇 주의 2가지:**
  1. 전역 `/tf`가 아니라 로봇 네임스페이스별 **`/robot1/tf`, `/robot1/tf_static`, `/robot2/tf`, `/robot2/tf_static`**이 분리돼 있습니다. 따라서 기본 `tf2_ros.TransformListener` 대신 로봇별 독립 `tf2_ros.Buffer`에 직접 주입하세요.
  2. 실물 AMCL은 `map -> odom` TF를 **약 `+1.0초` 미래 타임스탬프**로 발행합니다. 신선도 검사 시 `tf_age = now_sec - tf_stamp_sec`의 하한을 **`-2.0초`**로 두어야 정상 프레임을 미정합으로 버리지 않습니다.

---

## 2. 그대로 복사해 쓰는 위치·정합 구독 스니펫

```python
import math
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
import tf2_ros
from tf_transformations import euler_from_quaternion

amcl_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
tf_qos = QoSProfile(depth=100, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
tf_static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)

buf = tf2_ros.Buffer()
node.create_subscription(TFMessage, f'/{ns}/tf', lambda m: [buf.set_transform(t, ns) for t in m.transforms], tf_qos)
node.create_subscription(TFMessage, f'/{ns}/tf_static', lambda m: [buf.set_transform_static(t, ns) for t in m.transforms], tf_static_qos)

amcl_state = {'has': False, 'cov': -1.0}
def on_amcl(msg: PoseWithCovarianceStamped):
    cx, cy = float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
    if math.isfinite(cx) and math.isfinite(cy):
        amcl_state['has'] = True
        amcl_state['cov'] = max(cx, cy)
node.create_subscription(PoseWithCovarianceStamped, f'/{ns}/amcl_pose', on_amcl, amcl_qos)

def get_robot_pose(now_sec: float, tf_stale_sec: float = 5.0, max_cov: float = 0.5):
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

*(시각 동기화가 필요한 경우 `Time()` 대신 이미지 `header.stamp`를 넣고, 실패 시 `Time()` 최신 TF로 폴백하세요.)*

---

## 3. Part 1 커버리지 탐색(`coverage_search_node`) 물리 정합 파라미터

`ros2_ws/src/trace_bringup/config/coverage_params.yaml` 기준 수치입니다. 비전 탐지/후보 확정 임계값과 반드시 맞춰 주세요.

| 항목 | 현재 값 | 비전 연동 의미 |
| :--- | :---: | :--- |
| `camera_fov_deg` | `60.0°` | 탐색 시점이 바닥을 정면으로 조준하는 유효 수평 화각 |
| `camera_min_range_m` ~ `camera_max_range_m` | `0.70 ~ 1.60 m` | 소형 분실물 안정 탐지 거리 창 (`0.70 m` 미만은 탐색 완료 처리 제외) |
| `required_seen_sec` / `dwell_sec` | `1.5 s` | 각 탐색 시점 도착 후 정지 관찰 시간 (`3 fps` 기준 약 5프레임 확보) |
| `max_linear_vel_mps` / `max_angular_vel_radps` | `0.30 m/s` / `0.60 rad/s` | 이 속도를 넘는 이동/회전 프레임은 탐색 누적에서 제외(모션 블러 방지) |

- **선택 연동(저신뢰 후보 근접 재확인):** 애매한 후보 좌표를 `/coverage/inspect_point` (`geometry_msgs/PointStamped`, `frame_id: 'map'`)로 발행하면, `coverage_search_node`가 장애물 밖 안전 거리(`0.70~1.50 m`)의 관측 시점을 자동 계산해 가까운 로봇을 선점 이동시킵니다.

---

## 4. 통합 점검 체크리스트

- [ ] `trace_perception`에서 `RobotPose` import 및 `/{ns}/robot_pose` 구독 완전 제거
- [ ] `/{ns}/amcl_pose`(`TRANSIENT_LOCAL`) + 로봇별 `/{ns}/tf`, `/{ns}/tf_static` 버퍼 적용 및 `-2.0 <= tf_age` 하한 확인
- [ ] 정지 관찰 `1.5 s`(3 fps ≈ 5프레임) 안에 후보 확정(`N=5, K=3`)이 동작하는지 검증
- [ ] (선택) 저신뢰 후보 재확인 시 `/coverage/inspect_point` 발행 테스트
- [ ] 안내 중 사람 추종 인지(강사님 피드백 우선 과제)는 Part 2 담당으로 기존 계획대로 진행

---

## 5. 2027-01-02 추가 확인: Draft PR #35 (`feat/part2-item-model`, `43c35be`) 전환 위치

`main`의 `trace_perception` 본체는 이미 `/{ns}/tf`를 쓰고 있어 수정할 파이썬 코드가 없으나, 2027-01-02에 올라온 Draft PR #35(`origin/feat/part2-item-model`, `43c35be`)에서 `OtherRobots`가 `/{robot}/robot_pose`를 새로 구독하는 코드가 확인됐다.

- 수정 대상: `ros2_ws/src/trace_perception/trace_perception/item/perception_node.py`(`L24`, `L141`) 및 `item/patrol_filter.py`(`L243-276`, `OtherRobots.update`) — 수정 규모 약 15줄.
- 전환 방식: `RobotPose` 구독을 `/{robot}/amcl_pose`(`PoseWithCovarianceStamped`, `RELIABLE + TRANSIENT_LOCAL`) 및 로봇별 `/{robot}/tf` 활용으로 교체한다.
- 정지 상태 신선도 주의: 순정 `amcl_pose`는 이동량 임계값(`0.25 m` / `0.2 rad`) 초과 시에만 발행되므로, 정지한 상대 로봇을 거를 때 `robot_pose_max_age_sec`(`0.5 s`) 검사로 누락되지 않도록 `/{robot}/tf`(`map→base_link`) 최신 변환 또는 `odom` 연동 신선도 검사를 함께 둔다.
- 전환 배경: 커스텀 `robot_pose` 래퍼 폐기 및 표준 `amcl_pose`·`tf`·`odom` 직접 활용은 강사님 피드백을 반영한 구조다. 전체 대조 표는 [part1_optimization_migration_guide.md](./part1_optimization_migration_guide.md) 부록 A 참고.
