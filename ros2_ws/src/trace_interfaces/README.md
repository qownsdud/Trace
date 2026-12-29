# `trace_interfaces`

- **담당 파트:** 파트 3 (공통 계약, PR 리뷰·머지 관리)
- **역할:** TRACE 노드 간 ROS 2 커스텀 `msg` / `srv` / `action` 단일 원본 계약 정의 (12종 + 표준 `/robot{1,2}/amcl_pose`)
- **인터페이스 목록:**
  - `msg/` (4종): `DetectionEvent.msg`, `GuardAlert.msg`, `SystemHealth.msg`, `MissionUiState.msg`
  - `srv/` (6종): `SubmitLostItem.srv`, `ConfirmCandidate.srv`, `ConfirmDeparture.srv`, `SetPerceptionMode.srv`, `NavControl.srv`, `ValidatePath.srv`
  - `action/` (2종): `ExecuteRoute.action`, `SearchDb.action`
- **표준 토픽 사용:** 로봇 위치·방향은 별도 커스텀 메시지 없이 Nav2/AMCL 표준 `/robot{1,2}/amcl_pose` (`geometry_msgs/PoseWithCovarianceStamped`)를 직접 구독합니다.
- **빌드 방법:**
  ```bash
  cd Trace/ros2_ws
  colcon build --packages-select trace_interfaces
  source install/setup.bash
  ros2 interface package trace_interfaces
  ```
- **참고:** 필드 변경 시 영향받는 모든 파트(주행·비전·관제/UI)와 협의 후 반영합니다.
