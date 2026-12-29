# `trace_interfaces`

- **담당 파트:** 파트 3 (공통 계약, PR 리뷰·머지 관리)
- **역할:** TRACE 노드 간 ROS 2 커스텀 `msg` / `srv` / `action` 단일 원본 계약 정의 (13종)
- **인터페이스 목록:**
  - `msg/` (5종): `RobotPose.msg`, `DetectionEvent.msg`, `GuardAlert.msg`, `SystemHealth.msg`, `MissionUiState.msg`
  - `srv/` (6종): `SubmitLostItem.srv`, `ConfirmCandidate.srv`, `ConfirmDeparture.srv`, `SetPerceptionMode.srv`, `NavControl.srv`, `ValidatePath.srv`
  - `action/` (2종): `ExecuteRoute.action`, `SearchDb.action`
- **로봇 위치 전달 방식 (`RobotPose.msg`):** `/amcl_pose`는 정지 시 갱신이 멈추고 `/odom` 단독은 공통 지도(`map`)와 어긋나므로, 주행 노드가 **AMCL 보정(`map->odom`) + 실시간 Odom(`odom->base_link`)이 결합된 `TF(map->base_link)`** 를 10~20Hz로 읽어 `/robot1/robot_pose`, `/robot2/robot_pose`로 발행합니다.
- **빌드 방법:**
  ```bash
  cd Trace/ros2_ws
  colcon build --packages-select trace_interfaces
  source install/setup.bash
  ros2 interface package trace_interfaces
  ```
- **참고:** 필드 변경 시 영향받는 모든 파트(주행·비전·관제/UI)와 협의 후 반영합니다.
