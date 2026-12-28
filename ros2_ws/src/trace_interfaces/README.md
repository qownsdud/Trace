# `trace_interfaces`

- **담당 파트:** 파트 3 (공통 계약, PR 리뷰·머지 관리)
- **역할:** TRACE 중앙 노드 간 ROS 2 커스텀 `msg` / `srv` / `action` 단일 원본 계약 정의 (10종)
- **예정 파일:**
  - `msg/`: `CandidateEvent.msg`, `RobotStatus.msg`, `MissionStatus.msg`, `SystemHealth.msg`
  - `srv/`: `NormalizePrompt.srv`, `SetDetectionMode.srv`, `StartMission.srv`, `SubmitDecision.srv`, `ControlMission.srv`
  - `action/`: `NavigateRobot.action`
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md#2-ros-2-커스텀-인터페이스-상세-스키마-trace_interfaces)
- **참고:** 필드 변경 시 영향받는 모든 파트와 협의 후 반영합니다.
