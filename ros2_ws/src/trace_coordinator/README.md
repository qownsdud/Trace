# `trace_coordinator`

- **담당 파트:** 파트 3 (3명)
- **대응 노드 / 모듈:** `/trace_coordinator_node` (`MOD-02`)
- **역할:** 1시간 정기 순찰 스케줄러 + 단일 분실물(1개) 미션·로봇 FSM **단일 SSOT**, R1·R2 비겹침 구역 분배, 후보 확인 시 중앙 정지(`PAUSE`) 일원화, `rejected_points` 관리, 물건 기준점 `(X, Y)` 기반 대칭 역할 전환(`GUARD`/`GUIDE`), 관측·미해결 DB 관리
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/perception/detections` (`DetectionEvent`), `/robot{1,2}/perception/guard_alert` (`GuardAlert`), `/robot{1,2}/perception/status` (`PerceptionStatus`), `/system/health_status` (`SystemHealth`), `/robot{1,2}/robot_pose` (`RobotPose`)
  - Publish: `/mission/ui_state` (`MissionUiState.msg`, `TransientLocal`)
  - Service Server: `/ui/submit_request` (`SubmitLostItem`), `/ui/confirm_candidate` (`ConfirmCandidate`), `/ui/confirm_departure` (`ConfirmDeparture`), `/ui/control_mission` (`ControlMission`)
  - Service Client: `/robot{1,2}/set_perception_mode` (`SetPerceptionMode`), `/robot{1,2}/nav_control` (`NavControl`), `/navigation/validate_path` (`ValidatePath`)
  - Action Client: `/robot{1,2}/execute_route` (`ExecuteRoute`, `TASK_RETURN_DOCK=5` 포함) *(과거 순찰/습득물 조회는 로컬 SQLite DB 직접 조회)*
- **담당자 자율 영역:** FSM 구현 방식, 비동기 executor 구성, 로그 직렬화 포맷
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
