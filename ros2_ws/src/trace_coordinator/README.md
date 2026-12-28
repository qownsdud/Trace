# `trace_coordinator`

- **담당 파트:** 파트 3 (3명)
- **대응 노드 / 모듈:** `/trace_coordinator_node` (`MOD-02`)
- **역할:** 미션·로봇 이중 FSM **단일 SSOT(Single Writer)**, 2대 로봇 구역·웨이포인트 분배(`ZoneAllocator`), 동시 팝업 차단, `rejected_poses` 관리, 대칭 역할 전환(`RoleSwitcher`), 시연·오류 로그 기록
- **ROS 2 인터페이스:**
  - Subscribe: `/trace/candidate_event`, `/trace/system_health`, `/robot{1,2}/amcl_pose`
  - Publish: `/trace/mission_status` (`TransientLocal`, `KeepLast(1)`)
  - Service Server: `/trace/start_mission`, `/trace/submit_decision`, `/trace/control_mission`
  - Service Client: `/trace/set_detection_mode`, `/trace/normalize_prompt`
  - Action Client: `/trace/navigate_robot`
- **담당자 자율 영역:** FSM 구현 방식, 비동기 executor 구성, 로그 직렬화 포맷
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
