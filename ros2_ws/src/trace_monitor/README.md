# `trace_monitor`

- **담당 파트:** 파트 3 (3명)
- **대응 노드 / 모듈:** `/trace_health_monitor_node` (`MOD-05`)
- **역할:** 로봇별 위치(`RobotPose`)·비전 추론 생존(`PerceptionStatus`)·통신 타임아웃 및 AMCL 공분산 이상을 단일 기준으로 감시해 로봇별 및 시스템 전체(`robot_id=""`) 건전성 상태 발행
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/robot_pose` (`RobotPose.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz)
  - Publish: `/system/health_status` (`SystemHealth.msg`, `RELIABLE`, `TRANSIENT_LOCAL`)
- **담당자 자율 영역:** 공분산 이상 판정 방식, 추가 진단 항목 확장
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
