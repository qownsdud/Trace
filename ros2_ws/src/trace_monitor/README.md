# `trace_monitor`

- **담당 파트:** 파트 3 (3명)
- **대응 노드 / 모듈:** `/trace_health_monitor_node` (`MOD-05`, 실행 파일: `health_monitor_node`)
- **역할:** 로봇별 위치(`RobotPose`)·비전 추론 생존(`PerceptionStatus`)·통신 타임아웃·데이터 신선도 및 AMCL 공분산 이상을 단일 기준으로 감시해 로봇별 및 시스템 전체(`robot_id=""`) 건전성 상태를 발행한다. 직접 주행·정지 명령은 내리지 않는다.
- **ROS 2 인터페이스:**
  - Subscribe:
    - `/robot{1,2}/robot_pose` (`RobotPose.msg`, `BEST_EFFORT`, `KEEP_LAST(5)`)
    - `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, `RELIABLE`, `KEEP_LAST(5)`)
  - Publish:
    - `/system/health_status` (`SystemHealth.msg`, `RELIABLE`, `TRANSIENT_LOCAL`, `KEEP_LAST(10)`)
- **주요 기능:**
  - 로봇별 및 전체 상태 판정 (`SEVERITY_UNKNOWN` / `SEVERITY_OK` / `SEVERITY_WARN` / `SEVERITY_CRITICAL`)
  - 하트비트 타임아웃, 카메라 프레임·AI 추론 지연, AMCL 수렴/공분산 임계 초과 및 데이터 신선도 감시
  - 동일 장애 중복 이벤트 억제(`fault_since` 보존) 및 복구 안정화 시간(`recovery_stabilization_sec`) 적용
  - 장애 발생 및 복구 완료 타임스탬프 이력 기록
- **빌드 및 시험:**
  ```bash
  cd ros2_ws
  colcon build --packages-select trace_monitor
  ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 pytest src/trace_monitor/test
  ```
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
