# P1-06 `trace_navigation` Fake Nav2 단위 테스트 및 기동 검증

- **실행 ID:** `20261230-180622`
- **담당 파트 / 작성자:** 파트 1 / `qownsdud`
- **실행 시각:** `2026-12-30 18:05 ~ 18:06 KST`
- **시험 종류 / 실행 환경:** `UT` / `fake` (ROS 2 Jazzy, Python 3.12.3, `pytest 7.4.4`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DOMAIN_ID=199` 격리 실행)
- **Git 브랜치 / 기준 커밋:** `feat/navigation-node` (기반 `main` `9feff1e`, 구현 파일 추가 상태에서 실행)
- **목적:** 실물 로봇 없이 `trace_navigation` 5개 모듈(`nav_client_wrapper`, `route_executor`, `pose_bridge`, `path_validator`, `navigation_node`)의 계약 준수·예외 방어·2대 동시 동작을 검증한다.

## 적용 설계 기준 및 근거

- **AMCL/TF 실물 반영 (`2026-12-30` `/robot1` 조회 근거):**
  - `/{ns}/amcl_pose` 발행 QoS가 `RELIABLE + TRANSIENT_LOCAL`이고 정지 중 신규 메시지가 0회이므로 동일 QoS로 구독.
  - AMCL의 `map -> odom` TF가 약 `+1.0 s` 미래 타임스탬프로 발행되어 `-2.0 <= tf_age <= 3.0 s` 범위 허용.
  - `/{ns}/robot_pose`는 `IF-07` 규약대로 `BEST_EFFORT`, `KEEP_LAST(5)`, `15.0 Hz` 발행.
- **정책 기본값:**
  - `enable_waypoint_scan=False`, `waypoint_dwell_sec=2.0 s` (좁은 `0.7~0.8 m` 입구 회전 충돌 회피 우선, 옵션 `Spin` 실패 시 정지 관찰로 폴백).
  - `nav_retry_limit=3`, `nav_retry_wait_sec=2.0 s` (`STATUS_ABORTED`일 때만 재시도; `STATUS_UNKNOWN`/거부/취소 실패/예외 재시도 금지).
  - `verify_odom_stop=True`, `stop_confirm_timeout_sec=1.5 s` (`|vx| <= 0.02 m/s`, `|wz| <= 0.05 rad/s`).
  - `validate_snap_radius_m=0.5 m`, `validate_fallback_clearance_m=0.30 m` (`global_costmap` cost `< 99` 우선, 정적 `map` 폴백, 벽 넘음 직선 스냅 차단).
  - `zone_match_radius_m=1.2 m`, `max_amcl_cov=0.5`.

## 실행 및 재현 방법

```bash
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=199
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_navigation
source install/setup.bash
pytest -v src/trace_navigation/test/
```

## 결과

- **빌드:** `trace_interfaces` + `trace_navigation` 성공 (`3.07 s`)
- **단위 테스트 (`pytest`):** **`43 / 43` 통과 (`32.34 s`)**
- **2대 격리 노드 스모크 기동 (`smoke_check.log`):** `/robot1`(`enable_path_validator:=true`) + `/robot2`(`enable_path_validator:=false`) 동시 기동 시 `/robot1/execute_route`, `/robot2/execute_route`, `/robot1/nav_control`, `/robot2/nav_control`, `/robot1/robot_pose`, `/robot2/robot_pose`, `/navigation/validate_path` 정상 노출 확인, 경고/오류 0건.
- **원본 파일:**
  - `pytest_output.log` (Git 포함, 개인 경로 비식별화 완료)
  - `smoke_check.log` (Git 포함)
  - `results.csv` (Git 포함)
  - 대용량 rosbag/영상 없음 (`fake` 단위 테스트).

## 미실행 항목 및 제한 사항

- **실물 로봇 시험 미실행:** `ExecuteRoute`/`NavControl`/`RobotPose`/`ValidatePath`/`Spin`의 실물 TurtleBot 4(`/robot1`, `/robot2`) 주행·취소·차단·2대 동시 협업 검증은 `P1-05` 및 `P1-08` 현장 시험에서 수행한다.
- **`trace_params.yaml` 미연동:** 파트 3 관리 파일(`trace_params.yaml`)에는 아직 신규 키가 반영되지 않아 노드 내부 `declare_parameter` 기본값으로 동작한다.
- **알려진 경계 사항:** `Goal` 수락 직후 실행 시작 전의 짧은 구간에 `CMD_STOP`이 들어올 경우를 막는 상태 예약은 아직 추가하지 않았으며, 실행 중인 경로가 없을 때 `CMD_PAUSE`는 `success=False`를 반환한다.
