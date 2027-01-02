# `trace_coordinator`

| 항목 | 내용 |
| :--- | :--- |
| 담당 파트 | 파트 3 |
| 대응 노드 / 모듈 | `/trace_coordinator_node` (`MOD-02`) |
| 패키지 / 실행 파일 / 노드 | `trace_coordinator` / `coordinator_node` / `trace_coordinator_node` |
| 구현 상태 | 2027-01-02 `integration/direct-amr` 기준 **Direct-Nav2 3모듈 전환 완료**. 가짜 후보 주입 기반 실물 `hybrid` 통합 검증에서 1대(`T1~T4`) 4/4, 2대(`D1~D4`) 4/4 통과([종합 기록](../../../docs/direct_nav2_integration_report_20270102.md)). 남은 보완 및 미검증 항목은 [INTEGRATION_CHECKLIST.md](./INTEGRATION_CHECKLIST.md)와 종합 기록에 정리돼 있습니다. |

패키지 파일 구조는 3개 실행 모듈로 나뉩니다.

- `trace_coordinator/coordinator_node.py` (1,198줄): 중앙 관제 SSOT 상태머신, UI 서비스 4종, 비전·추적·대기열·순찰·복귀 총괄
- `trace_coordinator/nav_adapter.py` (394줄): Direct-Nav2 어댑터 (`amcl_pose`+`odom` 분리, `/coverage/command`, `navigate_to_pose`+`seq` 취소 가드)
- `trace_coordinator/mission_helpers.py` (702줄): `zones.yaml` 로더, `ActiveMission`, `MissionQueue`, `SpotVerifyTarget`, `DockReturnSession`, `PersonTracker`, `SearchStageQueue`

## ROS 2 인터페이스 (Direct-Nav2)

| 방향 | 토픽 · 서비스 · 액션 | 타입 · 비고 |
| :--- | :--- | :--- |
| Subscribe | `/{ns}/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` (`RELIABLE + TRANSIENT_LOCAL`, 위치·공분산 캐시, 타임아웃 미사용) |
| Subscribe | `/{ns}/odom` | `nav_msgs/Odometry` (`BEST_EFFORT`, 상시 생존 감지 및 정지 수렴 확인) |
| Subscribe | `/navigation/coverage_status` | `std_msgs/String` JSON |
| Subscribe | `/{ns}/perception/detections`, `guard_alert`, `status` | `DetectionEvent`, `GuardAlert`, `PerceptionStatus` |
| Subscribe | `/{ns}/perception/person_track_status` | `std_msgs/String` JSON |
| Subscribe | `/system/health_status` | `SystemHealth` (`TRANSIENT_LOCAL`) |
| Subscribe | `/ui/search_plan`, `/ui/zone_order` | `std_msgs/String` JSON (4단계 탐색 계획) |
| Publish | `/mission/ui_state`, `/mission/queue_status` | `MissionUiState`, `std_msgs/String` JSON (`RELIABLE + TRANSIENT_LOCAL`) |
| Publish | `/coverage/command`, `/coverage/inspect_point` | `std_msgs/String` JSON (`start`/`pause`/`stop`/`resume`/`set_priority`/`reset`), `PointStamped` |
| Service Server | `/ui/submit_request`, `/ui/confirm_candidate`, `/ui/confirm_departure`, `/ui/control_mission` | `SubmitLostItem`, `ConfirmCandidate`, `ConfirmDeparture`, `ControlMission` |
| Service Client | `/{ns}/set_perception_mode` | `SetPerceptionMode` |
| Action Client | `/{ns}/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` |

*(구형 `ExecuteRoute`, `NavControl`, `RobotPose`, `ValidatePath` 의존성은 코드에서 제거 완료했습니다.)*

## 주요 파라미터

- `zones_file`: 구역·대기·도크 좌표 파일 경로(기본값: `zones.yaml`, 미지정 시 `trace_bringup/config/zones.yaml` 탐색)
- `patrol_db_path`: `PatrolStore` SQLite DB 경로(미지정 시 환경변수 `TRACE_PATROL_DB` 또는 `runtime/logs/trace-ui-verification/patrol.sqlite3`)
- `require_departure_confirm`: 이용객 출발 확인 대기 여부(기본값 `true`)
- `require_ready_before_submit`: 두 로봇의 위치·생존·비전 신호가 모두 와야 신고를 받을지(기본값 `true`)
- `use_health_monitor`: 준비 판단에 `SystemHealth`를 포함할지(기본값 `false`)
- `ui_state_publish_hz`: `/mission/ui_state` 발행 주기(기본값 `4.0` Hz)
- `max_amcl_cov`: AMCL 정합 허용 상한(기본값 `0.5`)
- `odom_timeout_sec`: `odom` 생존 감지 타임아웃(기본값 `3.0` s)
- `stage_zone_complete_ratio`: 탐색 단계 완료 판정 비율(기본값 `0.85`; 실측 `zone_a` 최대 `83.3%` 기준 시연·통합 시 `0.80` 지정)
- `patrol_interval_sec` / `spot_verify_enabled` / `enable_auto_dock_return` / `person_tracking_enabled`: 정기 순찰·DB 우선 재확인·순차 도크 복귀·사람 추적 활성화

## 구현 범위 및 남은 보완 사항

대기열(`MissionQueue`), 4단계 확대 탐색(`SearchStageQueue`), 정기 순찰(`PATROLLING`), DB 기반 현장 재확인(`SPOT_VERIFY`), 후보 발견 시 `pause` → 거절 `resume` → 수락/중단 `stop`, 사람 추적 안내(STEP 1~4), `GUIDE` 우선 순차 도크 복귀를 구현했습니다.

통합 검증에서 확인된 주요 보완·미검증 사항입니다.

- 거절 후보가 `observations` 테이블에 `status='PRESENT'`로 잔존(1·2대 2회 재현)
- `ARRIVED_HANDOFF` 시점에 `GUARD`/`GUIDE` 역할이 즉시 해제됨(`INTEGRATION_CHECKLIST.md` §3-①)
- `ERR_CAMERA_LOST` 상태에서 타임스탬프 신선도만으로 `FC-01 READY`를 통과함
- `SEARCHING` 단계 무응답 타임아웃 미구현, 대기열 미션별 `search_plan_dict` 스냅샷 분리 권장
- 실물 `YOLOE` 탐지, 사람 추적(`person_tracking_enabled:=true`), 웹 UI 실기 결합은 미검증

## 주의사항

- `trace_fakes/fake_navigation_node.py`는 아직 구형 `ExecuteRoute` 기반입니다. 따라서 `central_system.launch.py`에서 **`use_coordinator:=true`와 `use_fake_navigation:=true`를 함께 켜지 마세요.**
- 실물 로봇과 분리해 시험할 때는 반드시 격리 도메인을 사용하세요.

## 빌드 및 자동 시험

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_storage trace_bringup trace_navigation trace_fakes trace_coordinator
source install/setup.bash

ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=189 pytest -v src/trace_coordinator/test
```

`test_fakes_integration.py`, `test_mission_helpers.py`, `test_nav_adapter.py` 총 13건으로 가상 통합 및 단위 동작을 확인합니다(가상 통과, 실물 `hybrid` 검증은 [종합 기록](../../../docs/direct_nav2_integration_report_20270102.md) 참고).
실물 실행 순서는 [통합 실행 안내](../../../docs/05_integration_guide.md)를 따릅니다.
