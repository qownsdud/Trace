# `trace_interfaces`

- **담당 파트:** 파트 3 (공통 계약, PR 리뷰·머지 관리)
- **역할:** TRACE 노드 간 ROS 2 커스텀 `msg` / `srv` / `action` 단일 원본 계약 정의 (기존 14종 + GUIDE 제안 2종)
- **탐지 모델 기준:** `YOLOE-26n / 26s` (+ 조건부 `YOLO26s`) + OPUS-MT 한→영 검색어 변환

## 기존 인터페이스 목록 (14종)

| 구분 | 파일명 | 토픽 / 서비스 / 액션 이름 | 권장 QoS | 비고 |
| :--- | :--- | :--- | :--- | :--- |
| `msg` | `RobotPose.msg` | `/robot{1,2}/robot_pose` | `BEST_EFFORT`, `KEEP_LAST(5)` | `TF(map->base_link)` 10~20Hz 발행 |
| `msg` | `DetectionEvent.msg` | `/robot{1,2}/perception/detections` | `RELIABLE`, `KEEP_LAST(10)` | 6중 검증 통과 후보 + JPEG 1장 |
| `msg` | `GuardAlert.msg` | `/robot{1,2}/perception/guard_alert` | `RELIABLE`, `KEEP_LAST(10)` | GUARD 5초 초과 미확인 경보 |
| `msg` | `PerceptionStatus.msg` | `/robot{1,2}/perception/status` | `RELIABLE`, `KEEP_LAST(5)` | 비전 생존·추론 상태 1Hz 발행 |
| `msg` | `SystemHealth.msg` | `/system/health_status` | `RELIABLE`, `TRANSIENT_LOCAL` | 로봇별 + 전체(`robot_id=""`) 상태 |
| `msg` | `MissionUiState.msg` | `/mission/ui_state` | `RELIABLE`, `TRANSIENT_LOCAL` | UI 상태·팝업·`guard_missing`·`mission_result`·`blocked_retry_count` |
| `srv` | `SubmitLostItem.srv` | `/ui/submit_request` | 기본 Service QoS (`RELIABLE`) | 분실물(1개) `report_id`·외형·순서 장소 제출 |
| `srv` | `ConfirmCandidate.srv` | `/ui/confirm_candidate` | 기본 Service QoS (`RELIABLE`) | 사용자 `[맞아요 / 아니요]` 응답 |
| `srv` | `ConfirmDeparture.srv` | `/ui/confirm_departure` | 기본 Service QoS (`RELIABLE`) | GUIDE 도착 후 출발 확인 |
| `srv` | `ControlMission.srv` | `/ui/control_mission` | 기본 Service QoS (`RELIABLE`) | 직원 UI → 관제 재개·중단·종료 |
| `srv` | `SetPerceptionMode.srv` | `/robot{1,2}/set_perception_mode` | 기본 Service QoS (`RELIABLE`) | 비전 6모드(`0 IDLE`~`5 GUARD` 확정)·검색어·구역·거절위치 |
| `srv` | `NavControl.srv` | `/robot{1,2}/nav_control` | 기본 Service QoS (`RELIABLE`) | 관제 → 주행 정지(`PAUSE/RESUME/STOP`) |
| `srv` | `ValidatePath.srv` | `/navigation/validate_path` | 기본 Service QoS (`RELIABLE`) | 사용자 선택 경로 유효 검증 |
| `action` | `ExecuteRoute.action` | `/robot{1,2}/execute_route` | 기본 Action QoS (`RELIABLE`) | 순찰·분할탐색·GUIDE 안내·도크 복귀(`TASK_RETURN_DOCK=5` 확정) |

## 기존 문서(`docs/04`) 대비 이름 대응표

| 기존 문서 | 신규 PR (`trace_interfaces`) | 변경 사유 |
| :--- | :--- | :--- |
| `CandidateEvent` | `DetectionEvent` + `GuardAlert` | 후보 보고(JPEG)와 5초 관찰 경보 분리 |
| `MissionStatus`, `RobotStatus` | `MissionUiState` + `RobotPose` | UI 상태 방송과 `TF(map->base_link)` 실시간 위치 분리 |
| `SystemHealth` | `SystemHealth` + `PerceptionStatus` | 비전 1Hz 추론 감시(`last_frame_stamp`, `last_infer_stamp`) 추가 |
| `StartMission` | `SubmitLostItem` | 외형·선택 구역·사용자 대기 위치 포함 |
| `SubmitDecision` | `ConfirmCandidate` | 후보 수락/거절 의미 명확화 |
| `SetDetectionMode` | `SetPerceptionMode` | 순찰·재탐색·현장재확인·GUARD 6모드 확장 |
| `NavigateRobot` | `ExecuteRoute` | 확인 완료/미확인 구역(`verified_zones`, `unverified_zones`) 반환 |
| `ControlMission` | `ControlMission` + `ConfirmDeparture` + `NavControl` | 직원 미션 제어 / 사용자 출발 확인 / 주행 정지 분리 |
| `NormalizePrompt` | `SetPerceptionMode`에 통합 | `raw_query_ko`를 비전 노드 내 OPUS-MT로 변환 |

## 빌드 방법
```bash
cd ~/Trace/ros2_ws
colcon build --packages-select trace_interfaces
source install/setup.bash
ros2 interface package trace_interfaces
```

## GUIDE 제안 계약

후방 추적 상태에는 `GuideTrackingStatus.msg`, 키오스크 인증 성공에는 `GuideKioskAuthorized.msg`를 제안합니다. 미션/대상 지정 및 정지 계약은 [연동 가이드](../../../docs/GUIDE_USER_TRACKING.md)를 참고하세요.
