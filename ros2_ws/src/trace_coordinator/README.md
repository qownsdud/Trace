# `trace_coordinator`

- **담당 파트:** 파트 3
- **대응 노드 / 모듈:** `/trace_coordinator_node` (`MOD-02`)
- **패키지 / 실행 파일 / 노드 이름:** `trace_coordinator` / `coordinator_node` / `trace_coordinator_node`
- **구현 상태:** 1차 구현(#27). 신고부터 안내 완료까지의 정상 흐름과 중단·종료, 경로 실패와 미발견 처리, 미션 중 장애 정지와 재개가 있습니다. 설계 전체는 아니므로 아래 [구현 범위](#구현-범위)를 먼저 봅니다.
- **역할:** 두 로봇(`robot1`, `robot2`) 협업 분실물 탐색·후보 확인(`PAUSE`/`RESUME`/`STOP`)·대칭 역할 전환(`GUARD`/`GUIDE`)·안내·즉시 정지(`ABORT`) 및 `trace_storage.PatrolStore` 관측/미해결 DB 관리
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/perception/detections` (`DetectionEvent`), `/robot{1,2}/perception/guard_alert` (`GuardAlert`), `/robot{1,2}/perception/status` (`PerceptionStatus`), `/system/health_status` (`SystemHealth`), `/robot{1,2}/robot_pose` (`RobotPose`)
  - Publish: `/mission/ui_state` (`MissionUiState.msg`, `RELIABLE + TRANSIENT_LOCAL`)
  - Service Server: `/ui/submit_request` (`SubmitLostItem`), `/ui/confirm_candidate` (`ConfirmCandidate`), `/ui/confirm_departure` (`ConfirmDeparture`), `/ui/control_mission` (`ControlMission`)
  - Service Client: `/robot{1,2}/set_perception_mode` (`SetPerceptionMode`), `/robot{1,2}/nav_control` (`NavControl`)
  - Action Client: `/robot{1,2}/execute_route` (`ExecuteRoute`)
- **주요 파라미터:**
  - `zones_file`: 구역·대기·도크 좌표 파일 경로(기본값: `trace_bringup/config/zones.yaml`)
  - `patrol_db_path`: `PatrolStore` SQLite DB 경로(미지정 시 환경변수 `TRACE_PATROL_DB` 또는 `runtime/logs/trace-ui-verification/patrol.sqlite3`)
  - `require_departure_confirm`: 이용객 출발 확인 대기 여부(기본값 `true`)
  - `ui_state_publish_hz`: 관리자 화면 로봇 실시간 위치 갱신용 `/mission/ui_state` 발행 주기(기본값 `4.0` Hz)
  - `require_ready_before_submit`: 신고 직전에 두 로봇의 위치·비전 신호와 주행·비전 서버의 준비 상태를 검사할지(기본값 `true`)
  - `use_health_monitor`: 준비 판단에 `SystemHealth`도 볼지(기본값 `false`)
  - `stop_response_timeout_sec`: 두 로봇의 정지 응답 제한 시간(기본값 `15.0`초). 주행 노드의 최대 정지 대기 12초에 응답 전달 여유 3초를 두며, 12초보다 큰 유한한 값을 시작 시 설정합니다.
  - `recovery_stable_sec`: 장애 뒤 `CMD_RESUME`을 받기 전에 모든 신호가 정상이어야 하는 시간(기본값 `3.0`초, 0보다 큰 유한한 값). 1Hz 비전 상태를 3번 이상 받는 값이며 실측으로 정한 값은 아닙니다.
  - `return_timeout_sec`: 도크 앞 복귀에서 로봇 한 대의 시도당 제한 시간(기본값 `90.0`초, 0보다 큰 유한한 값). 실물 T7의 두 대 동시 복귀 성공 기록(약 15~41초, [파트 1 실험](../../../experiments/p1_08_part1_integration/))의 두 배 남짓으로 정한 값이며, 한 대씩의 최장 시간은 따로 재지 않았습니다.
  - `spot_verify_max_age_sec`: 현장 재확인에 쓸 기록의 유효 시간(기본값 `3600`초)
  - `spot_verify_timeout_sec`: 이동을 포함한 현장 재확인 제한 시간(기본값 `90`초)
  - `spot_verify_observe_sec`: 재확인 지점에 도착한 뒤 재검출을 기다리는 시간(기본값 `10`초)
  - `require_staff_approval`: 값만 읽고 아직 쓰지 않음

## 구현 범위

현재 `coordinator_node.py`의 동작입니다. 시험 ID는 [관제 시험 기준](../../../experiments/criteria/03_coordinator.md)에 있습니다.

| 기능 | 시험 ID | 상태 | 지금의 동작 |
|---|---|---|---|
| 준비 완료 판단 | `COO-F11` | 구현됨 | 두 로봇의 위치와 비전 상태를 관제에서 각각 최근 3초 이내에 받았고, `is_localized=true`와 빈 `PerceptionStatus.error_code`를 확인하면 `BOOT → IDLE`. 로그에 `FC-01 READY 달성` |
| 신고 접수와 구역 배정 | `COO-F01` | 구현됨 | 접수 직전에 두 로봇의 위치·비전 수신 시각, `is_localized`, 빈 `error_code`, `nav_control`, `set_perception_mode`, `execute_route` 가용성을 다시 확인. 준비되지 않으면 응답에 로봇과 원인을 적어 거절. 접수한 구역은 신고 순서대로 로봇 1, 로봇 2, 로봇 1에 번갈아 배정. 로봇과 구역의 거리는 보지 않음 |
| 탐색 명령 | `IT-06` | 구현됨 | 신고 접수와 같은 잠금 구간에서 배정된 로봇에 `TASK_SEARCH`와 `MODE_ACTIVE_SEARCH`를 요청. 후보 처리는 두 탐색 Goal 요청을 보낸 뒤 가능하며, Goal 수락 콜백은 잠금 밖에서 연결 |
| 후보 발견 | `COO-F03` | 구현됨 | 두 로봇 `CMD_PAUSE`, 화면에 사진 표시, 순찰 DB에 판정 구역과 관측 저장. 주행 중인 로봇의 `CMD_PAUSE`가 거부되거나 전송되지 않으면 0.5초 감시 주기에 한 번 다시 보냄. 또 실패하거나 `stop_response_timeout_sec`(기본 15초) 안에 응답이 없으면 두 로봇을 정지하고 `PAUSED_FAULT`로 전환하며 후보는 유지 |
| 후보 거절 | `COO-F04` | 일부 | 남은 탐색 경로가 있는 로봇만 `CMD_PAUSE` 성공을 확인한 뒤 `CMD_RESUME`. 재개 성공 응답을 받은 로봇부터 거절 좌표와 함께 비전 탐색을 다시 켜고, 모든 로봇이 재개하면 `SEARCHING`으로 전환. 그 전에는 후보 없는 `WAITING_USER_CONFIRM`(`FC-06`)을 유지. `CMD_RESUME`이 거부되면 `CMD_PAUSE`로 정지부터 다시 확인. 실패 횟수와 응답 기한은 후보 발견과 같으며, 이 장애를 재개하면 탐색 Goal을 다시 보냄. 모든 배정 경로가 정상 완료됐다면 미발견 처리. 거절한 후보는 관측 기록만 남김. 재개를 확인하는 동안 경로를 마친 로봇이 보낸 첫 후보는 보관했다가 `SEARCHING`으로 돌아온 다음 감시 주기(0.5초)에 새 후보처럼 처리하며, 장애·중단·다른 후보가 생기면 버림 |
| 후보 수락 | `COO-Q01` | 구현됨 | 발견 로봇 `GUARD`, 다른 로봇 `GUIDE`. 두 로봇의 `CMD_STOP` 성공 응답을 확인한 뒤 안내 로봇이 대기 지점으로 이동 |
| 출발 확인과 안내 | `COO-F05` | 구현됨 | 확인 뒤 판정 구역의 `safe_arrival_pose`로 이동, 도착하면 `mission_result=1`. 구역을 판정할 수 없으면 사유를 표시하고 픽업과 안내를 시작하지 않음 |
| 현장 가림 알림 | `IT-04` | 구현됨 | 후보 수락 후 정지 응답 대기 중에도 현재 미션의 지킴이 알림을 `guard_missing`과 화면 문구에 반영함. 정지 성공을 확인한 뒤 안내를 시작함 |
| 중단, 종료 | `COO-F06` | 일부 | `CMD_ABORT` 직후 `CMD_FINISH`를 접수할 수 있으며, 진행 중인 정지 요청을 공유. 경로 실패 상태의 `CMD_ABORT`는 `ABORTED`로 미해결 DB에 저장. 미발견 상태의 `CMD_ABORT`는 결과와 DB 기록을 유지하고 정지만 다시 확인. 중단 시 이미 실패한 정지 응답이 있으면 두 로봇에 STOP을 다시 보내고, 먼저 접수된 종료 요청과 이전 경로의 수락 문제는 유지. 두 로봇의 정지 확인 뒤에만 `IDLE` 전환. 정지 실패 후 같은 미션으로 `CMD_FINISH` 재요청 가능. `CMD_RESUME`은 장애 일시 중단에서만 받고, 틀린 미션·후보 ID는 거부. 장애 일시 중단의 `CMD_FINISH`는 중단과 같이 `ABORTED`로 미해결 DB에 저장하고, 두 로봇의 정지를 확인한 뒤 `IDLE`로 전환. 정지를 확인하지 못하면 중단 상태에 남아 `CMD_FINISH`를 다시 받음. 이 종료는 `mission_result`를 발행하지 않아(0 유지) 웹에서 길 막힘으로 보이지 않고, 정지 실패 뒤에도 `FC-09`의 `종료` 버튼을 다시 누를 수 있음 |
| 정기 순찰 | `COO-F02` | 구현됨(시험 실행 전) | 준비된 대기 상태에서 구역 순찰과 관측 저장. 신고 접수 시 양쪽 정지 확인 후 기존 신고 흐름으로 전환. [설정·시험 절차](../../../docs/05_integration_guide.md#정기-순찰-설정과-확인) |
| 과거 기록 조회와 현장 확인 | `COO-F09` | 일부(실물 미검증) | 신고와 맞는 관측 기록이 있으면 로봇 1대로 `TASK_SPOT_VERIFY`와 `MODE_SPOT_VERIFY`를 보냄. 재검출하면 후보 확인으로, 못 하면 일반 탐색으로 전환. 순찰 관측(`observations`)만 조회. [과거 기록 현장 재확인](#과거-기록-현장-재확인) 참고 |
| 못 찾았을 때 | `COO-F10` | 구현됨(실물 미검증) | 지정 구역을 모두 확인해도 후보가 없으면 `zones.yaml`의 지정하지 않은 구역을 두 로봇에 겹치지 않게 나눠 한 번만 더 탐색(`FC-05`). 남은 구역이 없거나 확대 탐색까지 모두 확인하면 `RESULT_NOT_FOUND`를 발행하고 미해결 DB에 `NOT_FOUND`로 저장. 후보 확인 중에는 확대와 판정을 미루고, 거절 후 남은 경로가 없을 때 진행. `CMD_FINISH`로 종료 |
| 길 막힘, 주행 실패 | `COO-F07` | 일부 | 탐색·픽업·에스코트 중 `STATUS_BLOCKED`, `STATUS_FAILED`, Goal 거절, 액션 서버 미준비 또는 액션 자체의 실패 시 `RESULT_ABORTED`와 사유를 발행. 두 로봇에 `CMD_STOP` 및 비전 `MODE_IDLE` 요청 후 `CMD_FINISH`로 종료. 출발 확인 때 안내 Goal을 보내지 못하면 `started=false`와 사유를 응답. 정지를 다시 실패해도 화면에는 최초 종료 사유와 이번 실패만 표시 |
| 신호 끊김 정지와 재개 | `COO-F08` | 구현됨(가짜 시험) | 아래 [장애 정지와 재개](#장애-정지와-재개) 참고. 실물 로봇의 정지는 확인 전 |
| 끝난 뒤 복귀 | - | 구현됨(실물 미검증) | 종료(`CMD_FINISH`)나 경로 실패 뒤 두 로봇의 정지를 확인하고 한 대씩 도크 앞으로 이동. 도킹은 하지 않음. [도크 앞 복귀](#도크-앞-복귀) 참고 |
| 사용자 지정 좌표 보정 | `NAV-F05` | **없음** | `/navigation/validate_path`를 부르지 않음 |
| 직원 승인 | `ADR-04` | **없음** | `require_staff_approval` 값만 읽음 |

### 과거 기록 현장 재확인

신고를 받으면 `PatrolStore.find_observations`로 과거 관측을 조회합니다. 기록은 어디를 다시 볼지만 정하며, 물품이 있다는 판정은 비전의 재검출과 이용객 확인으로만 합니다.

- **맞는 기록:** 신고의 색상과 종류 단어가 모두 저장된 물품명에 들어 있어야 합니다. 특징은 쓰지 않습니다. **번역하지 않으므로** 물품명이 영문(`black bag`)인 기록은 한글 신고(`검정 가방`)와 맞지 않아 일반 탐색합니다. 종류가 비어 있으면 조회하지 않습니다.
- **쓰지 않는 기록:** `GONE` 상태, 유효 시간이 지났거나 시각이 미래·손상된 기록, 좌표가 유한하지 않은 기록, 신고에서 고르지 않은 구역, 좌표가 그 구역의 [범위](trace_coordinator/zone_areas.yaml) 밖인 기록. 남은 것 중 가장 최근 1건만 씁니다.
- **이동:** 주행·비전 서버가 준비된 로봇 중 물품에 직선거리로 가까운 1대만 보냅니다. 그 구역의 `search_waypoints`를 그대로 가고 마지막 지점의 방향만 물품 쪽으로 돌립니다. 다른 로봇은 대기합니다.
- **성공:** 재확인 로봇의 `MODE_SPOT_VERIFY` 탐지만 받고, 이후 후보 확인·수락은 일반 탐색과 같습니다. 구역 피드백이 없으므로, 탐지의 구역 ID와 지도 좌표로 구역을 판정하지 못하면 로봇을 보낸 기록의 구역을 씁니다. 좌표가 인접 구역 범위 안이면 그 인접 구역으로 판정합니다.
- **일반 탐색 전환:** 도착 후 관찰 시간 초과, 전체 제한 시간 초과, 후보 거절 시 전환합니다. 재확인 경로가 남아 있으면 두 로봇의 `CMD_STOP` 성공과 이전 Goal 수락 여부를 확인한 뒤 탐색을 보냅니다. 정지에 실패하면 이동을 금지하며 `CMD_ABORT` 뒤 `CMD_FINISH`로 종료합니다. 거절한 좌표는 일반 탐색에도 비전에 보냅니다. 관제는 거절 좌표 0.6m 안에 늦게 도착한 후보도 버리지만(비전의 `reject_suppress_radius_m`와 같은 임시값), 재확인에서 거절한 좌표는 이 관제 검사에서 뺍니다. 재확인의 늦은 탐지는 모드가 달라 이미 버려집니다.
- **전환 뒤 배정:** 재확인 구역이 다른 로봇의 배정 목록에 있으면 두 로봇의 목록을 통째로 맞바꿉니다. 재확인 로봇이 서 있는 지점으로 다른 로봇을 보내지 않기 위해서입니다.
- **장애 정지와 함께:** 재확인 중 `PAUSED_FAULT`가 되면 재확인 정보를 보관합니다. `CMD_RESUME` 때 같은 로봇에 재확인 경로와 비전 모드를 다시 보내고 제한 시간을 새로 잽니다. 일반 탐색 전환을 위한 정지 중에 장애가 났으면 재개할 때 일반 탐색을 시작합니다. 후보 확인 중이었으면 후보를 다시 표시하고, 거절하면 일반 탐색으로 전환합니다.
- **주행 실패:** 재확인 이동이 막히거나 실패하면 일반 탐색으로 넘기지 않고 다른 주행 실패와 같이 `RESULT_ABORTED`로 처리하고, 두 로봇의 정지와 복귀 안전 조건을 확인한 뒤 도크 앞 복귀를 시도합니다.
- **기록 유지:** 재검출에 실패해도 `mark_gone`을 부르지 않습니다. 유효 시간 안의 같은 신고는 다시 재확인합니다.
- **인계 뒤 삭제:** 재확인 후보를 수락해 인계까지 끝내고 `CMD_FINISH`가 완료되면, 이번 관측과 재확인의 원본 기록을 함께 지웁니다. 재검출의 물품명이나 판정 구역이 원본과 다르면 두 기록이 따로 저장되기 때문입니다. 후보를 거절하거나 미션을 중단하면 원본은 남깁니다.

시간 설정은 모두 실측 전 임시값입니다. 유효 시간 3600초는 설계의 정기 순찰 주기(1시간) 한 번, 제한 시간 90초는 한 구역까지의 이동에 여유를 둔 가정, 관찰 시간 10초는 가짜 비전의 기본 탐지 시간 5초의 두 배입니다. 실물의 이동·탐지 시간을 잰 뒤 다시 정해야 합니다.

남은 제한 사항입니다.

- 배정을 맞바꿔도 구역이 없는 로봇은 비키지 않고 그 자리에 섭니다. 그 위치가 다른 로봇의 통로를 막는지는 실물에서 확인하지 않았습니다.
- 가짜 주행 노드는 로봇 사이의 충돌을 계산하지 않습니다.

### 확대 탐색과 구역 확인

- 탐색 경로는 액션이 `STATUS_SUCCEEDED`, 결과가 `STATUS_COMPLETED`이고, 배정한 구역이 모두 `verified_zones`에 있으며 `unverified_zones`가 비어야 정상 완료입니다. 하나라도 다르면 미발견이 아니라 경로 실패(`RESULT_ABORTED`)입니다.
- 관제는 미션 동안 지도 전체 구역을 확인(`verified_zones`)과 미확인(`unverified_zones`)으로 나눠 보관합니다. 탐색이 실패하면(후보 확인 대기 중 실패 포함) `status_message`에 미확인 구역 ID를 적습니다. 실패로 함께 멈춘 로봇의 구역은 결과를 반영하지 않으므로 미확인에 남습니다. `MissionUiState`에는 구역 목록 필드가 없어 따로 발행하지 않습니다.
- 확대 탐색은 지정 구역이 모두 끝난 뒤에 시작합니다. 남은 구역이 하나면 로봇 1만 보내고 로봇 2는 `ROLE_IDLE`, `MODE_IDLE`로 둡니다. 거절한 후보 좌표는 확대 탐색에도 비전에 보냅니다.
- 확대 탐색 중 발견한 후보의 확인·거절·역할 전환은 지정 구역 탐색과 같습니다.
- 지정 구역 탐색에서 경로가 실패하면 확대하지 않고 종료합니다.

### 도크 앞 복귀

`zones.yaml`의 `dock_approach_poses`로 `ExecuteRoute(TASK_RETURN_DOCK)`을 robot1, robot2 순서로 보냅니다. 충전기 접속(도킹)은 손으로 합니다.

- **시작 시점:** 두 로봇의 `CMD_STOP` 성공을 확인한 직후입니다. 안내 완료·미발견·중단은 `CMD_FINISH` 뒤에, 경로 실패는 직원 조작 없이 시작합니다. 중단 뒤 `CMD_FINISH`를 보내도 로봇이 움직이므로 주변을 확인합니다.
- **이동 조건:** 두 로봇 모두 최근 3초 안의 위치 신호, `is_localized=true`, `nav_control`과 `execute_route` 준비, 도크 좌표가 있어야 합니다. `use_health_monitor=true`면 모니터 준비도 보고, 모니터가 `CRITICAL`로 알린 장애가 있으면 움직이지 않습니다. 관제가 받는 비전 상태는 보지 않습니다. 조건이 안 되면 사유를 표시하고 움직이지 않으며, 나중에 조건이 회복돼도 스스로 시작하지 않습니다. 이동 중에도 0.5초마다 확인해 깨지면 두 로봇을 정지합니다.
- **재시도:** `STATUS_FAILED`와 Goal 거절만 정지를 다시 확인한 뒤 한 번 재시도합니다. 길 막힘, 취소, 시간 초과, 응답 오류는 재시도 없이 현 위치에 정지합니다.
- **경로 실패 미션:** 복귀에 성공하면 자동으로 `IDLE`이 됩니다. 복귀하지 못하면 미션을 유지하므로 직원이 `CMD_FINISH`로 끝냅니다. [상세 설계](../../../docs/04_detailed_design.md)는 복귀하지 못해도 자동 `IDLE`이지만, 로봇이 도크 밖에 남은 것을 직원이 확인하도록 다르게 두었습니다. `blocked_retry_count` 제한은 구현하지 않았습니다.
- **끝난 미션:** `CMD_FINISH`로 끝난 미션은 바로 `IDLE`이 되고(`mission_id` 빈 값) 복귀는 뒤에서 계속합니다. 복귀 중 `CMD_FINISH`를 보낸 경로 실패 미션도 같습니다.
- **복귀 중 새 신고:** 접수한 뒤 두 로봇의 정지와 이전 Goal의 수락 여부를 확인합니다. 정지가 확인되면 과거 기록을 조회해 현장 재확인 또는 일반 탐색을 시작합니다. 정지를 확인하지 못하면 이동을 막고 `RESULT_ABORTED`로 종료를 기다립니다. 정지를 확인하기 전에 장애가 감지되면 `PAUSED_FAULT`가 되고, `CMD_RESUME` 뒤에 접수한 구역의 탐색을 시작합니다. 새 신고의 탐색이 시작되기 전에 중단했거나 복귀 정지를 확인하지 못한 경우에도, `CMD_FINISH` 뒤 정지를 확인하고 이동 조건을 만족하면 다시 복귀합니다.
- **장애 화면의 종료:** `PAUSED_FAULT`에서 `CMD_FINISH`를 보내도 같은 이동 조건을 만족하면 복귀합니다. 비전 장애만 남아 있으면 로봇이 움직입니다.
- **취소:** 미션 중이면 `CMD_ABORT`, 미션이 끝난 뒤면 `mission_id`를 비우고 `CMD_ABORT`를 보냅니다. 웹 화면에는 끝난 미션의 복귀를 취소하는 버튼이 없습니다.

  ```bash
  ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission "{mission_id: '', command: 1, reason: 'cancel return'}"
  ```

- **정지 재확인:** 끝난 미션의 복귀 정지를 확인하지 못하면 위 명령을 다시 보냅니다. STOP 응답을 기다리는 중이면 새로 보내지 않습니다.

### 장애 정지와 재개

`SEARCHING`, `WAITING_USER_CONFIRM`, `ROLE_SWITCHING`, `GUIDING_AND_GUARDING`에서 감시합니다. 안내 완료, 중단, 경로 실패처럼 끝난 상태는 감시하지 않습니다.

| 장애 | 판단 기준 |
|---|---|
| 위치 | `RobotPose`를 3초 넘게 받지 못함, 또는 `is_localized=false` 한 번 |
| 비전 | `PerceptionStatus`를 3초 넘게 받지 못함, 또는 비어 있지 않은 `error_code`(`ERR_CAMERA_LOST` 등) 한 번 |
| 모니터 | `use_health_monitor=true`일 때 `SystemHealth.severity=CRITICAL`(로봇별 또는 `robot_id=""`). `OK`·`WARN`을 받으면 해제하고 `UNKNOWN`은 이전 판단 유지. `message`는 보지 않음 |

3초는 준비 판단과 같은 값이며 실측으로 정한 값이 아닙니다. 감시 주기가 0.5초이므로 끊김 판단은 최대 약 3.5초 걸립니다. 모니터 메시지 자체가 끊기는 것은 판단하지 않습니다.

1. 장애를 감지하면 `PAUSED_FAULT`(`fc_stage=FC-09`)로 바꾸고 직전 단계, 후보, 역할, 남은 구역을 보존합니다. 두 로봇에 `CMD_STOP`을 보내고 수락된 Goal의 취소를 요청하며 비전을 `MODE_IDLE`로 바꿉니다. `ERR_DETECTOR_FAILURE`인 로봇은 추론에 성공해야 오류가 풀리므로 비전 모드를 바꾸지 않습니다. 일시 중단 중에 쉬기 모드인 로봇이 이 오류를 보고하면(카메라 오류에 가려졌거나 상태 주기 사이에 난 경우) `MODE_ACTIVE_SEARCH`를 보내 추론하게 하고, 빈 오류 코드를 받으면 다시 `MODE_IDLE`로 돌립니다. 이때의 탐지 이벤트는 무시합니다. 이 상태에서는 후보 확인과 출발 확인 버튼을 숨기고 새 Goal을 보내지 않습니다.
2. 두 로봇의 정지 성공 응답이 없으면 `status_message`에 `정지 확인 실패`를 표시하고 재개를 막습니다. 신호가 다시 정상이 되면 STOP을 한 번 더 보내고, `CMD_RESUME`을 받았을 때도 정지가 확인되지 않았으면 STOP만 다시 보내고 거절합니다.
3. `CMD_RESUME`은 정지 확인, 모든 신호가 `recovery_stable_sec` 동안 정상, 주행·비전 서버 준비를 모두 만족할 때만 받습니다. 자동으로 재개하지는 않습니다.

| 직전 단계 | 재개 동작 |
|---|---|
| `SEARCHING` | 현장 재확인 중이었으면 [재확인 경로를 다시 보냄](#과거-기록-현장-재확인). 그 밖에는 끝나지 않은 경로만 마지막 피드백 구역부터 다시 보냄. 피드백이 없으면 배정 구역 전체. 피드백이 지나간 앞 구역은 확인한 것으로 남김. 모든 경로가 이미 끝났으면 확대 탐색이나 미발견으로 진행 |
| `WAITING_USER_CONFIRM` | 후보를 다시 표시. 거절하면 `CMD_RESUME` 대신 탐색 Goal을 다시 보냄 |
| `ROLE_SWITCHING` | 지킴이 비전을 `MODE_GUARD`로 되돌리고 픽업 전이면 픽업 Goal을 다시 보냄. 출발 확인 대기였으면 그대로 대기 |
| `GUIDING_AND_GUARDING` | `MODE_GUARD`로 되돌리고 안내 Goal을 다시 보냄 |

재개하면서 다시 보낸 Goal의 수락 응답이 오기 전에 `CMD_ABORT`와 `CMD_FINISH`를 보내면, 늦은 수락이 정지 확인과 겹쳐 종료가 보류될 수 있습니다. 화면에 `이전 경로의 수락 응답`이 표시되면 `CMD_FINISH`를 다시 보냅니다.

감지·정지·안정화·재개 시각은 관제 로그에 `[장애기록] mission=... event=DETECTED|STOPPED|STOP_FAILED|STABLE|RESUMED at=<관제 PC 시각>` 형식으로 남습니다. `STOPPED`는 주행 노드의 성공 응답을 모두 받은 시각이며 로봇이 멈춘 순간을 잰 값이 아닙니다.

`require_ready_before_submit=false`는 신고 전 검사만 끕니다. 미션 중 감시는 계속하므로 위치나 비전 신호가 없으면 접수 직후 일시 중단됩니다.

`use_health_monitor=true`이면 준비 완료와 신고 접수에 시스템 모니터의 준비 상태도 필요합니다. `require_ready_before_submit=false`이면 바로 `IDLE`에서 시작하며 신고에서 준비 검사를 건너뜁니다. 다만 모니터가 `CRITICAL`로 알린 장애가 남아 있으면 이 옵션과 관계없이 신고를 거절합니다.

관제가 추론을 다시 시키는 것은 장애 일시 중단 중뿐이며, 중단·종료·완료 뒤에는 시키지 않습니다. 탐지 예외 뒤 정상 추론 전에 비전이 쉬기 모드로 돌아가면, 카메라 영상이 계속 들어와도 `ERR_DETECTOR_FAILURE`가 남을 수 있습니다. 현재 비전 노드는 추론에 성공하면 이 오류를 해제하며, 쉬기 모드에서는 추론을 실행하지 않습니다. 이 상태에서는 관제가 새 신고를 계속 거절하므로 해당 로봇의 비전 노드를 재시작하고 빈 오류 코드가 수신된 뒤 다시 신고합니다. 쉬기 모드에서 탐지 오류를 어떻게 복구할지는 비전 담당 파트에서 다룰 사항입니다.

탐지 구역은 `zones.yaml`에 등록된 `DetectionEvent.zone_id`, 지도 좌표계의 `object_pose`, 발견 로봇의 현재 탐색 경로에서 받은 마지막 `ExecuteRoute` 피드백의 `current_zone_id`(현장 재확인 중에는 기록의 구역) 순으로 판정합니다. 판정하지 못한 관측의 DB 구역 값은 `unknown`이며, 화면에 사유를 표시하고 후보 거절이나 미션 중단을 기다립니다.

[구역 범위](trace_coordinator/zone_areas.yaml)는 [웹의 구역 범위](../trace_ui/config/zone_areas.yaml)에서 A~C를 가져온 임시값입니다. 지도 벽 위치와 입구 웨이포인트를 기준으로 정했으며 현장 실측과 파트 1 확인은 이루어지지 않았습니다. 단위는 지도 좌표 m이고, 웹과 같은 방식으로 사각형의 왼쪽·아래 경계는 포함하고 오른쪽·위 경계는 제외합니다. 안내 목표는 `zones.yaml`의 기존 `safe_arrival_pose`를 사용합니다.

정지 서비스가 없거나 호출이 실패하거나 기한이 지나면 `/mission/ui_state.status_message`에 사유를 발행하고 추가 이동을 막습니다. 후보 수락 중 정지에 실패한 미션은 `CMD_ABORT` 뒤 `CMD_FINISH`로 종료할 수 있습니다. 종료 요청의 `success=true`는 요청 접수를 뜻합니다. `/mission/ui_state`의 미션 ID가 비면 종료가 완료된 것입니다. 이전 미션·경로의 액션 응답과 결과는 현재 경로 상태에 반영하지 않으며, 늦게 수락된 이전 Goal에는 취소 요청을 보냅니다. 현재 미션에서 정지 확인이 끝날 때까지 이전 Goal의 수락 여부를 확인하지 못했거나, 정지 확인 중 이전 Goal이 수락되거나 수락 응답에서 오류가 나면 정지를 다시 확인해야 합니다.

Goal 수락 응답의 대기 기한은 전송 후 `stop_response_timeout_sec`(기본 15초)입니다. 별도 시간 설정 없이 주행 응답 지연에 적용하는 기존 관제 제한 시간을 사용합니다. 중단·종료용, 도크 복귀 정지용, 새 탐색 인계용 정지를 새로 요청할 때 이미 기한이 지난 Goal은 수락 대기 목록에서 제외합니다. 이 경우에도 두 로봇의 새 정지 성공 응답이 있어야 종료할 수 있습니다. 안내 이동 전 정지 확인에는 미확인 Goal을 계속 포함합니다.

실물로 시험할 때 알아 둘 것입니다.

- **신고가 `accepted=true`여도 로봇이 움직인다는 뜻은 아닙니다.** 서버 가용성은 접수 직전 조회 결과입니다. `require_ready_before_submit=false`이면 신고는 접수하며 배정된 로봇의 주행 서버가 없으면 주행 실패로 종료합니다.
- 미발견과 경로 실패 시 `status_message`에 사유가 표시됩니다. 현재 미션 ID로 `/ui/control_mission`에 `CMD_FINISH`를 보내고 두 로봇의 정지가 확인되면 다음 신고를 받습니다. 실패한 구역의 탐색 재시도는 구현 범위 밖입니다. 경로 실패 뒤 도크 앞 복귀에 성공하면 `CMD_FINISH` 없이 대기로 돌아옵니다.
- 웹 화면은 장애 화면에서 종료한 미션과 관리자 중단을 따로 표시하지 않고, 이용객에게 `요청이 종료되었습니다.`만 보여 줍니다. 장애 때문에 끝났다는 안내가 필요하면 UI 파트에서 다뤄야 합니다.
- **현재 웹 화면은 경로 실패(`mission_result=3`) 뒤에 `CMD_FINISH`를 보내지 않습니다.** [UI 설명](../trace_ui/README.md)은 길 막힘 뒤 관제가 자동으로 대기로 돌아간다고 가정하며, 관리자 화면의 `종료` 버튼도 비활성입니다. 복귀에 성공하지 못하면 관제는 `CMD_FINISH`를 받을 때까지 새 신고를 거절하므로, UI 파트와 맞추기 전에는 관리자 권한의 `/api/missions/{mission_id}/control` 호출이나 `/ui/control_mission` 서비스로 종료해야 합니다.
- 웹 화면에는 끝난 미션의 도크 복귀를 취소하거나 정지를 다시 확인하는 버튼이 없습니다. UI 파트에서 다뤄야 합니다.
- 위치나 비전이 끊기면 관제가 STOP을 보내지만, 통신이 끊긴 로봇에는 명령이 닿지 않을 수 있습니다. 실물 정지는 확인 전이므로 로봇 옆에 즉시 멈출 사람이 있어야 합니다.
- 비전에 보내는 `text_prompts`에 신고 문구가 그대로 들어갑니다. 영어로 바꾸지 않습니다.

상태 전이도, 정상·장애 시퀀스, Topic·Service·Action 표는 [상세 설계 5-4절](../../../docs/04_detailed_design.md#5-4-관제-노드-구현-상태)에 있습니다.

## 실물 로봇과 함께 켜기

[통합 실행 안내](../../../docs/05_integration_guide.md)를 따릅니다.

## 빌드 및 가짜 노드 통합 확인

실물 로봇과 분리된 로컬 격리 설정을 먼저 적용합니다.

```bash
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=187

source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator
source install/setup.bash

ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_fake_navigation:=true \
  use_fake_perception:=true \
  scenario:=robot1_finds
```

가짜 비전 노드에 ROS 파라미터 `omit_zone_id:=true`를 설정하면 실제 비전과 같이 빈 구역 ID를 보냅니다. 기본값은 `false`이며, `item_zone`은 탐색 구역과 후보 좌표를 고르는 데 계속 사용합니다.

## 자동 시험

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
pytest ros2_ws/src/trace_coordinator/test -v
```

ROS 통합 시험(`*_integration.py`)은 시작할 때 `ros_domain.py`로 215~231 가운데 이 PC에서 UDP 포트가 쓰이지 않는 `ROS_DOMAIN_ID`를 골라 씁니다. 셸에 설정한 `ROS_DOMAIN_ID`는 쓰지 않습니다. 시험이 강제 종료되면 launch가 남을 수 있는데, 번호를 고정하면 다음 시험이 남은 관제의 상태를 받아 실패하기 때문입니다. 범위는 DDS 기본 포트 규칙(7400 + 250 × 번호)에서 리눅스 기본 임시 포트(32768~60999)와 겹치지 않는 번호입니다. 번호를 고른 직후 다른 시험이 같은 번호를 쓰는 경우는 막지 못합니다. 남은 launch는 자동으로 끄지 않으므로 `pgrep -af central_system`으로 확인해 직접 종료합니다.

`test_ros_domain.py`는 ROS 통신 없이 UDP 포트를 잡아 남은 노드를 흉내 내고, 사용 중인 번호를 피하는지 확인합니다.

`test_readiness.py`는 ROS 실행기와 통신 없이 카메라 오류와 복구, 준비 완료 뒤 신호나 서버 상태가 바뀌었을 때의 접수 거절, 준비 검사 생략 옵션을 확인합니다. 쉬기 모드의 탐지 오류 메시지가 반복되면 접수를 거절하고, 빈 오류 코드를 받으면 접수하는 경우도 확인합니다.

`test_stop_confirmation.py`는 ROS 실행기와 통신 없이 가짜 Future로 양쪽 정지 확인, 응답 시간 초과, 일부 정지 실패 후 중단 시 두 로봇에 STOP 재전송, 정지 응답 대기 중 가림 알림 유지, 수락 응답 유실 후 종료 재시도, 늦은 액션 콜백, 신고 직후 후보 발견·거절 시 두 탐색 Goal 유지와 재개 요청을 확인합니다.

`test_resume_retry.py`는 ROS 실행기와 통신 없이 정지를 확인하기 전에는 재개하거나 탐색 중으로 표시하지 않는지, 이용객 응답 대기 중 `CMD_PAUSE`의 거부·미전송·무응답이 안전 정지로 이어지는지, `CMD_RESUME` 거부 뒤 정지를 다시 확인하는지, 중단·새 후보·경로 완료와 겹칠 때의 동작을 확인합니다.

`test_detection_zone.py`는 ROS 실행기와 통신 없이 구역 A·B·C의 빈 ID 탐지가 해당 구역의 `safe_arrival_pose`로 이어지고 순찰 DB 저장 요청에 같은 구역이 쓰이는지 확인합니다. 탐색 피드백 대체와 판정 실패 시 안내 차단도 시험합니다.

`test_fault_recovery.py`는 ROS 실행기와 통신 없이 위치·비전·모니터 장애의 정지, 중복 이벤트, 정지 실패와 시간 초과, 늦은 액션 응답, 안정화 뒤 단계별 재개, 장애 기록을 확인합니다.

`test_fault_injection_integration.py`는 가짜 노드에 위치 끊김, 카메라 오류, 정지 실패를 주입하고 재개까지 확인하는 ROS 통합 시험입니다. 외부 스크립트에서 실행합니다.

`test_route_terminal.py`는 ROS 실행기와 통신 없이 경로 실패와 Goal 거절·서버 미준비, 배정 경로의 정상 완료, 후보 확인 중 완료와 거절 뒤 미발견, 양쪽 정지와 종료를 확인합니다. 중단된 액션이 기본 결과값을 반환해도 미발견으로 저장하지 않는지 시험합니다.

`test_expanded_search.py`는 ROS 실행기와 통신 없이 구역 확대와 비중복 배정, 중복 Goal 방지, 확대 중 후보 수락·거절, 주행 실패와 미확인 구역, 최종 미발견을 확인합니다.

`test_expanded_search_integration.py`는 가짜 노드로 확대 탐색 중 발견, 미발견, 주행 실패를 확인합니다. ROS 통합 시험이므로 외부 스크립트에서 실행합니다.

`test_return_dock.py`는 ROS 실행기와 통신 없이 복귀 순서, 안전 조건 차단, 재시도 한도, 취소, 시간 초과, 복귀 중 새 신고를 확인합니다. `test_return_dock_integration.py`는 가짜 노드로 정상 복귀, 길 막힘, 위치 끊김, 주행 실패 뒤 자동 복귀를 확인하며 외부 스크립트에서 실행합니다.

`test_spot_verify.py`는 ROS 실행기와 통신 없이 기록 선택(오래된 기록·잘못된 좌표), 재확인 성공, 시간 초과·거절 뒤 일반 탐색, 정지 실패와 중단을 확인합니다.

`test_spot_verify_integration.py`는 합성 관측을 심고 가짜 노드로 재확인 성공과 실패를 확인합니다. ROS 통합 시험이므로 외부 스크립트에서 실행합니다.

`test_fakes_integration.py`는 가짜 노드로 안내 완료, 거절 후 중단, 도착 후 물건 없음의 세 흐름을 확인합니다. 구역 A의 기본 가짜 주행 시간은 두 지점에 각 2초로, 가짜 비전의 5초 탐지보다 짧습니다. 후보 확인 흐름에서는 로봇 1의 지점당 시간을 시험에서만 4초로 설정합니다. 이 변경의 ROS 통합 시험은 외부 스크립트에서 실행합니다.

ROS 통합 시험은 launch를 켜기 전에 시험 도메인(`187`)에 이전 관제가 남아 있는지 3초 동안 확인하고, 있으면 바로 실패합니다. 3초는 같은 PC의 노드를 발견하기 위한 여유이며 실측으로 정한 값이 아닙니다. pytest가 중간에 강제 종료되면 launch가 남을 수 있습니다. 이 확인은 3초 안에 발견하지 못한 관제를 놓칠 수 있으므로, 통합 시험을 돌리기 전에 `pgrep -af 'central_system|coordinator_node|fake_'`로도 확인합니다. 로봇 없이 빠르게 확인할 때는 `-k 'not integration'`으로 통합 시험을 제외합니다.

- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
