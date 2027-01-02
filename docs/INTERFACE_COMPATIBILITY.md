# TRACE 인터페이스·Vision·GUIDE·UI 호환성 감사 보고서 (`INTERFACE_COMPATIBILITY.md`)

- **감사 일시:** 2027-01-01 (KST)
- **감사 유형:** 읽기 전용 정적 코드 감사 (P1-C Vision·GUIDE / P1-D UI·REST/WS)
- **기준 문서:** `AGENTS.md`, `docs/01_business_requirements.md` ~ `docs/05_integration_guide.md`, `docs/GUIDE_USER_TRACKING.md`, `ros2_ws/src/trace_interfaces/`
- **검증 한계 명시:** 본 감사는 정적 소스 코드 대조만 수행했으며, 빌드·단위 시험·ROS 실행·실물 주행 시험은 수행하지 않았다. 과거 실험 기록의 FAKE 통과 결과는 실물 통과와 명확히 구분해 표기한다.
- **판정 기준:** `PASS`(계약·구현 정합) / `FAIL`(명백한 결함·미구현·계약 충돌) / `PARTIAL`(일부 정합·우회/제한/문서 괴리 존재) / `UNKNOWN`(실물·동적 근거 부족으로 미확정)

---

## 1. 핵심 지정 결함 3건 현재 코드 상태 요약

| # | 점검 대상 결함 | 현재 판정 | 코드 확인 결과 및 근거 |
|---|---|---|---|
| **(1)** | `backend/main.py` `translate()`의 영문 전달 | **`PARTIAL`** *(종단 간 실비전 기준 `FAIL`)* | **기존 문서와 코드 모순 확인:** `README.md`, `tools/integration/preflight.py:644-652`는 UI가 한글을 그대로 전달한다고 서술하지만, 현재 코드 `ros2_ws/src/trace_ui/backend/main.py:506-513, 541-542`에는 `translate(request)`가 **이미 구현**되어 있다. 단어장(`trace_ui/config/item_words.csv`, 90항목)에 등록된 6개 언어 물품·색상은 `Words.to_class()`/`to_colors()`(`words.py:136-151`)가 영문 클래스명·영문 색상으로 변환한다.<br>**잔존 결함 3건:** ① `features`(특징)는 번역하지 않고 원문을 전달하는데, 관제 `coordinator_node.py:2484-2487`이 `color + item_type + features`를 한 문자열로 결합해 `text_prompts=[raw_query_ko]`로 전달(`coordinator_node.py:837, 1176, 1215, 1459, 1525, 2617, 2651, 2687`)하므로 특징 입력 시 `"black bag 지퍼 있음"`처럼 비영문이 섞인다. ② `trace_perception/detector.py:7-10, 30-41`의 `head_word()`는 **마지막 낱말**로 파인튜닝 모델(지갑·여권)을 고르므로, 특징 문자열이 붙으면 파인튜닝 모델 분기가 깨진다. ③ 단어장에 없는 물품·색상은 `translate()`가 원문을 폴백 전달(`translated=False`)하며, 실제 비전 `perception_node.py:132-149`는 `raw_query_ko`를 무시하고 OPUS-MT 없이 `text_prompts`만 사용한다. |
| **(2)** | `route["sequence"]`가 `selected_zones`를 덮어써 확대 탐색이 생략되는 문제 | **`FAIL`** *(미해결)* | `ros2_ws/src/trace_ui/backend/route.py:102-117`의 `RoutePlanner.plan(visited)`가 미선택 잔여 구역 `rest`를 최단 순열로 뒤에 붙여 전 구역 목록 `sequence`를 생성하고, `ros2_ws/src/trace_ui/backend/main.py:535, 544`가 **`values["selected_zones"] = route["sequence"]`**로 덮어써 `/ui/submit_request`에 전송한다. 관제 `coordinator_node.py:2515-2517`이 `remaining_zones(zone_order, selected_zones)`로 `expansion_zones`를 계산하므로, 웹에서 1개 구역만 선택해도 `expansion_zones == []`가 되어 2단계 확대 탐색(`FC-05`)이 완전 생략되고, `FC-03` 현장 재확인 구역 필터(`coordinator_node.py:1397-1405`)도 전 구역으로 과확장된다. |
| **(3)** | `AdminView.js` `renderButtons`의 `BLOCKED` 상태 `FINISH` 비활성 | **`FAIL`** *(미해결 — UI 데드락)* | `ros2_ws/src/trace_ui/frontend/src/pages/AdminView.js:67-74`에 `const usable = {RESUME: stopped, ABORT: !ended, FINISH: (ended && mission.outcome !== "BLOCKED") || stopped};`(`71`)가 그대로 남아 있다. 관제 `coordinator_node.py:1656-1657, 1710-1720, 1860-1868, 1872-1877`은 경로 실패(`ROUTE_FAILED`, `mission_result=3`) 뒤 도크 복귀에 실패하거나 조건 미달이면 `mission_id`를 유지한 채 `CMD_FINISH`를 대기한다. 이때 Gateway `main.py:180-191`(`184-185`)이 `outcome="BLOCKED"`로 분류하므로 `ended=true`, `stopped=false`가 되어 `AdminView`의 `RESUME`/`ABORT`/`FINISH` 3개 버튼이 **모두 비활성**된다. `UserView.js:29, 227-228, 241-247`(`242`)와 `main.py:593-601`(`customer_commands`)도 `BLOCKED` 종료를 막아 웹 UI 영구 데드락이 발생한다(관리자 토큰 API 직접 호출 또는 ROS CLI만 가능). |

---

## 2. ROS 2 공통 인터페이스 (`trace_interfaces`, 16종 IDL) 정합성 대조

현재 `ros2_ws/src/trace_interfaces/CMakeLists.txt:19-37`에는 **16종(msg 8, srv 7, action 1)**이 등록되어 있다. 기존 설계 문서(`docs/03`, `docs/04`)와 `tools/integration/preflight.py:62-83`은 "14종"으로 표기되어 있어 제안 계약 2종(`GuideTrackingStatus`, `GuideKioskAuthorized`)과의 문서 차이가 존재한다.

| # | 종류 | 이름 | 채널 경로 | QoS / 방향 | 판정 | 근거 및 특이사항 |
|---|---|---|---|---|---|---|
| 1 | Msg | `RobotPose` | `/robot{1,2}/robot_pose` | `BEST_EFFORT`, `KEEP_LAST(5)` | **`PASS`** | `trace_navigation/pose_bridge.py:137-148`, `trace_fakes/fake_navigation_node.py:252-258`, `coordinator_node.py:357-361, 383-389`, `health_monitor_node.py:138-142, 149-155`, `ros_bridge.py:143` 정합 |
| 2 | Msg | `DetectionEvent` | `/robot{1,2}/perception/detections` | `RELIABLE`, `KEEP_LAST(10)` | **`PARTIAL`** | 타입·QoS 정합. 단 실비전 `perception_node.py:207-223`은 `zone_id=""` 빈 값 발행(관제 `detection_zone.py`가 임시 `zone_areas.yaml`·피드백으로 보정), 관제 `_on_detection`은 과거 타임스탬프·중복 `candidate_id`(좌표 상이 시) 미차단 및 합성/실측 관측 미구분(`coordinator_node.py:2208-2218`) |
| 3 | Msg | `GuardAlert` | `/robot{1,2}/perception/guard_alert` | `RELIABLE`, `KEEP_LAST(10)` | **`FAIL`** | 타입·QoS 정합. 그러나 실비전 `mode_logic.py:91-105` `GuardBranch.handle`은 재발견 시 `alerted`를 풀지 않고 `is_missing=false`도 발행하지 않음(가짜 노드 `fake_perception_node.py:265-268, 273-284`만 발행). 관제 `_on_guard_alert`에 타임스탬프/역순 검사 없음 |
| 4 | Msg | `PerceptionStatus` | `/robot{1,2}/perception/status` | `RELIABLE`, `KEEP_LAST(5)`, 1Hz | **`PARTIAL`** | 타입·QoS·1Hz 정합. 단 실비전 `perception_node.py:237-251`은 `MODE_IDLE`에서 `last_infer_stamp`를 갱신하지 않아, 검색 후 `IDLE` 복귀 시 `trace_monitor` `infer_timeout_sec(5.0s)`와 충돌(`ERR_DETECTOR_FAILURE` 오탐 위험) |
| 5 | Msg | `SystemHealth` | `/system/health_status` | `RELIABLE`, `TRANSIENT_LOCAL(10)` | **`PARTIAL`** | `health_monitor_node.py:129-135`, `coordinator_node.py:348-353, 416-422`, `ros_bridge.py:40-42, 104` 정합. 단 관제 `_on_system_health`(`coordinator_node.py:2139-2160`, `2140-2145`)은 6초 초과 오래된 메시지만 거르고 메시지 간 역순 타임스탬프는 미검사 |
| 6 | Msg | `MissionUiState` | `/mission/ui_state` | `RELIABLE`, `TRANSIENT_LOCAL(10)`, 4Hz+이벤트 | **`PARTIAL`** | 스키마·QoS 정합. 의미론 충돌: ① `RESULT_ABORTED(3)`이 길 막힘과 관리자 중단을 겸해 Gateway가 메모리 `self.stopped`로 임시 분기(`main.py:180-191`, `184-185`), ② `blocked_retry_count`를 관제가 갱신하지 않음(항상 0), ③ 장애 화면 `CMD_FINISH` 시 `recovery.hide_result=True`로 `RESULT_NONE(0)` 발행(`coordinator_node.py:524-526`, `525`) |
| 7 | Msg | `GuideTrackingStatus` | `/robot{1,2}/guide_tracking/status` | `RELIABLE`, `KEEP_LAST(5)` (제안 계약) | **`PARTIAL`** | `trace_interfaces/msg/GuideTrackingStatus.msg`, `coordinator_node.py:373-378`, `fake_guide_tracking_node.py:23-26` 정합. 팀 미합의 초안이며 실제 Vision 생산자 미구현 |
| 8 | Msg | `GuideKioskAuthorized` | `/ui/guide_kiosk_authorized` | `RELIABLE`, `KEEP_LAST(5)` (제안 계약) | **`FAIL`** | `trace_interfaces/msg/GuideKioskAuthorized.msg`, `coordinator_node.py:411-415`만 존재. 운영 `trace_ui/backend/ros_bridge.py`에 발행자 미구현, ROS 토픽 자체 발행자 인증 없음 |
| 9 | Srv | `SubmitLostItem` | `/ui/submit_request` | `RELIABLE` | **`FAIL`** | 타입 정합이나 UI가 전 구역을 `selected_zones`에 덮어써 `FC-05` 확대 탐색 생략(결함 2), `features` 원문 전달로 비전 프롬프트 오염(결함 1) |
| 10 | Srv | `ConfirmCandidate` | `/ui/confirm_candidate` | `RELIABLE` | **`FAIL`** | `main.py:565-567`, `ros_bridge.py`, `coordinator_node.py:2580-2722`의 타입·ID 검증·역할 전환은 정합. **결함:** `_on_detection`(`2231-2247`)이 팝업 상태를 먼저 발행한 뒤 `CMD_PAUSE`를 비동기로 요청하는데, 전송된 `CMD_PAUSE`로 주행 노드가 정지 확인 중(`STATE_PAUSING`, 최대 12초, `route_executor.py:198-215`, `navigation_node.py:95`)일 때 거절이 들어오면 `_srv_confirm_candidate`(`2707-2712`)가 바로 `CMD_RESUME`을 보내 `route_executor.py:189-192`에서 거절된다. 이후 정지가 끝나면 로봇은 `PAUSED`로 굳고 `_call_nav_control` `report`(`1296-1300`)가 실패를 경고 로그만 남기고 무시해 미션이 `SEARCHING`에 영구 정지한다(상세는 6-1절). |
| 11 | Srv | `ConfirmDeparture` | `/ui/confirm_departure` | `RELIABLE` | **`PARTIAL`** | 기본 모드(`guide_tracking_enabled=false`) 정합(`PASS`). 단 GUIDE 추적 ON 시 `GuideKioskAuthorized` 별도 토픽 없이는 `started=false` 거절(`coordinator_node.py:2743-2752`), UI 미연동 |
| 12 | Srv | `ControlMission` | `/ui/control_mission` | `RELIABLE` | **`FAIL`** | `CMD_RESUME(0)`, `CMD_ABORT(1)`, `CMD_FINISH(2)` 타입 정합. 그러나 ① `BLOCKED` 상태 웹 버튼 비활성으로 데드락(결함 3), ② `CMD_FINISH` 비동기 `IDLE` 전환 시차 미반영, ③ 기본 활성 정기 순찰(`PATROL`)은 관제가 빈 ID(`mission_id=""`) `CMD_ABORT`만 수락하나(`coordinator_node.py:2797-2805`), 웹 `AdminView.js:73`과 `POST /api/missions/{mission_id}/control`(`main.py:41, 604-605`)이 빈 ID를 차단해 웹 UI·API 모두 중단 불가(ROS CLI만 가능), ④ 끝난 미션의 도크 복귀 취소·정지 재확인은 관제가 끝난 미션 ID(`job.mission_id`, `_unconfirmed_mission_id`)도 수락하고(`coordinator_node.py:2806-2837`) Gateway `control`(`main.py:604-617`)도 관리자 요청을 그대로 전달해 웹 API 직접 호출은 가능하나 `AdminView.js:73` 버튼이 비활성이라 UI 조작 불가 |
| 13 | Srv | `NavControl` | `/robot{1,2}/nav_control` | `RELIABLE` | **`FAIL`** | `CMD_PAUSE(0)`, `CMD_RESUME(1)`, `CMD_STOP(2)` 및 12초(주행) vs 15초(관제) 타임아웃 정합. **결함:** ① PAUSE 처리 중(`STATE_PAUSING`) 후보 거절 시 `CMD_RESUME` 거절(`route_executor.py:189-192`) → `_call_nav_control` `report`(`coordinator_node.py:1296-1300`) 경고 로그만 남기고 무시 → `PAUSED` 고착·`SEARCHING` 영구 정지(6-1절), ② `_on_detection`(`2242-2247`)의 `CMD_PAUSE` 미전송/실패도 경고 로그만 남기고 재시도·`CMD_STOP` 미수행, 요청 후 무응답이면 응답 기한이 없어 경고조차 없음(`1281-1313`, 6-1절 3번), ③ `route_executor.py:442-456` `PAUSED` 중 SIGINT/SIGTERM 종료 hang(`N-1`), ④ `nav_client_wrapper.py:134-142` `_has_odom=False` 시 `is_odom_stopped()=True` 반환 |
| 14 | Srv | `SetPerceptionMode` | `/robot{1,2}/set_perception_mode` | `RELIABLE` | **`FAIL`** | ① 실비전 `perception_node.py:141-142`는 `MODE_PATROL_PLUS_RESEARCH=2` 거부(Fake는 수락), ② 관제 `coordinator_node.py:1252`가 순찰 외 모드에서 `Future` 응답(`success=false`) 미검사, ③ `raw_query_ko` 무시 및 `text_prompts` 한·영 혼합 전달(결함 1) |
| 15 | Srv | `ValidatePath` | `/navigation/validate_path` | `RELIABLE` (`robot1` 단독) | **`PARTIAL`** | `trace_navigation/navigation_node.py:155-161`, `fake_navigation_node.py:274-280` 제공. 관제(`coordinator_node.py`)·UI 모두 미호출(지도 선택 좌표 Costmap 보정 미연동) |
| 16 | Action | `ExecuteRoute` | `/robot{1,2}/execute_route` | Action (`TASK 0~5`) | **`PASS`** *(실물 `UNKNOWN`)* | `TASK_PATROL(0)` ~ `TASK_RETURN_DOCK(5)` 6종 모두 `trace_navigation`, `trace_fakes`, `trace_coordinator`에서 구현·연결 확인(단 실물 로봇 전체 통합은 미검증) |

---

## 3. Vision (`trace_perception`) vs `trace_fakes` vs Coordinator 정밀 감사

| 점검 항목 | 실제 `trace_perception` | 가짜 `fake_perception_node` | 판정 | 근거 및 영향 |
|---|---|---|---|---|
| 실행 구조·네임스페이스·YAML | `perception_node` / `trace_perception_node`, 로봇별 `/robot1`, `/robot2` 필수(`/` 시 `SystemExit`, `perception_node.py:51-53`), `perception.yaml` 17키 필수(`32-37, 54, 76-81`) | `fake_perception_node`, 로봇별 네임스페이스, `zones_file` + 시나리오 인자 | **`PASS`** | `central_system.launch.py:300-319`이 로봇별 네임스페이스 + `perception.yaml` 전달. 실비전 단독 `perception.launch.py`와 동일 계약 |
| 카메라 입력 토픽·QoS | `{ns}/oakd/rgb/image_raw/compressed`, `{ns}/oakd/stereo/image_raw/compressedDepth`, 각 `camera_info` (`BEST_EFFORT`, `depth=3`, `perception_node.py:103-114`) | 카메라 구독 없음 | **`PASS`** *(실물 `UNKNOWN`)* | `trace_params.yaml:10-11` 템플릿과 일치. 실물 카메라 연동 통합 시험은 미수행 |
| `SetPerceptionMode` 모드 지원 및 응답 검사 | `0(IDLE)`, `1(PATROL)`, `3(ACTIVE_SEARCH)`, `4(SPOT_VERIFY)`, `5(GUARD)`만 허용. `2(PATROL_PLUS_RESEARCH)`는 `ValueError` 거부(`perception_node.py:141-142`) | `0~5` 모두 수락(`fake_perception_node.py:29-36`) | **`PARTIAL`** | 현재 관제는 `0, 1, 3, 4, 5`만 호출해 당장 충돌은 없으나, `coordinator_node.py:1227-1256`이 순찰(`_advance_patrol_locked`) 외 모드에서 `Future` 응답(`success=false`)을 확인하지 않아 비전 거절 시 맹목 주행 위험 |
| 검색어 언어 (`raw_query_ko` vs `text_prompts`) | `raw_query_ko` 전혀 미참조. `text_prompts`가 비면 거부(`perception_node.py:132-144`). OPUS-MT 미구현. `detector.py:7-10, 30-41`이 `text_prompts`의 **마지막 낱말(`head_word`)**로 파인튜닝(`YOLO26s`) vs `YOLOE-26s` 분기 | `text_prompts`/`raw_query_ko` 무시, 파라미터 `item_label`(기본 `'black bag'`) 고정 발행 | **`FAIL`** | 결함 (1): UI `translate()`가 `item_type`/`color`를 영문화해도 관제가 `features` 원문을 결합해 `text_prompts`에 넣어 한·영 혼합 및 `head_word` 모델 분기 파괴. 미등록 단어·직접 ROS 한글 신고 시에도 비영문 그대로 전달 |
| 6중 후보 검증 구현 정합성 | `mode_logic.py:55-75` `RequestBranch`는 **단일 프레임**에서 `map_xyz != None`, `target` 반경(`0.6m`), `rejected` 반경(`0.6m`)만 검사 후 최고 `confidence` 1건 즉시 발행(`finished=True`). `depth_min_mm=200`, `depth_max_mm=10000` | 시간(`detect_after_sec=5.0`) + `active_zones` + `rejected_points`(`0.6m`)만 검사, `confidence=0.9` 고정 | **`PARTIAL`** | `docs/02`·`docs/04` 6-2절의 6중 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇 제외)과 현재 1차 뼈대 코드 간 괴리 존재. `active_zones` 필터도 실비전 미구현 |
| `DetectionEvent.zone_id` 처리 | `zone_id` 미설정(`""` 공백 발행, `perception_node.py:207-223`), `frame_id="map"` | 기본 `item_zone` 발행, `omit_zone_id:=true`로 공백 재현 가능 | **`PASS`** *(보정 의존)* | 관제 `detection_zone.py:20-37`이 `reported_zone → map_xy(zone_areas.yaml) → search_feedback` 순으로 보정. 단 `zone_areas.yaml`은 미실측 임시값 |
| `GuardAlert` 가림 감지 및 복구 | `mode_logic.py:78-105` `GuardBranch`: `missing_sec > guard_missing_sec(5.0)` 초과 시 `is_missing=True` 1회 발행. **재발견 시 `missing_sec=0.0`만 초기화하고 `alerted=False`/`is_missing=False` 미발행** | `guard_missing_after_sec` 후 `True`, `guard_recover_after_sec` 후 `False` 발행(`fake_perception_node.py:260-284`) | **`FAIL`** | 실비전에서는 한 번 5초 가림 경보가 뜨면 물품이 다시 보여도 UI 가림 배너가 미션 종료까지 해제되지 않고, 이후 재가림도 재발행되지 않음 |
| 탐지 오류 복구 (`ERR_DETECTOR_FAILURE`) | `perception_node.py:186-194`: `detector.detect()` 예외 시 `self.detector_failed = True`, 다음 `detect()` 성공 시 `False` 복구. **단 `MODE_IDLE`에서는 `self.branch is None`으로 `process_latest()` 조기 반환(`164-165`)해 추론 미실행** | `error_code` 파라미터로 수동 주입·해제 | **`PARTIAL`** | ① **`PAUSED_FAULT` 중 복구(`PASS`):** 관제 `fault_recovery.py:64-69` + `coordinator_node.py:829-840`이 `PAUSED_FAULT` 중 `MODE_IDLE` + `ERR_DETECTOR_FAILURE` 로봇에 `MODE_ACTIVE_SEARCH`를 보내 추론 성공 시 자동 해제 유도.<br>② **비활성/`IDLE` 중 잔존(`FAIL`):** 중단·종료·완료 후 `MODE_IDLE`로 돌아간 상태에서는 관제가 재추론을 유도하지 않으므로 `ERR_DETECTOR_FAILURE`가 영구 잔존해 신규 신고를 계속 거절(비전 노드 재시작 필요).<br>③ **모델 로드 실패(`PARTIAL`):** `perception_node.py:83-90` `_load_detector()`가 `__init__`에서 `time.sleep(5.0)` 무한 재시도(서비스·토픽 미생성, 관제 `require_ready_before_submit=true`가 출발은 차단). |
| 카메라 단절 감지 (`ERR_CAMERA_LOST`) | `perception_node.py:247-248`: `last_pair_time is None` 또는 `> camera_timeout_sec(3.0)` 시 `ERR_CAMERA_LOST` 발행 | `error_code` 수동 주입 또는 `publish_status=false` | **`PASS`** *(실물 `UNKNOWN`)* | 카메라 복구 시 `on_pair()`가 `last_pair_time`을 갱신해 `ERR_CAMERA_LOST` 자동 해제 |
| `MODE_IDLE` × Monitor `infer_timeout_sec` 충돌 | `last_infer_stamp`는 최초 `Time(0)`으로 시작해 한 번 추론 성공하면 그 시각을 유지하며, `MODE_IDLE`에서는 갱신되지 않음(`perception_node.py:62, 193`) | 매 1초 `last_infer_stamp = header.stamp` 갱신(`fake_perception_node.py:298`) | **`FAIL`** *(Real + Monitor ON)* | `trace_monitor/health_evaluator.py:380-389`는 `mode`를 보지 않고 `last_infer_stamp_ros is not None`이면 `now_ros - last_infer_stamp_ros > infer_timeout_sec(5.0)`일 때 `SEVERITY_CRITICAL / ERR_DETECTOR_FAILURE`를 발행한다. 즉 실비전이 한 번 탐색한 뒤 `MODE_IDLE`로 내려오면 5초 뒤 Monitor가 장애로 오판한다(FAKE에서는 가짜 노드가 매초 갱신해 가려졌음). |

---

## 4. GUIDE 사용자 추적 (`guide_tracking.py` · `coordinator_node.py` · `fake_guide_tracking_node.py`) 감사

- **설계 기준:** `docs/GUIDE_USER_TRACKING.md` (팀 미합의 제안 계약, `guide_tracking_enabled: false` 기본 꺼짐)
- **이전 FAKE 검증 근거:** `experiments/final_guide_integration/20270101-160646-a0a7/README.md` (G01~G15 + GUIDE 우선 복귀 17/17 FAKE 통과; 단 G10 주행 `FAILED` 동시 주입은 `HOLD`, `PAUSED` 종료 시 7건 `SIGKILL` 정리).

| 점검 항목 | 판정 | 코드 근거 및 세부 분석 |
|---|---|---|
| 기본 비활성 정책 및 격리 | **`PASS`** | `trace_params.yaml:19`, `coordinator_node.py:254`: `guide_tracking_enabled=False` 기본. 꺼져 있으면 `/robot{1,2}/guide_tracking/status`, `/robot{1,2}/odom`, `/ui/guide_kiosk_authorized` 구독 자체를 생성하지 않아 기존 동작에 무영향(`coordinator_node.py:373-382, 411-415`) |
| 키오스크 인증 게이트 및 지연/타 미션 차단 | **`PARTIAL`** *(관제 `PASS` / UI `FAIL`)* | 관제 `coordinator_node.py:956-966` & `guide_tracking.py:46-50`: `ROLE_SWITCHING` + `waiting_departure_confirm=True` + 픽업 도착 시각 이후(`stamp > _guide_pickup_arrived_at`) + `freshness(1.0s)` 이내 + 첫 성공 1회만 수락. `ConfirmDeparture`만으로 에스코트 시작 불가(`coordinator_node.py:2743-2752`). **결함:** 운영 UI/Gateway에 `/ui/guide_kiosk_authorized` 발행 및 QR/PIN 검증이 없어 실제 환경에서는 활성화 시 안내 시작 불가 |
| 이용객 유실(`lost`) 감지 및 `CMD_PAUSE` | **`PASS`** *(FAKE 확인 / 실물 `UNKNOWN`)* | `guide_tracking.py:95-103, 120-124`: `subject_visible=False` 또는 `same_subject=False` 시 `loss_since` 기록, `loss_delay(0.75s)` 이상 지속되면 `should_pause=True` → `coordinator_node.py:1022-1084`가 현재 GUIDE 로봇에만 `NavControl.CMD_PAUSE` 전송(GUARD 유지). **주의:** `_fault_tick` 주기(0.5s)가 더해져 실지연은 0.75~1.25s(FAKE 관측 0.76~1.08s), 실물 제동 거리 미측정 |
| 장기 유실 잠금 (`guide_long_loss_sec`) | **`PASS`** *(FAKE 확인 / 실물 `UNKNOWN`)* | `guide_tracking.py:127-129`, `coordinator_node.py:988-989, 1043`: 유실 지속 `>= 15.0s` 시 `self.failure`를 래치해 이후 이용객이 재등장해도 자동 `CMD_RESUME`을 영구 차단하고 관리자 중단/재요청 안내 문구 발행 |
| 재획득(`tracked`) 및 `CMD_RESUME` 안전 게이트 | **`PASS`** *(FAKE 확인 / 실물 `UNKNOWN`)* | `coordinator_node.py:1044-1060`, `guide_tracking.py:112-117`: ① 긍정 `PAUSE` 응답(`pause_ack`), ② 응답 이후 촬영·수신된 신선 정지 `odom`(`stamp > ack_ros`, `received > ack_mono`, `freshness <= 1.0s`, 선속도 `<= 0.01 m/s`, 각속도 `<= 0.01 rad/s`), ③ 동일 `subject_token` + `subject_visible=True` + `same_subject=True`, ④ `stable_delay(0.5s)` 이상 연속(단조 시계와 `capture_stamp` 증가 모두 검증), ⑤ 기존 건강 조건(`_runtime_issues_locked()==[]`) 5중 게이트 통과 시에만 `CMD_RESUME` 발행. 또한 `RESUME` 응답 대기 중 추적 중단 시 즉시 `PAUSED_FAULT` 전환(`coordinator_node.py:1030-1036`) |
| 타인 재획득(`other`) 차단 | **`PARTIAL`** *(관제 `PASS` / 실제 Vision `FAIL`)* | 관제 `guide_tracking.py:95-98`: `ConfirmDeparture` 시점에 고정된 `self.subject`와 `sample.subject == self.subject` AND `sample.same_subject == True`를 동시에 요구해 토큰 변경·`same_subject=False` 시 `RESUME` 차단(FAKE `other` 모드 0건 재개 확인). **한계:** 동일인 판별을 수행하는 실제 Vision 생산자(Re-ID/추적기)가 미구현 |
| 영상·스트림·추론 단절 및 변조 (`camera`, `inference`, `silent`, `stale`, `duplicate`, `reverse`) | **`PASS`** *(관제·FAKE 확인 / 실물 `UNKNOWN`)* | `guide_tracking.py:54-92, 120-124`: ① `stream_ok=False`/`active=False`/`inference_ok=False`, ② `now - received > 1.0s`(`silent`), ③ `ros_now - stamp > 1.0s` 또는 `capture_stamp <= authorized_at` 또는 `capture > inference > stamp` 위반(`stale`), ④ `session_id` 변경·`sequence` 비증가·`stamp` 비증가(`duplicate`/`reverse`) 모두 `accept()` 거부 또는 유예 없는 즉시 `should_pause=True` 처리. `PAUSE`/`RESUME` 실패·타임아웃·정지 odom 미확인(`15.0s`) 시 `PAUSED_FAULT` 래치(`coordinator_node.py:1037-1054, 1076-1078, 1101-1103`) |
| 후방 USB/SSH 영상 파이프라인 및 실제 생산자 | **`FAIL`** | `fake_guide_tracking_node.py`만 존재. 실제 USB 웹캠 수신, SSH/MJPEG 스트리밍, 후방 YOLO/Re-ID 추론 노드, 시계 동기화·원격 프로세스 정리는 미구현 |
| 정상 인계 후 GUIDE 우선 도크 복귀 | **`PASS`** *(FAKE 확인 / 실물 `UNKNOWN`)* | `coordinator_node.py:2990-2997`: `ARRIVED_HANDOFF` 완료 후 `CMD_FINISH` 시 `robots = (self.guide_robot, self.guard_robot)` 순서로 도크 복귀(FAKE 2건 양방향 순서 확인). 단 실물 공간 여유·충돌 미검증 |

---

## 5. UI 흐름, REST/WS 계약, 데드락, 모바일/QR 감사

### 5-1. REST / WebSocket 엔드포인트 계약 대조

| 엔드포인트 | 설계 문서(`docs/03` 6-2) | 실제 코드(`trace_ui/backend/main.py`) | 판정 | 근거 및 차이 |
|---|---|---|---|---|
| `GET /api/zones` | `zones.yaml` 조회 | `main.py:408-410`, `contract.py:63-68` (`zones.yaml` + `zone_areas.yaml` 병합) | **`PASS`** | 좌표는 `zones.yaml` 기준, 임시 사각형 `area`만 부가 |
| `POST /api/prompts/normalize` | `trace_ui/README.md:6` 명시 | **미구현** (`main.py`에 라우트 없음) | **`FAIL`** | 대신 `GET /api/words` + `POST /api/missions` 내부 `translate()` 사용. 문서/계약 정리 필요 |
| `POST /api/missions` | `/ui/submit_request` 연동 | `main.py:517-561` | **`FAIL`** | ① `values["selected_zones"] = route["sequence"]`(`544`)로 확대 탐색 무력화(결함 2), ② `features` 원문 전달(결함 1), ③ 수락 시 비공식 토픽 `/ui/zone_order` 발행(`main.py:559`, 구독자 없음) |
| `POST /api/candidates/{id}/decision` | `/ui/confirm_candidate` 연동 | `main.py:565-567` | **`PASS`** | `candidate_id` + `mission_id` + `accept` 전달 정합 |
| `POST /api/missions/{id}/departure` | `/ui/confirm_departure` 연동 | `main.py:570-572` | **`PARTIAL`** | 기본 모드 정합. GUIDE 추적 ON 시 키오스크 인증 미연동 |
| `POST /api/missions/{id}/contact` | `report_contacts` 저장 | `main.py:577-587`, `store.py:74-87` | **`PASS`** | 국제번호 검증, 별도 `contacts.sqlite3`(`0o600`, `secure_delete`, 30일 만료) 분리 저장 |
| `POST /api/missions/{id}/control` | `/ui/control_mission` 연동 | `main.py:604-617` | **`PARTIAL`** | API 자체는 `admin` 토큰으로 활성 `mission_id`의 `RESUME`/`ABORT`/`FINISH`를 전달하며, 활성 미션 여부를 별도 검사하지 않으므로 **종료 후 도크 복귀 중·정지 미확인 상태에서도 끝난 미션 ID(`job.mission_id`, `_unconfirmed_mission_id`)로 `POST /api/missions/<끝난 미션 ID>/control`(`ABORT`)을 호출하면 취소·정지 재확인이 동작한다**(`coordinator_node.py:2806-2837`). 단 ① `customer_commands`(`593-601`)는 `BLOCKED` 미허용, ② `AdminView.js:71`이 `BLOCKED`에서 `FINISH` 버튼 비활성(결함 3), ③ `AdminView.js:73`이 `!mission?.mission_id`일 때 모든 버튼을 비활성화해 종료 후 복귀 취소·정지 재확인을 UI 버튼으로 조작 불가, ④ 경로 인자 `mission_id: Text`(`main.py:41`, `min_length=1`)가 빈 문자열을 허용하지 않아 **빈 ID만 수락하는 정기 순찰(`PATROL`, `coordinator_node.py:2797-2805`) 중단용 `CMD_ABORT`는 웹 API로도 전달 불가**(ROS CLI만 가능) |
| `GET /snapshots/{mission_id}/{filename}` | 스냅샷 정적 서빙 | `main.py:621-633` | **`PASS`** | 경로 정규식(`ID`) 검증, `items`(직원), `patrol`(직원·관리자) RBAC 적용 |
| `WS /ws/status` | `MissionUiState` + `SystemHealth` 푸시 | `main.py:216-231, 637-677`, `ros_bridge.py:103-104` | **`PASS`** | `TRANSIENT_LOCAL` 초기 상태 전달, 비관리자에게 `robot1_*`/`robot2_*`/`health`/`route` 차단. 단 `outcome`은 Gateway 메모리 `self.stopped` 기반 임시 추론 |
| 추가 엔드포인트 (`/api/login`, `/api/signup*`, `/api/items`, `/api/reports`, `/api/observations`, `/api/unresolved`, `/api/robots/{id}/camera`, `/api/robot-logs`, `/api/map`, `/api/words`) | `docs/03` 미명세 (`trace_ui/README.md`에만 기술) | `main.py:336-501` | **`PARTIAL`** | 구현 및 RBAC(`401/403`) 정상. 단 HTTPS·로그인 시도 횟수 제한 미구현(`trace_ui/README.md:53`), 설계 문서 동기화 필요 |

### 5-2. UI 상태 흐름, 데드락 및 핵심 9개 시나리오 판정

| # | 검증 항목 | 판정 | 코드 근거 및 실제 동작 |
|---|---|---|---|
| 1 | **도크 복귀 실패 길 막힘 시 웹 UI 영구 데드락 (결함 3)** | **`FAIL`** | `AdminView.js:67-74`(`FINISH: (ended && mission.outcome !== "BLOCKED") || stopped`, `71`), `UserView.js:29, 227-228, 241-247`(`242`), `main.py:180-191, 593-601`. 복귀 성공 시 관제가 자동 `IDLE`로 돌아가지만(`coordinator_node.py:1872-1877`), 복귀 실패·차단 시 `mission_id`와 `mission_result=3`이 유지돼 `AdminView` 3개 버튼 전부 비활성 + `UserView` 재신고 거절로 **완전 데드락** |
| 2 | **선택 구역 덮어쓰기로 인한 확대 탐색(`FC-05`) 생략 (결함 2)** | **`FAIL`** | `route.py:102-117` + `main.py:544` (`values["selected_zones"] = route["sequence"]`). 1개 구역만 골라도 전 구역 전달 → `expansion_zones = []` |
| 3 | **`FINISH` 접수 응답 vs 실제 `IDLE` 전환 비동기 레이스** | **`PARTIAL`** | `coordinator_node.py:2898`은 양 로봇 정지 확인 전 즉시 `res.success = True` 반환. `UserView.js:243-246`은 `result.success`만 보고 즉시 `goHome()` 호출해 직후 신규 신고 시 `이미 진행 중인 미션이 있습니다` 거절 가능 |
| 4 | **`PAUSED_FAULT`(`FC-09`) 표시 및 `CMD_RESUME` 전달** | **`PASS`** *(이용객 문구 `PARTIAL`)* | `AdminView.js:69-71, 170-186, 199-216`에서 `FC-09` 배너·오류코드 표시 및 `RESUME`/`ABORT`/`FINISH` 활성, 정확한 `mission_id` 전달. `StaffView.js:63-64` `"로봇 점검 중"` 표시. 단 장애 화면 `CMD_FINISH` 후 이용객에게는 일반 종료와 동일한 `"요청이 종료되었습니다."`만 표시 |
| 5 | **기본 활성 정기 순찰(`PATROL`, `FC-02`) 자율 출발 및 웹 정지 불가** | **`FAIL`** *(안전·운영 결함)* | `trace_params.yaml:36`과 `coordinator_node.py:224`의 `patrol_interval_sec` 기본값이 **3600.0초(기본 켜짐)**이다. `coordinator_node.py:637-671` `_patrol_tick_locked`는 `IDLE`에서 준비 조건이 맞으면 **신고 없이 두 로봇을 자동 출발**시킨다(`TASK_PATROL`, `mission_id=""`). 관제는 빈 `mission_id=""`의 `CMD_ABORT`만 순찰 정지로 수락하지만(`coordinator_node.py:2797-2805`), `AdminView.js:73`이 `!mission?.mission_id`일 때 모든 제어 버튼을 비활성화하고 `POST /api/missions/{mission_id}/control`(`main.py:41, 604-605`)도 빈 `mission_id`를 허용하지 않아 **웹 UI와 웹 API 어느 쪽으로도 순찰 중인 실물 로봇을 멈출 수 없다**(ROS CLI만 가능). |
| 6 | **끝난 미션의 도크 복귀 취소 및 정지 재확인 UI** | **`PARTIAL`** *(웹 API `PASS` / UI 버튼 `FAIL`)* | 관제 `_srv_control_mission`(`coordinator_node.py:2806-2837`)은 빈 ID뿐 아니라 **끝난 미션의 ID(`job.mission_id`, `_unconfirmed_mission_id`)도 `CMD_ABORT`로 수락**하고, Gateway `main.py:604-617` `control`은 활성 미션 여부를 검사하지 않고 관리자 요청을 그대로 전달한다. 따라서 관리자 토큰으로 `POST /api/missions/<끝난 미션 ID>/control`에 `ABORT`를 호출하면 도크 복귀 취소와 정지 재확인이 동작한다. 그러나 `AdminView.js:73`은 `mission.mission_id`가 비어 있는 종료 뒤 상태에서 모든 제어 버튼을 비활성화하므로 **관리자 화면 버튼으로는 조작할 수 없다**(관리자 토큰 웹 API 직접 호출 또는 ROS CLI 필요). |
| 7 | **`RESULT_ABORTED(3)` 길 막힘 vs 관리자 중단 구분** | **`PARTIAL`** | `main.py:180-191`(`184-185`): 이 Gateway를 통해 `ABORT`를 보냈는지(`self.stopped` 메모리 dict)로만 구분. ROS CLI로 중단하거나 Gateway 재시작 시 관리자 중단도 `BLOCKED`로 오분류됨 |
| 8 | **`blocked_retry_count` 3회 제한 연동** | **`FAIL`** | `UserView.js:7, 144-145`와 `main.py:188`은 `blocked_retry_count < 3`으로 `[다시 찾기]`를 제어하나, 관제 `coordinator_node.py:326`은 `self.blocked_retry_count = 0`에서 **증가시키는 코드가 없어** 제한이 실제로 작동하지 않음 |
| 9 | **모바일 웹 / 미션 전용 QR / 키오스크 4자리 PIN 인증** | **`FAIL`** *(미구현)* | `docs/GUIDE_USER_TRACKING.md`에 정의된 미션 전용 QR 코드 발급, 모바일 추적 뷰, 키오스크 4자리 PIN 검증, `/ui/guide_kiosk_authorized` 발행 코드가 `trace_ui/backend/` 및 `trace_ui/frontend/` 전체에 존재하지 않음(`UserView.html:5`의 `<meta name="viewport">`만 존재) |

---

## 6. AMR (`trace_navigation`) vs `trace_fakes` vs Coordinator 정합성 요약

| 항목 | 실제 `trace_navigation` | 가짜 `fake_navigation_node` | 판정 | 근거 및 주의사항 |
|---|---|---|---|---|
| `ExecuteRoute` 6종(`TASK 0~5`) & 구역 집계 | `route_executor.py` `reserve_goal`, `compute_zone_summary` | 실제 `RouteExecutor` 그대로 상속(`fake_navigation_node.py:180`) | **`PASS`** *(실물 통합 `UNKNOWN`)* | 관제 `TASK_PATROL(0)`, `TASK_SEARCH(1)`, `TASK_SPOT_VERIFY(2)`, `TASK_GUIDE_PICKUP(3)`, `TASK_GUIDE_ESCORT(4)`, `TASK_RETURN_DOCK(5)` 모두 연결 확인 |
| `CMD_STOP` 정지 확인 타임아웃 | 최대 12초(`navigation_node.py:95`), `odom` 속도 `<=0.02 m/s, 0.05 rad/s` 확인 | 즉시 `OUTCOME_CANCELED`, `reject_stop`으로 실패 주입 | **`PARTIAL`** | 관제 `15.0s > 12.0s` 정합. **주의:** `nav_client_wrapper.py:134-142` `is_odom_stopped()`는 `_has_odom=False`(odom 미수신)일 때 `True`를 반환하므로 실물에서 `/robot{1,2}/odom` 발행 사전 확인 필수 |
| `CMD_PAUSE` 중 노드 정상 종료 (SIGINT/SIGTERM) | `route_executor.py:442-456` `_wait_while_paused()`가 `context.ok()`를 검사하지 않음 | 동일 코드 상속 | **`FAIL`** | `PAUSED` 상태에서 SIGINT/SIGTERM 시 프로세스가 종료되지 않아 `ros2 launch`가 15초 뒤 `SIGKILL` 강제 종료(FAKE 9/9 재현, `N-1`/`B-1`) |
| `CMD_PAUSE` 처리 중 후보 거절 시 `CMD_RESUME` 거절 및 탐색 고착 | `route_executor.py:189-215`(`STATE_PAUSING` 중 `CMD_RESUME` 거절) × `coordinator_node.py:2231-2247, 2707-2712, 1296-1300` | 동일 `RouteExecutor` 상속 | **`FAIL`** | 정지 확인(최대 12초) 전에 거절하면 `CMD_RESUME`이 거절되고 경고 로그만 남은 채 `PAUSED`로 굳어 일반 탐색이 영구 정지(상세 6-1절) |
| 웨이포인트 스캔 소요 시간 차이 | `enable_waypoint_scan=True`(구역 최종 지점 360° 4단계 `Spin` + 2초 대기) | `waypoint_dwell_sec=0.0`, `enable_waypoint_scan=False` | **`UNKNOWN`** *(실물 측정 필요)* | 실물은 구역당 16~25초 추가 소요. `spot_verify_timeout_sec(90s)`, `patrol_timeout_sec(900s)` 실물 재검증 필요 |
| `/ui/zone_order` 토픽 | 구독자 없음 | 구독자 없음 | **`PARTIAL`** | `trace_ui/backend/ros_bridge.py:183-184`이 발행하나 어느 패키지에도 구독 코드 없음(`contract.py:15` 임시값) |

### 6-1. 후보 거절 `PAUSE`/`RESUME` 경합 및 비-STOP `NavControl` 실패 누락 상세

1. **후보 거절 뒤 탐색 영구 정지 (`ConfirmCandidate` × `NavControl`, `FAIL`)**
   - **근거:** `trace_coordinator/coordinator_node.py` `_on_detection`(`2231-2247`), `_srv_confirm_candidate`(`2707-2712`), `_call_nav_control` 내부 `report`(`1296-1300`); `trace_navigation/route_executor.py` `handle_nav_control`(`189-215`), `_wait_while_paused`(`442-456`); `trace_navigation/navigation_node.py` `TraceNavigationNode.__init__`(`95`, `stop_wait_timeout_sec=12.0`).
   - **발생 순서 및 재현 조건:**
     1. `_on_detection`은 잠금 안에서 `WAITING_USER_CONFIRM`으로 바꾸고 **후보 팝업 상태를 먼저 발행**한다(`2231-2240`). 그 뒤 잠금을 풀고 두 로봇에 `CMD_PAUSE`를 차례로 요청한다(`2242-2247`). 전송은 비동기이며 정지 응답을 기다리지 않는다. 따라서 팝업이 보인다고 `CMD_PAUSE`가 전송됐거나 로봇이 멈춘 것은 아니다.
     2. `CMD_PAUSE`가 실제로 전송된 경우, 주행 노드는 Nav2 취소와 odom 정지를 확인하는 동안 `STATE_PAUSING`에 머문다(`route_executor.py:198-215`, 서비스 응답 대기 최대 12초).
     3. 이 구간에서 이용객이 후보를 거절(`accept=false`)하면 `_srv_confirm_candidate`(`2707-2712`)가 바로 `CMD_RESUME`을 보낸다.
     4. `route_executor.py:189-192`는 `self._state != STATE_PAUSED`이므로 `success=false`로 재개를 거절한다.
     5. 이후 정지 확인이 끝나면 주행 노드는 `_wait_while_paused`(`442-456`)에서 `STATE_PAUSED` 상태로 남는다.
     6. `_call_nav_control`의 `report`(`1296-1300`)는 `batch is None`(정지 배치가 아님)이므로 `CMD_RESUME` 실패를 경고 로그만 남기고 무시한다.
   - **구분할 분기 — 상태 변경에 따른 `CMD_PAUSE` 전송 생략:** 팝업 발행과 `CMD_PAUSE` 요청 사이에 거절이 먼저 처리되면 위 고착과 다른 결과가 된다.
     - `_call_nav_control`(`1274-1280`)은 전송 직전에 상태와 미션 ID를 다시 확인한다. 상태가 이미 `SEARCHING`이면 `CMD_PAUSE`를 보내지 않고 **경고 없이 반환**한다. 이는 전송 실패가 아니라 뒤늦은 정지를 막는 의도된 생략이다. 검사는 로봇마다 하므로 첫 로봇에만 전송되고 둘째 로봇은 생략될 수도 있다.
     - 생략된 로봇이 경로를 주행 중(`STATE_RUNNING`)이면 뒤이은 `CMD_RESUME`은 `"일시 정지 상태가 아니어서 재개할 수 없습니다."`로 거절되고(`route_executor.py:189-192`) 경고가 남는다. 로봇은 멈춘 적이 없으므로 탐색을 계속하며, 이 분기만으로는 `STATE_PAUSED` 고착이 생기지 않는다.
     - `_on_detection`의 완료 로그(`2248-2250`)는 생략 여부와 관계없이 `두 로봇 CMD_PAUSE`라고 남으므로 전송 증거로 쓸 수 없다.
     - **재현 방법(미실행):** 격리된 Fake 환경에서 시험용 래퍼로 관제의 첫 `_call_nav_control(CMD_PAUSE)` **호출 직전**을 지연시킨다. 주행 노드의 응답을 늦추면 이미 전송된 뒤이므로 이 분기가 재현되지 않는다. 남은 탐색 경로가 있는 일반 탐색 후보를 팝업 발행 직후 거절하고 지연을 푼 뒤, 로봇별 `nav_control` 요청에 `CMD_PAUSE` 없이 `CMD_RESUME`만 있는지와 탐색이 계속되는지 확인한다.
   - **위험(`CMD_PAUSE`가 전송된 뒤 거절한 경우):** 미션은 `SEARCHING`에 머물고 로봇은 `PAUSED` 상태로 움직이지 않는다. 일반 탐색(`TASK_SEARCH`)에는 제한 시간도 없어 운영자가 수동 중단하기 전까지 미션이 영구 정지한다.
   - **권고 수정:** 관제에서 `CMD_PAUSE` 완료 확인 뒤에만 `CMD_RESUME`을 보내도록 PAUSE 진행·완료 상태를 추적하거나(PAUSE 중 거절 시 응답 완료 후 재개 전송), `CMD_RESUME` 실패 시 재시도 또는 `PAUSED_FAULT`/안전 정지로 전환한다.
   - **검증 방법(미실행):** 격리된 Fake 환경에서 `STATE_PAUSING`을 붙잡아 둔 채 거절한다. `CMD_PAUSE`의 **서비스 응답 전달만 늦추면 안 된다.** `_wait_while_paused`는 `STATE_PAUSED`로 바꾼 뒤(`447-449`) 서비스에 완료를 알리므로(`450`), 그때는 이미 `STATE_PAUSED`여서 `CMD_RESUME`이 성공할 수 있고 경합 수정 여부를 판별할 수 없다.
     1. **지연 위치:** 시험용 `FakeRouteExecutor` 하위 클래스에서 `_wait_while_paused` 진입 직후, 원래 함수를 호출하기 **전**에 시험용 이벤트를 기다리게 한다. 이 지점은 `STATE_PAUSED` 전환 직전이며 잠금을 잡지 않아 `CMD_RESUME`도 처리된다. Fake 이동은 요청 즉시 멈추므로 이 대기가 정지 확인 지연을 대신한다.
     2. **상태 확인:** 남은 탐색 경로가 있는 로봇이 `execute_route`를 실행 중(`STATE_RUNNING`)일 때 일반 탐색 후보를 발생시킨다. 대상 로봇이 `CMD_PAUSE`를 받고 위 지연 지점에 도달했으며 `get_state()`가 `STATE_PAUSING`인지 확인한다. 아니면 이 시험은 무효다.
     3. **거절:** 지연을 유지한 채 `/ui/confirm_candidate`(`accept=false`)를 호출하고, `processed=true` 응답 뒤에도 `STATE_PAUSING`인지 확인한다.
     4. **지연 해제:** 현재 코드에서는 `CMD_RESUME`이 `success=false`로 거절된 것을 확인한 뒤 푼다. 수정 후 코드는 정지 완료까지 `CMD_RESUME`을 보내지 않을 수 있으므로 3번 확인 뒤 푼다. `CMD_PAUSE` 접수부터 해제까지는 Fake의 대기 한도인 기본 7초(`RouteExecutor.__init__`의 `stop_wait_timeout_sec`, 실물은 12초)보다 짧아야 한다. 넘기면 `CMD_PAUSE` 실패라는 다른 조건이 된다.
     5. **판정:** 현재 코드는 해제 뒤 미션이 `SEARCHING`인데 대상 로봇이 `STATE_PAUSED`에 남으면 결함이 재현된 것이다. 수정 후에는 `STATE_PAUSED` 전환 뒤 `CMD_RESUME`이 성공해 남은 웨이포인트 주행을 이어 가거나, 권고 수정에 따른 안전 정지·`PAUSED_FAULT` 전환이 일어나야 한다.
2. **후보 확인 대기 중 `CMD_PAUSE` 미전송/실패 무대응 (`_on_detection` × `_call_nav_control`, `FAIL`)** — 서비스 미준비·전송 예외·실패 응답처럼 `report`에 오류가 전달되는 경우다. 1번의 의도된 전송 생략과 3번의 무응답은 포함하지 않는다.
   - **근거:** `trace_coordinator/coordinator_node.py` `_on_detection`(`2242-2247`), `_call_nav_control`(`1260-1313`, 특히 `report` `1296-1300`); `trace_navigation/route_executor.py` `handle_nav_control`(`198-201`).
   - **재현 조건:** 탐색 경로를 실행 중인 로봇의 `nav_control` 서비스가 내려갔거나 `CMD_PAUSE`에 `success=false`를 반환하는 상태에서 후보 이벤트를 발생시킨다.
   - **위험:** `report`가 경고 로그만 남기고 재시도나 `CMD_STOP`을 수행하지 않아, 화면은 후보 확인 대기(`WAITING_USER_CONFIRM`)인데 로봇은 계속 주행할 수 있다.
   - **권고 수정:** **진행 중인 탐색 경로가 있는 로봇**에 대해 후보 발견 `CMD_PAUSE`가 미전송되거나 실패하면 재시도 또는 `CMD_STOP`/`PAUSED_FAULT` 전환을 수행한다. 단 `_on_detection`은 구역이 없거나 이미 탐색을 마쳐 `STATE_IDLE`인 로봇에도 `CMD_PAUSE`를 보내며 이때 `handle_nav_control`(`route_executor.py:200-201`)은 `"실행 중인 경로가 없습니다."`와 함께 `success=false`를 돌려주므로, 진행 중인 경로가 없는 로봇은 장애 전환 대상에서 제외(애초에 활성 경로가 있는 로봇에만 전송하거나 `STATE_IDLE` 정상 거절을 예외 처리)해야 정상 후보 발견이 `PAUSED_FAULT`로 오전환되지 않는다.
   - **검증 방법:** ① 탐색 경로를 실행 중인 로봇의 `nav_control` 서비스만 중단하거나 `reject_pause=true`로 설정해 후보를 발생시키고 관제가 정지·장애 전환하는지 확인하며, ② 한 로봇의 탐색이 이미 끝난 뒤 다른 로봇이 후보를 발견했을 때 불필요한 `PAUSED_FAULT`로 전환되지 않는지도 함께 확인한다.
3. **후보 확인 `CMD_PAUSE` 요청 후 무응답 시 감시 기한 없음 (`_call_nav_control`, `FAIL`)**
   - **판정 범위:** 소스 대조로 확인한 결함이며, Fake 재현과 실물 확인은 모두 미실행이다.
   - **근거:** `trace_coordinator/coordinator_node.py` `_call_nav_control`은 `call_async()`(`1286`) 뒤 완료 콜백만 등록한다(`1302-1313`). Future가 완료되지 않으면 `after_nav`와 `report`가 호출되지 않아 2번과 달리 **경고조차 남지 않는다**. `batch is None`인 이 요청은 Future와 기한을 보관하지 않으며, `_watchdog_tick`(`596-602`)은 `CMD_STOP` 묶음의 기한만 검사한다. 반면 GUIDE 추적의 `CMD_PAUSE`는 `_guide_tick_locked`(`1037-1039, 1079`)에서 `stop_response_timeout_sec`(기본 15초)를 넘기면 장애 정지로 전환한다.
   - **재현 조건:** 탐색 경로를 주행 중인 로봇의 `nav_control` 서비스는 발견되지만(`service_is_ready()=True`), `CMD_PAUSE` 요청이 처리되지 않아 응답이 오지 않는 상태에서 후보 이벤트를 발생시킨다. 위치·비전 등 다른 상태 신호는 정상으로 유지한다. 정상 동작하는 `handle_nav_control`은 최대 12초 뒤 실패라도 응답하므로, 이 조건은 서비스 콜백이 멈추거나 요청·응답이 유실된 경우에 해당한다.
   - **위험:** 화면은 후보 확인 대기(`WAITING_USER_CONFIRM`)인데 로봇은 남은 경로를 계속 주행할 수 있다. 다른 신호가 정상이면 이 무응답만으로 `CMD_STOP`이나 `PAUSED_FAULT` 전환이 일어나지 않는다. 이용객이 수락하거나 운영자가 중단하면 기한이 있는 `CMD_STOP`이 시작되지만, 그 전에는 정지 확인이 없다. 응답만 유실됐다면 로봇은 멈췄을 수도 있으나 관제는 둘을 구분하지 못한다.
   - **권고 수정:** 후보 확인 `CMD_PAUSE`의 Future·로봇·미션 ID·경로 토큰·기한을 보관하고 `_watchdog_tick` 등에서 감시한다. 기한은 주행 노드의 최대 대기 12초보다 긴 기존 `stop_response_timeout_sec`(기본 15초)를 재사용할 수 있다. 기한을 넘기면 **진행 중인 경로가 있는 로봇**에 대해 `CMD_STOP`으로 정지를 확인하거나 `PAUSED_FAULT`로 전환한다. 이전 미션·경로의 늦은 응답은 무시하고, 탐색을 마쳤거나 배정 구역이 없는 로봇은 제외한다.
   - **검증 방법:** 격리된 Fake 시험에서 `execute_route`와 상태 발행은 유지하고, 시험용 서비스 콜백으로 `CMD_PAUSE`만 응답 없이 붙잡는다. 기존 `reject_pause=true`는 즉시 실패를 응답하므로 이 조건을 재현하지 못한다.
     - 현재 코드: 후보 이벤트를 주입하고 확인 버튼을 누르지 않은 채 15초를 넘겨 기다린다. 경고·`CMD_STOP`·장애 전환 없이 경로 피드백이 계속되는지 확인한다.
     - 수정 후: 관제 응답 기한을 넘기면 진행 중인 경로에 `CMD_STOP` 정지 확인 또는 `PAUSED_FAULT` 전환이 수행되는지 확인한다. 이어진 `CMD_STOP`까지 무응답이면 정지 성공으로 표시하지 않아야 한다.
     - 오탐 방지: 기한 안의 정상 응답, 경로가 없는 로봇, 기한 전에 거절·수락·중단한 미션의 늦은 응답이 새 장애 전환을 만들지 않는지도 확인한다.

---

## 7. 종합 판정 및 수정 우선순위

| 우선순위 | 대상 | 상태 | 권고 조치 |
|---|---|---|---|
| **P0 (병합 차단)** | 결함 (3) `AdminView.js:71` `BLOCKED` `FINISH` 비활성 + `UserView.js`/`main.py` 데드락 | **`FAIL`** | `AdminView.js`에서 `mission.outcome !== "BLOCKED"` 예외 제거 및 이용객/관리자 복귀 실패 종료 정책 합의 |
| **P0 (병합 차단)** | 결함 (2) `main.py:544` `values["selected_zones"] = route["sequence"]` | **`FAIL`** | 관제 전달 `selected_zones`는 고객 선택 `visited`만 보내고 `route["sequence"]`는 표시용으로 분리(또는 팀 합의로 정책 일원화) |
| **P0 (실비전 차단)** | 결함 (1) `translate()` + 관제 `features` 결합 → 비전 `head_word()` 파손 | **`PARTIAL`/`FAIL`** | `text_prompts`에는 영문 `color + item_type`만 전달하고 `features`는 `raw_query_ko`로 분리하며 미번역 단어 처리 계약 확정 |
| **P0 (Real+Monitor 차단)** | 실비전 `MODE_IDLE` `last_infer_stamp` 미갱신 × Monitor `infer_timeout_sec(5.0s)` | **`FAIL`** | `health_evaluator.py:380-389`가 `PerceptionStatus.mode == MODE_IDLE`일 때 추론 타임아웃 검사를 생략하도록 수정(또는 비전 계약 합의) |
| **P0 (탐색 고착·안전)** | `CMD_PAUSE` 처리 중 후보 거절 시 `CMD_RESUME` 거절·`SEARCHING` 영구 정지 및 `CMD_PAUSE` 실패·무응답 무대응 (`coordinator_node.py:1281-1313, 2231-2247, 2707-2712`, `route_executor.py:189-215`, 상세 6-1절) | **`FAIL`** | PAUSE 확인 뒤 RESUME 전송(또는 RESUME 실패 시 재시도·장애 전환), PAUSE 응답 기한 감시 및 진행 중인 경로가 있는 로봇의 PAUSE 실패·응답 기한 초과 시 안전 정지/장애 전환 추가(구역이 없거나 탐색을 이미 마쳐 `STATE_IDLE`인 로봇은 예외) |
| **P1 (현장 안전/UI)** | 기본 활성 정기 순찰(`patrol_interval_sec=3600.0`) 중 웹 API/UI 정지 불가(`AdminView.js:73`, `main.py:41, 604-605`) 및 종료 후 도크 복귀 취소 UI 버튼 비활성 | **`FAIL`** | Gateway에 빈 `mission_id` `CMD_ABORT`(순찰 정지) 전용 엔드포인트 추가, `AdminView.js`에 순찰 정지·도크 복귀 취소 버튼 추가, 현장 시험 시 `patrol_interval_sec: 0.0` 안전 기본 정책 검토 |
| **P1 (안전/종료)** | `route_executor.py:442-456` `PAUSED` 중 SIGINT/SIGTERM hang (`N-1`) | **`FAIL`** | `_wait_while_paused()` 루프에 `not self._node.context.ok()` 탈출 조건 추가 |
| **P1 (비전 복구)** | `mode_logic.py:91-105` `GuardBranch.handle` `is_missing=false` 미발행 & `MODE_IDLE` `ERR_DETECTOR_FAILURE` 영구 잔존 | **`FAIL`** | 재발견 시 `alerted=False` 초기화 + `is_missing=False` 발행 및 `MODE_IDLE` 오류 해제/헬스체크 전략 확정 |
| **P2 (기능/계약)** | GUIDE 실제 Vision 생산자, 모바일/QR·PIN 인증, `blocked_retry_count`, `/ui/zone_order`, `ValidatePath` | **`FAIL`/`PARTIAL`** | 미합의 기능은 `guide_tracking_enabled=false` 유지, 팀 계약 확정 후 단계별 구현 |
