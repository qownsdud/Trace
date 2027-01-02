# TRACE SSOT·설정 중복·네임스페이스·Monitor 동기화·임시값 감사 보고서 (`SSOT_AUDIT.md`)

- **감사 일시:** 2027-01-01 (KST)
- **감사 유형:** 읽기 전용 정적 설정·코드 감사 (P1-F SSOT 및 파라미터 일관성)
- **기준 문서:** `AGENTS.md`, `docs/03_high_level_design.md` (4장 SSOT 7대 원칙), `docs/04_detailed_design.md` (7장 파라미터 스키마), `ros2_ws/src/trace_interfaces/`
- **검증 한계 명시:** 정적 코드·YAML 파일 대조 결과이며, 런타임 파라미터 덤프·실물 측정은 수행하지 않았다.
- **판정 기준:** `PASS`(단일 원본 준수·정합) / `FAIL`(중복·불일치·미주입 결함) / `PARTIAL`(임시 사본·부분 중복·문서/코드 괴리) / `UNKNOWN`(실측 근거 부재)

---

## 1. SSOT 7대 원칙 준수 현황 (`docs/03_high_level_design.md` 4장 기준)

| # | 데이터 도메인 | 설계상 단일 원본 (SSOT) | 판정 | 코드 확인 근거 및 위반/주의 사항 |
|---|---|---|---|---|
| **1** | 공통 지도·사전 등록 구역 | `trace_bringup/maps/map.yaml` + `trace_bringup/config/zones.yaml` | **`PARTIAL`** | 웨이포인트·안전도착점·도크 좌표는 `zones.yaml` 단일 원본 유지. 그러나 ① 사각형 구역 범위 `zone_areas.yaml`이 `trace_ui/config/`와 `trace_coordinator/trace_coordinator/` **2곳에 중복** 존재, ② UI 표시용 벽 도면 `trace_ui/config/map_layout.yaml`이 `map.pgm`과 별도 수동 관리(최대 0.25~0.5m 오차), ③ `wait_desk`는 계산 임시값 |
| **2** | 런타임 설정 파라미터 | `trace_bringup/config/trace_params.yaml` | **`FAIL`** | ① `trace_common:`은 ROS 2 노드명이 아니어서 어느 노드에도 자동 주입되지 않음, ② 실제 `trace_perception`은 `trace_params.yaml` 대신 별도 `trace_perception/config/perception.yaml`(17키)만 사용하며 키 이름이 전부 다름, ③ `trace_navigation_node` 22개 파라미터 중 2개만 `trace_params.yaml`에 등재, ④ `READY_FRESH_SEC=3.0`, `0.6m` 거절 반경, `MAX_BLOCKED_RETRIES=3` 등이 여러 소스 파일에 상수 하드코딩 |
| **3** | 미션·로봇 상태 (`MissionSession`) | `/trace_coordinator_node` → `/mission/ui_state` | **`PARTIAL`** | 상태 발행은 관제 단독 수행(`PASS`). 그러나 Gateway가 `self.stopped`/`self.results` 메모리로 `BLOCKED` vs `STOPPED`를 자체 추론(`main.py:180-191`)하고, 관제를 우회해 `/ui/zone_order` 토픽을 별도 발행(`ros_bridge.py:183-184`) |
| **4** | 거절 후보 좌표 (`rejected_points`) | `/trace_coordinator_node` → `SetPerceptionMode.srv` | **`PASS`** *(반경 상수 `PARTIAL`)* | 거절 목록 소유 및 서비스 전달은 관제 단일 원본 준수. 단 거절 억제 반경(`0.6m`) 상수가 `perception.yaml:24`, `trace_params.yaml:52`, `fake_perception_node.py:40`, `coordinator_node.py:2191-2197` 4곳에 중복 정의 |
| **5** | 후보 이미지 / 승인 상태 | 이미지: 비전 (`DetectionEvent`) / 승인: 관제 | **`PARTIAL`** | JPEG 전송과 승인 전이는 준수. 단 관제가 DB `observations.image_uri`에 `/snapshots/{mission_id}/{candidate_id}.jpg`를 기록(`coordinator_node.py:2206`)하지만, 실제 파일 저장은 Gateway(`main.py:146-156`)에 의존해 Gateway 미실행 시 깨진 URI가 저장됨 |
| **6** | 로봇 실시간 위치 | `TF(map -> base_link)` → `/robot{1,2}/robot_pose` | **`PASS`** *(GUIDE `PARTIAL`)* | 탐색·안내·모니터는 `/robot{1,2}/robot_pose` 단일 사용. 단 GUIDE 추적 활성화 시 관제가 정지 속도 확인을 위해 `/robot{1,2}/odom`을 별도 직접 구독(`coordinator_node.py:379-382`) |
| **7** | 건전성·비전 상태 | `/trace_health_monitor_node` → `/system/health_status` | **`PARTIAL`** | `trace_monitor` 구현·연동 완료. 단 관제 자체 감시(`READY_FRESH_SEC=3.0`)와 Monitor 감시(`heartbeat_timeout_sec=3.0`, `camera_timeout_sec=3.0`, `recovery_stabilization_sec=2.0`)가 이중으로 동작하고, 실비전 `MODE_IDLE` 시 `infer_timeout_sec(5.0s)` 오탐 결함 존재 |

---

## 2. 설정 파일별 중복·드리프트 상세 감사

### 2-1. 구역·지도 설정 (`zones.yaml` / `zone_areas.yaml` / `map_layout.yaml`)

| 파일 경로 | 관리 항목 | 중복·충돌 현황 | 판정 |
|---|---|---|---|
| `ros2_ws/src/trace_bringup/config/zones.yaml` | `zone_a`~`zone_c` 탐색/안전 도착점, `wait_desk`, `dock_approach_poses` | `area`(사각형 구역 범위) 미포함. `dock_approach_poses`는 `robot1`, `robot2` 정의 | **`PASS`** *(임시 좌표 주석 명시)* |
| `ros2_ws/src/trace_ui/config/zone_areas.yaml` | `zone_a`~`zone_c` 사각형 범위 (`[x_min, y_min, x_max, y_max]`) | `contract.py:63-68`이 `zones.yaml`에 병합. `map.pgm` 눈대중 임시값, 미실측 | **`PARTIAL`** |
| `ros2_ws/src/trace_coordinator/trace_coordinator/zone_areas.yaml` | `trace_ui/config/zone_areas.yaml`의 **완전 사본** | 현재 좌표는 UI 파일과 100% 일치(`zone_a` 1개, `zone_b` 2개, `zone_c` 2개 사각형). 그러나 2곳 분리로 수정 시 드리프트 위험 상존(`setup.py:13` 별도 패키징) | **`FAIL`** *(SSOT 사본 분리)* |
| `ros2_ws/src/trace_navigation/trace_navigation/pose_bridge.py:61-73` | `match_zone_id(..., zone_match_radius_m=1.2)` | 웨이포인트 반경 1.2m 기준 구역 판정 → UI·관제의 사각형 `zone_areas.yaml` 판정과 경계가 다름(`robots.py:71-73`이 빈 `zone_id`만 사각형으로 보완) | **`PARTIAL`** |
| `ros2_ws/src/trace_ui/config/map_layout.yaml` | 화면 표시용 직교 벽 좌표 | `map.pgm` 원본과 최대 0.25~0.5m 차이. `map.pgm` 변경 시 수동 동기화 필요 | **`PARTIAL`** |

### 2-2. 파라미터 파일 중복·불일치 (`trace_params.yaml` vs `perception.yaml` vs `nav2.yaml` vs `coverage_params.yaml` vs 코드)

| 설정 영역 | 중복·불일치 내역 | 판정 | 코드 근거 |
|---|---|---|---|
| **`trace_common:` 미적용 섹션** | `trace_params.yaml:4-13`의 `trace_common:`은 ROS 2 노드명이 아니므로 어떤 노드에도 자동 로드되지 않음(`/**` 아님). 오직 `trace_ui/backend/contract.py:73-77`이 YAML을 직접 파싱해 `camera_rgb_topic_template`만 읽음 | **`FAIL`** | `trace_params.yaml:4-13`, `docs/04_detailed_design.md:596`, `preflight.py:455-465` |
| **`trace_perception_node:` vs `perception.yaml`** | `trace_params.yaml:43-53`에는 구형 9키(`detector_weights`, `finetuned_weights`, `inference_hz_per_robot`, `box_threshold`, `confirm_window_n`, `confirm_hits_k`, `max_bbox_jitter_px`, `reject_suppress_radius_m`, `occlusion_alert_sec`)가 남아 있으나, 실제 `perception_node.py:32-37, 76-81`은 `trace_perception/config/perception.yaml`(`/**`)의 17키(`yoloe_weights`, `process_hz`, `confidence`, `same_item_radius_m`, `guard_radius_m`, `guard_missing_sec` 등)만 강제 로드 | **`FAIL`** | `trace_params.yaml:43-53`, `trace_perception/config/perception.yaml:1-27`, `perception_node.py:32-37, 76-81` |
| **`trace_navigation_node:` 부분 등재** | `trace_params.yaml:55-58`은 2키(`nav_retry_limit`, `nav_retry_wait_sec`)만 정의. 실제 `navigation_node.py:80-101`은 22키 선언, `robots_bringup.launch.py:222-224`는 `waypoint_dwell_sec`, `enable_waypoint_scan`, `verify_odom_stop`를 별도 덮어씀. `route_executor.py:80` 기본 `stop_wait_timeout_sec=7.0` vs `navigation_node.py:95` `12.0` | **`PARTIAL`** | `trace_params.yaml:55-58`, `navigation_node.py:80-101`, `robots_bringup.launch.py:222-224` |
| **`nav2.yaml` vs `coverage_params.yaml` vs `route.py`** | 로봇 물리치·속도가 3곳에 중복: `nav2.yaml`(반경 `0.189m`, `desired_linear_vel: 0.26`, `max_rotational_vel: 1.0`) ↔ `coverage_params.yaml`(`nav_v_max_mps: 0.26`, `nav_w_max_radps: 1.0`, `min_clearance_m: 0.40`) ↔ `trace_ui/backend/route.py:9`(`CLEARANCE = 0.2`) | **`PARTIAL`** | `nav2.yaml:54, 85-92, 209`, `coverage_params.yaml:21, 46-47`, `route.py:9` |
| **GUIDE 파라미터 (`trace_params.yaml` vs 코드)** | `trace_params.yaml:19-25`의 7개 GUIDE 파라미터가 `coordinator_node.py:254-271` 선언·기본값과 100% 일치(`PASS`). 단 정지 판정 속도 임계값이 `nav_client_wrapper.py:40-41`(`0.02 m/s, 0.05 rad/s`)과 GUIDE(`0.01 m/s, 0.01 rad/s`)로 이원화(`PARTIAL`) | **`PARTIAL`** | `trace_params.yaml:19-25`, `coordinator_node.py:254-271`, `nav_client_wrapper.py:40-41` |
| **정기 순찰 기본 활성 (`patrol_interval_sec=3600.0`)** | `trace_params.yaml:36`과 `coordinator_node.py:224`가 모두 `patrol_interval_sec=3600.0`을 기본값으로 두고 있어, `IDLE`에서 1시간이 지나면 신고 없이 두 로봇이 자동 순찰(`FC-02`, `TASK_PATROL`)을 시작한다(`coordinator_node.py:637-671`). `central_system.launch.py`에는 개별 `patrol_interval_sec` 런치 인자가 없고 기동 시 1회만 읽히므로 끄려면 `params_file` 사본에서 `0.0`으로 재정의해야 하며, 순찰 중에는 `mission_id=""`여서 웹 `AdminView.js:73`·`main.py:41, 604-605`로 정지할 수 없다 | **`FAIL`** *(현장 안전·운영 주의)* | `trace_params.yaml:36-37`, `coordinator_node.py:224-231, 637-671`, `AdminView.js:73`, `main.py:41, 604-605` |
| **타임아웃·반경·재시도 상수 하드코딩 중복** | ① 신호 신선도 `3.0s`: `coordinator_node.py:103` (`READY_FRESH_SEC`), `trace_ui/backend/robots.py:10` (`TIMEOUT`), `trace_params.yaml:62-63`, `health_monitor_node.py:88-89`, `perception.yaml:15` (5곳 중복).<br>② 거절/동일 물품 반경: `0.6m` 4곳(`perception.yaml:24`, `trace_params.yaml:52`, `fake_perception_node.py:40`, `coordinator_node.py:2191-2197`) vs `PatrolStore.SAME_ITEM_RADIUS_M = 0.5` (`trace_storage/store.py:13`).<br>③ `MAX_BLOCKED_RETRIES = 3`: `trace_ui/backend/contract.py:36`, `UserView.js:7`에만 존재, `trace_params.yaml`·`coordinator_node.py`에는 미등재·미구현.<br>④ `snapshot_root_dir`: `trace_params.yaml:9`는 `"runtime/snapshots"`, 실제 Gateway `main.py:245, 256`은 `runtime/logs/trace-ui-verification/snapshots/` 사용 | **`FAIL`** | 각 좌측 명시 라인 |
| **`item_words.csv` vs `perception.yaml` `patrol_names`** | `trace_ui/backend/words.py:13-14` `NEAREST_CLASS`는 `backpack`/`handbag`을 `bag`으로 매핑하나, `perception.yaml:10` `patrol_names`는 `["backpack", "handbag", "suitcase", "laptop", "wallet", "passport"]`를 사용. 순찰 DB에 `backpack`으로 저장된 항목은 `bag` 신고(`spot_verify.py:16-18` 단순 부분문자열 `instr` 검색)와 매칭 실패! | **`FAIL`** | `words.py:13-14`, `perception.yaml:10`, `spot_verify.py:16-18`, `trace_storage/store.py:113-118` |

---

## 3. 네임스페이스(Namespace) 정합성 감사

| 노드 / 프로세스 | 실제 네임스페이스 | 예상/설계 네임스페이스 | 판정 | 근거 및 특이사항 |
|---|---|---|---|---|
| `trace_coordinator_node` | `/` | `/` | **`PASS`** | `central_system.launch.py:297` (`namespace='/'`) |
| `trace_health_monitor_node` | `/` | `/` | **`PASS`** | `central_system.launch.py:297` (`namespace='/'`) |
| `trace_gateway_node` | `/` | `/` | **`PASS`** | `ros_bridge.py:100` (`Node("trace_gateway_node")`) |
| `trace_perception_node` | `/robot1`, `/robot2` (로봇별 2인스턴스) | 설계 문서 `docs/03`은 단일 `/trace_perception_node`, 실제 구현은 로봇별 분리 | **`PASS`** *(문서 갱신 필요)* | `perception_node.py:51-53`은 `/` 네임스페이스 즉시 `SystemExit`. `central_system.launch.py:309-319`와 `perception.launch.py:15-19`가 로봇별 분리 기동으로 정합 확보 |
| `trace_navigation_node` | `/robot1`, `/robot2` | `/robot1`, `/robot2` | **`PASS`** | `robots_bringup.launch.py:168-180` (`remappings=[('/tf','tf'),('/tf_static','tf_static')]`), `robot1`만 전역 `/navigation/validate_path` 활성(`auto`) |
| `fake_navigation_node` / `fake_perception_node` | `/robot1`, `/robot2` | `/robot1`, `/robot2` | **`PARTIAL`** | 토픽·서비스·액션 경로는 실제 노드와 완전 일치. 단 노드명이 `fake_*`여서 `central_system.launch.py:176-191, 336-338`가 `trace_params.yaml`을 넘겨도 `trace_navigation_node:`/`trace_perception_node:` 섹션이 적용되지 않음(파라미터 딕셔너리 인자로만 전달) |
| `fake_guide_tracking_node` | `/` (단일 노드가 양 로봇 토픽 발행) | 로봇별 `/robot{1,2}/guide_tracking/status` | **`PARTIAL`** | 발행 토픽 경로는 계약 일치(`fake_guide_tracking_node.py:23-26`). 단 노드 자체 네임스페이스 분리는 미적용 |
| `trace_params.yaml` 네임스페이스 매칭 | 노드명 키만 존재(`/**` 없음) | 전 노드 주입 | **`PARTIAL`** | `robots_bringup.launch.py:135-146`이 네임스페이스 불일치를 피하기 위해 YAML을 직접 파싱해 dict로 주입하는 우회 코드 유지 |

---

## 4. `ROS_DOMAIN_ID` 격리 및 통신 환경 감사

| 점검 항목 | 판정 | 근거 및 현황 |
|---|---|---|
| 단위·통합 pytest 자동 도메인 격리 | **`PASS`** *(경미한 경합 주의)* | `ros2_ws/src/trace_coordinator/test/ros_domain.py:7-37`: DDS UDP 포트(`7400 + 250*d`) 바인딩 검사로 215~231 범위의 빈 도메인 자동 선택. 단 선택 직후 실행 전 다른 프로세스 선점 경합은 미차단 |
| `central_system.launch.py` 도메인 가시성 | **`PASS`** | `central_system.launch.py:279-288`: 기동 로그에 현재 `ROS_DOMAIN_ID` 명시 출력 |
| 표준 실행 래퍼(`run_mode.sh`)의 FAKE 격리 안전성 | **`FAIL`** | `tools/integration/run_mode.sh:13, 133-136`: 기본 `DOMAIN_ID=220`을 export하지만, `trace_fakes/README.md:8-10`이 요구하는 **`unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE` 및 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 수행하지 않음**. 실물 환경변수가 남은 셸에서 실행 시 격리 불완전 |
| 문서·도구 간 예시 도메인 번호 분산 | **`PARTIAL`** | `run_mode.sh`: `220`, `docs/FINAL_RUNBOOK.md`: test `97` / fake `94`, `trace_coordinator/README.md`: `187`, `trace_monitor/README.md`: `42`, `ros_domain.py`: `215~231`. 운영상 혼선 방지를 위해 역할별 권장 대역 통일 필요 |
| `ROS_SUPER_CLIENT=True` 및 Discovery Server 검사 | **`PASS`** *(정적 경고)* | `tools/integration/preflight.py:684-693`: Hybrid/Real에서 `ROS_DISCOVERY_SERVER` 사용 시 `ROS_SUPER_CLIENT=True` 미설정을 `WARN`으로 사전 경고 |

---

## 5. Monitor (`trace_monitor`) 파라미터 동기화 감사

| 점검 항목 | 판정 | 근거 및 분석 |
|---|---|---|
| `central_system.launch.py` ↔ 관제 `use_health_monitor` 동기화 | **`PASS`** | `central_system.launch.py:229-237, 291-297`: `coordinator_use_health_monitor` 기본값 `auto`가 launch의 `use_health_monitor`와 관제 파라미터 `use_health_monitor`를 자동 동기화(별도 PC 분리 시 `true`/`false` 수동 지정 가능) |
| `trace_params.yaml` ↔ `health_monitor_node.py` 파라미터 키 일치 | **`PASS`** *(1키 경미 누락)* | `trace_params.yaml:60-71`의 10개 파라미터(`heartbeat_timeout_sec`, `camera_timeout_sec`, `infer_timeout_sec`, `max_amcl_cov`, `warn_amcl_cov`, `stale_data_warn_sec`, `recovery_stabilization_sec`, `clock_skew_tolerance_sec`, `publish_hz`, `eval_hz`)가 `health_monitor_node.py:88-97` 선언과 100% 일치. 단 `robot_namespaces`는 `trace_common:`에만 있어 코드 기본값 `('robot1','robot2')`에 의존 |
| 관제 `health_timeout_sec(6.0s)` ↔ Monitor `publish_hz(1.0Hz)` | **`PASS`** *(임시값)* | `trace_params.yaml:31, 70`: 1Hz 발행 대비 6초(6회 누락) 타임아웃 설정. 관제 `coordinator_node.py:555-558, 2139-2145`에서 stale 캐시·수신 중단 모두 감지 |
| 복구 안정화 시간 중첩 (`2.0s` + `3.0s`) | **`PARTIAL`** | Monitor `recovery_stabilization_sec(2.0s)` 해소 후 관제 `recovery_stable_sec(3.0s)`가 시작돼 실제 재개 허용까지 약 5.15~5.68초 소요되나, 관제 거절 메시지는 `"신호 안정화 중입니다(3초 필요)"`만 표시(`coordinator_node.py:1134`, `M-2`) |
| 실비전 `MODE_IDLE` × Monitor `infer_timeout_sec(5.0s)` 동기화 결함 | **`FAIL`** | `health_evaluator.py:380-389`는 `PerceptionStatus.mode`를 전달받지 않으며(`health_monitor_node.py:199-213`에서 `msg.mode` 미전달), `last_infer_stamp_ros`가 한 번이라도 채워지면 `MODE_IDLE`에서도 5초 초과 시 `ERR_DETECTOR_FAILURE` `CRITICAL`을 발행함. 실제 `perception_node.py`와 Monitor를 함께 켤 때 탐색 1회 완료 후 5초 만에 오탐 장애 발생 |
| Monitor CPU 점유율 (과거 FAKE 관측) | **`UNKNOWN`** *(원인 미확인)* | `trace_monitor/README.md:20`, `TEAM_HANDOFF.md:106`: 30회 연속 FAKE 실행에서 CPU ~21%(1코어) 관측(`M-1`). `health_monitor_node.py:195, 213`에서 15Hz `RobotPose` 수신마다 `_evaluate_and_publish_tick()`를 즉시 호출(초당 ~32회 평가 + 락 경합)하는 구조가 유력 원인 후보이나 프로파일링 미수행 |

---

## 6. 실측값 vs 임시값(Placeholder / TBD / 합성값) 전수 대조표

`AGENTS.md` 원칙에 따라 실측 근거가 있는 수치와 계산·추측·임시(`TBD`)·시험 합성값을 엄격히 구분한다.

| 분류 | 항목 / 파일 | 현재값 | 근거 및 검증 상태 | 판정 |
|---|---|---|---|---|
| **실측값** | `zones.yaml` `zone_a`~`zone_c` `search_waypoints`, `safe_arrival_pose` | 9개 지점 좌표 | 2026-12-29 실물 `robot1` 바닥 표시 9곳 LiDAR 정합(`experiments/zone_points/20261229-211120/`). 단 2·3·9번은 벽 0.4m 조건으로 조정 | **`PASS`** *(주행 연동 일부 미완)* |
| **실측값** | `zones.yaml` `dock_approach_poses` (x, y) | `robot1(-0.714, -0.026)`, `robot2(-0.605, -1.140)` | 2026-12-30 실물 `robot1` 바닥 표시 2곳 정합(`experiments/zone_points/20261230-112746/`). **주의: `yaw: 0.0`은 비실측 지정값** | **`PARTIAL`** |
| **실측값** | `perception.yaml` `focal_scale`, `robot1_camera_pitch_deg`, `image_size` | `1.81818...` (`1280/704`), `4.0°`, `704` | `robot2` 실측 및 `robot1` 카메라 기울기 반영(`perception.yaml:8, 18-19`) | **`PASS`** |
| **실측값** | `nav2.yaml` `local/global inflation_radius`, RPP 제어기, `max_accel`, `update_frequency` | `0.2`/`0.45`, `0.5 m/s²`, `8`/`3 Hz` | `experiments/inflation_compare/`(`robot2` 실물) 및 `experiments/rpp_tuning/`(`robot1` 실물 7회) 근거 | **`PASS`** |
| **계산/임시값** | `zones.yaml` `user_wait_zones(wait_desk)` | `(-0.660, -0.583, yaw=0.0)` | 두 `dock_approach_poses`의 단순 산술 중간값. **현장 미실측** | **`UNKNOWN`** *(실측 필요)* |
| **임시값** | `zone_areas.yaml` (UI·관제 2곳) 및 `map_layout.yaml` | 사각형/벽 좌표 | `map.pgm` 픽셀 눈대중 지정. **현장 미실측·파트 1 미확인** | **`UNKNOWN`** *(실측·통합 필요)* |
| **임시값 (`TBD`·운영 가정값)** | `trace_params.yaml` 관제 시간 파라미터 9종 | `stop_response_timeout_sec=15.0`, `recovery_stable_sec=3.0`, `health_timeout_sec=6.0`, `return_timeout_sec=90.0`, `spot_verify_max_age_sec=3600.0`, `spot_verify_timeout_sec=90.0`, `spot_verify_observe_sec=10.0`, **`patrol_interval_sec=3600.0`**, `patrol_timeout_sec=900.0` | 대부분 실물 미측정 가정값(`return_timeout_sec=90.0`만 T7 15~41초의 약 2배 근거). **주의: `patrol_interval_sec=3600.0`은 기본 활성 상태(`trace_params.yaml:36`, `coordinator_node.py:224, 637-671`)로 1시간 대기 시 두 로봇이 자동 순찰 출발함(`0.0`으로 비활성화 가능)** | **`UNKNOWN`** *(실물 확정·운영 정책 확인 필요)* |
| **임시값 (`TBD`)** | `trace_params.yaml` GUIDE 추적 파라미터 6종 | `freshness=1.0s`, `loss_delay=0.75s`, `stable=0.5s`, `long_loss=15.0s`, `linear_stop=0.01 m/s`, `angular_stop=0.01 rad/s` | 전부 실측 전 잠정값(`docs/GUIDE_USER_TRACKING.md:30`) | **`UNKNOWN`** *(실물 확정 전 자동 재개 금지)* |
| **임시값 (`TBD`)** | `trace_params.yaml` Monitor 파라미터 10종 | `heartbeat_timeout_sec=3.0s`, `camera_timeout_sec=3.0s`, `infer_timeout_sec=5.0s`, `max_amcl_cov=0.5`, `warn_amcl_cov=0.3`, `stale_data_warn_sec=1.5s`, `recovery_stabilization_sec=2.0s`, `clock_skew_tolerance_sec=0.5s`, `publish_hz=1.0`, `eval_hz=2.0` | 실장비 네트워크·AMCL 시험 전 임시값(FAKE 민감도만 확인) | **`UNKNOWN`** *(실물 확정 필요)* |
| **임시값 (`제안`)** | `perception.yaml` 모델/판단 파라미터 | `confidence=0.25`, `pair_slop_sec=0.1`, `camera_timeout_sec=3.0`, `same_item_radius_m=0.6`, `guard_radius_m=0.5`, `guard_missing_sec=5.0`, `crop_margin=0.2`, `patrol_names` | 파일 주석 `(제안)` 표기, 실물 통합 시험 전 | **`UNKNOWN`** *(실물 PoC 확정 필요)* |
| **임시값** | `trace_navigation` 관찰·스캔·정지 파라미터 | `waypoint_dwell_sec=2.0`, `scan_yaw_steps=4`, `scan_step_dwell_sec=2.0`, `stop_wait_timeout_sec=12.0`, `tf_stale_sec=5.0`, `zone_match_radius_m=1.2`, `STOP_LINEAR_EPS=0.02`, `STOP_ANGULAR_EPS=0.05` | 파트 1 실물 단위 주행에서 동작 확인했으나 관제·비전 통합 시간 실측 미완 | **`PARTIAL`** |
| **임시값** | `trace_ui` 정책·운영 상수 | `CONTACT_DAYS=30`(`store.py:14`), `SESSION_SECONDS=43200`(`accounts.py:24`), `DOCK_TIMEOUT=10.0`(`robots.py:12`), `CLEARANCE=0.2`(`route.py:9`), `CAMERA_KEEP=5.0`(`ros_bridge.py:33`) | 코드 주석에 팀 합의 전 임시값 명시 | **`PARTIAL`** |
| **합성값** | `trace_fakes` 이동·탐지·odom | `travel_sec=2.0`, `detect_after_sec=5.0`, `confidence=0.9`, `odom linear.x=0.1` | 시험용 합성값(실측값으로 인용 금지). **주의:** 관제 `_on_detection`(`coordinator_node.py:2208-2218`)과 `_plan_spot_check_locked`(`1398-1421`)는 합성 관측과 실측 관측을 구분하지 않으므로 FAKE·HYBRID(`use_fake_perception:=true`)는 반드시 REAL과 다른 `patrol_db_path`를 사용해야 함 | **`FAIL`** *(합성/실측 DB 미구분)* |
