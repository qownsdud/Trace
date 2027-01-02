# TRACE Bringup·Launch·DB 경로 감사 보고서 (`BRINGUP_REVIEW.md`)

- **감사 일시:** 2027-01-01 (KST)
- **감사 유형:** 읽기 전용 정적 Bringup 감사 (P1-F Fake/Hybrid/Real launch, Monitor 연동, DB 경로, 실측/임시값)
- **대상 파일:** `ros2_ws/src/trace_bringup/{launch,config,scripts,CMakeLists.txt,package.xml,README.md}`, `ros2_ws/src/trace_perception/launch/perception.launch.py`, `ros2_ws/src/trace_ui/run_real.sh`, `tools/integration/{preflight.py,run_mode.sh}`, `docs/05_integration_guide.md`, `docs/FINAL_RUNBOOK.md`
- **검증 한계 명시:** 본 감사는 정적 코드·설정 대조만 수행했으며, `colcon build`·`ros2 launch`·`pytest`·실물 기동은 실행하지 않았다. 이전 문서의 구형 기록(`trace_monitor` 미구현 가정 등)을 현재 코드 기준으로 전면 갱신했다.
- **판정 기준:** `PASS` / `FAIL` / `PARTIAL` / `UNKNOWN`

---

## 1. Bringup 21개 항목 정밀 감사 결과

| # | 점검 항목 | 대상 파일 | 판정 | 코드 근거 및 현재 상태 |
|---|---|---|---|---|
| 1 | 패키지·실행 파일 참조 정합성 | `central_system.launch.py`, `trace_monitor/setup.py`, `trace_perception/setup.py`, `trace_coordinator/setup.py`, `trace_fakes/setup.py` | **`PASS`** *(주석·문서 `PARTIAL`)* | `trace_coordinator/coordinator_node`, `trace_monitor/health_monitor_node`, `trace_perception/perception_node`, `trace_fakes/{fake_navigation_node,fake_perception_node}` 모두 실제 등록·존재 확인. 단 `central_system.launch.py:33`, `trace_bringup/README.md:107`, `preflight.py:263`에 "미구현" 구형 문구 잔존 |
| 2 | ROS 노드 이름 및 파라미터 섹션 매칭 | `central_system.launch.py`, `robots_bringup.launch.py`, `trace_params.yaml` | **`PARTIAL`** | `trace_coordinator_node`, `trace_health_monitor_node`, `trace_navigation_node`, `trace_perception_node` 이름은 일치. 그러나 ① `trace_common:` 미전달(`FAIL`), ② `fake_*` 노드는 `trace_params.yaml` 섹션 미매칭, ③ `robots_bringup.launch.py:135-146`은 `/**` 부재를 YAML 수동 파싱으로 우회 |
| 3 | 실제 Vision 로봇별 네임스페이스·YAML 전달 | `central_system.launch.py:300-319`, `perception.launch.py` | **`PASS`** | `use_perception:=true` 시 `perception_robots`(기본 `robot1,robot2`)별 네임스페이스 + `perception_params_file`(기본 `trace_perception/config/perception.yaml`) 자동 전달(`DEF-01` 해소 확인) |
| 4 | Monitor 활성화 ↔ 관제 파라미터 동기화 | `central_system.launch.py:229-237, 291-297` | **`PASS`** | `coordinator_use_health_monitor:=auto`가 `use_health_monitor`와 관제 `use_health_monitor`를 자동 동기화(`DEF-02` 해소 확인) |
| 5 | `map` / `odom` / `base_link` 프레임 일관성 | `zones.yaml`, `nav2.yaml`, `pose_bridge.py`, `perception_node.py`, `coordinator_node.py` | **`PASS`** | 전 구간 `map` / `odom` / `base_link` 일치. `robots_bringup.launch.py:175-178`과 `robot_nav_stack.launch.py:151-156`에서 `/tf`→`tf`, `/tf_static`→`tf_static` 리매핑 적용 |
| 6 | 로봇별 비대칭 설정 정합성 | `robots_bringup.launch.py`, `central_system.launch.py`, `perception.yaml`, `zones.yaml` | **`PASS`** | `robot1`만 전역 `/navigation/validate_path` 활성(`auto`), `robot1_camera_pitch_deg: 4.0`은 `robot1` 전용, `dock_approach_poses` 2대 분리 |
| 7 | 실제 / Fake 비전·주행 혼입 방지 | `central_system.launch.py:251-252`, `trace_fakes/common.py:57-109`, `run_mode.sh:127-131` | **`PARTIAL`** | `use_perception` + `use_fake_perception` 동시 실행 차단(`PASS`), `trace_fakes` 6초 사전 감시 + 1초 중복 감시 + `Shutdown` 전체 종료(`PASS`), `run_mode.sh` Hybrid/Real `--execute` 차단(`PASS`). **결함:** `run_mode.sh`가 FAKE 실행 시 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 및 `unset ROS_DISCOVERY_SERVER`를 강제하지 않아 실물 환경변수 잔존 시 혼입 위험(`FAIL`) |
| 8 | `trace_params.yaml` 관제·Monitor 파라미터 등재 | `trace_bringup/config/trace_params.yaml` | **`PASS`** *(비전·주행 섹션 `FAIL`)* | 관제 21키(GUIDE 7키 포함, `trace_params.yaml:17-37`)·Monitor 10키(`trace_params.yaml:60-71`) 최신화 완료(`PASS`). 단 `trace_perception_node:` 구형 9키 잔존 및 `trace_navigation_node:` 2키만 등재(`FAIL`, 상세는 `docs/SSOT_AUDIT.md`) |
| 9 | `nav2.yaml` `TRACE_ROOT` 의존성 처리 | `nav2.yaml:20`, `robots_bringup.launch.py:253-256`, `robot_nav_stack.launch.py:203-214` | **`PASS`** | 두 launch 모두 `_detect_repo_root()`로 `TRACE_ROOT`를 자동 설정하고 `robot_nav_stack.launch.py`는 `replan_2hz_smooth.xml` 존재를 사전 검증 |
| 10 | 설치 경로 (`CMakeLists.txt` / `setup.py`) | `trace_bringup/CMakeLists.txt`, `trace_perception/setup.py`, `trace_coordinator/setup.py` | **`PASS`** | `share/trace_bringup/{config,launch,maps,scripts}`, `lib/trace_bringup/wait_initial_pose.py`, `share/trace_perception/{config,launch}` 정상 설치 정의 |
| 11 | 패키지 의존성 (`package.xml`) | `trace_bringup/package.xml` | **`PASS`** | 선택 패키지(`trace_coordinator`, `trace_perception`, `trace_monitor`, `trace_fakes`)를 `central_system.launch.py` 실행 시점에 검사하도록 분리해 로봇 PC 단독 빌드 보호 |
| 12 | `robot_nav_stack.launch.py` 기동 순서·초기 위치 대기 | `robot_nav_stack.launch.py`, `scripts/wait_initial_pose.py` | **`PARTIAL`** | `Localization → RViz → wait_initial_pose(exit 0 시만 Nav2)` 순서는 안전(`PASS`). 단 `wait_initial_pose.py:91` `count_subscribers < 2`가 `ROS_SUPER_CLIENT=False` 환경에서 `[1/3]` 고착 위험 잔존(`DEF-09`). `wait_for_initial_pose:=false` 우회 가능 |
| 13 | 정상 종료(SIGINT/SIGTERM) 및 잔류 프로세스 정리 | `route_executor.py:442-456`, `central_system.launch.py:335-338` | **`FAIL`** | `CMD_PAUSE` 상태에서 `route_executor.py` `_wait_while_paused()`가 `context.ok()`를 검사하지 않아 SIGINT/SIGTERM 시 `fake_navigation_node`·`navigation_node`가 종료되지 않고 `SIGKILL`까지 ~15초 대기(`N-1`/`B-1`, FAKE 9/9 및 GUIDE 7건 확인) |
| 14 | `ROS_DOMAIN_ID` 격리 | `ros_domain.py`, `run_mode.sh`, `central_system.launch.py` | **`PARTIAL`** | pytest는 215~231 자동 격리(`PASS`). launch 로그에 도메인 출력(`PASS`). 단 `run_mode.sh`의 Discovery/LOCALHOST 미강제 및 문서별 예시 도메인 번호 분산(`PARTIAL`) |
| 15 | GUIDE 추적 launch 통합 상태 | `central_system.launch.py`, `trace_fakes/setup.py` | **`PARTIAL`** | `fake_guide_tracking_node`는 `trace_fakes`에 등록됐으나 `central_system.launch.py` 옵션에는 미포함(별도 `ros2 run` 실행 필요). 기본 OFF 정책(`guide_tracking_enabled: false`)은 정상 유지 |
| 16 | `trace_ui` 실물 연동 스크립트 (`run_real.sh`) | `ros2_ws/src/trace_ui/run_real.sh` | **`PASS`** *(단일 호스트 제한)* | 토픽/서비스 사전 점검, 카메라 토픽 자동 탐지, 관제 `patrol_db_path` 자동 추론(`/proc/$pid/cwd` 포함), 포트 충돌 검사 제공. 단 관제와 웹이 **다른 PC**에 분리된 경우 관제 DB 경로 자동 탐색 불가(수동 `TRACE_PATROL_DB` 필요) |
| 17 | SQLite DB 경로 및 스냅샷 경로 일관성 (FAKE·HYBRID·REAL 분리 포함) | `coordinator_node.py`, `main.py`, `run_real.sh`, `run_mode.sh`, `trace_params.yaml` | **`FAIL`** | ① 4종 DB 및 스냅샷 경로 기본값이 실행 방식·CWD에 따라 분기됨, ② `run_mode.sh:14`는 FAKE/HYBRID/REAL 모두 같은 `runtime/logs/patrol.sqlite3`를 기본값으로 쓰고 관제 `_on_detection`(`coordinator_node.py:2208-2218`)·`_plan_spot_check_locked`(`1398-1421`)도 합성/실측 관측을 구분하지 않아 **FAKE뿐 아니라 HYBRID(`use_fake_perception:=true`)의 합성 관측도 실물 순찰 DB에 섞이는 위험** 존재(상세는 아래 3절) |
| 18 | `tools/integration/preflight.py` 정합성 | `tools/integration/preflight.py` | **`PARTIAL`** | ① `EXPECTED_IDLS`(`62-83`)가 구형 14종만 검사(신규 GUIDE 2종 누락), ② `RISK-VISION-LANG` 문구(`644-652`)가 `translate()` 병합 전 구문, ③ `PKG-trace_monitor` 오류 문구(`263`)가 "미구현" 구형 문구, ④ `fake_guide_tracking_node` 미검사 |
| 19 | `trace_bringup/README.md` 최신화 상태 | `ros2_ws/src/trace_bringup/README.md` | **`FAIL`** | 신규 인자 4종(`perception_robots`, `perception_params_file`, `coordinator_use_health_monitor`, `patrol_db_path`) 및 신규 시나리오 2종(`robot1_finds_no_zone`, `robot1_guard_missing`) 누락, "비전과 Monitor는 아직 ROS 패키지가 아니어서..." 구문(`107`)이 현재 코드와 모순 |
| 20 | 동일 로봇 AMCL/Nav2 다중 PC 중복 기동 방지 | `robot_nav_stack.launch.py`, `robots_bringup.launch.py`, `preflight.py` | **`PARTIAL`** | 로컬 launch는 원격 PC 프로세스를 막지 못함. `preflight.py --check-graph` 및 `docs/05_integration_guide.md` 체크리스트로 수동 확인 의존 |
| 21 | 기본 활성 정기 순찰(`patrol_interval_sec=3600.0`) 기동 안전성 | `trace_params.yaml:36`, `coordinator_node.py:224-231, 637-671`, `central_system.launch.py`, `AdminView.js:73` | **`FAIL`** | `patrol_interval_sec` 기본값이 `3600.0`초(기본 켜짐)이므로 HYBRID/REAL 기동 후 1시간 대기 시 신고 없이 실물 로봇 2대가 자동 순찰 출발한다. `central_system.launch.py`에는 개별 `patrol_interval_sec` 인자가 없어 `params_file` 사본에서 `0.0`으로 재정의해야 하며, 순찰 중에는 `mission_id=""`여서 웹 관리자 화면의 모든 제어 버튼이 비활성화된다(ROS CLI 빈 ID `CMD_ABORT`만 가능) |

---

## 2. Fake / Hybrid / Real 모드별 Launch 정밀 평가

| 실행 모드 | 구성 | 판정 | 코드·설정 근거 및 차단/주의 사항 |
|---|---|---|---|
| **FAKE** | `central_system.launch.py` (`use_coordinator:=true use_fake_navigation:=true use_fake_perception:=true`) + `trace_ui` (`ROS_MODE=real`) | **`PARTIAL`** *(핵심 흐름 FAKE 확인 / UI·종료·DB 격리 결함 잔존)* | **동작:** `run_mode.sh --mode fake --execute` 및 `central_system.launch.py` 기동 정합. Monitor ON/OFF 자동 동기화(`PASS`).<br>**결함·주의:** ① `run_mode.sh`가 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 및 `unset ROS_DISCOVERY_SERVER` 미강제, ② `run_mode.sh:14` 기본 `PATROL_DB`가 실물용 `patrol.sqlite3`와 동일해 FAKE 합성 관측 오염 위험(반드시 `patrol_fake.sqlite3` 및 `trace-ui-fake` 분리 필수), ③ `PAUSED` 중 종료 시 `fake_navigation_node` SIGKILL(`N-1`), ④ 웹 경유 시 결함 (2)(확대 탐색 생략)·결함 (3)(복귀 실패 `BLOCKED` `FINISH` 비활성) 그대로 재현, ⑤ `robot1_finds` 기본 `detect_after_sec=5.0`은 2구역 이하일 때 주행 완료(`4s`)보다 늦어 3구역 이상 또는 시간 조정 필요 |
| **HYBRID** | 실물 TB4 `robot_nav_stack.launch.py` + `robots_bringup.launch.py` + `central_system.launch.py` (`use_coordinator:=true use_fake_perception:=true`) + `trace_ui` | **`PARTIAL`** *(실물 전체 시나리오 `UNKNOWN`)* | **동작:** `run_mode.sh --mode hybrid`는 안전 보호로 `--execute` 차단(`PASS`), `use_fake_navigation:=false` 유지(`PASS`).<br>**주의:** ① **합성 관측 DB 오염 위험:** HYBRID는 `use_fake_perception:=true`이므로 탐지 결과가 합성값(`black bag` 등)인데, 관제 `_on_detection`(`coordinator_node.py:2208-2218`)이 이를 `record_observation`으로 `patrol_db_path`에 그대로 저장한다. REAL과 같은 `patrol.sqlite3`를 공유하면 1시간(`spot_verify_max_age_sec=3600.0`) 이내 REAL 신고 시 `_plan_spot_check_locked`(`1398-1421`)가 HYBRID 합성 관측을 선택해 **실물 로봇이 가짜 위치로 현장 재확인(`FC-03`)을 하러 이동**할 수 있다. 반드시 HYBRID 전용 DB·UI 폴더(`patrol_hybrid.sqlite3`, `trace-ui-hybrid`)로 REAL과 분리해야 한다. ② **기본 정기 순찰 경고:** `patrol_interval_sec=3600.0`이 기본 켜져 있어 1시간 대기 시 두 실물 로봇이 자동 출발하며 웹에 정지 버튼이 없음(시험 시 `params_file` 사본에서 `patrol_interval_sec: 0.0` 설정 권고), ③ `detect_after_sec=5.0`을 실물 이동 시간에 맞게 `ros2 param set`으로 늘려야 함(`docs/05_integration_guide.md:154`), ④ `wait_initial_pose.py` `[1/3]` 고착 시 `ROS_SUPER_CLIENT=True` 또는 `wait_for_initial_pose:=false` 필요, ⑤ 실물 2대 예비 확인(`20261231-154822-4b09`)은 이동 출발까지만 확인했고 수락·안내·도크복귀·장애정지는 실물 미검증 |
| **REAL** | 실물 TB4 주행 스택(`robot_nav_stack.launch.py` + `robots_bringup.launch.py`) + `central_system.launch.py` (`use_coordinator:=true use_perception:=true`) + `trace_ui` | **`FAIL`** *(실물 통합 0회 `UNKNOWN`)* | **개선된 점:** `central_system.launch.py`가 로봇별 네임스페이스(`/robot1`, `/robot2`)와 `perception.yaml`을 로드해 과거 `DEF-01` 크래시 해소.<br>**차단 결함:** ① **Real + Monitor ON 충돌:** 실비전이 `MODE_IDLE`에서 `last_infer_stamp`를 갱신하지 않아 1회 탐색 후 5초 만에 `trace_monitor`가 `ERR_DETECTOR_FAILURE` 오탐(`health_evaluator.py:380-389`), ② **검색어 계약(결함 1):** `features` 원문 결합 시 `detector.py` `head_word()` 파인튜닝 분기 파괴, ③ **탐지 오류 복구:** `MODE_IDLE` 잔존 `ERR_DETECTOR_FAILURE` 미해제 및 모델 로드 실패 시 무한 재시도, ④ **기본 정기 순찰 경고:** `patrol_interval_sec=3600.0` 기본 활성 및 웹 정지 불가, ⑤ 검증 PC 기준 `torch`/`ultralytics`/가중치 미설치 시 `preflight.py` `FAIL`, ⑥ 실제 카메라/GPU 통합 실행 기록 0회 |
| **GUIDE 추적 ON** | `trace_params.yaml` 사본(`guide_tracking_enabled: true`) + `fake_guide_tracking_node` | **`FAIL`** *(운영 불가 / FAKE 시험 전용)* | 실제 Vision 후방 추적 생산자와 Gateway 키오스크 인증(`/ui/guide_kiosk_authorized`)이 미구현이므로, 운영 환경에서 `guide_tracking_enabled: true`로 켜면 `ConfirmDeparture`가 영구 거절됨. `docs/FINAL_RUNBOOK.md:67`과 동일 결론 |

---

## 3. SQLite DB 및 스냅샷 경로 정합성 감사

현재 시스템은 **4종의 SQLite DB**와 **스냅샷 폴더**를 사용하며, 실행 방식에 따라 기본 경로가 서로 다르게 분기된다.

| 저장소 | 쓰기 주체 / 읽기 주체 | 기본 경로 (환경변수 미설정 시) | 환경변수 / 인자 | 판정 | 문제점 및 근거 |
|---|---|---|---|---|---|
| **`patrol.sqlite3`** (`PatrolStore`) | 쓰기: `trace_coordinator`<br>읽기: `trace_ui` (`read_only=True`) | • 관제(`coordinator_node.py:107, 181-182`): **상대경로** `runtime/logs/trace-ui-verification/patrol.sqlite3` (실행 CWD 기준!)<br>• UI(`main.py:245, 252-253`): 절대경로 `<repo>/runtime/logs/trace-ui-verification/patrol.sqlite3`<br>• `run_real.sh:96-97`: `<repo>/runtime/logs/trace-ui-real/patrol.sqlite3` (관제 파라미터 자동 추적 시도)<br>• `run_mode.sh:14`: `<repo>/runtime/logs/patrol.sqlite3` (FAKE/HYBRID/REAL 공용!) | `TRACE_PATROL_DB` / `patrol_db_path:=` | **`FAIL`** | ① 관제를 `ros2_ws/` 등 저장소 루트 밖 CWD에서 실행하고 `TRACE_PATROL_DB`·`patrol_db_path`를 생략하면 관제와 UI가 **서로 다른 파일**을 열어 순찰 관측·미해결 목록이 UI에 나타나지 않음.<br>② `run_mode.sh`(`runtime/logs/patrol.sqlite3`), `uvicorn` 직접 실행(`trace-ui-verification/patrol.sqlite3`), `run_real.sh`(`trace-ui-real/patrol.sqlite3`) 3곳의 기본 경로가 모두 다름.<br>③ **FAKE·HYBRID ↔ REAL 합성 관측 DB 오염 위험:** FAKE뿐 아니라 **HYBRID도 `use_fake_perception:=true`로 합성 관측을 발행**하며, 관제 `_on_detection`(`coordinator_node.py:2208-2218`)이 합성/실측 구분 없이 `record_observation`으로 `patrol_db_path`에 저장한다. **재현 조건:** (1) FAKE 또는 HYBRID `robot1_finds`를 REAL과 같은 `patrol.sqlite3`로 실행해 합성 `black bag` 관측을 저장 → (2) `spot_verify_max_age_sec=3600.0`(`trace_params.yaml:33`) 안에 REAL에서 같은 물품을 신고 → (3) `_plan_spot_check_locked`(`coordinator_node.py:1398-1421`)가 합성 관측의 `observation_id`를 채택해 **실물 로봇이 가짜 위치로 현장 재확인(`FC-03`)을 하러 이동**한다(`run_real.sh:108`도 Mock 혼입 경고). **권장 수정·검증:** FAKE(`patrol_fake.sqlite3`·`trace-ui-fake`), HYBRID(`patrol_hybrid.sqlite3`·`trace-ui-hybrid`), REAL(`patrol.sqlite3`·`trace-ui-real`)을 물리 분리하고, 근본적으로는 `PatrolStore`/관제에서 합성 관측 출처를 구분해 실물 `FC-03` 선택을 차단한 뒤 HYBRID 실행 후 REAL 신고에서 `FC-03`이 HYBRID `observation_id`를 고르지 않음을 확인한다. |
| **`trace_ui.sqlite3`** (`ReportStore`) | `trace_ui` 단독 | • `uvicorn` 직접 실행(`main.py:245-247`): `<repo>/runtime/logs/trace-ui-verification/trace_ui.sqlite3`<br>• `run_real.sh:96`: `<repo>/runtime/logs/trace-ui-real/trace_ui.sqlite3` | `TRACE_UI_DATA` | **`PARTIAL`** | `docs/05_integration_guide.md:172` 및 `docs/FINAL_RUNBOOK.md:43`은 `TRACE_UI_DATA` 없이 `ROS_MODE=real uvicorn`을 직접 실행하므로, 실물/HYBRID/FAKE 신고 기록이 Mock용 `trace-ui-verification/` 폴더에 섞여 저장됨 |
| **`contacts.sqlite3`** | `trace_ui` 단독 | `${TRACE_UI_DATA}/contacts.sqlite3` (`chmod 0o600`, `PRAGMA secure_delete = ON`) | `TRACE_UI_DATA` | **`PASS`** | 전화번호를 신고 DB와 별도 파일로 분리하고 권한 제한·30일 만료 삭제 구현(`store.py:35-39, 68-71, 90-102`). 단 30일은 임시값 |
| **`trace-ui-admin.sqlite3`** (`AccountStore`) | `trace_ui` 단독 | `<repo>/runtime/logs/trace-ui-admin.sqlite3` (`chmod 0o600`, scrypt 해시) | `TRACE_ADMIN_DB` | **`PASS`** | 신고 폴더 외부에 독립 저장, 권한 보호 및 환경변수 분리 지원(`accounts.py:17, 27-28, 71`) |
| **후보 스냅샷 디렉터리** | 저장·서빙: `trace_ui` (`main.py:146-156, 256`)<br>URI 기록: `trace_coordinator` (`coordinator_node.py:2206`) | • `trace_params.yaml:9`: `snapshot_root_dir: "runtime/snapshots"` (미사용)<br>• `main.py:256`: `${TRACE_UI_DATA}/snapshots/{mission_id}/{candidate_id}.jpg` | `TRACE_UI_DATA` | **`FAIL`** | `trace_params.yaml`의 `snapshot_root_dir: "runtime/snapshots"`는 어느 노드도 읽지 않으며 실제 저장 위치(`${TRACE_UI_DATA}/snapshots`)와 불일치. 또한 Gateway 미실행 시 `observations.image_uri`가 존재하지 않는 파일을 가리킴 |

---

## 4. Bringup 관련 실측값 vs 임시값 구분

| 구분 | 설정 파일 / 코드 | 항목 및 값 | 근거 |
|---|---|---|---|
| **실측값** | `trace_bringup/config/nav2.yaml` | `local_costmap.inflation_radius=0.2`, `global_costmap.inflation_radius=0.45`, RPP 튜닝, `max_accel=0.5`, `update_frequency=8/3 Hz` | `experiments/inflation_compare/`, `experiments/rpp_tuning/` 실물 로봇 시험 |
| **실측값** | `trace_bringup/config/zones.yaml` | `zone_a`~`zone_c` 9개 좌표, `dock_approach_poses` (x, y) | `experiments/zone_points/20261229-211120/`, `20261230-112746/` 실물 LiDAR 정합 |
| **실측 기반 여유값** | `trace_fakes/common.py:15` | `SERVER_CHECK_SEC = 6.0` | 동일 PC 21회 측정 최대 2.4초에 여유 부여 |
| **임시값 (실측 전)** | `robot_nav_stack.launch.py:265-268` | `rviz_delay_sec=3.0`, `post_pose_delay_sec=2.5`, `nav2_fixed_delay_sec=8.0` (`docs/05` SSH 예시 `60.0`) | 현장 PC 부팅·AMCL 안정화 조건에 따라 조정 필요한 임시값 |
| **임시값 (실측 전)** | `scripts/wait_initial_pose.py:64-65` | `amcl_wait_timeout_sec=30.0`, `post_pose_delay_sec=2.5` | 경고/안정화 임시값 |
| **임시값 (실측 전)** | `trace_bringup/config/zones.yaml` | `wait_desk (-0.660, -0.583, yaw=0.0)`, `dock_approach_poses.yaw=0.0` | 계산값·지정값(현장 미실측) |
| **임시값 (실측 전·기본 활성 주의)** | `trace_bringup/config/trace_params.yaml:36-37`, `coordinator_node.py:224-226` | `patrol_interval_sec=3600.0` (기본 활성, `0.0` 시 비활성), `patrol_timeout_sec=900.0`, 그 외 관제·Monitor·GUIDE·비전 타임아웃/임계값 전반 (`# TBD`) | 실물 2대 통합 시험 후 확정 필요 (상세 목록 `docs/SSOT_AUDIT.md` 6절) |

---

## 5. 모드별 표준 실행 절차 (현행 코드 기준 권고)

> **주의:** 아래 명령은 현재 코드 기준의 정적 검증된 실행 절차이며, 본 감사 실행에서는 셸 명령을 수행하지 않았다.
> - **FAKE, HYBRID, REAL 3모드는 절대 같은 `TRACE_PATROL_DB`·`TRACE_UI_DATA`를 공유하지 않는다.** (FAKE뿐 아니라 HYBRID도 `use_fake_perception:=true` 합성 관측을 생성해 관제 `_on_detection`이 DB에 저장하므로, REAL과 공유 시 1시간 이내 실물 `FC-03` 현장 재확인 경로에 가짜 위치가 섞인다.)
> - **실물 로봇(HYBRID/REAL)은 반드시 현장 안전 담당자 입회 하에 실행하고, `guide_tracking_enabled: false`를 유지한다.**
> - **정기 순찰 주의:** `trace_params.yaml:36`의 기본값 `patrol_interval_sec: 3600.0`이 켜져 있어 HYBRID/REAL 기동 후 1시간 대기 시 두 실물 로봇이 신고 없이 자동 출발하며, 순찰 중에는 웹 관리자 화면에 정지 버튼이 없다(`AdminView.js:73`). 순찰 없는 현장 시험에서는 아래처럼 `trace_params.yaml` 사본에 `patrol_interval_sec: 0.0`을 설정해 `params_file:=<사본 절대 경로>`로 실행한다(`central_system.launch.py`에는 개별 `patrol_interval_sec` 인자가 없다).

### 공통 사전 절차: 빌드 및 ROS 환경 준비 (모든 터미널)
```bash
# 1) 최초 1회 또는 코드/설정 변경 시 — 반드시 ros2_ws 안에서 빌드한 뒤 저장소 루트로 돌아온다.
source /opt/ros/jazzy/setup.bash
cd <저장소 절대 경로>/ros2_ws
colcon build --packages-select \
  trace_interfaces trace_storage trace_navigation trace_bringup \
  trace_fakes trace_coordinator trace_monitor trace_perception
cd <저장소 절대 경로>

# 2) 모든 ROS 터미널에서 실행
source /opt/ros/jazzy/setup.bash
source <저장소 절대 경로>/ros2_ws/install/setup.bash
```
- Web Gateway(`uvicorn`)를 직접 실행할 때는 `ros2_ws/src/trace_ui/backend/requirements.txt`가 설치된 Python 환경이 필요하다(`run_real.sh`는 `.venv`를 자동 구성한다).

### 모드 1: FAKE (실물 로봇 및 실물 DB와 완전 격리 필수)
```bash
# 두 터미널 모두 실행 — run_mode.sh가 LOCALHOST 격리와 FAKE 전용 DB 분리를 강제하지 않으므로 직접 지정한다.
cd <저장소 절대 경로>
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=220
export TRACE_PATROL_DB="<저장소 절대 경로>/runtime/logs/patrol_fake.sqlite3"
export TRACE_UI_DATA="<저장소 절대 경로>/runtime/logs/trace-ui-fake"
mkdir -p "$(dirname "$TRACE_PATROL_DB")" "$TRACE_UI_DATA"

# 터미널 1: 정적 점검 후 관제 + 가짜 주행/비전 (+ 선택 Monitor)
python3 tools/integration/preflight.py --mode fake --monitor on
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true use_fake_navigation:=true use_fake_perception:=true \
  use_health_monitor:=true scenario:=robot1_finds patrol_db_path:="$TRACE_PATROL_DB"

# 터미널 2: 실제 Web Gateway/UI (FAKE 전용 TRACE_PATROL_DB / TRACE_UI_DATA 유지)
cd <저장소 절대 경로>/ros2_ws/src/trace_ui
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

### 모드 2: HYBRID (실물 주행 + 가짜 비전, `use_fake_navigation:=false` 엄수, HYBRID 전용 DB 분리 필수)
- 아래 절차는 현장 안전을 위해 **① HYBRID 전용 DB·UI 폴더(`patrol_hybrid.sqlite3`, `trace-ui-hybrid`)로 REAL DB 오염을 차단하고**, **② 관제 기동 터미널(3번)에서 매 실행 시 최신 `trace_params.yaml`로부터 `patrol_interval_sec: 0.0` 사본을 새로 생성·검증해 정기 순찰을 끈 상태**로 기동한다. 정기 순찰(`3600.0`초)을 의도적으로 켜고 실행할 때만 3번의 `NO_PATROL_YAML` 생성·검증 블록을 생략하고 `ros2 launch`의 `params_file:="$NO_PATROL_YAML"` 인자를 제거한다.
```bash
# 모든 HYBRID 터미널 공통: 공통 사전 절차(source setup.bash) + 현장 통신 설정 + HYBRID 전용 DB 경로 (FAKE·REAL DB와 분리)
cd <저장소 절대 경로>
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=<현장 도메인 번호>
export ROS_DISCOVERY_SERVER="<현장 Discovery Server 주소>"
export ROS_SUPER_CLIENT=True
export TRACE_PATROL_DB="<저장소 절대 경로>/runtime/logs/patrol_hybrid.sqlite3"
export TRACE_UI_DATA="<저장소 절대 경로>/runtime/logs/trace-ui-hybrid"
mkdir -p "$(dirname "$TRACE_PATROL_DB")" "$TRACE_UI_DATA"

python3 tools/integration/preflight.py --mode hybrid --monitor off

# 1) 로봇 PC A/B (또는 관제 PC 단독): Localization + Nav2
#    (SSH 헤드리스 환경이면 include_rviz:=false wait_for_initial_pose:=false nav2_fixed_delay_sec:=60.0 + 초기 위치 지정)
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2

# 2) 실제 주행 노드 2대 (PC A/B 분리 시 mode:=single robot_ns:=robot1|robot2)
ros2 launch trace_bringup robots_bringup.launch.py mode:=dual

# 3) 관제 PC: 최신 trace_params.yaml에서 순찰 비활성화 사본 생성·검증 후 관제 + 가짜 비전 기동
#    (절대 use_fake_navigation:=true 금지; 이전 /tmp 사본 재사용을 막기 위해 매 실행 시 새로 생성한다)
NO_PATROL_YAML="$(mktemp /tmp/trace_params_no_patrol.XXXXXX.yaml)"
python3 - "<저장소 절대 경로>/ros2_ws/src/trace_bringup/config/trace_params.yaml" "$NO_PATROL_YAML" <<'PY'
import re, sys, yaml
src, dst = sys.argv[1], sys.argv[2]
text = open(src, encoding="utf-8").read()
updated, count = re.subn(
    r"^([ \t]*patrol_interval_sec:[ \t]*)[^\s#]+",
    r"\g<1>0.0",
    text,
    flags=re.MULTILINE,
)
assert count == 1, f"patrol_interval_sec 항목 수 이상: {count}"
open(dst, "w", encoding="utf-8").write(updated)
loaded = yaml.safe_load(updated)
assert loaded["trace_coordinator_node"]["ros__parameters"]["patrol_interval_sec"] == 0.0
print(f"생성 및 검증 완료: {dst} (patrol_interval_sec=0.0)")
PY
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true use_fake_perception:=true use_health_monitor:=false \
  scenario:=robot1_finds patrol_db_path:="$TRACE_PATROL_DB" \
  params_file:="$NO_PATROL_YAML"

# 4) 별도 터미널 (3번 launch가 터미널을 점유하므로, 노드 기동 확인 후 신고 전에 별도 터미널에서 실행)
#    공통 사전 절차와 위 현장 통신 환경변수를 불러온 뒤 가짜 비전 탐지 지연 시간을 실물 주행 시간에 맞춘다.
ros2 param set /robot1/fake_perception_node detect_after_sec 60.0

# 5) Web Gateway/UI (HYBRID 전용 TRACE_PATROL_DB / TRACE_UI_DATA 유지한 채 run_real.sh 실행)
cd <저장소 절대 경로>/ros2_ws/src/trace_ui && ./run_real.sh 3106
```

### 모드 3: REAL (실물 주행 + 실제 비전 — 사전 결함 해소 후 실행)
- **실행 전 필수 선행 조건:** ① `preflight.py --mode real --monitor off` `FAIL=0` (`torch`/`ultralytics`/가중치/카메라 확인), ② 결함 (1) `features` 결합·`head_word()` 해소, ③ Monitor ON 사용 시 실비전 `MODE_IDLE` × `infer_timeout_sec(5.0s)` 충돌 해소(해소 전에는 `use_health_monitor:=false` 유지).
- 아래 절차는 HYBRID와 동일하게 **관제/비전 PC 터미널(3번)에서 매 실행 시 최신 `trace_params.yaml`로부터 `patrol_interval_sec: 0.0` 사본을 새로 생성·검증해 정기 순찰을 끈 상태**로 기동한다(새 PC·재부팅 직후에도 단독 실행 가능). 정기 순찰(`3600.0`초)을 켜고 실행할 때만 3번의 `NO_PATROL_YAML` 생성·검증 블록을 생략하고 `params_file:="$NO_PATROL_YAML"` 인자를 제거한다.
```bash
# 모든 REAL 터미널 공통: 공통 사전 절차(source setup.bash) + 현장 통신 설정 + 실물 전용 DB 경로 (FAKE·HYBRID DB와 분리)
cd <저장소 절대 경로>
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=<현장 도메인 번호>
export ROS_DISCOVERY_SERVER="<현장 Discovery Server 주소>"
export ROS_SUPER_CLIENT=True
export TRACE_PATROL_DB="<저장소 절대 경로>/runtime/logs/patrol.sqlite3"
export TRACE_UI_DATA="<저장소 절대 경로>/runtime/logs/trace-ui-real"
mkdir -p "$(dirname "$TRACE_PATROL_DB")" "$TRACE_UI_DATA"

python3 tools/integration/preflight.py --mode real --monitor off

# 1) 로봇 PC A/B (또는 관제 PC 단독): Localization + Nav2
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2

# 2) 실제 주행 노드 2대 (PC A/B 분리 시 mode:=single robot_ns:=robot1|robot2)
ros2 launch trace_bringup robots_bringup.launch.py mode:=dual

# 3) 관제/비전 PC: 최신 trace_params.yaml에서 순찰 비활성화 사본 생성·검증 후 기동
#    (로봇별 /robot1, /robot2 네임스페이스 + perception.yaml 자동 적용)
NO_PATROL_YAML="$(mktemp /tmp/trace_params_no_patrol.XXXXXX.yaml)"
python3 - "<저장소 절대 경로>/ros2_ws/src/trace_bringup/config/trace_params.yaml" "$NO_PATROL_YAML" <<'PY'
import re, sys, yaml
src, dst = sys.argv[1], sys.argv[2]
text = open(src, encoding="utf-8").read()
updated, count = re.subn(
    r"^([ \t]*patrol_interval_sec:[ \t]*)[^\s#]+",
    r"\g<1>0.0",
    text,
    flags=re.MULTILINE,
)
assert count == 1, f"patrol_interval_sec 항목 수 이상: {count}"
open(dst, "w", encoding="utf-8").write(updated)
loaded = yaml.safe_load(updated)
assert loaded["trace_coordinator_node"]["ros__parameters"]["patrol_interval_sec"] == 0.0
print(f"생성 및 검증 완료: {dst} (patrol_interval_sec=0.0)")
PY
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true use_perception:=true use_health_monitor:=false \
  patrol_db_path:="$TRACE_PATROL_DB" \
  params_file:="$NO_PATROL_YAML"

# 4) Web Gateway/UI (run_real.sh 권장; 수동 실행 시 ROS_MODE=real uvicorn 사용)
cd <저장소 절대 경로>/ros2_ws/src/trace_ui && ./run_real.sh 3106
```
- **참고 — 기본 정기 순찰(`PATROL`, `mission_id=""`)이 시작됐을 때 정지 CLI:** 관리자 웹 화면에서는 정지 버튼이 비활성화되므로 비상 시 아래 ROS CLI로 정지한다(`coordinator_node.py:2797-2805`).
```bash
ros2 service call /ui/control_mission trace_interfaces/srv/ControlMission \
  "{mission_id: '', command: 1, reason: 'manual patrol stop'}"
```

---

## 6. Bringup 개선 권고 요약

1. **[HIGH]** 모드별 DB·네트워크 격리(`tools/integration/run_mode.sh` + 관제/저장소): ① `--mode fake` 시 `unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE` 및 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 강제, ② FAKE(`patrol_fake.sqlite3`·`trace-ui-fake`), HYBRID(`patrol_hybrid.sqlite3`·`trace-ui-hybrid`), REAL(`patrol.sqlite3`·`trace-ui-real`)의 기본 DB·UI 경로를 물리 분리, ③ `coordinator_node.py` `_on_detection`/`_plan_spot_check_locked`와 `PatrolStore`에서 합성 관측과 실측 관측을 구분해 HYBRID/FAKE 합성 기록이 REAL `FC-03` 현장 재확인 목표로 선택되지 않도록 차단.
2. **[HIGH]** 정기 순찰·도크 복귀 안전 제어: `central_system.launch.py`에 `patrol_interval_sec` 오버라이드 인자 추가(또는 현장 시험 안전 기본값 합의), Gateway에 빈 `mission_id` `CMD_ABORT`(정기 순찰 정지) 전용 엔드포인트 추가, 그리고 `AdminView.js`에 순찰 정지 및 종료 후 도크 복귀 취소 버튼 추가(도크 복귀 취소 자체는 끝난 미션 ID로 `POST /api/missions/<끝난 미션 ID>/control` `ABORT` 호출 시 웹 API로 가능).
3. **[HIGH]** DB·스냅샷 경로 통일: `coordinator_node.py` 기본 `patrol_db_path`를 상대경로 대신 저장소 기준 절대경로(또는 필수 인자)로 정리하고, `run_mode.sh`·`run_real.sh`·`main.py`·`docs/05`의 기본 DB/데이터 경로와 `trace_params.yaml`의 `snapshot_root_dir`를 단일화.
4. **[HIGH]** `trace_navigation/route_executor.py` `_wait_while_paused()`에 `context.ok()` 탈출 추가(`N-1`/`B-1` `SIGKILL` 종료 해소).
5. **[MEDIUM]** `tools/integration/preflight.py` 최신화: 16종 IDL 검사(`62-83`), `translate()` 반영된 언어 경고 문구(`644-652`), `trace_monitor` 구형 오류 문구(`263`) 정리, `fake_guide_tracking_node` 검사 추가.
6. **[LOW]** `ros2_ws/src/trace_bringup/README.md`와 `central_system.launch.py:33` 주석에서 구형 "미구현" 표기를 제거하고 신규 launch 인자 4종·시나리오 2종을 반영.
