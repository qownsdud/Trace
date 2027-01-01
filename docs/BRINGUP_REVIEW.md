# TRACE Bringup 감사 및 개선 보고서 (`BRINGUP_REVIEW.md`)

- **대상 패키지:** `ros2_ws/src/trace_bringup/`
- **작업 브랜치:** `audit/system-bringup-integration` (`~/trace-system-integration/`)
- **원칙:** 기존 `central_system.launch.py`, `robots_bringup.launch.py`, `robot_nav_stack.launch.py`의 CLI 옵션과 실행 위치 100% 하위 호환 유지, 최소 수정.

---

## 1. Bringup 16개 항목 정밀 감사 결과

| # | 점검 항목 | 대상 파일 | 감사 결과 (수정 전 `48e5d2d`/`3e8ddc9`) | 조치 상태 |
|---|---|---|---|---|
| 1 | 존재하지 않는 package/executable 참조 | `central_system.launch.py` | `trace_monitor/health_monitor_node`는 선택 기능으로 미구현(`check_installed`가 실행 시점에 차단). `trace_coordinator/coordinator_node`, `trace_perception/perception_node`, `trace_fakes/*`는 정상 존재 | 유지 + `preflight.py` 사전 탐지 |
| 2 | ROS 노드 이름 불일치 | `central_system.launch.py`, `trace_params.yaml` | `trace_coordinator_node`, `trace_navigation_node`, `trace_perception_node`, `trace_health_monitor_node` 이름 일치. 단 `trace_params.yaml`의 `trace_common:`은 노드명이 아니어서 전달 안 됨 | `trace_common:` 경고 등록(팀 합의 후 `/**` 결정) |
| 3 | namespace 누락 또는 중복 | `central_system.launch.py` | **결함(DEF-01):** `use_perception:=true`가 `namespace='/'` 단일 노드로 실행 → `perception_node.py` 즉시 `SystemExit` | **수정 완료:** 로봇별 `namespace=robot1/robot2` 분리 실행 |
| 4 | `map` frame 불일치 | `zones.yaml`, `nav2.yaml`, `coordinator_node.py`, `pose_bridge.py`, `perception_node.py` | 전체 `map` / `base_link` / `odom` 일치 확인 | 정상 (`PASS`) |
| 5 | 로봇 번호별 설정 불일치 | `robots_bringup.launch.py`, `perception.yaml`, `zones.yaml` | `robot1`만 전역 `/navigation/validate_path` 활성(`auto`). `perception.yaml`의 `robot1_camera_pitch_deg: 4.0`은 `robot1`에만 적용. `dock_approach_poses` 2대 구분 확인 | 정상 (`PASS`) |
| 6 | 실제 / Fake 노드 중복 실행 | `central_system.launch.py`, `trace_fakes/common.py` | `use_perception` + `use_fake_perception` launch 단계 차단. `trace_fakes` 자체 `ensure_no_server`/`watch_duplicate_server` + `on_exit=Shutdown` 보유. 단 `use_fake_navigation`과 원격 실제 로봇 혼입은 운영 주의 필요 | `preflight.py --check-graph` 중복·혼입 탐지 보강 |
| 7 | 공통 파라미터 전달 누락 | `trace_params.yaml` | **결함(DEF-07):** 개선 관제 신규 파라미터 6종(`stop_response_timeout_sec`, `recovery_stable_sec`, `spot_verify_*`, `use_health_monitor`) 미등재 | **수정 완료:** `trace_params.yaml`에 6종 + 기본값 등재 |
| 8 | Vision 전용 YAML 전달 누락 | `central_system.launch.py`, `trace_perception/config/perception.yaml` | **결함(DEF-01):** `use_perception:=true`가 `perception.yaml` 대신 `trace_params.yaml` 전달 → 필수 17개 키 누락으로 즉시 종료 | **수정 완료:** `perception_params_file` 자동 탐색/전달 |
| 9 | Monitor 활성화 ↔ 관제 설정 불일치 | `central_system.launch.py` | **결함(DEF-02):** `use_health_monitor:=true`여도 `trace_coordinator_node`에 `use_health_monitor=true` 미전달 | **수정 완료:** `coordinator_use_health_monitor:=auto`로 자동 동기화 |
| 10 | 설치된 config·launch 파일 경로 | `trace_bringup/CMakeLists.txt`, `trace_perception/setup.py` | `share/trace_bringup/{config,launch,maps,scripts}`, `lib/trace_bringup/wait_initial_pose.py`, `share/trace_perception/{config,launch}` 정상 설치 구성 | 정상 (`PASS`) |
| 11 | 패키지 실행 의존성 누락 | `trace_bringup/package.xml`, `trace_coordinator/package.xml` | `trace_coordinator`에 `action_msgs`, `python3-yaml` 정상 추가됨. `trace_bringup/package.xml`의 구형 주석만 갱신 필요 | **주석 최신화 완료** (미구현 `trace_monitor`는 빌드 보호를 위해 제외 유지) |
| 12 | 실행 순서 및 초기 준비 상태 | `robot_nav_stack.launch.py`, `wait_initial_pose.py`, `coordinator_node.py` | `wait_initial_pose.py`가 `ROS_SUPER_CLIENT=False`에서 `[1/3]` 고착 이력(`DEF-09`). 관제는 `require_ready_before_submit=true`로 서버·신호 준비 전 접수 차단 | `preflight.py` 환경 경고 추가, 파트 1 확인 요청 |
| 13 | shutdown 및 child process 정리 | `central_system.launch.py`, `trace_coordinator/README.md` | Fake 노드 종료 시 `Shutdown` 액션으로 전체 정리. 단 강제 종료(`SIGKILL`) 시 잔여 프로세스 수동 확인 필요(`pgrep -af central_system`) | 문서화 및 `preflight.py --check-graph` 확인 |
| 14 | 시험 실행별 `ROS_DOMAIN_ID` 격리 | `trace_coordinator/test/ros_domain.py`, `tools/integration/run_mode.sh` | 단위/통합 테스트는 215~231 빈 포트 자동 할당. `central_system.launch.py` 시작 로그에 현재 `ROS_DOMAIN_ID` 명시 출력 추가 | **로그 출력 및 래퍼(`run_mode.sh`) 보강** |
| 15 | 실제 로봇과 Fake 노드 혼입 방지 | `trace_fakes/common.py`, `run_mode.sh` | `trace_fakes` 6초 사전 감시 + 1초 주기 중복 감시. `run_mode.sh`는 `HYBRID`/`REAL`에서 `use_fake_navigation`을 절대 켜지 않으며 자동 실행 차단 | 안전 보호 유지·강화 |
| 16 | 동일 로봇 AMCL/Nav2 중복 실행 방지 | `robot_nav_stack.launch.py`, `robots_bringup.launch.py` | 관제 PC와 로봇 PC에서 동시 실행 시 중복 발생 가능(런치 자체는 로컬 프로세스만 인식) | `preflight.py --check-graph` 중복 노드 감지 + 체크리스트 명시 |

---

## 2. 변경 파일 목록 및 변경 이유 (`audit/system-bringup-integration`)

| 파일 | 변경 내용 | 변경 이유 | 기존 명령어 호환성 |
|---|---|---|---|
| `ros2_ws/src/trace_bringup/launch/central_system.launch.py` | ① `use_perception:=true` 시 `PERCEPTION_NODE`를 `perception_robots`(기본 `robot1,robot2`)별 네임스페이스 + `perception_params_file`(기본 `trace_perception/config/perception.yaml`)로 실행.<br>② `coordinator_use_health_monitor`(기본 `auto`) 추가해 `use_health_monitor`와 관제 파라미터 자동 동기화.<br>③ 선택적 `patrol_db_path` 인자 및 기동 요약 로그(`ROS_DOMAIN_ID` 포함) 추가.<br>④ Fake 시나리오 2종(`robot1_finds_no_zone`, `robot1_guard_missing`) 비파괴 추가. | `DEF-01`(실제 비전 즉시 크래시) 및 `DEF-02`(Monitor↔관제 설정 불일치) 해소, DB 경로 일관성 및 도메인 가시성 확보 | **100% 호환** (기존 8개 인자명·기본값·동작 동일) |
| `ros2_ws/src/trace_bringup/config/trace_params.yaml` | `trace_coordinator_node.ros__parameters`에 신규 6종 파라미터(`stop_response_timeout_sec: 15.0`, `recovery_stable_sec: 3.0`, `spot_verify_max_age_sec: 3600.0`, `spot_verify_timeout_sec: 90.0`, `spot_verify_observe_sec: 10.0`, `use_health_monitor: false`) + `require_ready_before_submit`, `ui_state_publish_hz` 등재. `trace_perception_node:`에 `perception.yaml` 참조 주석 추가. | SSOT 파라미터 스키마 최신화 (`DEF-07`), 안전 파라미터 하향 없음, 실측 전 임시값(TBD) 명시 | **100% 호환** |
| `ros2_ws/src/trace_bringup/package.xml` | 선택 패키지 관련 구형 주석 최신화 | 실제 패키지 구조(`trace_coordinator`, `trace_perception` 존재, `trace_monitor` 미구현)와 일치 | **100% 호환** |
| `tools/integration/preflight.py` | 정적/동적 Preflight 및 14종 인터페이스 계약 검사기 신규 작성 | 실행 전 패키지·YAML·SSOT·GPU·도메인·중복 노드 사전 차단 | 신규 보조 도구 |
| `tools/integration/run_mode.sh` | `FAKE` / `HYBRID` / `REAL` × `Monitor ON/OFF` 표준 실행 래퍼(기본 dry-run) | 팀원 공통 실행 명령 표준화 및 실물 오실행 방지 | 신규 보조 도구 |
| `tools/integration/integration_harness.py` | 17개 시스템 통합 시나리오 명세·Dry-run·격리 실행 하네스 | S01~S17 표준 판정 및 로그 체계 준비 | 신규 보조 도구 |

---

## 3. SSOT 및 파라미터 통합 검토

| 설정 파일 | 현재 관리 주체 | 상태 및 불일치 사항 | 통합 권고 |
|---|---|---|---|
| `trace_bringup/config/zones.yaml` | 파트 1 (공통 SSOT) | `zone_a`, `zone_b`, `zone_c` 탐색/안전 도착점, `wait_desk`, `dock_approach_poses` 관리. 단 `wait_desk`는 계산값(미실측) | 최우선 SSOT 유지 |
| `trace_ui/config/zone_areas.yaml` | 파트 3 웹 | 지도 픽셀 눈대중 임시 사각형 범위(`zone_a`~`zone_d`, `zone_d`는 Mock 전용) | 임시값 유지, 실측 후 `zones.yaml` 통합 합의 필요 |
| `trace_coordinator/trace_coordinator/zone_areas.yaml` | 파트 3 관제 | `trace_ui/config/zone_areas.yaml`의 `zone_a`~`zone_c` 사본 (현재 좌표 100% 일치 확인) | **사본 드리프트 위험:** `preflight.py`가 불일치 자동 감지. 정식 이동/통합은 파트 1·3 합의 후 진행 |
| `trace_bringup/config/trace_params.yaml` | 파트 3 관제 | 관제 파라미터 반영 완료. `trace_common:` 미적용 키 및 `trace_perception_node:` 구형 키(`detector_weights`, `box_threshold` 등) 잔존 | 파트 2·3 합의로 `perception.yaml` 키 통일 또는 역할 분리 명문화 |
| `trace_perception/config/perception.yaml` | 파트 2 비전 | 실제 `perception_node`가 필수 참조하는 17개 키(`/**` 스코프) | `central_system.launch.py`가 이 파일을 직접 로드하도록 연결 완료 |
| `trace_bringup/config/nav2.yaml` | 파트 1 AMR | `TRACE_ROOT` 환경변수로 `replan_2hz_smooth.xml` 참조 | `robot_nav_stack.launch.py`가 자동 설정. 임의 수정 금지 |

---

## 4. Fake / Hybrid / Real 표준 실행 명령어

> **주의:** 아래 명령은 기존 AI 회귀 시험 종료 및 승인 이후에만 실제 실행한다. 현재는 `preflight.py` 및 `run_mode.sh`(기본 dry-run)로 정적 검증만 수행한다.

### 공통 사전 빌드 (최초 1회 또는 config 수정 후)
```bash
cd ~/trace-system-integration/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator trace_perception
source install/setup.bash
```

### 모드 1: `FAKE` (가짜 주행 + 가짜 비전 + 실제 관제 + 실제 UI + Storage)
```bash
# 0) 정적 Preflight
python3 tools/integration/preflight.py --mode fake --monitor off

# 1) 터미널 1: 관제 + 가짜 주행/비전 (격리 도메인 권장: 215~231)
export ROS_DOMAIN_ID=220
export TRACE_PATROL_DB=$PWD/runtime/logs/patrol_fake.sqlite3
mkdir -p "$(dirname "$TRACE_PATROL_DB")"
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_fake_navigation:=true \
  use_fake_perception:=true \
  use_health_monitor:=false \
  scenario:=robot1_finds \
  patrol_db_path:="$TRACE_PATROL_DB"

# 2) 터미널 2: 실제 Web Gateway/UI
export ROS_DOMAIN_ID=220
export TRACE_PATROL_DB=$PWD/runtime/logs/patrol_fake.sqlite3
cd ros2_ws/src/trace_ui
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

### 모드 2: `HYBRID` (실제 Navigation + 가짜 Perception + 실제 관제 + 실제 UI)
```bash
# 0) 정적 Preflight
python3 tools/integration/preflight.py --mode hybrid --monitor off

# 1) 로봇 PC A / PC B (또는 관제 PC 1대): Localization + Nav2 (로봇별 1회만 실행!)
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2

# 2) 실제 주행 노드 2대
ros2 launch trace_bringup robots_bringup.launch.py mode:=dual

# 3) 관제 + 가짜 비전 (절대 use_fake_navigation:=true 금지!)
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_fake_perception:=true \
  use_health_monitor:=false \
  scenario:=robot1_finds \
  patrol_db_path:="$TRACE_PATROL_DB"

# 4) 실물 도착 전 조기 탐지 방지용 시간 조정 후 웹 기동
ros2 param set /robot1/fake_perception_node detect_after_sec 60.0
cd ros2_ws/src/trace_ui && ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

### 모드 3: `REAL` (실제 Navigation + 실제 Perception + 실제 관제 + 실제 UI)
```bash
# 0) 정적 Preflight (GPU/ultralytics/가중치/perception.yaml 포함 검사)
python3 tools/integration/preflight.py --mode real --monitor off

# 1) 로봇 PC A / PC B: Localization + Nav2 + 실제 주행 노드
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2
ros2 launch trace_bringup robots_bringup.launch.py mode:=dual

# 2) 관제/비전 PC: 관제 + 실제 비전 (로봇별 /robot1, /robot2 + perception.yaml 자동 적용)
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_perception:=true \
  use_health_monitor:=false \
  patrol_db_path:="$TRACE_PATROL_DB"

# (별도 비전 PC 분리 실행 시)
# 관제 PC: ros2 launch trace_bringup central_system.launch.py use_coordinator:=true
# 비전 PC: ros2 launch trace_bringup central_system.launch.py use_perception:=true perception_robots:=robot1,robot2

# 3) 실제 Web Gateway/UI
cd ros2_ws/src/trace_ui && ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

### Monitor 연동 모드 (`trace_monitor` 구현 완료 후)
```bash
# 단일 launch: use_health_monitor:=true 지정 시 관제의 use_health_monitor 파라미터도 자동 true 동기화
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  use_health_monitor:=true \
  use_perception:=true

# Monitor를 별도 터미널/PC에서 켤 때 관제만 동기화:
ros2 launch trace_bringup central_system.launch.py \
  use_coordinator:=true \
  coordinator_use_health_monitor:=true
```
