# 실물 로봇(TurtleBot 4 2대) 통합 인수 시험 체크리스트

> [!CAUTION]
> 본 문서의 모든 시험은 **`REAL_REQUIRED` (실물 장비·안전 담당자 필수)** 항목이다.
> 데스크탑/노트북의 `FAKE` 시험 통과가 실물 TurtleBot 4 + Nav2 + OAK-D/YOLOE의 물리적 주행 안전성이나 무선 DDS 신뢰성을 보증하지 않으므로, 현장 기동 전 반드시 아래 Preflight 및 안전 수칙을 순서대로 수행한다.

---

## 1. 현장 안전 및 사전 준비 체크리스트 (기동 전 필수)

- [ ] **비상 정지 준비:** 두 로봇(`robot1`, `robot2`)의 물리 E-Stop/전원 위치 확인 및 각 로봇 옆 전담 안전요원 1명씩 배치.
- [ ] **네트워크 및 DDS 확인:**
  - 동일 `ROS_DOMAIN_ID` 설정 여부 확인 (예: 현장 표준 도메인).
  - 로컬 격리 변수 해제 확인 (`unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE` 또는 `SUBNET` 설정).
  - FastDDS Discovery Server 사용 시 관제/비전/UI 터미널에 `export ROS_SUPER_CLIENT=True` 설정 확인.
- [ ] **배터리 및 센서 점검:**
  - `robot1`, `robot2` 배터리 잔량 `>= 40%` 확인.
  - OAK-D 카메라 압축 토픽 발행 확인 (`/{robot1,robot2}/oakd/rgb/image_raw/compressed`, `.../stereo/image_raw/compressedDepth`).
- [ ] **비전 GPU 환경 점검 (관제/비전 PC):**
  - `torch`, `ultralytics`가 설치된 Python 가상환경/시스템 환경 활성화 후 아래 Preflight가 **`FAIL=0`**인지 확인:
    ```bash
    export TRACE_PATROL_DB=$PWD/runtime/logs/patrol.sqlite3
    python3 tools/integration/preflight.py --mode real --monitor on
    ```
- [ ] **팀 합의 패치 반영 확인 ([TEAM_HANDOFF.md](TEAM_HANDOFF.md) 참조):**
  - `ISS-B01`: `trace_ui/backend/main.py`의 `selected_zones = route["visited"]` 적용 여부.
  - `ISS-B02`: `BLOCKED` 상태 `FINISH` 허용 패치 적용 여부.
  - `ISS-B03`: 한글 신고어 ↔ YOLOE 영문 클래스 변환(또는 영문 신고 입력 규칙) 적용 여부.
  - 비전 검색어: 비전은 `text_prompts`의 마지막 낱말로 모델을 고른다. 영문 `색상 + 종류` 형식으로 합의했는지 확인.
- [ ] **종료 절차:** 일시정지 중인 주행 노드는 SIGINT·SIGTERM으로 끝나지 않는다(FAKE 확인). 종료 뒤 `pgrep -af navigation_node`로 확인.
- [ ] **GUIDE 추적:** 실제 Vision과 키오스크 인증이 없으면 `guide_tracking_enabled=false`를 유지한다([계약 초안](GUIDE_USER_TRACKING.md)).
- [ ] **재개 대기:** Monitor를 켜면 신호 복귀 뒤 재개까지 약 5초(FAKE)다.

월요일 진행 순서와 중단 기준은 [추가 검증 체크리스트](../experiments/additional_validation/REAL_ROBOT_CHECKLIST.md)에 있다.

---

## 2. 실측 후 확정해야 할 임시(`TBD`) 파라미터 목록

| 설정 파일 | 파라미터명 | 현재 임시값 | 실물 확정 기준 |
|---|---|---:|---|
| `zones.yaml` | `zones[*].search_waypoints`, `safe_arrival_pose`, `user_wait_zones`, `dock_approach_poses` | 시뮬레이션/초기 지도 좌표 | 현장 `map.yaml` 위 RViz2 / `amcl_pose` 실측 좌표로 확정 |
| `zone_areas.yaml` | `areas.zone_a ~ zone_c` | 사각형 임시 범위 | 현장 구역 경계 실측 후 `trace_ui`·`trace_coordinator` 동일 반영(또는 `zones.yaml` 통합) |
| `trace_params.yaml` | `stop_response_timeout_sec` | `15.0s` | 실물 Nav2 주행 중 `CMD_STOP` 최악 정지 응답 시간 측정 후 `+3.0s` 여유 부여 (`NavClientWrapper` 최악 `21.5s` 발생 시 `navigation_node` `12s`와 함께 상향) |
| `trace_params.yaml` | `recovery_stable_sec` | `3.0s` | Wi-Fi 로밍/일시 지터 회복 후 재단절이 없는 최소 안정화 시간(`3~5s`) 확정 |
| `trace_params.yaml` | `return_timeout_sec` | `90.0s` | 최원거리 구역에서 `dock_approach_poses`까지 단일 로봇 복귀 최장 시간의 1.5~2배 |
| `trace_params.yaml` | `spot_verify_timeout_sec` / `spot_verify_observe_sec` | `90.0s` / `10.0s` | 현장 이동 시간 + 카메라 정면 응시 후 YOLOE 6중 확정 소요 시간 기준 |
| `trace_params.yaml` | `heartbeat_timeout_sec` / `camera_timeout_sec` / `max_amcl_cov` | `3.0s` / `3.0s` / `0.5` | 현장 무선 패킷 지연 분포(99-percentile) 및 정상 주행 AMCL 공분산 상한 실측 |
| `perception.yaml` | `confidence`, `process_hz`, `same_item_radius_m`, `guard_missing_sec` | `0.25`, `3.0`, `0.5`, `5.0` | 현장 조명 및 대상 분실물(가방/지갑/여권 등) 오탐·누락 곡선 측정 후 확정 |

---

## 3. 단계별 실물 기동 및 인수 시험 순서

### 3.1 단계 1 — Hybrid 검증 (실물 AMR 2대 + 가짜 비전, 주행 안전 우선 확인)
1. **로봇별 Localization + Nav2 기동:**
   ```bash
   ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
   ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2
   ```
2. **초기 위치(2D Pose Estimate) 수렴 및 실제 주행 노드 2대 기동:**
   ```bash
   ros2 launch trace_bringup robots_bringup.launch.py mode:=dual
   ```
3. **관제 + Monitor + 가짜 비전 기동 (`detect_after_sec`는 실제 이동 시간을 고려해 충분히 설정):**
   ```bash
   export TRACE_PATROL_DB=$PWD/runtime/logs/patrol.sqlite3
   ros2 launch trace_bringup central_system.launch.py \
     use_coordinator:=true use_health_monitor:=true use_fake_perception:=true \
     patrol_db_path:=$TRACE_PATROL_DB
   ```
4. **라이브 그래프 확인:**
   ```bash
   python3 tools/integration/preflight.py --mode hybrid --monitor on --check-graph
   ```
5. **인수 확인 항목:**
   - [ ] `S01`: 15초 내 `FC-01 READY -> IDLE` 전환 및 중복 노드 0건.
   - [ ] `S06` / `S11`: 안전 장애물 배치 시 `STATUS_BLOCKED` 수신, 반대 로봇 즉시 정지, 두 로봇 **한 대씩 순차적**으로 `dock_approach_poses` 복귀 후 자동 `IDLE` 전환.
   - [ ] `S09`: 한 로봇 위치 발행 일시 중단(또는 공분산 발산) 시 3.5초 내 양 로봇 물리 정지(`PAUSED_FAULT`), 복구 및 안정화 전 `CMD_RESUME` 거절, 안정화 후 재개 주행.

### 3.2 단계 2 — Full Real 검증 (실물 AMR 2대 + 실물 OAK-D/YOLOE 비전 + Web UI)
1. 가짜 비전을 끄고 실제 비전(`use_perception:=true`, 로봇별 네임스페이스 및 `perception.yaml` 자동 적용)으로 관제 기동:
   ```bash
   ros2 launch trace_bringup central_system.launch.py \
     use_coordinator:=true use_health_monitor:=true use_perception:=true \
     patrol_db_path:=$TRACE_PATROL_DB
   ```
2. 실제 Web Gateway/UI 기동:
   ```bash
   cd ros2_ws/src/trace_ui
   TRACE_PATROL_DB=$TRACE_PATROL_DB ROS_MODE=real \
     python3 -m uvicorn backend.main:app --host 0.0.0.0 --port 3106
   ```
3. **인수 확인 항목:**
   - [ ] `S02`: 이용객 화면(`/`) 신고 → 탐색 → 실제 물품 발견 스냅샷 팝업 → 수락 → 두 로봇 완전 정지 후 지킴이(`GUARD`)/안내(`GUIDE`) 역할 교대 → 대기 지점 도착 및 출발 확인 → `safe_arrival_pose` 안내 도착 → `FINISH` 후 DB 삭제 및 도크 앞 순차 복귀.
   - [ ] `S03`: 오탐 후보 거절 시 `0.6m` 반경 재팝업 없이 잔여 경로 탐색 재개.
   - [ ] `S04` / `S05`: 1개 구역 선택 신고 → 미발견 시 잔여 구역 자동 확대 탐색(`FC-05`) → 전 구역 미발견 시 `unresolved_requests` 기록 및 연락처 저장.
   - [ ] `S13` / `S14` / `S10`: 단축 순찰 주기(`patrol_interval_sec:=30.0`)에서 순찰 관측 DB 적재 → 순찰 중 신규 신고 선점 정지 → 동일 물품 신고 시 `FC-03` 최단 거리 로봇 1대 현장 재확인 출동.
   - [ ] `S08` / `S16`: 카메라 스트림 차단 시 Monitor `CRITICAL` 및 관제 `PAUSED_FAULT` 정지 → 복구 안정화 후 관리자(`/admin`) `[재개]` 동작 확인.
