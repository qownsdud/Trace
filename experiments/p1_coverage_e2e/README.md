# P1 커버리지 탐색 E2E 자동 시험 및 로봇별 로그 모니터

관제 PC에서 **명령 1줄**로 사전 점검 → 가상 물건 탐색·발견 → 두 로봇 정지 → 이용객 마중·안내(`T5`) → 안내 로봇 복귀(`T7`) → 발견 로봇 복귀(`T7`) → 결과·로그 저장까지 자동으로 수행합니다.
실행할 때마다 고유한 결과 폴더(`results/<YYYYMMDD-HHMMSS>/`)를 자동 생성하며, 통신·응답 지연으로 단계가 실패하면 자동으로 정지·대기 후 재시도합니다.

> **주의:** 가상 물건 발견은 카메라·탐지 모델을 쓰지 않고 로봇 위치·방향·벽 가림으로 판정하는 시험입니다. 실물 로봇 검증 전 항목은 실제 시험 후 기록합니다.

---

## 1. 관제 PC — E2E 전체 자동 실행 (1줄)

두 로봇의 위치 추정(Localization), Nav2, 주행 노드(`robots_bringup.launch.py`)를 켠 뒤 관제 PC에서 실행합니다. **`coverage_search_node`는 따로 켜지 않습니다.**

```bash
source ~/Trace/ros2_ws/install/setup.bash
python3 ~/Trace/experiments/p1_coverage_e2e/run_e2e.py --zone random
```

또는 설치된 CLI 이름으로 직접 실행할 수 있습니다.

```bash
ros2 run trace_navigation e2e_mission_test --zone random
```

### 자주 쓰는 옵션
- `--zone random|zone_a|zone_b|zone_c`: 숨길 방 지정(기본 `random`)
- `--rounds 3`: 연속 N회 자동 실행(회차마다 새 폴더 자동 생성)
- `--skip-guide`: `wait_desk` 실측 전 마중·안내(`T5`) 단계 생략
- `--seed 7`: 같은 위치에 가상 물건 재현
- `--output-root <폴더>`: 결과 상위 폴더 변경(기본 `experiments/p1_coverage_e2e/results`)
- `--stage-retries 3`: 단계별 자동 재시도 횟수(기본 `3`, 최초 포함 총 4회)
- `--route-timeout-sec 300`: 경로 주행 1회 대기 시간(기본 `300초`)
- `--goal-accept-timeout-sec 45`: Goal 수락 대기 시간(기본 `45초`)
- `--service-timeout-sec 30`: 서비스 응답 대기 시간(기본 `30초`)
- `--search-timeout-sec 420`: 탐색·발견 대기 시간(기본 `420초`)
- `--stop-wait-sec 30`: 발견·중단 후 정지 확인 대기 시간(기본 `30초`)
- `--preflight-timeout-sec 90`: 시작 전 두 로봇 준비 대기 시간(기본 `90초`)

실행 중 위험하면 `Ctrl+C`를 한 번 누릅니다. 두 로봇을 정지한 뒤 지금까지의 로그와 결과를 저장하고 종료합니다.

---

## 2. PC A(`robot1`) · PC B(`robot2`) — 시간 단위 실시간 로그 보기

### 방법 A: 코드를 pull·빌드한 경우 (권장 — 상시 상태·경고·자동 파일 저장)

- **PC A (`robot1`):**
  ```bash
  source ~/Trace/ros2_ws/install/setup.bash
  python3 ~/Trace/experiments/p1_coverage_e2e/watch_robot.py --robot robot1
  ```
- **PC B (`robot2`):**
  ```bash
  source ~/Trace/ros2_ws/install/setup.bash
  python3 ~/Trace/experiments/p1_coverage_e2e/watch_robot.py --robot robot2
  ```

`watch_robot.py`는 E2E 시작 전·중·후 상관없이 `robot_pose`, `is_localized`, `odom`, `bt_navigator` 활성 상태, `coverage_status`, 그리고 `/amr_e2e/events` 이벤트를 `[YYYY-MM-DD HH:MM:SS] [robotN]` 형식으로 출력하며 `experiments/p1_coverage_e2e/logs/`에 자동 저장합니다.

### 방법 B: 코드를 아직 pull하지 않은 경우 (즉시 사용 가능 — `ros2 topic echo`)

`trace_interfaces` 변경 없이 표준 `std_msgs/msg/String` 토픽만 쓰므로 바로 구독할 수 있습니다.

- **PC A (`robot1`):**
  ```bash
  ROS_SUPER_CLIENT=True ros2 topic echo --no-arr --full-length /amr_e2e/log/robot1 --field data
  ```
- **PC B (`robot2`):**
  ```bash
  ROS_SUPER_CLIENT=True ros2 topic echo --no-arr --full-length /amr_e2e/log/robot2 --field data
  ```

---

## 3. 공통 토픽 규약

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/amr_e2e/events` | `std_msgs/String` (JSON) | `timestamp`, `phase`, `level`, `run_id`, `zone`, `finder`, `guide`, `item_xy_m`, `attempt`, `max_attempts`, `message`, `robots` |
| `/amr_e2e/log/robot1` | `std_msgs/String` | PC A(`robot1`) 관점 한 줄 한글 로그(`우리 로봇` / `다른 로봇` 구분) |
| `/amr_e2e/log/robot2` | `std_msgs/String` | PC B(`robot2`) 관점 한 줄 한글 로그(`우리 로봇` / `다른 로봇` 구분) |

---

## 4. 자동 저장 산출물 (`results/<run_id>/`)

- `e2e_summary.json`: 실행 메타정보, 타임아웃 설정, 단계별 재시도·결과 요약
- `results.csv`: 단계별 판정(`PASS`/`FAIL`/`SKIPPED`), 시도 횟수, 소요 시간
- `README.md`: 사람 검토용 한글 요약 보고서(개인 경로 비식별화)
- `timeline.log`: 관제 PC 전체 시간별 이벤트 로그
- `robot1.log` / `robot2.log`: 각 로봇 관점 시간별 이벤트 로그
- `search.log`: 내부 `coverage_search_node` stdout/stderr 로그
- `zones_used.yaml`, `nav2_used.yaml`, `coverage_used.yaml`: 실행 시점 설정 사본
