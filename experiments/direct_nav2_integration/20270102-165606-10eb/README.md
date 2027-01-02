# Direct-Nav2 관제–AMR 통합 검증 기록 (`robot2` 1대, `hybrid`)

| 항목 | 값 |
| :--- | :--- |
| 실행 ID | `20270102-165606-10eb` |
| 실제 시험 시각 | 2027-01-02 16:56 ~ 16:58 KST (`rosbag` 구간 `16:56:24` ~ `16:58:32`, `128.2 s`) |
| 담당 파트 / 실행자 | `integration` / `qownsdud` |
| 시험 ID / 유형 / 환경 | `SYS-INT-01` / `IT` / `hybrid` (`robot2` 실물 1대 + `fake_perception_node` + 가짜 후보 메시지 주입) |
| Git 브랜치 / 커밋 | `test/direct-nav2-integration` (`e5ce5d2`, 로컬 임시 통합 브랜치: `feat/part1-direct-nav2-optimized` `e5ce252` + `origin/feat/coordinator-final-direct-nav2` `2d9d7e9`, 코드 충돌 0건, `qownsdud.html` 문서 충돌 1건 `--ours` 정리) |

## 1. 목적 및 실행 조건

`robot1` 실물 투입이 불가능한 상태에서 `robot2` 실물 1대로 Direct-Nav2 기반 관제(`trace_coordinator_node`), 동적 탐색(`coverage_search_node`), 순정 Nav2(`localization_container` + `nav2_container`) 연동 구간(T1~T4)을 검증한다.

- 로봇 브링업: `ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2 auto_undock:=true auto_initial_pose:=true include_rviz:=false` (시각 확인용 RViz2는 시험 직전 별도 실행)
- 동적 탐색 노드: `ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml -p auto_start:=false -p "robot_namespaces:=['robot2']"`
- 가짜 비전 노드: `ros2 run trace_fakes fake_perception_node --ros-args -r __ns:=/robot2 -p zones_file:=ros2_ws/src/trace_bringup/config/zones.yaml -p has_item:=false`
- 관제 노드: `ros2 run trace_coordinator coordinator_node --ros-args --params-file ros2_ws/src/trace_bringup/config/trace_params.yaml -p zones_file:=ros2_ws/src/trace_bringup/config/zones.yaml -p require_ready_before_submit:=false -p person_tracking_enabled:=false -p stage_zone_complete_ratio:=0.80`
- 사전 상태: `robot2` AMCL `(-0.052, -1.229)`, 공분산 `0.0357` (`≤ 0.5`), `odom` 약 `11 Hz`, `navigate_to_pose` 액션 서버 정상, `patrol.sqlite3` 초기 레코드 `0`건.
- 후보 주입 방식: 실물 `robot2`가 `GUIDE` 역할을 수행하도록 `/robot1/perception/detections`에 `robot_id='robot1'` 후보를 수동 발행(`cand-t1-001`, `cand-t3-002`).

## 2. 시나리오별 결과

사전 격리 도메인(`ROS_DOMAIN_ID=189`, `LOCALHOST`) 단위·가상 통합 테스트는 **37/37 통과**(가상 통과)였고, 실물 `robot2` 1대 시나리오 **T1~T4는 4/4 통과**했다.

| 시나리오 | 검증 항목 | 핵심 실측값 | 판정 |
| :--- | :--- | :--- | :--- |
| **T1** (`MIS-14CAC124`) | 신고 접수 → `SEARCHING` → `start` → 실물 이동 → 후보 주입 → `WAITING_USER_CONFIRM` → `pause` 정지 | 후보 발행 후 `odom` 정지 응답 **`0.554 s`** (`pause` 명령 수신 확인) | 통과 |
| **T2** (`MIS-14CAC124`) | 후보 거절 → `SEARCHING` → `resume` 재탐색 | 재개 전 `(-0.432, -0.893)` → 재개 후 `(-0.691, -0.352)` 이동 확인 | 통과 |
| **T3** (`MIS-14CAC124`) | 후보 수락(`robot1=GUARD`, `robot2=GUIDE`) → `stop` → `GUIDE_PICKUP` → 출발 확인 → `GUIDE_ESCORT` → `CMD_FINISH` → `RETURN_DOCK` → `IDLE` | 픽업 `6.935 s` (오차 `0.1869 m`), 안내 `19.376 s` (오차 `0.1558 m`), 도크 복귀 `18.901 s` (오차 `0.1979 m`), `robot1` 미준비 자동 건너뜀 | 통과 |
| **T4** (`MIS-417A96C2`) | 신규 탐색 중 `CMD_ABORT` → 즉시 정지 → `5 s` 재출발 감시 → `CMD_FINISH` 복귀 | 중단 후 정지 응답 **`0.507 s`**, 정지 후 5초 최대 선속도 `0.0153 m/s` · 각속도 `0.0180 rad/s` (재출발 없음), 도크 복귀 오차 `0.1745 m` | 통과 |

![robot2 실물 통합 검증 궤적, 선속도 시계열, 목표 오차 요약](plots/robot2_integration_overview.png)

*좌측은 AMCL 궤적과 주요 목표 지점, 중앙은 `odom` 선속도 및 서비스 이벤트 시점, 우측은 4회 목표 도착 오차(`TF/AMCL` 기준, 줄자 실측 아님)와 `NAV-Q01` 기준선(`0.25 m`)이다.*

## 3. 시험 중 확인한 통합 이슈 및 관제 파트 전달 사항

1. **거절된 후보(`cand-t1-001`)가 `patrol.sqlite3`에 `PRESENT`로 잔존:** `raw/patrol_db_after.json` 확인 결과, T3에서 수락·완료된 `cand-t3-002`는 삭제됐지만 T1에서 거절된 `cand-t1-001`은 `observations` 테이블에 `status='PRESENT'`로 남아 있다. 동일 유형 재신고 시 거절 위치가 `SPOT_VERIFY` 대상으로 재조회될 수 있으므로, 거절 시 `mark_gone` 또는 `remove_observation` 처리 여부를 관제 파트와 확정해야 한다. (`unresolved_requests`에는 T4 `MIS-417A96C2`, `ABORTED`가 정상 기록됨.)
2. **`ARRIVED_HANDOFF` 시점 역할 즉시 해제:** T3 안내 도착(`t=38.40 s`) 직후 `robot1_role=0`, `robot2_role=0`으로 풀렸다(`INTEGRATION_CHECKLIST.md` §3-①의 미보완 항목과 일치).
3. **기존 사전 식별 이슈 유지:** 2회차 `SPOT_VERIFY` `spot_base_*` 리셋 버그, `zone_a` 최대 커버리지(`83.3%`) 대비 기본 기준(`0.85`), `zone_lobby` vs `lobby` 불일치, `central_system.launch.py` 내 `coverage_search_node` 미등록은 이번 1대 시험에서 `-p stage_zone_complete_ratio:=0.80` 및 수동 실행으로 우회했다.

## 4. 미검증 항목 및 제한 사항

- 실물 1대 시험 한계: `robot1` 미연결로 `require_ready_before_submit:=true` 2대 동시 `FC-01 READY`, 2대 분할 탐색·배타 점유·최소 이격(`≥ 0.60 m`), 2대 실제 순차 도크 복귀(1번 완료 후 2번 실제 출발)는 **미검증**이다.
- 비전·사람 추적: 실제 `trace_perception_node`, 사람 등록·추적(`person_tracking_enabled:=true`), `GUARD` 유실 알림(`GuardAlert`)은 **미검증**이다.
- 줄자 실측 미실시: T3·T4 목표 오차(`0.1558~0.1979 m`)는 `TF/AMCL` 기준이며 바닥 표시 기준 줄자 실측값이 아니다.
- 추가 시나리오: `SPOT_VERIFY`, 대기열(`MissionQueue`), 정기 순찰(`PATROLLING`), 웹 UI(`trace_ui`) 연동은 이번 실행에 포함하지 않았다.
- `robot2` `bag` 전송 손실: `rosbag2_recorder` 종료 로그에 전송 계층 손실 `1`건이 기록되었다.

## 5. 보존 근거 및 공유 상태

| 자료 | 경로 | 크기 / 상태 |
| :--- | :--- | :--- |
| 실행·기록 스크립트 | `experiments/direct_nav2_integration/20270102-165606-10eb/run_robot2_integration.py` | Git 추적 가능 (현재 로컬 임시 브랜치) |
| 이벤트 원본 로그 | `experiments/direct_nav2_integration/20270102-165606-10eb/raw/events.jsonl` | `11 KB` |
| 결과 요약·DB 스냅샷 | `raw/summary.json`, `raw/patrol_db_after.json`, `raw/pose_odom_trace.csv`, `metrics.csv` | 로컬 저장 |
| 요약 그래프·생성 코드 | `plots/robot2_integration_overview.png`, `plots/make_plot.py` | 로컬 저장 |
| 설정 스냅샷 | `config/coverage_params.yaml`, `config/trace_params.yaml`, `config/zones.yaml` | IP·토큰·비밀번호 없음 확인 |
| ROS bag (`mcap`) | `runtime/logs/experiments/direct_nav2_integration/20270102-165606-10eb/bag/bag_0.mcap` | **`3.9 MiB` (`8,589`건, `128.2 s`), Git 제외 / 미업로드 (로컬 보관)** |
