# Direct-Nav2 관제–AMR 실물 2대 통합 검증 기록 (`robot1` + `robot2`, `hybrid`)

| 항목 | 값 |
| :--- | :--- |
| 실행 ID | `20270102-170402-975c` |
| 실제 시험 시각 | 2027-01-02 17:04 ~ 17:06 KST (`rosbag` 구간 `17:04:42` ~ `17:06:42`, `120.2 s`) |
| 담당 파트 / 실행자 | `integration` / `qownsdud` |
| 시험 ID / 유형 / 환경 | `SYS-INT-02` / `IT` / `hybrid` (`robot1`·`robot2` 실물 2대 + `robot1` 실제 비전 노드 + `robot2` 가짜 비전 노드 + 가짜 후보 주입) |
| Git 브랜치 / 커밋 | `test/direct-nav2-integration` (`e5ce5d2`, 로컬 임시 통합 브랜치: `feat/part1-direct-nav2-optimized` `e5ce252` + `origin/feat/coordinator-final-direct-nav2` `2d9d7e9`) |

## 1. 목적 및 실행 조건

`robot1`과 `robot2` 실물 2대가 모두 연결된 상태에서 Direct-Nav2 기반 관제(`trace_coordinator_node`), 동적 탐색(`coverage_search_node`), 순정 Nav2(`localization_container` + `nav2_container`) 연동 구간(D1~D4)을 검증한다.

- 디스커버리 구성: 두 로봇의 Discovery Server 슬롯(1, 6)을 하나의 `ROS_DISCOVERY_SERVER`에 병기해 관제 PC가 두 로봇과 동시에 통신했다. (실제 주소는 공개 저장소 보안 기준에 따라 생략)
- 로봇 브링업: `robot_nav_stack.launch.py`를 로봇별로 실행했다(`auto_undock:=true auto_initial_pose:=true include_rviz:=false`, `robot1`은 언독 상태에서 기동해 자동 언독 생략 후 라이다 벽 겹침 `100%` 확인). 시각 확인용 RViz2는 두 로봇 모두 별도 실행했다.
- 동적 탐색 노드: `ros2 run trace_navigation coverage_search_node --ros-args --params-file ros2_ws/src/trace_bringup/config/coverage_params.yaml -p auto_start:=false -p "robot_namespaces:=[\"robot1\", \"robot2\"]"`
- 비전 노드 구성: `robot1`은 타 PC에서 실행 중인 실제 `trace_perception_node`를 그대로 유지했고(기동 시 `ERR_CAMERA_LOST` 상태), `robot2`는 `fake_perception_node`(`has_item:=false`)를 단독 실행했다.
- 관제 노드: `ros2 run trace_coordinator coordinator_node --ros-args --params-file ros2_ws/src/trace_bringup/config/trace_params.yaml -p zones_file:=ros2_ws/src/trace_bringup/config/zones.yaml -p require_ready_before_submit:=true -p person_tracking_enabled:=false -p stage_zone_complete_ratio:=0.80` (신규 DB `patrol_dual_test.sqlite3` 사용)
- 후보 주입 방식: `/robot1/perception/detections`에 `robot_id='robot1'` 후보를 수동 발행(`cand-d2-001`, `cand-d3-002`)해 `robot1=GUARD`, `robot2=GUIDE` 역할을 검증했다.

## 2. 시나리오별 결과

실물 2대 시나리오 **D1~D4는 4/4 통과**했다(`103.43 s`). 전체 `1,021`표본 중 D2 분할 탐색 구간 최소 이격은 `0.9166 m`로 `0.60 m` 기준을 통과했으나, D3 안내 주행 중 순간 최소 이격은 `0.5739 m`로 기준보다 `0.0261 m` 근접했다.

| 시나리오 | 검증 항목 | 핵심 실측값 | 판정 |
| :--- | :--- | :--- | :--- |
| **D1** | 2대 동시 `FC-01 READY` (`require_ready_before_submit:=true`) | `robot1` 공분산 `0.0453`, `robot2` 공분산 `0.0369`, 초기 이격 `1.1618 m`, `BOOT -> IDLE` 전환 확인 | 통과 |
| **D2** (`MIS-929ECA44`) | 2대 분할 탐색, 동시 `pause`, 거절 후 동시 `resume` | 배타 점유(`robot1=zone_a`, `robot2=zone_b`), 정지 응답 `robot1=0.676 s`·`robot2=0.547 s`, 탐색 최소 이격 **`0.9166 m`** (`n=106`), 거절 후 2대 동시 재출발 | 통과 |
| **D3** (`MIS-929ECA44`) | 후보 수락, 역할 전환, 실제 `GuardAlert`, 픽업·안내, 2대 순차 도크 복귀 | `robot1=GUARD`·`robot2=GUIDE`, `t=20.28 s` 실제 `GuardAlert` 수신 후 안내 계속 진행, 픽업 `10.227 s`(오차 `0.1587 m`), 안내 `19.669 s`(오차 `0.1455 m`), 순차 복귀 **`robot2(0.0 s)`→`robot1(19.563 s)`** (오차 `0.1433 m`·`0.1650 m`) | 통과 |
| **D4** (`MIS-48021106`) | 2대 동시 주행 중 `CMD_ABORT`, `5 s` 유지, 반대 순서 순차 도크 복귀 | 정지 응답 `robot1=0.478 s`·`robot2=0.544 s`, 5초 최대 선속도 `0.0077`/`0.0052 m/s`(재출발 없음), 순차 복귀 **`robot1(0.298 s)`→`robot2(6.571 s)`** (오차 `0.1947 m`·`0.1941 m`) | 통과 |

![robot1·robot2 실물 2대 통합 검증 궤적, 이격 거리, 선속도 및 순차 복귀, 목표 오차](plots/dual_integration_overview.png)

*좌상은 두 로봇 AMCL 궤적, 우상은 이격 거리 시계열(`0.60 m` 기준선), 좌하는 선속도와 순차 도크 복귀 시점, 우하는 6회 목표 도착 오차(`AMCL/TF` 기준, 줄자 실측 아님)다.*

## 3. 시험 중 확인한 통합 이슈 및 관제·비전 파트 전달 사항

1. **거절 후보 DB 잔존 버그 2회 연속 재현:** 1대 시험(`20270102-165606-10eb`)에 이어 이번 2대 시험(`raw/patrol_db_after.json`)에서도 D3 수락·수령 완료 후보(`cand-d3-002`)는 삭제됐지만, D2에서 거절된 후보(`cand-d2-001`)는 `observations` 테이블에 `status='PRESENT'`로 남아 있다. 재신고 시 `SPOT_VERIFY`가 거절 위치를 재조회할 수 있어 거절 시 `mark_gone` 또는 삭제 처리 확정이 필요하다. (`unresolved_requests`에는 D4 `MIS-48021106`, `ABORTED`가 정상 기록됨.)
2. **`ARRIVED_HANDOFF` 시점 역할 즉시 해제:** D3 안내 도착 직후 `handoff_roles`가 `[0, 0]`으로 풀렸다(`INTEGRATION_CHECKLIST.md` §3-①의 기존 미보완 항목 재확인).
3. **`ERR_CAMERA_LOST` 상태에서 `FC-01 READY` 통과 및 상태 발행 빈도 저하:** `robot1` 실제 `trace_perception_node`는 기동 당시 `ERR_CAMERA_LOST`였고 `120.2 s` 동안 `/robot1/perception/status`를 `53`건만 발행했다(`robot2` 가짜 비전 `120`건). 현재 관제는 타임스탬프 신선도만 검사하므로 `READY`를 통과했다. 실운용에서 `error_code` 차단 정책을 둘지 파트 2·3 합의가 필요하다.
4. **D3 안내 중 순간 최소 이격 `0.5739 m` (`t=34.78 s`):** `robot2`가 대기 지점과 `zone_a` 사이를 오가는 중 정지 중인 `robot1` 옆을 지나며 `NAV-Q03` 기준(`0.60 m`)보다 `0.0261 m` 가까워졌다. 충돌은 없었으나 `min_robot_goal_sep_m` 또는 `inflation_layer` 조정 검토 대상이다.
5. **기존 사전 식별 이슈 유지:** 2회차 `SPOT_VERIFY` `spot_base_*` 리셋 버그, `zone_a` 최대 커버리지(`83.3%`) 대비 기본 기준(`0.85`), `zone_lobby` vs `lobby` 불일치, `central_system.launch.py` 내 `coverage_search_node` 미등록은 `-p stage_zone_complete_ratio:=0.80` 및 수동 실행으로 우회했다.

## 4. 미검증 항목 및 제한 사항

- 실물 카메라 탐지·사람 추적: 실제 `YOLOE` 탐지, 사람 등록·추적(`person_tracking_enabled:=true`)은 **미검증**이다(`GuardAlert` 수신·유지 동작만 실물 `robot1` 비전 노드로 1건 확인됨).
- 줄자 실측 미실시: 모든 목표 오차(`0.1433~0.1947 m`)는 `AMCL/TF` 기준이며 바닥 표시 기준 줄자 실측값이 아니다.
- 추가 시나리오: `SPOT_VERIFY` 재확인, 대기열(`MissionQueue`), 정기 순찰(`PATROLLING`), 웹 UI(`trace_ui`) 연동은 이번 실행에 포함하지 않았다.
- ROS bag 손실: `rosbag2_recorder` 종료 로그에 전송 계층 손실 `4`건이 기록되었다.

## 5. 보존 근거 및 공유 상태

| 자료 | 경로 | 크기 / 상태 |
| :--- | :--- | :--- |
| 실행·기록 스크립트 | `experiments/direct_nav2_integration/20270102-170402-975c/run_dual_integration.py` | 로컬 임시 브랜치 |
| 이벤트·추적 원본 | `raw/events.jsonl`, `raw/dual_pose_odom_trace.csv`, `raw/summary.json`, `raw/patrol_db_after.json`, `metrics.csv` | 로컬 저장 |
| 요약 그래프·생성 코드 | `plots/dual_integration_overview.png`, `plots/make_plot.py` | 로컬 저장 |
| 설정 스냅샷 | `config/coverage_params.yaml`, `config/trace_params.yaml`, `config/zones.yaml` | IP·토큰·비밀번호 없음 확인 |
| ROS bag (`mcap`) | `runtime/logs/experiments/direct_nav2_integration/20270102-170402-975c/bag/bag_0.mcap` | **`6.6 MiB` (`14,876`건, `120.2 s`), Git 제외 / 미업로드 (로컬 보관)** |
