# Direct-Nav2 관제–AMR 통합 검증 종합 기록 (`robot2` 1대 · `robot1`+`robot2` 2대, `hybrid`)

Direct-Nav2 전환 이후 관제(`trace_coordinator_node`), 동적 탐색(`coverage_search_node`), 순정 Nav2(`localization_container` + `nav2_container`) 연동 결과를 1대 시험(`T1~T4`)과 2대 시험(`D1~D4`)으로 묶어 정리한 통합 문서다.

사전 격리 도메인(`ROS_DOMAIN_ID=189`, `LOCALHOST`) 단위·가상 통합 테스트 **37/37 통과**(가상 통과) 후, 실물 `hybrid` 환경에서 **1대 `T1~T4` 4/4 통과** 및 **2대 `D1~D4` 4/4 통과**를 확인했다. 다만 두 시험 모두 가짜 후보 주입 기반이며, 거절 후보 DB 잔존 등 후속 보완 이슈 5건과 미검증 항목(실물 `YOLOE` 탐지, 사람 추적, 웹 UI, 순찰 등)이 남아 있다.

## 1. 시험 개요 및 실행 정보

| 항목 | 1대 통합 검증 (`SYS-INT-01`) | 2대 통합 검증 (`SYS-INT-02`) |
| :--- | :--- | :--- |
| 실행 ID | `20270102-165606-10eb` | `20270102-170402-975c` |
| 실제 시험 시각 | 2027-01-02 16:56 ~ 16:58 KST | 2027-01-02 17:04 ~ 17:06 KST |
| `rosbag` 구간 | `16:56:24` ~ `16:58:32` (`128.2 s`) | `17:04:42` ~ `17:06:42` (`120.2 s`) |
| 담당 파트 / 실행자 | `integration` / `qownsdud` | `integration` / `qownsdud` |
| 유형 / 환경 | `IT` / `hybrid` (`robot2` 실물 + `fake_perception_node` + 후보 주입) | `IT` / `hybrid` (`robot1`·`robot2` 실물 + `robot1` 실제 비전 + `robot2` 가짜 비전 + 후보 주입) |
| 실행 당시 Git 커밋 | `test/direct-nav2-integration` (`e5ce5d2`) | `test/direct-nav2-integration` (`e5ce5d2`) |
| 병합 기반 | `feat/part1-direct-nav2-optimized`(`e5ce252`) + `origin/feat/coordinator-final-direct-nav2`(`2d9d7e9`) | 동일 (`qownsdud.html` 문서 충돌 1건 `--ours` 정리, 코드 충돌 0건) |

*(실행 당시 로컬 임시 브랜치였던 `test/direct-nav2-integration`(`e5ce5d2`)은 문서·주석 보강 후 원격 `origin/integration/direct-amr`로 통합됐다.)*

## 2. 실행 조건 비교

두 시험 모두 로봇 PC에 커스텀 상주 노드를 두지 않고 `robot_nav_stack.launch.py`로 단일 컨테이너(`localization_container` + `nav2_container`)를 기동했다. 시각 확인용 RViz2는 별도 실행했다.

| 구성 항목 | 1대 시험 (`robot2`) | 2대 시험 (`robot1` + `robot2`) |
| :--- | :--- | :--- |
| 디스커버리 | `robot2` 단일 연결 | 두 로봇 Discovery Server 슬롯(1, 6)을 하나의 `ROS_DISCOVERY_SERVER`에 병기(주소 비공개) |
| 로봇 브링업 | `robot_ns:=robot2 auto_undock:=true auto_initial_pose:=true include_rviz:=false` | 동일 옵션으로 두 대 실행(`robot1`은 언독 상태에서 기동해 자동 언독 생략, 라이다 벽 겹침 `100%` 확인) |
| 동적 탐색 노드 | `coverage_search_node`, `auto_start:=false`, `robot_namespaces:=['robot2']` | `coverage_search_node`, `auto_start:=false`, `robot_namespaces:=["robot1", "robot2"]` |
| 비전 노드 | `robot2`: `fake_perception_node`(`has_item:=false`) | `robot1`: 타 PC 실제 `trace_perception_node`(기동 시 `ERR_CAMERA_LOST`), `robot2`: `fake_perception_node`(`has_item:=false`) |
| 관제 옵션 | `require_ready_before_submit:=false`, `person_tracking_enabled:=false`, `stage_zone_complete_ratio:=0.80` | `require_ready_before_submit:=true`, `person_tracking_enabled:=false`, `stage_zone_complete_ratio:=0.80` |
| SQLite DB | `patrol.sqlite3`(초기 레코드 `0`건) | 신규 `patrol_dual_test.sqlite3` |
| 사전 정합 상태 | `robot2` AMCL `(-0.052, -1.229)`, 공분산 `0.0357`(`≤ 0.5`), `odom` 약 `11 Hz`, `navigate_to_pose` 정상 | `robot1` 공분산 `0.0453`, `robot2` 공분산 `0.0369`, 초기 이격 `1.1618 m` |
| 후보 주입 | `/robot1/perception/detections`에 `robot_id='robot1'` 수동 발행(`cand-t1-001`, `cand-t3-002`) | 동일 경로에 `cand-d2-001`, `cand-d3-002` 수동 발행(`robot1=GUARD`, `robot2=GUIDE`) |

## 3. 시나리오별 결과

### 3-1. `robot2` 1대 검증 (`T1~T4`, 4/4 통과)

| 시나리오 | 검증 흐름 | 핵심 실측값 | 판정 |
| :--- | :--- | :--- | :--- |
| **T1** (`MIS-14CAC124`) | 신고 접수 → `SEARCHING` → `start` → 실물 이동 → 후보 주입 → `WAITING_USER_CONFIRM` → `pause` 정지 | 후보 발행 후 `odom` 정지 응답 **`0.554 s`** (`pause` 수신 확인) | 통과 |
| **T2** (`MIS-14CAC124`) | 후보 거절 → `SEARCHING` → `resume` 재탐색 | 재개 전 `(-0.432, -0.893)` → 재개 후 `(-0.691, -0.352)` 이동 | 통과 |
| **T3** (`MIS-14CAC124`) | 후보 수락(`robot1=GUARD`, `robot2=GUIDE`) → `stop` → `GUIDE_PICKUP` → 출발 확인 → `GUIDE_ESCORT` → `CMD_FINISH` → `RETURN_DOCK` → `IDLE` | 픽업 `6.935 s`(오차 `0.1869 m`), 안내 `19.376 s`(오차 `0.1558 m`), 도크 복귀 `18.901 s`(오차 `0.1979 m`), `robot1` 미준비 자동 건너뜀 | 통과 |
| **T4** (`MIS-417A96C2`) | 신규 탐색 중 `CMD_ABORT` → 즉시 정지 → `5 s` 재출발 감시 → `CMD_FINISH` 복귀 | 중단 후 정지 응답 **`0.507 s`**, 정지 후 5초 최대 선속도 `0.0153 m/s`·각속도 `0.0180 rad/s`(재출발 없음), 도크 복귀 오차 `0.1745 m` | 통과 |

![robot2 실물 통합 검증 궤적, 선속도 시계열, 목표 오차 요약](../experiments/direct_nav2_integration/20270102-165606-10eb/plots/robot2_integration_overview.png)
*좌측: AMCL 궤적과 주요 목표 지점. 중앙: `odom` 선속도와 서비스 이벤트 시점. 우측: 4회 목표 도착 오차(`TF/AMCL` 기준, 줄자 실측 아님)와 `NAV-Q01` 기준선(`0.25 m`).*

### 3-2. `robot1`·`robot2` 2대 검증 (`D1~D4`, 4/4 통과)

전체 소요 시간은 `103.43 s`다. 전체 `1,021`표본 중 D2 분할 탐색 구간 최소 이격은 `0.9166 m`로 `0.60 m` 기준을 통과했으나, D3 안내 주행 중 순간 최소 이격은 `0.5739 m`로 기준보다 `0.0261 m` 근접했다.

| 시나리오 | 검증 흐름 | 핵심 실측값 | 판정 |
| :--- | :--- | :--- | :--- |
| **D1** | 2대 동시 `FC-01 READY`(`require_ready_before_submit:=true`) | `robot1` 공분산 `0.0453`, `robot2` 공분산 `0.0369`, 초기 이격 `1.1618 m`, `BOOT -> IDLE` 전환 확인 | 통과 |
| **D2** (`MIS-929ECA44`) | 2대 분할 탐색, 동시 `pause`, 거절 후 동시 `resume` | 배타 점유(`robot1=zone_a`, `robot2=zone_b`), 정지 응답 `robot1=0.676 s`·`robot2=0.547 s`, 탐색 최소 이격 **`0.9166 m`**(`n=106`), 거절 후 2대 동시 재출발 | 통과 |
| **D3** (`MIS-929ECA44`) | 후보 수락, 역할 전환, 실제 `GuardAlert`, 픽업·안내, 2대 순차 도크 복귀 | `robot1=GUARD`·`robot2=GUIDE`, `t=20.28 s` 실제 `GuardAlert` 수신 후 안내 계속 진행, 픽업 `10.227 s`(오차 `0.1587 m`), 안내 `19.669 s`(오차 `0.1455 m`), 순차 복귀 **`robot2(0.0 s)`→`robot1(19.563 s)`**(오차 `0.1433 m`·`0.1650 m`) | 통과 |
| **D4** (`MIS-48021106`) | 2대 동시 주행 중 `CMD_ABORT`, `5 s` 유지, 반대 순서 순차 도크 복귀 | 정지 응답 `robot1=0.478 s`·`robot2=0.544 s`, 5초 최대 선속도 `0.0077`/`0.0052 m/s`(재출발 없음), 순차 복귀 **`robot1(0.298 s)`→`robot2(6.571 s)`**(오차 `0.1947 m`·`0.1941 m`) | 통과 |

![robot1·robot2 실물 2대 통합 검증 요약 그래프(궤적·이격 거리·선속도·목표 오차)](../experiments/direct_nav2_integration/20270102-170402-975c/plots/dual_integration_overview.png)
*좌상: 두 로봇 AMCL 궤적. 우상: 이격 거리 시계열(`0.60 m` 기준선). 좌하: 선속도와 순차 도크 복귀 시점. 우하: 6회 목표 도착 오차(`AMCL/TF` 기준, 줄자 실측 아님).*

### 3-3. 핵심 정량 지표 요약

| 지표 | 1대 (`robot2`) | 2대 (`robot1` / `robot2`) | 비고 |
| :--- | :--- | :--- | :--- |
| 후보 수신·정지 응답(`pause`) | `0.554 s` | `0.676 s` / `0.547 s` | `odom` 정지 기준 |
| 중단 정지 응답(`CMD_ABORT`) | `0.507 s` | `0.478 s` / `0.544 s` | 5초간 재출발 없음 |
| 목표 도착 오차(`AMCL/TF`) | `0.1558~0.1979 m` (4회) | `0.1433~0.1947 m` (6회) | 전 회차 `≤ 0.25 m` (줄자 미실측) |
| 로봇 간 최소 이격 거리 | 해당 없음(1대) | 탐색 `0.9166 m` / 안내 순간 `0.5739 m` | 안내 중 `0.60 m` 대비 `-0.0261 m` |

## 4. 확인된 통합 이슈 및 타 파트 전달 사항

1. **거절 후보 DB 잔존 버그(1·2대 2회 연속 재현):** `raw/patrol_db_after.json`에서 수락·완료된 후보(`cand-t3-002`, `cand-d3-002`)는 삭제됐지만, 거절된 후보(`cand-t1-001`, `cand-d2-001`)는 `observations` 테이블에 `status='PRESENT'`로 남았다. 재신고 시 `SPOT_VERIFY`가 거절 위치를 재조회할 수 있으므로 거절 시 `mark_gone` 또는 `remove_observation` 처리 확정이 필요하다. (`unresolved_requests`에는 T4 `MIS-417A96C2`·D4 `MIS-48021106` `ABORTED`가 정상 기록됐다.)
2. **`ARRIVED_HANDOFF` 시점 역할 즉시 해제:** T3 안내 도착(`t=38.40 s`, `robot1_role=0`, `robot2_role=0`)과 D3 안내 도착 직후(`handoff_roles=[0, 0]`) 역할이 즉시 풀렸다(`INTEGRATION_CHECKLIST.md` §3-① 기존 미보완 항목 재확인).
3. **`ERR_CAMERA_LOST` 상태의 `FC-01 READY` 통과 및 상태 발행 저하:** 2대 시험에서 `robot1` 실제 `trace_perception_node`는 `ERR_CAMERA_LOST` 상태였고 `120.2 s` 동안 `/robot1/perception/status`를 `53`건만 발행했다(`robot2` 가짜 비전 `120`건). 현재 관제는 타임스탬프 신선도만 검사하므로 `READY`를 통과했다. 실운용 `error_code` 차단 정책을 파트 2·3과 합의해야 한다.
4. **D3 안내 중 순간 최소 이격 `0.5739 m`(`t=34.78 s`):** `robot2`가 대기 지점과 `zone_a` 사이를 이동하며 정지 중인 `robot1` 옆을 지날 때 `NAV-Q03` 기준(`0.60 m`)보다 `0.0261 m` 가까워졌다. 충돌은 없었으나 `min_robot_goal_sep_m` 또는 `inflation_layer` 조정을 검토할 대상이다.
5. **기존 사전 식별 이슈 유지:** 2회차 `SPOT_VERIFY` `spot_base_*` 리셋 버그, `zone_a` 최대 커버리지(`83.3%`) 대비 기본 기준(`0.85`), `zone_lobby` vs `lobby` 불일치, `central_system.launch.py` 내 `coverage_search_node` 미등록은 두 시험 모두 `-p stage_zone_complete_ratio:=0.80` 및 수동 실행으로 우회했다.

## 5. 미검증 항목 및 제한 사항

1대 시험(`SYS-INT-01`)에서 미검증이던 2대 동시 `READY`, 분할 탐색·배타 점유, 2대 순차 도크 복귀는 2대 시험(`SYS-INT-02`)으로 검증했다. 두 시험을 합친 뒤에도 남아 있는 미검증·제한 항목은 아래와 같다.

- 실물 카메라 탐지·사람 추적: 실제 `YOLOE` 탐지, 사람 등록·추적(`person_tracking_enabled:=true`)은 미검증이다(`GuardAlert` 수신·유지 동작만 실물 `robot1` 비전 노드로 1건 확인).
- 줄자 실측 미실시: 모든 목표 도착 오차(`0.1433~0.1979 m`)는 `AMCL/TF` 기준이며 바닥 표시 기준 줄자 실측값이 아니다.
- 추가 시나리오: `SPOT_VERIFY` 재확인, 대기열(`MissionQueue`), 정기 순찰(`PATROLLING`), 웹 UI(`trace_ui`) 연동은 이번 실행 범위에서 제외했다.
- `rosbag2_recorder` 손실: 종료 로그 기준 전송 계층 손실이 1대 `1`건, 2대 `4`건 발생했다.

## 6. 보존 근거 및 공유 상태

개별 실행 폴더의 원본 `README.md`·로그·그래프는 수정 없이 그대로 보존한다.

| 시험 | 자료 구분 | 경로 | 크기 / 공유 상태 |
| :--- | :--- | :--- | :--- |
| 1대 (`20270102-165606-10eb`) | 실행 스크립트·설정·원본·그래프 | `experiments/direct_nav2_integration/20270102-165606-10eb/` | `README.md`, `run_robot2_integration.py`, `raw/`, `plots/`, `config/` (Git 추적 가능) |
| 1대 (`20270102-165606-10eb`) | ROS bag (`mcap`) | `runtime/logs/experiments/direct_nav2_integration/20270102-165606-10eb/bag/bag_0.mcap` | `3.9 MiB` (`8,589`건, `128.2 s`), Git 제외 / 미업로드 (로컬 보관) |
| 2대 (`20270102-170402-975c`) | 실행 스크립트·설정·원본·그래프 | `experiments/direct_nav2_integration/20270102-170402-975c/` | `README.md`, `run_dual_integration.py`, `raw/`, `plots/`, `config/` (Git 추적 가능) |
| 2대 (`20270102-170402-975c`) | ROS bag (`mcap`) | `runtime/logs/experiments/direct_nav2_integration/20270102-170402-975c/bag/bag_0.mcap` | `6.6 MiB` (`14,876`건, `120.2 s`), Git 제외 / 미업로드 (로컬 보관) |
