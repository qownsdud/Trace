# 파트 1(AMR) 실물 델타 검증 전략 및 수행 결과 반영본 (`v1.0`)

## 1. 핵심 결론

이 문서는 초기 검증 계획(`v0.5`, `DELTA-Q1~Q3`)에 **2027-01-02 실제 수행·생략 내역과 PR #34 공식 ID(`NAV-Q01~Q03`)**를 반영한 최종 정리본이다. `main`과 최적화본(`feat/part1-direct-nav2-optimized`, `b9cc4bb`) 사이에서 `nav2.yaml`, `map.pgm`, `map.yaml`은 바이트 단위로 동일하고, `zones.yaml`도 기존 주행 좌표(`zones`, `user_wait_zones`, `dock_approach_poses`)는 그대로 유지한 채 자동 브링업용 도크·언독 좌표(`dock_poses`, `post_undock_poses`)만 추가했다. Nav2 공식 소스와 논문 9건(`[S1]`~`[S9]`)을 1차 출처로 대조했고, 원문을 열지 못한 `ISO 18646-2:2024`는 합격 수치 근거에서 제외했다.

## 2. 최적화본 변경 범위와 기존 실물 로그 재사용

최적화본은 제어·통신 래퍼 계층을 걷어 내 `trace_navigation` 실행 코드줄을 `5,562줄`에서 `1,512줄`(`−72.8%`)로 줄였고, 로봇 PC 브링업(`robot_nav_stack.launch.py`)은 `localization_container` + `nav2_container`(`use_composition=True`) 단일 컨테이너 2개와 `auto_undock`·LiDAR 스캔 정합 보정으로 개선했다. 하부 주행 파라미터와 지도 파일은 그대로이므로 기존 실물 주행 24건(탐색 `5`, `T5a 4`, `RPP E 7`, `T7a 8`)과 2대 통합 `T0~T7` 8/8 통과 기록은 재사용 근거로 유지한다.

![trace_navigation 코드 축소(−72.8%)와 재사용 실물 주행 기록(24건)](diagrams/delta_01_code_reduction_and_real_logs.png)
*출처: TRACE 저장소 `main`(`7e67b33`) vs `feat/part1-direct-nav2-optimized` 코드줄 비교 및 `experiments/virtual_find/results/`, `experiments/p1_coverage_e2e/results/20261231-142053/`, `experiments/rpp_tuning/20261230-191305-real-E/drives.csv`, `experiments/p1_08_part1_integration/20261230-215335-dual-scan/`*

| 계층 | 변경 여부 | 실물 시험 판단 | 근거 |
| :--- | :--- | :--- | :--- |
| `nav2.yaml`, `map.pgm`, `map.yaml` | 바이트 동일 | 기존 실물 로그 재사용 | `T0~T7` 8/8, RPP `E` 7/7 |
| `zones.yaml` | 기존 주행 좌표 유지 (`dock_poses`·`post_undock_poses` 추가) | `NAV-Q01` 6/6 실물 재확인 완료 | `20270102` 실물 측정 |
| `coverage_grid.py` (`830 → 828` 코드줄) | `scipy.ndimage` 정리 | `NAV-Q03` 2대 협업 전역 탐색으로 검증 완료 | 파라미터 변경 0건 [S4][S5] |
| 제어·통신 계층 (`4,732 → 684` 코드줄, `−85.5%`) | Direct-Nav2 전환 + 단일 컨테이너 브링업 | `robot1`·`robot2` 실물 기동 및 주행 검증 완료 | 로봇 PC 커스텀 노드 0개 |
| 물리 경로 차단 (`NAV-Q02`) | 미실행 구간 | `robot1` 4회 우회·충돌 0건 확인 (`robot2` 및 완전 봉쇄 보고 생략) | `SR-NFR-04` [S6][S7] |

## 3. 정적 지도 바닥 커버리지 기준선 (1차 vs 2차)

실물 `NAV-Q03`(초기 표기 `DELTA-Q1`)의 커버리지 합격선(`≥85.0%`)과 `NAV-Q01`(초기 표기 `DELTA-Q3`)의 목표 지점 6곳은 정적 지도 기준선(`mode: sim`) 위에서 정했다. 1차 고정 웨이포인트 방식(`74/440셀`, `16.8%`)은 로비 구역 관측 비율이 `9.7%`에 그친 반면, 2차 공유 격자 방식(`418/440셀`, `95.0%`)은 로비(`95.8%`)와 방 3곳(`90.9~95.0%`)을 고르게 덮는다. 이 수치는 정적 지도 시뮬레이션 결과이므로 실물 주행 결과(`97.1%`)와 분리해 해석한다.

![정적 지도 바닥 커버리지 비교: 1차 고정 스캔(16.8%) vs 2차 공유 격자(95.0%)](diagrams/delta_02_floorplan_coverage_ab_map.png)
*출처: `ros2_ws/src/trace_bringup/maps/map.pgm` (`0.05 m`), `zones.yaml`, `sim_coverage_ab_compare.py` (`mode: sim`, `total_cells=440`)*

## 4. 계획 대비 실제 수행 및 생략 내역 (2027-01-02)

초기 계획은 신규 실물 16회를 20분 주행 2회(`DELTA-Q1~Q3`)로 잡았으나, 현장 장비 가용 순서(`robot1` 단독 선행 후 `robot2` 합류)와 탐색 알고리즘 기준 우선순위에 맞춰 아래와 같이 조정·수행했다. 아래 도식의 `DELTA-Q1 / Q2 / Q3`은 PR #34 공식 ID `NAV-Q03 / Q02 / Q01`에 각각 대응한다.

![TurtleBot 4 Standard 센서 구성 및 실물 델타 검증 항목 (DELTA-Q1~Q3)](diagrams/delta_03_turtlebot4_delta_verification_map.png)
*출처: 초기 계획(`v0.5`) 기준 센서 매핑 도식 (`DELTA-Q1`=`NAV-Q03`, `DELTA-Q2`=`NAV-Q02`, `DELTA-Q3`=`NAV-Q01`)*

| 공식 ID (초기 ID) | 초기 계획 (`v0.5`) | 실제 수행 (2027-01-02) | 생략·변경 사유 및 판정 |
| :--- | :--- | :--- | :--- |
| `NAV-Q01` (`DELTA-Q3`) | `robot1` 3회 + `robot2` 3회 도착 및 **줄자 실측** | 6/6 도착 성공, 평균 TF 오차 `0.162 m`(`0.104~0.249 m`), 충돌 `0/6건` | **줄자 실측 생략** (`TF` 기준 오차만 기록, `≤0.25 m` 통과) [S1][S3] |
| `NAV-Q02` (`DELTA-Q2`) | 부분 차단 A 3회(`r1` 2 + `r2` 1) + 완전 차단 B 4회(`r1` 2 + `r2` 2, `T7b` 포함) | `robot1` 4회 수행(부분 A 2회 + 완전 시도 B 2회), 충돌 `0/4건` (`A1` 목표 `0.33 m` 전 `ABORTED`, `A2`·`B1`·`B2` 우회 도착) | **`robot2` 3회 생략**, `B1`·`B2`는 열린 우회로로 통과해 **완전 봉쇄 `ABORTED` 보고 시간 미측정** (탐색 알고리즘 기준 우선순위 낮아 생략) [S2][S6][S7] |
| `NAV-Q03` (`DELTA-Q1`) | 가상 물건 발견 2회(방 1 + 로비 1) + `pause→resume→inspect_point→stop` 1회 | ① 2대 협업 전역 커버리지 탐색 1회(`97.1%`, 로비 `99.2%`, `~165.2~170.1 s`, 목표 `37`개, 순간 이격 `0.513 m`) ② 2대 동시 주행 이격 1회(`1.192 m`) ③ 주행 중 `cancel` 선점 정지 1회(`0.501 s`) | **가상 물건 발견 2회 및 `pause/resume/inspect_point` 생략**, 전역 협업 커버리지 실측으로 대체. 커버리지·시간·정지·동시 주행 통과, **협업 탐색 중 순간 이격 `0.513 m` 미달**(`-0.087 m`) [S4][S5] |

- 상세 실측 표·곡선·RViz 녹화 시퀀스는 별도 결과 보고서(`part1_real_test_report_20270102.html`)와 `experiments/p1_nav_verification/20270102-*` 3개 폴더에 저장했다.

## 5. 전 파트 전달 사항

파트 1은 2027-01-02 실물 검증과 `feat/part1-direct-nav2-optimized`(`b9cc4bb`) 반영을 마쳤다. `localization_container` + `nav2_container` 단일 컨테이너 전환은 내부 프로세스 구성 변경일 뿐이며, 아래 타 파트 인터페이스는 변동이 없다.

| 대상 파트 | Direct-Nav2 전환 요구사항 (병합 전 반영) | 통합 확인 항목 |
| :--- | :--- | :--- |
| 통합 담당 | `record_run.py` 구독 토픽을 `robot_pose`에서 `/{ns}/amcl_pose`·`/{ns}/odom`·`/navigation/coverage_status`로 전환 | `01_navigation.md` 실물 결과 반영, `wait_desk` 실측 좌표 확정 |
| 파트 2 (비전) | `README.md`의 `/{ns}/robot_pose` 표기 정리, 기존 `/{ns}/tf`·`/{ns}/tf_static` 직접 구독 유지 (`tf_age >= -2.0 s` 가드 필수) | 정지 관찰 창(`1.5 s`, `0.70~1.60 m`, FOV `60°`) 내 5장 중 3장 확인 조건 정합 |
| 파트 3 (관제·모니터) | **관제 1차 전환·실물 `hybrid` 검증 완료(`integration/direct-amr`):** `ExecuteRoute`·`NavControl`·`RobotPose`·`ValidatePath` 제거, `/{ns}/navigate_to_pose` + `/coverage/command` + `/navigation/coverage_status` 연동, 위치(`/{ns}/amcl_pose`)·생존(`/{ns}/odom`) 분리 | `STATUS_BLOCKED`/`STATUS_FAILED` 수신 시 자동 도크 복귀와 `IDLE` 복귀 연동, 모니터 구현 시 `odom` 기준 반영 |
| 파트 3 (웹/UI) | `ROSBridge`는 이미 `/mission/ui_state`·`/ui/*`만 사용 중; 확장 시 `/mission/queue_status`·`/ui/search_plan` 합의 및 선택 `/navigation/coverage_map` 오버레이 | 미발견·차단·도크 복귀 후 자동 `IDLE` 복귀 화면(`UIG-F07`, `UIG-F09`) 확인 |

*상세 코드 스니펫 및 Heartbeat 주의사항: `part1_optimization_migration_guide.html` 및 저장소 `docs/handoff_part*.md`*

## 6. 근거 공백 및 남은 한계

- `ISO 18646-2:2024` 원문은 `iso.org`에서 HTTP 403을 반환해 열람하지 못했다. 합격 수치 근거에서 제외했고 `claims.jsonl`에 `unverified`로 분리 기록했다.
- `ASTM F3244` [S6]와 `ASTM F3265-17(2023)` [S7]은 본문이 유료라 Crossref 서지와 초록 일부만 확인했다.
- 이항 표본 한계($1 - 0.05^{1/n}$, 95% 신뢰도)로 `NAV-Q01` `0/6` 충돌의 실패율 상한은 `39.3%`, `NAV-Q02` `0/4` 충돌은 `52.7%`다 [S8]. 기존 실물 로그와 합산하지 않는다.
- 생략·미달 항목: ① `NAV-Q01` 줄자 실측 미측정(`TF` 기준 기록), ② `NAV-Q02` `robot2` 3회 생략 및 완전 봉쇄 `ABORTED` 보고 시간 미측정, ③ `NAV-Q03` 협업 탐색 중 순간 최소 이격 `0.513 m`(`t=59.0 s`, 기준 `≥0.60 m` 대비 `-0.087 m`, 필요 시 `min_robot_goal_sep_m` 상향 검토).

## 7. 출처 목록

- [S1] ROS 2 Jazzy Nav2 `SimpleGoalChecker` 소스: https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_controller/plugins/simple_goal_checker.cpp (primary, 확인일: 2027-01-01)
- [S2] ROS 2 Jazzy Nav2 `SimpleProgressChecker` 소스: https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_controller/plugins/simple_progress_checker.cpp (primary, 확인일: 2027-01-01)
- [S3] Macenski · Singh · Martin (2023), *Regulated Pure Pursuit for Robot Path Tracking*: https://arxiv.org/abs/2305.20026 (primary, 확인일: 2027-01-01)
- [S4] Bircher et al. (2016), *Receding Horizon "Next-Best-View" Planner for 3D Exploration*: https://doi.org/10.1109/icra.2016.7487281 (primary, 확인일: 2027-01-01)
- [S5] Mitra & Saha (2024), *Online On-Demand Multi-Robot Coverage Path Planning*: https://arxiv.org/abs/2303.00047 (primary, 확인일: 2027-01-01)
- [S6] ASTM F45 Committee (2024), *ASTM F3244 Test Method for Navigation: Defined Area*: https://doi.org/10.1520/f3244 (primary, 초록만 확인, 확인일: 2027-01-01)
- [S7] ASTM F45 Committee (2024), *ASTM F3265-17(2023) Test Method for Grid-Video Obstacle Measurement*: https://doi.org/10.1520/f3265-17r23 (primary, 초록만 확인, 확인일: 2027-01-01)
- [S8] Wilson, E. B. (1927), *Probable Inference, the Law of Succession, and Statistical Inference*: https://doi.org/10.1080/01621459.1927.10502953 (primary, 확인일: 2027-01-01)
- [S9] Bostelman · Hong · Legowik (2016), *Mobile robot and mobile manipulator research towards ASTM standards development*: https://doi.org/10.1117/12.2228464 (primary, 확인일: 2027-01-01)
