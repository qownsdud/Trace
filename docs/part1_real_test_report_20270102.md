# 파트 1 실물 브링업 및 주행 검증 종합 리포트 (2027-01-02)

`robot1`과 `robot2` 실물 환경에서 브링업 개선(`localization_container` + `nav2_container`, `auto_undock`, LiDAR 스캔 정합 보정)과 `NAV-Q01~Q03` 주행 시험을 마쳤다. 핵심 지표는 모두 통과했고, 협업 탐색 중 순간 최소 이격(`0.513 m`)과 미측정 항목(`NAV-Q01` 줄자 실측, `NAV-Q02` 완전 봉쇄 보고)은 그대로 한계로 남겼다.

## 1. 브링업 개선 결과

| 항목 | 변경 전 (`use_composition=False`) | 변경 후 (`use_composition=True`) | 실물 검증 |
|---|---|---|---|
| Localization | OS 프로세스 3개 (`map_server` `change_state` 2회 실패) | `localization_container` 1개 | `robot1` `0.36 s active`, 오류 0건 |
| Nav2 | OS 프로세스 11개 (`0.16~0.20 s` 응답 타임아웃) | `nav2_container` 1개 + `RewrittenYaml` | `robot1` `28.2~32.6 s` / `robot2` `29.6 s` `active` |
| 초기 위치 설정 | 수동 RViz `2D Pose Estimate` | `auto_undock` → `scan` → 스캔 정합 보정 → `amcl_pose` 확인 | `score=0.94~0.97`, 각도 `16~17°` 자동 보정 |
| RViz 기본 표시 | `Local`·`Global Costmap` 비활성 | 둘 다 기본 활성 (`Enabled`/`Value: true`) | 두 로봇 화면 정상 표시 |

- 코드 검증: 브링업 단위 테스트 `pytest` **12/12 통과**(`trace_navigation` 패키지 전체 **24/24 통과**), `colcon build` 성공(`2.35 s`), `scan_slop(mode="code")` **0건**.
- 비교 문서: [nav2_composition_report.md](nav2_composition_report.md), [localization_composition_report.md](localization_composition_report.md).

## 2. `NAV-Q01` 목표점 정확도 및 `NAV-Q02` 장애물 우회

![NAV-Q01 목표점 오차(6회) 및 NAV-Q03 정지 응답·최소 이격 실측](diagrams/03_nav_q01_q03_metrics.png)
*출처: `experiments/p1_nav_verification/20270102-134400-robot1-q01-q03/`, `20270102-135500-robot2-q01-q03/`, `20270102-140200-dual-coverage-q03/`.*

| 시험 항목 | 조건·표본 | 실측값 | 기준 | 판정 |
|---|---|---|---|---|
| `NAV-Q01` 도착 정확도 | `robot1` 3회 + `robot2` 3회 (TF) | 6/6 성공, 평균 `0.162 m` (`0.104~0.249 m`), 충돌 `0/6건` | `6/6`, `≤ 0.25 m` | 통과 (`줄자 미측정`) |
| `NAV-Q02` 부분 차단 A | `robot1` 2회 (`A1`, `A2`) | 충돌 `0/2건` (`A1` 목표 `0.33 m` 전 `ABORTED`, `A2` `31.36 s` 도착) | 충돌 `0건` | 충돌 없음 확인 |
| `NAV-Q02` 완전 차단 시도 B | `robot1` 2회 (`B1`, `B2_T7b`) | 충돌 `0/2건` (우회로로 도착) | 완전 봉쇄 `ABORTED` | 조건 미성립 (미측정) |
| `NAV-Q03` 선점 정지 응답 | `robot1` `0.150 m/s` → 취소 | `0.501 s` (정지 후 최대 `0.0027 m/s`) | `≤ 3.0 s` | 통과 |
| `NAV-Q03` 2대 동시 주행 이격 | `3,476` AMCL 표본 | `1.192 m`, 충돌·교착 `0건` | `≥ 0.60 m` | 통과 |
| `NAV-Q03` 협업 탐색 중 이격 | `26,661` AMCL 표본 | `0.513 m` (`t=59.0 s`) | `≥ 0.60 m` | **미달** (`-0.087 m`) |

![NAV-Q02 동적 장애물 우회 주행 RViz 시퀀스 (robot1)](diagrams/05_rviz_q02_obstacle_bypass.png)
*출처: 2027-01-02 `13:49:55` RViz 녹화 영상(`00:08`, `00:16`, `00:24` 프레임 발췌) 및 `q02_full_B2_T7b.json`.*

복도 중앙에 놓인 상자가 로컬·글로벌 코스트맵에 원형 장애물로 올라오자 `robot1`이 우측 여유 공간으로 경로를 다시 계획해 접촉 없이 `dock_robot1`까지 도착했다(`18.28 s`, 오차 `0.145 m`).

## 3. `NAV-Q03` 2대 동시 주행 및 협업 바닥 커버리지 탐색

![NAV-Q03 2대 동시 주행 및 상호 회피 RViz 화면 (robot1 · robot2)](diagrams/06_rviz_q03_dual_driving.png)
*출처: 2027-01-02 `13:57:18` RViz 2대 동시 녹화 영상(`00:16`, `00:32` 프레임 발췌) 및 `nav_q03_dual_separation.json`.*

동시 출발 구간(`00:16`)에서 `robot2`의 코스트맵에 전방 `robot1`이 동적 장애물로 반영되었고, `robot2`가 좌측으로 우회 경로를 잡아 두 로봇 모두 충돌 없이 목표에 도착했다(최소 이격 `1.192 m`).

![NAV-Q03 2대 협업 바닥 커버리지 진행 곡선 및 구역별 최종 결과](diagrams/04_nav_q03_coverage_curve.png)
*출처: `experiments/p1_nav_verification/20270102-140200-dual-coverage-q03/coverage_status_history.jsonl` (48구간 표본) 및 `nav_q03_coverage_result.json`.*

![NAV-Q03 2대 협업 바닥 커버리지 탐색 진행 RViz 타임랩스](diagrams/07_rviz_q03_coverage_timelapse.png)
*출처: 2027-01-02 `14:02:11` RViz 협업 탐색 녹화 영상(`00:02`, `00:52`, `01:30`, `02:50` 프레임 발췌).*

| 지표 | 실측값 | 기준 | 판정 |
|---|---:|---|---|
| 전체 바닥 커버리지율 | `97.1%` (`362 / 373 visible cells`) | `≥ 85.0%` | 통과 |
| `zone_lobby` 커버리지율 | `99.2%` (`263 / 265`) | `≥ 80.0%` | 통과 |
| 구역별 커버리지 (`A / B / C`) | `83.3% / 100.0% / 93.9%` | 참고 | `zone_a` 좌상단 7칸 잔여 |
| 완료 시간 (`completed: true`) | `~165.2~170.1 s` (목표 `37`개) | `≤ 300.0 s` | 통과 |
| 재도킹 (`robot1` / `robot2`) | `true` / `true` | 정상 도킹 | 통과 |

- `01:30` 시점에 `robot1`은 `zone_c`, `robot2`는 `zone_a`로 분리 진입해 좁은 방 배타 점유 규칙대로 동작했다.
- `zone_a` 왼쪽 위 모서리 7칸(전체 440칸 중 `1.6%`)은 벽·`inflation_layer(0.45 m)`·최소 시야 거리(`0.70 m`)가 겹쳐 관측 좌표가 생성되지 않은 구역이다.
- `coverage_search_node`는 `165.2 s`에 `97.1%`에 도달하고 종료했지만, 측정 스크립트가 종료 키로 `completed` 대신 `all_done`을 조회해 `240.0 s`까지 대기했다.

## 4. 남은 항목과 후속 조치
- 협업 탐색 중 순간 최소 이격(`0.513 m`) 보완이 필요하면 `min_robot_goal_sep_m`를 `0.80 m`에서 `0.90~1.00 m`로 상향해 재확인한다.
- `NAV-Q01` 바닥 표시 기준 줄자 실측과 `NAV-Q02` 완전 봉쇄(`ABORTED`) 보고 시간은 이번 세션에서 측정하지 않았다.
- 원본 데이터 경로: `experiments/p1_nav_verification/20270102-134400-robot1-q01-q03/`, `20270102-135500-robot2-q01-q03/`, `20270102-140200-dual-coverage-q03/`.
