# 파트 1 주행 검증 및 2차 통합 실행 안내

[01_navigation.md](../criteria/01_navigation.md) (`v0.2`) 기준에 따라 토요일 실물 검증 3종(`NAV-Q01` 6회, `NAV-Q02` 7회, `NAV-Q03` 3회 = 총 16회)과 그래프·요약표를 만드는 폴더다.

토요일 단독 시험은 `feat/part1-direct-nav2-optimized` 브랜치 기준으로 수행해 최적화본 회귀와 자료화를 한 번에 처리한다. 타 파트 전환이 지연돼 `main`(`7e67b33`)으로 폴백하더라도 하부 설정 4종이 동일해 `NAV-Q01`/`Q02` 실측 데이터는 그대로 쓸 수 있다. 공개 저장소이므로 접속 정보와 이메일·개인 PC 경로를 CSV와 문서에 넣지 않는다.

## 1. 안전·운영 수칙

1. 주행 전 2대 충전 상태와 비상 정지 담당자를 확인한다.
2. 경로 차단(`NAV-Q02`)에는 불투명 상자(`0.30 × 0.30 × 0.30 m` 이상)만 사용하고, 사람은 로봇 앞에 직접 서지 않는다.
3. 전원 강제 차단이나 물리 접촉이 나면 해당 회차를 지우지 않고 `중단`으로 남긴 뒤, 충전과 AMCL 초기 위치 재정합 후 이어 간다.

## 2. 토요일 실행 순서 (20분 주행 2회 + 충전·정리)

| 단계 | 소요 | 구간 | 실행 내용 | 남길 산출물 |
| :--- | :--- | :--- | :--- | :--- |
| 1단계 | 20분 | 사전 준비 | 브링업·초기 위치 점검, 테이프·상자·줄자·카메라 세팅 | 시작 체크 |
| 2단계 | 20분 | 1차 실물 주행 | `NAV-Q03`(3회) + `NAV-Q01`(6회) | CSV, RViz 캡처, 영상 |
| 3단계 | 90분 | 충전·중간 정리 | 2대 충전, 1차 로그·CSV 백업 및 집계, 상자 코스 배치 | 1차 요약표 |
| 4단계 | 20분 | 2차 실물 주행 | `NAV-Q02`(부분 A 3회 + 완전 B 4회, `T7b` 포함) | CSV, 차단 영상, 로그 |
| 5단계 | 90분 | 충전·최종 마감 | 전체 백업, 최종 PNG·요약표 생성 | `*.png`, `*_summary.md` |

## 3. 촬영 목록 (3건)

1. `NAV-Q01`: 바닥 십자(+) 교점 위 로봇 정지 및 줄자 측정 장면
2. `NAV-Q02`: 부분 차단(A) 우회·정지 및 완전 차단(B, `T7b` 포함) 정지·보고 장면
3. `NAV-Q03`: 2대 협업 탐색 장면 및 RViz 커버리지 화면 캡처

## 4. 최적화본 병합 전 2차 통합 체크

1. 파트 2·3 및 `record_run.py` 인터페이스 전환 반영 확인 (`feat/part1-direct-nav2-optimized` 내 전달서 2종 기준).
2. `main` 병합 후 `IT-06`/`IT-07` 상태·위치 연동 확인.
3. 전 구간 E2E 1회 통과 확인 후 파트 1 동결.

## 5. 분석·그래프 실행 명령

```bash
# 1) 1차 vs 2차 정적 지도 기준선 비교 (mode: sim, 실물 결과와 분리)
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 experiments/p1_nav_verification/sim_coverage_ab_compare.py \
  --out-dir experiments/p1_nav_verification/results/<run_id>/sim_baseline

# 2) 실물 CSV 집계 및 그래프·요약 Markdown 생성 (시험마다 한 번씩 실행)
python3 experiments/p1_nav_verification/analyze_part1_metrics.py \
  --test-id NAV-Q01 --csv <nav_q01_goal_accuracy.csv> \
  --out-dir experiments/p1_nav_verification/results/<run_id>/analysis
python3 experiments/p1_nav_verification/analyze_part1_metrics.py \
  --test-id NAV-Q02 --csv <nav_q02_path_blocked.csv> \
  --out-dir experiments/p1_nav_verification/results/<run_id>/analysis
python3 experiments/p1_nav_verification/analyze_part1_metrics.py \
  --test-id NAV-Q03 --csv <nav_q03_coverage_compare.csv> \
  --out-dir experiments/p1_nav_verification/results/<run_id>/analysis

# 3) 도구 단위 테스트
pytest experiments/p1_nav_verification/test_part1_verification_tools.py
```

CSV 템플릿 3종은 `templates/` 폴더에 있다(`nav_q01_goal_accuracy.csv`, `nav_q02_path_blocked.csv`, `nav_q03_coverage_compare.csv`).

### CSV 작성과 판정

전체 판정은 명령의 종료 코드가 아니라 요약표의 `PASS`/`FAIL`로 확인한다. 아래 계획 회차가 부족하거나 판정에 필요한 칸이 비면 `FAIL`이며, 경고에 회차와 열 이름이 나온다. 측정하지 못한 값을 `0`이나 `false`로 채우지 않는다.

| 시험 | 필요한 회차 | 꼭 적을 열 |
| :--- | :--- | :--- |
| `NAV-Q01` | 로봇별 계획 지점 3곳 각 1회 | `arrived`, `collision`. 도착한 회차는 `tape_err_m`, `amcl_err_m`. `travel_sec`는 참고 기록이라 판정하지 않는다 |
| `NAV-Q02` | A: `robot1` 2회, `robot2` 1회. B: 로봇별 2회, 이 중 도크 복귀(`T7b`) 1회 | `case_type`, `collision`, `outcome`. B는 `nav_version`(`main` 또는 `optimized`), `dock_return`(`T7b`면 `true`), `blocked_report_sec`, `nav2_recovery_count`, `node_retry_count` |
| `NAV-Q03` | 2차 방식(`version: 2nd`) 실물: 방 발견 1회, 로비 발견 1회, 선점 1회 | `mode`, `trial_type`(`find` 또는 `preempt`), `collision`, `makespan_sec`, `min_robot_sep_m`, `room_dual_entry_count`, `infinite_loop_count`, `deadlock_count`. 발견 회차는 `item_zone`, `found`, 커버리지 3종. 선점 회차는 `stop_response_sec` |

- `node_retry_count` 한도는 `NAV-F06`에 따라 `main` 3회, `optimized` 2회다.
- `item_zone`은 `zone_a`, `zone_b`, `zone_c`(방) 또는 `zone_lobby`(로비)다.
- `stop_response_sec`는 `stop` 또는 `pause` 발행부터 속도 `0.02 m/s` 이하까지의 시간이며, 여러 번 쟀으면 가장 긴 값을 적는다.
- `NAV-Q03`의 커버리지는 전체(`85%` 이상)와 로비(`80%` 이상) 평균만 판정한다. `rooms_coverage_pct`도 반드시 적지만, 값은 합격 기준이 없는 참고 기록이다.
- `NAV-Q03`의 1차 방식 행은 선택 사항이다. 같은 `mode`의 1차 행이 있을 때만 개선폭(`40%p` 이상)을 판정한다. `sim`과 `real`을 한 CSV에 섞으면 `FAIL`이다.
