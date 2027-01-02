# orch-main 변경 반영 기록

작성일: 2027-01-02

## 1. 반영 방식

**Git 이력은 병합되지 않음.** orch-main의 파일 내용만 통합 후보에 옮겼습니다.

이번 실행에서 허용된 Git 명령은 `git log`, `git diff`, `git status`뿐이라 정식 병합(`git merge`)을 할 수 없었습니다. 따라서 아래 출처 커밋은 통합 브랜치의 조상이 아니며, `git log`에 나타나지 않습니다. 나중에 `main`과 정식 병합하면 이 9개 파일이 다시 병합 대상으로 나올 수 있습니다.

| 구분 | SHA |
|---|---|
| 출처 orch-main | `5ca72b954e6f0d8e09fe63c361353909d63287a9` (PR #34 병합 커밋) |
| 출처 변경 커밋 | `860337f74024d3abbd1c6b9e6b2dae54feafa273` |
| 기준 orch-final | `6e03a2d4ebd80b771a56b9d2226029a4479f6b42` |
| merge-base | `d5aae12905447e820d91d8d51df5160c8d41fbfc` |
| 작업 시작 HEAD | `9366b8e841615a53781346898fe26df3ff60344b` (orch-final에 비교·감사 문서만 더한 상태) |

## 2. 반영한 파일

`docs/MAIN_FINAL_COMPARISON.md` 3절의 9개 전부이며, 내용을 고치지 않았습니다.

| 구분 | 파일 |
|---|---|
| 수정 | `docs/part1_notes/members/qownsdud.html` |
| 수정 | `experiments/criteria/01_navigation.md` (`v0.1` → `v0.2`) |
| 추가 | `experiments/p1_nav_verification/README.md` |
| 추가 | `experiments/p1_nav_verification/analyze_part1_metrics.py` |
| 추가 | `experiments/p1_nav_verification/sim_coverage_ab_compare.py` |
| 추가 | `experiments/p1_nav_verification/templates/nav_q01_goal_accuracy.csv` |
| 추가 | `experiments/p1_nav_verification/templates/nav_q02_path_blocked.csv` |
| 추가 | `experiments/p1_nav_verification/templates/nav_q03_coverage_compare.csv` |
| 추가 | `experiments/p1_nav_verification/test_part1_verification_tools.py` |

- 목록 밖에서 바꾼 파일은 이 기록 문서뿐입니다.
- 충돌 해결은 없었습니다. 작업 시작 HEAD의 수정 대상 2개는 merge-base와 같았고, 추가 대상 7개는 없었습니다.
- `01_navigation.md`의 판정 기준 변경은 orch-main에서 파트 1이 정한 내용입니다. 이 작업에서 새로 정하거나 고친 기준은 없습니다. 문서 상태는 `초안 (통합 담당 검토 대기)`입니다.

## 3. 보존 확인

`ros2_ws/`, `tools/`는 orch-final과 차이가 없습니다. 관제, GUIDE, 커버리지 탐색, Vision, UI, Monitor 코드와 기존 시험, IDL, QoS, timeout, 임계값이 그대로입니다. 계약 변경도 없습니다. 이는 파일이 같다는 확인이며 동작 시험 결과가 아닙니다.

## 4. 확인 결과

| 확인 | 결과 |
|---|---|
| 9개 파일과 orch-main의 내용 비교 (`git diff --exit-code`) | 9/9 차이 없음 |
| `ros2_ws`, `tools`와 orch-final 비교 | 차이 없음 |
| `python3 -m pytest experiments/p1_nav_verification/test_part1_verification_tools.py` | 6/6 통과 (합성 CSV를 쓰는 분석 도구 시험이며 주행 결과가 아님) |
| `test_coverage_grid.py` | **실행 안 됨.** 이 셸에 ROS 환경이 없어 `geometry_msgs`를 불러오지 못함 |
| `sim_coverage_ab_compare.py` 실행 | 미실행. 문서의 `16.8%`, `95.0%`는 orch-main에 적힌 값이며 재현하지 않음 |
| `docs/part1_notes/build.py` | 미실행. 허용된 명령이 아님 |
| 빌드, ROS 시험, FAKE 통합 시험 | 작성 시점에 미실행. 오케스트레이터가 이후 실행 |
| 실물 로봇 | 미실행. 이번 작업에서 금지 |

재현 예시:

```bash
# 수정 파일 비교: 출력이 없으면 같다.
git diff --exit-code 5ca72b954e6f0d8e09fe63c361353909d63287a9 -- docs/part1_notes/members/qownsdud.html experiments/criteria/01_navigation.md
# 추가 파일 비교: 파일마다 경로를 바꿔 실행한다.
git diff --exit-code 5ca72b954e6f0d8e09fe63c361353909d63287a9:experiments/p1_nav_verification/README.md experiments/p1_nav_verification/README.md
```

## 5. orch-main 원본에서 발견한 문제 (고치지 않음)

원본을 그대로 반영하는 작업이라 수정하지 않았습니다. 파트 1 담당자의 확인이 필요합니다.

1. **README의 분석 명령이 실행되지 않습니다.** README는 `--q01`, `--q02`, `--q03`을 안내하지만 `analyze_part1_metrics.py`는 `--test-id`와 `--csv`를 필수로 받습니다. 시험별로 `--test-id NAV-Q01 --csv <파일> --out-dir <폴더>` 형식으로 실행해야 합니다.
2. **분석 도구의 기준이 `01_navigation.md` `v0.2`와 다릅니다.** 도구는 `v0.2`를 기준으로 한다고 적고 있습니다.

   | 시험 | 문서 | 도구 |
   |---|---|---|
   | `NAV-Q01` | 6회, 성공 6/6, 이동 시간은 참고 기록 | 로봇당 30회 미만이면 경고, 성공률 28/30·57/60, 이동 시간 60초 이하, 실측 P95 0.30 m 이하 |
   | `NAV-Q02` | A 3회(3/3), B 4회 | A·B 각 10회 미만이면 경고, A 성공률 9/10 |
   | `NAV-Q03` | 실물 3회, 1차 방식 실물 주행 없음 | 1차·2차 각 5회 미만이면 경고, 1차 대비 개선폭 40%p 이상 필수 |

   `NAV-Q03`은 계획대로 2차 결과만 넣으면 개선폭을 계산할 수 없어 항상 FAIL입니다. 문서의 선점 정지 응답(3.0초 이하)은 도구가 판정하지 않습니다.
3. **`v0.2`에는 최적화본(`feat/part1-direct-nav2-optimized`)의 인터페이스 전환 계획이 들어 있습니다.** 이 코드는 반영 대상이 아니며 통합 후보에 없습니다. 계획대로 전환하면 topic과 action 계약이 바뀌므로 별도 결정이 필요합니다.
