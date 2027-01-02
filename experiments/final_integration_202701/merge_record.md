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

`docs/MAIN_FINAL_COMPARISON.md` 3절의 9개 전부입니다. 커밋 `4d31f54`에서 원본 그대로 옮겼고, 이후 검토에서 나온 문제를 고치느라 6개는 원본과 달라졌습니다.

| 구분 | 파일 | 원본과의 차이 |
|---|---|---|
| 수정 | `docs/part1_notes/members/qownsdud.html` | 없음 |
| 수정 | `experiments/criteria/01_navigation.md` (`v0.1` → `v0.2`) | 있음 (5절) |
| 추가 | `experiments/p1_nav_verification/README.md` | 있음 (5절) |
| 추가 | `experiments/p1_nav_verification/analyze_part1_metrics.py` | 있음 (5절) |
| 추가 | `experiments/p1_nav_verification/sim_coverage_ab_compare.py` | 없음 |
| 추가 | `experiments/p1_nav_verification/templates/nav_q01_goal_accuracy.csv` | 없음 |
| 추가 | `experiments/p1_nav_verification/templates/nav_q02_path_blocked.csv` | 있음 (5절) |
| 추가 | `experiments/p1_nav_verification/templates/nav_q03_coverage_compare.csv` | 있음 (5절) |
| 추가 | `experiments/p1_nav_verification/test_part1_verification_tools.py` | 있음 (5절) |

- 파일 충돌은 없었습니다. 작업 시작 HEAD의 수정 대상 2개는 merge-base와 같았고, 추가 대상 7개는 없었습니다.
- 목록 밖에서는 이 기록 문서, `trace_coordinator`의 파일 4개, `experiments/additional_validation/scripts/scenarios.py`의 `s03_resume()`을 바꿨습니다. 관제와 시나리오 변경은 충돌 해결이 아니라 검토에서 지적된 기존 결함의 수정입니다(5절 4번, 5번). `scenarios.py` 수정은 사용자가 이 함수에 한해 승인했습니다.
- `01_navigation.md`의 수치 기준(`NAV-Q01`~`Q03`)은 orch-main에서 파트 1이 정한 그대로입니다. 문서 상태는 `초안 (통합 담당 검토 대기)`입니다.

## 3. 보존 확인

- `tools/`와 `ros2_ws/`의 나머지 파일은 orch-final과 같습니다. GUIDE, 커버리지 탐색, Vision, UI, Monitor 코드와 기존 ROS 시험 파일은 바꾸지 않았습니다.
- IDL, topic·service·action 이름, QoS, enum, 단위, timeout과 임계값은 바꾸지 않았습니다. 관제의 재개 재시도 기한은 기존 `stop_response_timeout_sec`를 씁니다.
- 이는 변경 내용의 확인이며 동작 시험 결과가 아닙니다.

## 4. 확인 결과

| 확인 | 결과 |
|---|---|
| `python3 -m pytest experiments/p1_nav_verification/test_part1_verification_tools.py` | 18/18 통과 (합성 CSV를 쓰는 분석 도구 시험이며 주행 결과가 아님) |
| `trace_coordinator`의 새 시험 `test_resume_retry.py`와 기존 시험 | **실행 안 됨.** 이 셸에서는 ROS 공유 라이브러리(`librcl_action.so`)를 불러올 수 없음. 오케스트레이터의 `unit` 등에서 확인 필요 |
| 바뀐 `s03_resume` 실행 | **실행 안 됨.** 이 셸에 ROS 환경이 없음. 저장된 이전 기록 3건의 사건 순서를 새 판정식과 눈으로 대조함(5절 5번). 재실행 결과가 아님 |
| `sim_coverage_ab_compare.py` 실행 | 미실행. 문서의 `16.8%`, `95.0%`는 orch-main에 적힌 값이며 재현하지 않음 |
| `docs/part1_notes/build.py` | 미실행. 허용된 명령이 아님 |
| 빌드, ROS 시험, FAKE 통합 시험 | 작성 시점에 미실행. 오케스트레이터가 이후 실행 |
| 실물 로봇 | 미실행. 이번 작업에서 금지 |

재현 예시:

```bash
# 반영한 파일이 orch-main 원본에서 달라진 내용
git diff 5ca72b954e6f0d8e09fe63c361353909d63287a9 -- docs/part1_notes/members/qownsdud.html experiments/criteria/01_navigation.md experiments/p1_nav_verification
# 관제에서 바뀐 내용
git diff 6e03a2d4ebd80b771a56b9d2226029a4479f6b42 -- ros2_ws tools
```

## 5. 반영 뒤 고친 문제

파트 1 파일의 변경은 담당자(`qownsdud`)의 확인이 필요합니다.

1. **`NAV-F01`~`F05`의 통과 조건 복원.** `v0.2`에서 빠진 `RobotPose` 수신, `current_waypoint_index` 확인, 실제 방문과 `verified_zones`·`unverified_zones`의 대조, 실패 사유 확인 등 `v0.1` 조건을 되살렸습니다. `v0.2`에서 더한 내용은 유지했습니다.
2. **README의 분석 명령.** 도구가 받지 않는 `--q01`, `--q02`, `--q03` 대신 시험별 `--test-id`와 `--csv`로 바꿨습니다. 안내한 명령이 실행되는지 시험으로 확인합니다.
3. **분석 도구의 판정을 `v0.2` 문서에 맞춤.**

   | 시험 | 바꾼 판정 |
   |---|---|
   | `NAV-Q01` | 계획한 6회와 성공 6/6 필수. 이동 시간과 문서에 없는 실측 P95는 판정하지 않음 |
   | `NAV-Q02` | 로봇별 계획 회차(A 3회, B 4회, `T7b` 포함) 필수, A 3/3. 노드 재시도 한도는 `main` 3회, 최적화본 2회 |
   | `NAV-Q03` | 2차 실물 3회(방·로비 발견 각 1회, 선점 1회)만으로 판정. 정지 응답(3.0초 이하)과 교착(0건) 추가. 개선폭은 같은 `mode`의 1차 행이 있을 때만 판정하고, `sim`과 `real`이 섞이면 실패 |
   | 공통 | 판정에 필요한 칸이 비거나 잘못되면 실패 |

   이를 위해 CSV 열을 추가했습니다. Q02는 `nav_version`, `dock_return`, Q03은 `trial_type`, `deadlock_count`, `stop_response_sec`입니다. **이 열이 없는 이전 양식의 CSV는 입력 오류가 됩니다.** 기존 시험 6건은 판정 검사를 그대로 두고, 입력 데이터에 새 열과 계획 회차만 채웠습니다.
4. **후보 거절 뒤 로봇이 재개되지 않는 결함(관제).** 로봇이 일시 정지를 마치기 전에 거절하면 `CMD_RESUME`이 거부되고 로봇이 `PAUSED`에 남았습니다. 이제 관제가 `CMD_PAUSE` 응답을 기다린 뒤 재개를 다시 보냅니다. `CMD_PAUSE`가 실패했거나 전송되지 않았으면 로봇이 주행 중인지 멈췄는지 알 수 없으므로, `CMD_PAUSE`부터 다시 보내 정지를 확인하고 재개합니다. 재개 요청 후 `stop_response_timeout_sec`(기본 15초) 안에 성공 응답이 없으면 원인과 관계없이 두 로봇을 정지하고 `PAUSED_FAULT`로 바꿉니다. 재개를 확인하는 동안에는 새 상태값을 만들지 않고 `SEARCHING`으로 표시합니다. 중단, 새 후보, 경로 완료 뒤에는 다시 보내지 않습니다. 수정은 `coordinator_node.py`와 `fault_recovery.py`, 시험은 `test_resume_retry.py`, 설명은 관제 README에 있습니다.
   - FAKE 시험 도구의 `nav_send` 사건은 첫 재개만 기록합니다. 재시도는 로봇 쪽 `nav_recv`, `nav_done` 사건과 관제 로그(`탐색 재개 재시도`)로 확인합니다.
5. **`s03_resume()`의 S03-1과 S03-4 판정.** 파일은 `experiments/additional_validation/scripts/scenarios.py`이며 S03-2, S03-3과 대기 시간은 그대로입니다.
   - S03-1: `CMD_RESUME` 전송에 더해, 미완료 로봇이 재개를 수락하고 그 뒤 탐색 경로를 `STATUS_COMPLETED`로 끝내야 통과합니다.
   - S03-4: 거절 시각으로 탐지를 거르지 않습니다. 후보 확인 대기 진입이 미션 전체에서 1회뿐이고, 거절한 후보와 후보 ID나 미션 ID가 다른 탐지가 수락되지 않아야 통과합니다. 같은 후보를 다시 알려도 확인 대기 진입이 2회가 되어 실패합니다.
   - 저장된 기록 3건(`scenarios_run1`, `fake_integration`의 `0c8b912`와 `4d31f54` 실행)에 대조하면 S03-4는 모두 통과, S03-1은 모두 실패입니다. 세 기록 모두 관제를 고치기 전이며 재개가 거부된 채 남았습니다.

## 6. 남은 문제

1. **관제와 S03 수정본의 ROS 시험 결과가 아직 없습니다.** 오케스트레이터가 승인된 시험 실행기 `trace_tests_merge_main.py`로 이 작업 뒤에 실행합니다. 이전 시험 결과는 현재 수정본의 통과 근거가 아닙니다. 실행기가 허용하는 `scenarios.py`의 Git blob은 `bc8fa5569c4de6b8a35ac14c8756ccfc04c106a6`이며, 이후 이 파일은 바꾸지 않았습니다.
2. **후보 확인 대기 중의 `CMD_PAUSE` 실패는 감시하지 않습니다.** 이용객이 후보를 거절하거나 수락할 때까지는 경고만 남으며, 그동안 로봇이 계속 주행할 수 있습니다. 거절하면 위 4번의 정지 재확인을, 수락하면 기존 `CMD_STOP` 확인을 거칩니다. 기존 감사 문서 `docs/INTERFACE_COMPATIBILITY.md`에 기록된 문제이며 이번 수정 범위에는 넣지 않았습니다.
3. **`v0.2`에는 최적화본(`feat/part1-direct-nav2-optimized`)의 인터페이스 전환 계획이 들어 있습니다.** 이 코드는 반영 대상이 아니며 통합 후보에 없습니다. 계획대로 전환하면 topic과 action 계약이 바뀌므로 별도 결정이 필요합니다.
