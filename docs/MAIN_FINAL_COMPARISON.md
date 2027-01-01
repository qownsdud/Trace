# P0 기준선 비교: orch-main / orch-final / orch-guide

## 1. 요약

| 항목 | 결과 |
|---|---|
| 작업 기준 HEAD | `6e03a2d4ebd80b771a56b9d2226029a4479f6b42` = orch-final (일치) |
| merge-base (main, final) | `d5aae12905447e820d91d8d51df5160c8d41fbfc` (PR #33 병합 커밋) |
| ahead / behind (final 기준) | 88 / 2 |
| main에만 있는 변경 파일 | **9개** (수정 2, 추가 7). 목록은 3절 |
| 충돌 | **UNKNOWN**. 양쪽에서 함께 바꾼 경로는 없으나 병합 결과는 검증하지 못함 (3절) |
| orch-guide가 orch-final의 조상인지 | **예** |
| GUIDE 코드·시험 | orch-guide와 동일 |
| PR #32 / PR #33 | 둘 다 반영 |
| main이 기준 SHA 뒤로 바뀌었는지 | **UNKNOWN** (7절) |

| 이름 | SHA |
|---|---|
| orch-main | `5ca72b954e6f0d8e09fe63c361353909d63287a9` |
| orch-final | `6e03a2d4ebd80b771a56b9d2226029a4479f6b42` |
| orch-guide | `193bd783ad005f047fddf57d2e0f38f127e7ca4d` |

분석을 시작한 HEAD는 orch-final이었습니다. 이후 쌓인 이 작업의 커밋은 orch-final에 이 문서 하나를 추가한 것뿐입니다(`git diff --name-status 6e03a2d HEAD`).

확인에는 `git log`, `git diff`, `git status`를 사용했습니다. 빌드와 시험은 실행하지 않았습니다.

## 2. 이력

- merge-base는 하나입니다. main 쪽 두 커밋의 부모가 `d5aae12`와 그 사이 커밋뿐입니다.
- main에만 있는 커밋 2개, final에만 있는 커밋 88개입니다.

### main에만 있는 커밋 (2)

```text
5ca72b9 Merge pull request #34 from qownsdud/docs/part1-navigation-criteria
860337f docs(part1): 주행 검증 기준(v0.2)·2차 통합 계획 및 데이터 수집 도구 추가
```

### final에만 있는 커밋 (88)

```text
6e03a2d merge: integrate latest origin/main (PR #32 coverage exploration, PR #33 perception criteria)
352a929 merge: integrate UI updates from test-trace-mock-verification into local-trace-final-guide
193bd78 docs(integration): 새 main 확인 결과 기록
c71588e docs(integration): 전체 회귀 최종 집계와 인수 증거 보존
b0dbd2b fix(coordinator): 재개가 감시 주기보다 먼저 와도 STABLE 장애 기록 남기기
7cd43fb test(integration): GUIDE 시험 증거 및 회귀 진행 상태 보존
6a4bfe4 fix(coordinator): GUIDE 구독 연결 및 정상 인계 복귀 순서 보완
e86ca5d feat(coordinator): 키오스크 인증 기반 GUIDE 추적 제어 추가
85df8c4 docs: sync design, handoff and traceability with current code
506c2bb test(validation): add fake dynamic verification, raw data and reports
e6d44e5 docs: update team handoff and add verification reports, runbook and baseline data
658eff8 test(integration): record fake regression, S01-S17 and monitor B/C results
8fbe136 docs: record integration branch status and rejected-point guard behavior
55f5df6 fix(coordinator): exclude spot-verify rejections from the in-flight duplicate guard
09f0024 fix(coordinator): guard SystemHealth liveness/staleness and suppress rejected-radius race
e399710 feat(bringup,integration): integrate Neon bringup, preflight, and 17-scenario harness
ec747ab merge: integrate TRACE monitor
6336419 fix(coordinator): keep mission callbacks on the coordinator class
d184373 feat(coordinator): periodic patrol with mission preemption
e7a7dd7 test: reuse isolated coordinator launch for spot verification
395cbcc merge: integrate TRACE 08
3e8ddc9 feat(coordinator): 08-spot-verification
56d978a test: isolate coordinator launches and reap orphaned test groups
af2edee fix(coordinator): 07-return-dock (relay 4)
f371f33 fix(coordinator): 07-return-dock (relay 3)
e5d2950 fix(coordinator): 07-return-dock (relay 2)
cb19f71 fix(coordinator): 07-return-dock (relay 1)
20ecc82 07-return-dock 이전 구현 가져오기
1fe0dbd feat(coordinator): 05-runtime-recovery
69afdd2 fix(coordinator): 06-expanded-search (relay 2)
8138933 fix(coordinator): 06-expanded-search (relay 1)
ba5d0de fix(coordinator): 03-stuck (relay 2)
7dfdffb fix(coordinator): 03-stuck (relay 1)
e62f118 fix(coordinator): 03-stuck (한도로 중단된 수정분)
0bfc43d fix(coordinator): 03-stuck (relay 1)
c12c40d fix(coordinator): 04-ready (relay 2)
223d37f fix(coordinator): 04-ready (relay 1)
1c9bcf6 fix(coordinator): 02-zone (relay 1)
06085ee Merge commit '4da66bc' into feat/monitor-and-evaluation
4da66bc feat(experiments): add fault evaluation harness and 48e5d2d baseline (15 trials)
0ee19a0 fix(coordinator): 01-stop-and-idle (relay 3)
26711d9 fix(coordinator): 01-stop-and-idle (relay 2)
4ab4057 fix(coordinator): 01-stop-and-idle (relay 1)
6fcef79 feat(trace_monitor): implement trace_health_monitor_node and tests
78effb3 fix(coordinator): 01-stop-and-idle (relay 2)
1ad4d24 fix(coordinator): 01-stop-and-idle (relay 1)
0f50fc6 fix(coordinator): stop and idle handling pending verification
dddf449 feat(ui): 지도를 직사각형 방으로 다시 그리고 세 화면에 같은 가로 지도 적용
8f57ce1 fix(ui): 관리자 가로 지도를 180도 돌리고 벽을 곧은 선으로 표시
aa8268a feat(ui): 신고와 직원 보관 물품 비교, 새 신고 바로 표시, 화면용 지도 정리
dfe39f7 fix(ui): 위치가 없는 시간을 도크에서 나온 때부터 표시
2c6602c fix(ui): 관리자 화면에 현재 인증코드 칸을 항상 표시
7f3f0f0 feat(ui): 관제·비전과는 영문 클래스명으로, 화면은 고객 언어로 통일
64b83d8 docs(experiments): 웹 화면·Gateway의 설계 결정과 비교 측정 추가
509ab7f feat(ui): 로봇 도킹 상태를 받아 현재 구역을 Docked로 표시
2b803af feat(ui): 관리자 화면에 가로 지도와 로봇별 작업 기록 추가, 인증코드 변경에 현재 코드 확인
e439fab feat(ui): 이용객 화면 6개 언어와 외국어 신고의 한국어 변환 추가
440c312 feat(ui): 6개 언어 물품 단어장을 채우고 번역·검색에 사용
6c3b71f feat(ui): 관제 노드와 순찰 DB를 함께 쓰고 물품 이름을 한국어로 표시
47d5ed5 Merge remote-tracking branch 'origin/main' into test-trace-mock-verification
f1b034c feat(ui): 실제 로봇에 연결하는 실행 스크립트 추가
8192632 feat(ui): 관리자 화면에서 회원가입 인증코드 변경
9605a86 feat(ui): 탐색 구역을 A·B·C로 줄이고 순서를 딕셔너리로 AMR에 전송
80dddd1 feat(ui): 관리자 화면에서 로봇 임무·구역·경로·카메라 관측
e6ef761 merge: main의 1차 통합 결과를 webUI에 반영
facd49e merge: webUI를 최종 UI 시스템으로 교체
d5a06b1 docs(ui): UI 시스템 설계도를 현재 코드 기준으로 추가
86106b2 feat(ui)!: 공항 직원 화면과 로봇 관리자 화면을 분리
1a8759f feat(ui)!: 화면과 Gateway를 확정된 관제 약속(#16)에 맞춤
e6b0ba8 docs(experiments): 웹·Gateway 시험 기준의 TBD를 채우고 예비 측정 추가
2b817c1 Merge remote-tracking branch 'origin/main' into feat/ui-mock-integration
6cc397c feat(ui): 미발견 이용객 연락처 입력 팝업 추가
44eb715 feat(ui): 인증코드로 가입하는 관리자 회원가입 팝업 추가
a15e1dc feat(ui): 관리자 계정 DB와 직원 화면 로그인 추가
e743c13 feat(ui): 방문 구역 판정과 전수 비교 탐색 순서 추가
aaa530c feat(ui,storage): 물건 찾음 확인과 관측 물품 삭제 추가
1a902b2 fix(ui): 가상 로봇이 단계마다 처음 위치로 돌아가는 문제 수정
6a4544c feat(ui): 이용객 처음 화면 이동 추가, 로봇 위치 제거
386f2a8 feat(ui): 길 막힘 뒤 이용객 다시 찾기·그만 찾기 추가
e804223 Merge remote-tracking branch 'origin/main' into feat/ui-mock-integration
bba383d feat(ui,storage): Mock 기반 이용객·직원 화면과 순찰 DB 추가
f59161a Record TRACE independent and Fake DDS verification
43b6604 Add TRACE Gateway mock and ROS 2 verification
dc26e7c Document web UI development roadmap
04c053b Move demo files to repository root
1fdb056 Replace webUI contents with TRACE demo
b82e084 feat: Add Trace_demo folder
6afec10 feat(webUI): 다국어 고객·직원 화면과 Mock Gateway, SQLite 연동 및 검증 기록 추가
```

## 3. main에만 있는 변경 파일 (`merge-main` 작업용)

merge-base `d5aae12` 이후 main에서 바뀐 전체 목록입니다. 앞 글자 `M`은 수정, `A`는 추가입니다.

```text
M	docs/part1_notes/members/qownsdud.html
M	experiments/criteria/01_navigation.md
A	experiments/p1_nav_verification/README.md
A	experiments/p1_nav_verification/analyze_part1_metrics.py
A	experiments/p1_nav_verification/sim_coverage_ab_compare.py
A	experiments/p1_nav_verification/templates/nav_q01_goal_accuracy.csv
A	experiments/p1_nav_verification/templates/nav_q02_path_blocked.csv
A	experiments/p1_nav_verification/templates/nav_q03_coverage_compare.csv
A	experiments/p1_nav_verification/test_part1_verification_tools.py
```

재현 명령:

```bash
git diff --name-status --no-renames 6e03a2d4ebd80b771a56b9d2226029a4479f6b42...5ca72b954e6f0d8e09fe63c361353909d63287a9
```

### 기존 보고 "9개, 충돌 없음" 재확인

- **9개: 맞습니다.**
- **충돌 없음: UNKNOWN.** 두 기준 SHA의 병합 결과를 검증하지 못했습니다. 이번 실행에서 허용된 Git 명령은 `git log`, `git diff`, `git status`뿐이라 `git merge-tree`나 시험 병합을 실행할 수 없었습니다. 따라서 기존 보고의 "충돌 없음"은 확인된 것이 아닙니다.
- 경로 분석 결과(실제 병합 실행을 대신하지 않습니다):
  - **양쪽에서 함께 바꾼 경로는 없습니다.** 아래 명령은 main이 바꾼 경로에 대한 final 쪽 변경을 조회하며, 출력이 비어 있습니다. `experiments/p1_nav_verification`은 폴더 전체를 지정했습니다.

    ```bash
    git diff --name-status --no-renames d5aae12905447e820d91d8d51df5160c8d41fbfc 6e03a2d4ebd80b771a56b9d2226029a4479f6b42 -- docs/part1_notes/members/qownsdud.html experiments/criteria/01_navigation.md experiments/p1_nav_verification
    ```

  - 이름 변경 감지(`-M`)를 켠 `git diff`에서 main 쪽은 위 9개의 수정·추가만 나옵니다. final 쪽의 이름 변경·복사·삭제·유형 변경(`--diff-filter=DRCT`)은 `ros2_ws/src/trace_ui/backend/seed.sql` 삭제 하나만 나옵니다.
  - 따라서 경로 겹침이나 이름 변경으로 충돌이 생길 근거는 찾지 못했습니다. 이는 diff를 근거로 한 추정이며 병합 결과의 확인은 아닙니다.
- 확인 방법: 병합 조회가 가능한 환경에서 아래 명령을 실행합니다(Git 2.38 이상). 종료 코드 0이면 충돌 없음, 1이면 충돌이며 출력에 충돌 경로가 표시됩니다. 그 밖의 코드는 검증 실패입니다.

```bash
git merge-tree --write-tree 6e03a2d4ebd80b771a56b9d2226029a4479f6b42 5ca72b954e6f0d8e09fe63c361353909d63287a9
```

- 9개에는 `ros2_ws` 파일이 없습니다. `test_part1_verification_tools.py`는 `experiments/` 아래 시험이며 이번에 실행하지 않았습니다.

## 4. final 쪽 패키지별 변경

merge-base 대비 총 692개 파일입니다(`--no-renames` 기준).

| 구분 | 추가 | 수정 | 삭제 |
|---|---:|---:|---:|
| `trace_bringup` | 0 | 3 | 0 |
| `trace_coordinator` | 27 | 5 | 0 |
| `trace_fakes` | 1 | 7 | 0 |
| `trace_interfaces` | 2 | 2 | 0 |
| `trace_monitor` | 9 | 1 | 0 |
| `trace_ui` | 12 | 26 | 1 |
| `docs/` | 8 | 3 | 0 |
| `tools/` | 3 | 0 | 0 |
| `README.md` | 0 | 1 | 0 |
| `experiments/` | 579 | 2 | 0 |

`trace_navigation`, `trace_perception`, `trace_storage`는 merge-base와 같습니다.

### 파일 목록

경로는 각 패키지 폴더 기준입니다.

**`trace_bringup`**

- 수정: `config/trace_params.yaml`, `launch/central_system.launch.py`, `package.xml`

**`trace_coordinator`**

- 수정: `README.md`, `package.xml`, `setup.py`, `test/test_fakes_integration.py`, `trace_coordinator/coordinator_node.py`
- 추가(`test/`): `launch_guard.py`, `ros_domain.py`, `test_detection_zone.py`, `test_expanded_search.py`, `test_expanded_search_integration.py`, `test_fault_injection_integration.py`, `test_fault_recovery.py`, `test_guide_tracking.py`, `test_guide_tracking_integration.py`, `test_periodic_patrol.py`, `test_periodic_patrol_integration.py`, `test_readiness.py`, `test_return_dock.py`, `test_return_dock_integration.py`, `test_ros_domain.py`, `test_route_terminal.py`, `test_spot_verify.py`, `test_spot_verify_integration.py`, `test_stop_confirmation.py`
- 추가(`trace_coordinator/`): `detection_zone.py`, `fault_recovery.py`, `guide_tracking.py`, `readiness.py`, `return_dock.py`, `search_plan.py`, `spot_verify.py`, `zone_areas.yaml`

**`trace_fakes`**

- 수정: `README.md`, `package.xml`, `setup.py`, `test/test_fake_navigation.py`, `test/test_fake_perception.py`, `trace_fakes/fake_navigation_node.py`, `trace_fakes/fake_perception_node.py`
- 추가: `trace_fakes/fake_guide_tracking_node.py`

**`trace_interfaces`**

- 수정: `CMakeLists.txt`, `README.md`
- 추가: `msg/GuideKioskAuthorized.msg`, `msg/GuideTrackingStatus.msg`

**`trace_monitor`**

- 수정: `README.md`
- 추가: `package.xml`, `resource/trace_monitor`, `setup.cfg`, `setup.py`, `test/test_health_evaluator.py`, `test/test_health_monitor_node.py`, `trace_monitor/__init__.py`, `trace_monitor/health_evaluator.py`, `trace_monitor/health_monitor_node.py`

**`trace_ui`**

- 수정: `README.md`, `check_mock.sh`, `run_mock.sh`, `config/zone_areas.yaml`
- 수정(`backend/`): `accounts.py`, `contract.py`, `fake_ros.py`, `fixture.py`, `main.py`, `ros_bridge.py`, `route.py`, `store.py`
- 수정(`frontend/src/`): `api/gateway.js`, `api/phone.js`, `pages/AdminView.html`, `pages/AdminView.js`, `pages/StaffView.html`, `pages/StaffView.js`, `pages/UserView.html`, `pages/UserView.js`, `pages/style.css`
- 수정(`test/`): `test_gateway.py`, `test_route.py`, `verify_browser.py`, `verify_retry.py`, `verify_views.py`
- 추가: `backend/map_image.py`, `backend/robot_log.py`, `backend/robots.py`, `backend/words.py`, `config/item_words.csv`, `config/map_layout.yaml`, `docs/TRACE_UI_시스템설계도.drawio`, `docs/TRACE_UI_시스템설계도.pdf`, `frontend/src/api/messages.js`, `run_real.sh`, `test/test_robots.py`, `test/verify_language.py`
- 삭제: `backend/seed.sql`

**`tools/`**

- 추가: `integration/integration_harness.py`, `integration/preflight.py`, `integration/run_mode.sh`

**`experiments/`** (581개, 패키지가 아니므로 폴더만 적음)

- 수정: `criteria/04_ui_gateway.md`, `traceability.md`
- 추가가 있는 폴더: `additional_validation`, `criteria`, `fault_comparison`, `final_guide_integration`, `final_integration_verification`, `guide_tracking_contract`, `ui_design_compare`, `ui_item_class`, `ui_request_time`, `ui_status_restore`

## 5. IDL, 공통 설정, 시험, 문서 차이

main에만 있는 변경은 3절의 9개뿐입니다. 아래는 final 쪽이 main에 더하는 내용입니다.

### IDL

- `msg/GuideTrackingStatus.msg`, `msg/GuideKioskAuthorized.msg` 추가. 두 파일 모두 "제안 계약"이라고 적고 있습니다.
- 등록 수가 14종(msg 6)에서 16종(msg 8)으로 바뀝니다. srv 7, action 1은 그대로입니다.
- 기존 `.msg`, `.srv`, `.action` 파일은 바뀌지 않았습니다.

### 공통 설정

| 파일 | 차이 |
|---|---|
| `trace_bringup/config/trace_params.yaml` | 관제 파라미터 추가(GUIDE 추적, 준비 검사, 정지·복구·복귀·현장 재확인·순찰 시간). `guide_tracking_enabled`는 `false`. Monitor 임계값 추가 |
| `trace_bringup/launch/central_system.launch.py` | 실제 비전 노드를 로봇별 네임스페이스와 `perception.yaml`로 실행. 옵션 `perception_robots`, `perception_params_file`, `coordinator_use_health_monitor`, `patrol_db_path` 추가. FAKE 시나리오 2개 추가 |
| `trace_coordinator/trace_coordinator/zone_areas.yaml` | 새 파일 |
| `trace_ui/config/zone_areas.yaml` | `zone_d`와 `provisional_zones` 제거. 탐색 구역은 A·B·C |

설정에는 `TBD`, `잠정값`, `임시값`으로 표시된 수치가 있습니다. 실측값이 아닙니다.

### 시험

- `trace_coordinator`: `test/`에 파일 19개 추가(보조 파일 2개 포함), 1개 수정
- `trace_monitor`: 시험 파일 2개 추가
- `trace_ui`: `test_robots.py`, `verify_language.py` 추가, 기존 5개 수정
- `trace_fakes`: 기존 2개 수정
- main 쪽: `experiments/p1_nav_verification/test_part1_verification_tools.py` 추가

수정된 시험의 검사가 약해졌는지는 이번 비교에서 검토하지 않았습니다.

### 문서

- final 추가: `docs/`의 `BRINGUP_REVIEW`, `FINAL_RUNBOOK`, `GUIDE_USER_TRACKING`, `INTEGRATION_TEST_PLAN`, `INTERFACE_COMPATIBILITY`, `REAL_ROBOT_ACCEPTANCE`, `SYSTEM_INTEGRATION_AUDIT`, `TEAM_HANDOFF`
- final 수정: `README.md`, `docs/03_high_level_design.md`, `docs/04_detailed_design.md`, `docs/05_integration_guide.md`
- main 수정: `docs/part1_notes/members/qownsdud.html`, `experiments/criteria/01_navigation.md`

## 6. GUIDE, PR #32, PR #33

### orch-guide

- **orch-guide는 orch-final의 조상입니다.** `git log 6e03a2d..193bd78`의 출력이 비어 있습니다.
- `193bd78`과 `6e03a2d` 사이에 `trace_coordinator`, `trace_fakes`, `trace_interfaces`, `trace_bringup`, `trace_monitor`, `docs/GUIDE_USER_TRACKING.md`의 차이가 없습니다.
- 따라서 GUIDE 추적 로직, FAKE 발행기, IDL, 단위·통합 시험이 orch-guide 그대로 남아 있습니다.
- orch-guide 이후 삭제된 파일은 `trace_ui/backend/seed.sql` 하나입니다.
- 이는 코드가 같다는 확인입니다. `6e03a2d`에서 GUIDE 시험을 실행하지는 않았습니다.

### PR #32 커버리지 탐색: 반영

- 병합 커밋 `7e67b33`은 merge-base `d5aae12`의 부모이므로 main과 final 모두에 있습니다.
- final은 merge-base 이후 `trace_navigation`을 바꾸지 않았고, main 쪽도 바꾸지 않았습니다.

### PR #33 인식 기준: 반영

- 병합 커밋 `d5aae12`가 merge-base입니다.
- final은 `experiments/criteria/02_perception.md`를 바꾸지 않았습니다.
- 이 문서는 멀어짐 판단과 로봇 연결이 아직 구현 전이라고 적고 있습니다. 기준의 반영이며 기능 구현이 아닙니다.

## 7. main 변경 여부: UNKNOWN

- 이 실행용 저장소에는 `main`, `origin/main` ref가 없습니다(`git log` 실패: unknown revision).
- `git log --all`에서 main과 final 밖의 커밋은 이번 실행의 감사 작업과 체크포인트 커밋뿐이었습니다.
- 원격은 조회하지 않았습니다. 실제 `main`이 `5ca72b9` 뒤로 바뀌었는지는 원격 조회 권한이 있는 쪽에서 확인해야 합니다.
- 기준 SHA는 바꾸지 않았습니다.
- 참고: orch-final의 병합 커밋 제목은 "latest origin/main"이라고 적지만, orch-main에는 그 뒤의 PR #34가 있고 orch-final에는 없습니다.
