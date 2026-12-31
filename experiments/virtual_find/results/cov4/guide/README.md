# 파트 1 통합 테스트 결과

실행 모드와 조건은 아래 실행 정보를 확인하십시오.

## 목적

파트 1 주행 노드의 위치 발행, 좌표 검증, 경로 실행·제어, 도크 앞 복귀를 한 번에 확인합니다.

## 담당 파트

파트 1 (주행·내비게이션)

## 판정 기준 (NAV-F01~NAV-F08)

| 시나리오 | 요구사항 ID | PASS 조건 |
|---|---|---|
| T0 | - | 액션·서비스 서버 준비, 위치 수렴, 공분산 상한 이내(이동 명령 없음) |
| T1 | NAV-F01 | robot_pose 10.0Hz 이상, map 좌표계, 위치 수렴, 구역 ID |
| T2 | NAV-F05 | 좌표 수·순서 보존, 보정 0.55m 이내, 지도 밖 거부 |
| T3 | NAV-F02, NAV-F03 | 탐색 완료, 피드백 순서, verified_zones 일치 |
| T4 | NAV-F03, NAV-F04 | 일시정지 후 재개 완료, 정지 시 CANCELED와 미확인 구역 |
| T5 | NAV-F03, NAV-F06, NAV-F07 | 길안내 완료, 차단 시험 시 재시도 한도 후 BLOCKED |
| T6 | - | 두 로봇 동시 탐색 완료, 로봇 간 거리 측정 |
| T7 | NAV-F08 | 도크 앞 대기 위치 복귀 완료, 차단 시험 시 BLOCKED |

※ T0·T6은 실물 사전 점검 및 2대 동시 주행 안전성 확인 항목이며, T4·T5의 상세 검증 기준은 `experiments/criteria/01_navigation.md`를 따릅니다.

## 재현 방법

같은 커밋에서 ROS 2 환경을 불러온 뒤 새 출력 폴더를 지정해 실행합니다.
실물 로봇과 섞이지 않도록 Fake 실행은 별도의 `ROS_DOMAIN_ID`를 사용합니다.

    ros2 run trace_navigation part1_integration_test --output-dir <새 폴더>

## 실행 정보

- run_id: 20261231-124001
- started_at: 2026-12-31T12:40:01+09:00
- mode: real_robot
- command: part1_integration_runner --robots robot1 --scenarios T5 --guide-zone zone_b --output-dir experiments/virtual_find/results/cov4/guide
- settings: {'robots': 'robot1', 'scenarios': 'T5', 'preflight': False, 'zones_file': '', 'zone_primary': 'zone_a', 'zone_secondary': 'zone_b', 'guide_zone': 'zone_b', 'include_wait_desk': False, 'test_blocked': False, 'fake_harness': False, 'output_dir': 'experiments/virtual_find/results/cov4/guide', 'timeout_sec': 180.0}
- zones_file: <REPO_ROOT>/ros2_ws/install/trace_bringup/share/trace_bringup/config/zones.yaml
- platform: Linux-7.0.0-44-generic-x86_64-with-glibc2.39
- ros_distro: jazzy
- ros_domain_id: 6
- git_branch: feat/coverage-exploration
- git_commit: 3bf6360ff288c89f6e6cc4157b30015002d06745
- git_uncommitted: ?? docs/diagrams/
?? docs/p1_05_prompts/
?? experiments/virtual_find/results/
- finished_at: 2026-12-31T12:40:12+09:00

## 결과

PASS 0건, FAIL 1건, SKIPPED 0건

| ID | 항목 | 결과 | 소요(초) | 내용 |
|---|---|---|---|---|
| T5 | 실행 오류 | FAIL | 11.255 | RuntimeError: robot1: Goal 수락 응답 시간 초과 |

## 근거 파일

- `results.csv`: 시나리오별 결과와 측정값
- `summary.json`: 실행 정보, 설정 사본, 결과 전체
- `zones_used.yaml`: 저장 시점의 설정 파일 사본(개인 경로 비식별화)
- `nav2_used.yaml`: 저장 시점의 설정 파일 사본(개인 경로 비식별화)
- `nav2_used.yaml`은 구역 파일과 같은 폴더의 `nav2.yaml`이며, 실행 중인 Nav2가 이 값을 읽었는지는 확인하지 않았습니다.
