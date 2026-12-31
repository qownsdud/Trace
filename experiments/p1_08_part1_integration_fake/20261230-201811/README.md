# 파트 1 통합 테스트 결과

실물 없이 Fake Nav2로 실행한 합성 결과이며 실측값이 아닙니다.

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

    ros2 run trace_navigation part1_integration_test --fake-harness --output-dir <새 폴더>

## 실행 정보

- run_id: 20261230-201812
- started_at: 2026-12-30T20:18:12+09:00
- mode: fake_harness
- command: part1_integration_runner --fake-harness --output-dir <REPO_ROOT>/experiments/p1_08_part1_integration_fake/20261230-201811
- settings: {'robots': 'robot1,robot2', 'scenarios': 'T0,T1,T2,T3,T4,T5,T6,T7', 'preflight': False, 'zones_file': '', 'zone_primary': 'zone_a', 'zone_secondary': 'zone_b', 'guide_zone': 'zone_a', 'include_wait_desk': False, 'test_blocked': False, 'fake_harness': True, 'output_dir': '<REPO_ROOT>/experiments/p1_08_part1_integration_fake/20261230-201811', 'timeout_sec': 45.0}
- zones_file: <REPO_ROOT>/ros2_ws/src/trace_bringup/config/zones.yaml
- platform: Linux-7.0.0-44-generic-x86_64-with-glibc2.39
- ros_distro: jazzy
- ros_domain_id: 199
- git_branch: fix/navigation-return-dock
- git_commit: b5491a9be1d7dddd5378dc09239c6253c16575eb
- git_uncommitted: M docs/part1_notes/members/qownsdud.html
 M ros2_ws/src/trace_navigation/README.md
 M ros2_ws/src/trace_navigation/setup.py
 M ros2_ws/src/trace_navigation/test/test_pose_bridge.py
 M ros2_ws/src/trace_navigation/test/test_route_executor.py
 M ros2_ws/src/trace_navigation/trace_navigation/navigation_node.py
 M ros2_ws/src/trace_navigation/trace_navigation/pose_bridge.py
 M ros2_ws/src/trace_navigation/trace_navigation/route_executor.py
?? docs/diagrams/
?? docs/p1_05_prompts/
?? experiments/p1_08_part1_integration_fake/
?? ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py
?? ros2_ws/src/trace_navigation/test/test_part1_integration.py
?? ros2_ws/src/trace_navigation/trace_navigation/part1_integration_runner.py
- finished_at: 2026-12-30T20:18:36+09:00

## 결과

PASS 8건, FAIL 0건, SKIPPED 0건

| ID | 항목 | 결과 | 소요(초) | 내용 |
|---|---|---|---|---|
| T0 | 무주행 사전 점검 | PASS | 1.251 | 서버·위치 준비 확인 |
| T1 | RobotPose 수신 | PASS | 2.801 | 수신·수렴 확인 |
| T2 | ValidatePath | PASS | 0.739 | 순서 보존·보정·지도 밖 거부 확인 |
| T3 | 단일 구역 탐색 | PASS | 2.371 | 탐색 완료 |
| T4 | 일시정지·재개·정지 | PASS | 6.859 | PAUSE/RESUME/STOP 확인 |
| T5 | 길안내·차단 | PASS | 3.496 | 길안내 완료, 차단 보고 확인 |
| T6 | 2대 동시 주행 | PASS | 3.278 | 2대 완료·거리 측정 |
| T7 | 도크 앞 복귀·차단 | PASS | 2.402 | 도크 앞 복귀 완료, 차단 보고 확인 |

## 근거 파일

- `results.csv`: 시나리오별 결과와 측정값
- `summary.json`: 실행 정보, 설정 사본, 결과 전체
- `zones_used.yaml`: 저장 시점의 설정 파일 사본(개인 경로 비식별화)
- `nav2_used.yaml`: 저장 시점의 설정 파일 사본(개인 경로 비식별화)
- `nav2_used.yaml`은 구역 파일과 같은 폴더의 `nav2.yaml`이며, 실행 중인 Nav2가 이 값을 읽었는지는 확인하지 않았습니다.
