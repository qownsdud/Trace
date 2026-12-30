# 파트 1 통합 테스트 결과

실물 없이 Fake Nav2로 실행한 합성 결과이며 실측값이 아닙니다.

## 실행 정보

- run_id: 20261230-191528
- started_at: 2026-12-30T19:15:28+09:00
- mode: fake_harness
- command: part1_integration_runner --fake-harness --output-dir <REPO_ROOT>/experiments/p1_08_part1_integration_fake/20261230-191527
- settings: {'robots': 'robot1,robot2', 'scenarios': 'T1,T2,T3,T4,T5,T6', 'zones_file': '', 'zone_primary': 'zone_a', 'zone_secondary': 'zone_b', 'guide_zone': 'zone_a', 'include_wait_desk': False, 'test_blocked': False, 'fake_harness': True, 'output_dir': '<REPO_ROOT>/experiments/p1_08_part1_integration_fake/20261230-191527', 'timeout_sec': 45.0}
- zones_file: <REPO_ROOT>/ros2_ws/src/trace_bringup/config/zones.yaml
- platform: Linux-7.0.0-44-generic-x86_64-with-glibc2.39
- ros_distro: jazzy
- ros_domain_id: 199
- git_branch: feat/navigation-node
- git_commit: b7f92c17354f5a26e38e6ffebdd8cc8863f03cf0
- git_uncommitted: M ros2_ws/src/trace_navigation/setup.py
 M ros2_ws/src/trace_navigation/trace_navigation/navigation_node.py
 M ros2_ws/src/trace_navigation/trace_navigation/route_executor.py
?? docs/diagrams/
?? docs/p1_05_prompts/
?? ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py
?? ros2_ws/src/trace_navigation/test/test_part1_integration.py
?? ros2_ws/src/trace_navigation/trace_navigation/part1_integration_runner.py
- finished_at: 2026-12-30T19:15:46+09:00

## 결과

PASS 6건, FAIL 0건, SKIPPED 0건

| ID | 항목 | 결과 | 소요(초) | 내용 |
|---|---|---|---|---|
| T1 | RobotPose 수신 | PASS | 1.613 | 수신·수렴 확인 |
| T2 | ValidatePath | PASS | 0.059 | 순서 보존·보정 확인 |
| T3 | 단일 구역 탐색 | PASS | 2.907 | 탐색 완료 |
| T4 | 일시정지·재개·정지 | PASS | 7.835 | PAUSE/RESUME/STOP 확인 |
| T5 | 길안내·차단 | PASS | 2.864 | 길안내 완료, 차단 보고 확인 |
| T6 | 2대 동시 주행 | PASS | 2.369 | 2대 완료·거리 측정 |

## 근거 파일

- `results.csv`: 시나리오별 결과와 측정값
- `summary.json`: 실행 정보, 설정 사본, 결과 전체
