# 파트 1 커버리지 E2E 자동 시험 결과

- 종류: 가상 물건 발견(카메라·탐지 모델 미사용)
- 실행 ID: 20261231-142053
- 시작/종료: 2026-12-31 14:20:53 / 2026-12-31 14:24:47
- 구역: zone_a, seed: None
- 물건 좌표(m): [-2.868, 4.288]
- 발견 로봇: robot2, 안내 로봇: robot1
- 종료 코드: 0, 중단 여부: False
- 브랜치/커밋: feat/coverage-exploration / 726a46cedda9ff7a7d7cbda531e788dc645331a6
- 실행 명령: <REPO_ROOT>/experiments/p1_coverage_e2e/run_e2e.py --zone random
- 장비·환경(실물/시뮬레이션): 확인 못함. 실험자가 확인해 기록해야 합니다.

| 단계 | 판정 | 시도 | 시간(초) | 설명 |
|---|---|---|---|---|
| PREFLIGHT | PASS | 1 | 3.587 | 두 로봇 준비 확인 |
| SEARCH | PASS | 1 | 111.867 | robot2 발견 |
| STOP | PASS | 1 | 1.5 | 정지 확인 |
| GUIDE_PICKUP | PASS | 1 | 14.985 | robot1: status=0 모든 웨이포인트를 완료했습니다. |
| GUIDE_ESCORT | PASS | 1 | 47.665 | robot1: status=0 모든 웨이포인트를 완료했습니다. |
| 안내 로봇 복귀 | PASS | 1 | 14.192 | robot1: status=0 모든 웨이포인트를 완료했습니다. |
| 발견 로봇 복귀 | PASS | 1 | 36.571 | robot2: status=0 모든 웨이포인트를 완료했습니다. |

재현: `ros2 run trace_navigation e2e_mission_test --zone zone_a --seed None`
