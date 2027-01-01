#!/usr/bin/env python3
"""E2E 자동 통합 시험 실행 래퍼(`trace_navigation.e2e_mission_runner:main` 위임).

사용 예:
    python3 experiments/p1_coverage_e2e/run_e2e.py --zone random
"""
import sys  # 종료 코드 전달

from trace_navigation.e2e_mission_runner import main  # 실제 E2E 러너 진입점

if __name__ == '__main__':
    raise SystemExit(main())  # 명령행 인자를 그대로 전달해 실행
