#!/usr/bin/env python3
"""PC A(`robot1`)·PC B(`robot2`) 실시간 로그 모니터 실행 래퍼.

사용 예:
    python3 experiments/p1_coverage_e2e/watch_robot.py --robot robot1
"""
import sys  # 종료 코드 전달

from trace_navigation.robot_log_monitor import main  # 실제 모니터 진입점

if __name__ == '__main__':
    raise SystemExit(main())  # 명령행 인자를 그대로 전달해 실행
