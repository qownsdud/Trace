# `experiments/p1_coverage_e2e`

- 이 폴더의 `results/`(`20261231-142053/`)는 기존 1차 커스텀 래퍼(`ExecuteRoute`/`RobotPose`) 기반 실물 로봇 2대 E2E v2 통과 기록(가상 물건 발견, 카메라 탐지 미사용)을 **원본 그대로 보존**한 아카이브입니다.
- 2차 통합 Direct-Nav2 전환에 따라 구형 실행 래퍼(`run_e2e.py`, `watch_robot.py`)와 `e2e_mission_runner.py`, `robot_log_monitor.py`는 제거되었습니다.
- 현재 구조에서는 로봇 PC에 `robot_nav_stack.launch.py`만 기동하고, 관제 PC에서 `coverage_search_node`를 실행합니다. 자세한 실행 방법은 [trace_navigation README](../../ros2_ws/src/trace_navigation/README.md)를 참고하세요.
