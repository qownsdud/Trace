"""TRACE 파트 1 분산 주행 제어 패키지 (`trace_navigation`).

주요 구성:
- `nav_client_wrapper`: Nav2 NavigateToPose·Spin 호출, 재시도, 취소 검증, 예외 방어
- `route_executor`: ExecuteRoute 순차 루프, PAUSE/RESUME/STOP, 관찰·스캔, 구역 집계
- `pose_bridge`: TF(map->base_link) + amcl_pose 공분산 결합 RobotPose(15 Hz) 발행
- `path_validator`: /navigation/validate_path (costmap 우선 / static map 폴백, 벽 넘음 방지)
- `navigation_node`: PC A·PC B 대칭 실행 노드 진입점
"""
