"""E2E 자동 통합 시험 러너(`e2e_mission_runner`) 및 로봇 로그 모니터(`robot_log_monitor`) 검증 테스트.

검증 시나리오 (4종):
1. 수동 번호 증가 없이 `allocate_run_dir()`이 항상 충돌 없는 고유 폴더를 자동 생성
2. `robot_log_monitor`가 우리 로봇 발견 / 다른 로봇 발견 / 경고(`bt_navigator` 비활성·위치 미수신·재시도)를 구분 포맷
3. `run_with_retries()`가 일시 타임아웃·예외 실패 후 정리·대기를 거쳐 자동 재시도로 복구 및 최대 횟수 초과 처리
4. `FakePart1Harness` + 정적 지도 환경에서 명령 1회 E2E 전 구간 자동 통과 + `STATUS_FAILED` 시 공유 지도 미오염 검증
"""
import json  # 결과 요약/이벤트 JSON 검증
import os  # 격리 환경 변수
from pathlib import Path  # 임시 폴더
from types import SimpleNamespace  # 가짜 Future 결과

from trace_navigation.e2e_mission_runner import (  # 검증 대상 러너
    allocate_run_dir,
    E2EConfig,
    E2EMissionRunner,
    PHASE_FOUND,
    PHASE_RETRY,
    run_with_retries,
    STATUS_FAIL,
    STATUS_PASS,
)
from trace_navigation.robot_log_monitor import (  # 검증 대상 모니터
    format_event_for_robot,
    format_heartbeat_for_robot,
)


def test_allocate_run_dir_never_collides_without_manual_numbering(tmp_path: Path):
    """시나리오 1: 같은 이름으로 여러 번 호출해도 덮어쓰기 없이 고유 폴더를 자동 생성."""
    named = [allocate_run_dir(tmp_path, 'cov_auto') for _ in range(3)]  # 같은 이름 3회
    assert [p.name for p in named] == ['cov_auto', 'cov_auto_02', 'cov_auto_03']
    unnamed = [allocate_run_dir(tmp_path) for _ in range(2)]  # 시각 이름
    assert len(set(named + unnamed)) == 5  # 모두 다름
    assert all(p.is_dir() for p in named + unnamed)  # 모두 존재


def test_robot_log_monitor_formats_self_vs_other_discovery_and_warnings():
    """시나리오 2: `FOUND` 이벤트에서 우리 로봇/다른 로봇 발견 구분 및 비정상 상태 `[경고]` 표기."""
    event = {
        'timestamp': '2026-12-31 10:00:00', 'phase': PHASE_FOUND, 'level': 'INFO',
        'zone': 'zone_b', 'finder': 'robot2', 'item_xy_m': [-0.5, 4.0], 'search_sec': 12.3,
    }
    mine = format_event_for_robot('robot2', event)  # 발견한 로봇 관점
    other = format_event_for_robot('robot1', event)  # 상대 로봇 관점
    assert mine.startswith('[2026-12-31 10:00:00] [robot2] ')
    assert '[물건 발견 - 우리 로봇(robot2)]' in mine and '현장 지킴' in mine
    assert other.startswith('[2026-12-31 10:00:00] [robot1] ')
    assert '[물건 발견 - 다른 로봇(robot2)]' in other
    assert '우리 로봇(robot1) 안내 역할 전환' in other
    assert 'zone_b' in other and '12.3초' in other

    retry = format_event_for_robot(  # 재시도 이벤트
        'robot1', {'phase': PHASE_RETRY, 'attempt': 2, 'max_attempts': 4, 'message': '재시도'})
    assert '[경고]' in retry and '(2/4)' in retry

    pose = (0.0, 0.0, 0.0, True)  # 정상 위치
    args = (0.0, 0.0)  # 속도
    normal = format_heartbeat_for_robot('robot1', pose, 0.1, *args, 3, 0.5)
    assert '[경고]' not in normal and 'Nav2 활성' in normal
    inactive = format_heartbeat_for_robot('robot1', pose, 0.1, *args, 2, None)
    assert '[경고]' in inactive and 'Nav2 비활성(state=2)' in inactive
    assert '[경고]' in format_heartbeat_for_robot('robot1', pose, 3.5, *args, 3, None)
    lost = format_heartbeat_for_robot(
        'robot1', (0.0, 0.0, 0.0, False), 0.1, *args, 3, None)
    assert '[경고]' in lost and '미정합' in lost
    assert '위치 미수신' in format_heartbeat_for_robot('robot1', None, None, *args, None, None)


def test_stage_auto_retry_recovers_from_goal_timeout_and_transient_failure():
    """시나리오 3: 일시적 Goal 시간 초과·예외 이후 자동 정리 및 재시도 복구, 초과 시 FAIL 반환."""
    cleanups, retries = [], []  # 호출 기록

    def flaky(attempt):
        """1회차는 실패 반환, 2회차는 예외, 3회차는 성공한다."""
        if attempt == 1:
            return False, 'Goal 수락 시간 초과', {}
        if attempt == 2:
            raise TimeoutError('응답 없음')
        return True, '성공', {'attempt': attempt}

    result = run_with_retries(
        'RETURN', flaky, 3, 0.0, on_retry=lambda *a: retries.append(a),
        cleanup_fn=lambda: cleanups.append(1), sleep_fn=lambda _: None)
    assert (result.status, result.attempts) == (STATUS_PASS, 3)
    assert len(cleanups) == 2 and len(retries) == 2
    assert 'TimeoutError' in retries[1][2]

    cleanups.clear()
    result = run_with_retries(
        'RETURN', lambda _: (False, '항상 실패', {}), 2, 0.0,
        cleanup_fn=lambda: cleanups.append(1), sleep_fn=lambda _: None)
    assert (result.status, result.attempts) == (STATUS_FAIL, 3)
    assert len(cleanups) >= 2


def test_full_e2e_mission_with_fake_harness_and_status_failed_isolation(
    tmp_path: Path, monkeypatch,
):
    """시나리오 4: 격리 도메인 `FakePart1Harness` E2E 전 구간 1회 자동 통과 + `STATUS_FAILED` 공유 지도 미오염."""
    # 실물 로봇과 분리한다(rclpy 초기화 전에 설정).
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 40))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from test.test_coverage_grid import (
        load_real_map_occupancy_grid,
        MAP_YAML,
        ZONES_YAML,
    )
    from trace_interfaces.action import ExecuteRoute
    from trace_navigation.coverage_coordinator_node import CoverageCoordinatorNode
    from trace_navigation.part1_integration_runner import FakePart1Harness
    from nav_msgs.msg import OccupancyGrid

    config = E2EConfig(
        zone='zone_b', seed=1, output_root=str(tmp_path), zones_file=ZONES_YAML,
        map_yaml=MAP_YAML, countdown_sec=0, post_stop_settle_sec=0.3,
        preflight_timeout_sec=30.0, search_timeout_sec=90.0, route_timeout_sec=60.0,
        status_log_interval_sec=1.0, stage_retries=2, retry_backoff_sec=0.5)
    with FakePart1Harness(ZONES_YAML, nav_exec_duration_sec=0.3):
        map_node = rclpy.create_node('e2e_test_map_pub')  # 정적 지도 발행 노드
        try:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publisher = map_node.create_publisher(OccupancyGrid, '/robot1/map', latched)
            publisher.publish(load_real_map_occupancy_grid())
            code, run_dir = E2EMissionRunner(config).run_round()
        finally:
            map_node.destroy_node()

    assert code == 0
    for name in (
            'e2e_summary.json', 'results.csv', 'README.md', 'timeline.log',
            'robot1.log', 'robot2.log', 'search.log'):
        assert (run_dir / name).is_file(), name
    logs = [(run_dir / f'{ns}.log').read_text(encoding='utf-8') for ns in ('robot1', 'robot2')]
    assert sorted('발견 - 우리 로봇' in text for text in logs) == [False, True]
    assert sorted('발견 - 다른 로봇' in text for text in logs) == [False, True]
    summary = json.loads((run_dir / 'e2e_summary.json').read_text(encoding='utf-8'))
    assert '카메라·탐지 모델 미사용' in summary['kind']
    home = os.path.expanduser('~')  # 개인 경로 노출 확인
    for path in run_dir.iterdir():
        assert home not in path.read_text(encoding='utf-8', errors='replace'), path.name

    # STATUS_FAILED는 공유 지도에 차단을 남기지 않고 해당 로봇만 잠시 대기해야 한다.
    owns = not rclpy.ok()
    if owns:
        rclpy.init()
    node = None
    try:
        node = CoverageCoordinatorNode()
        node._on_static_map('robot1', load_real_map_occupancy_grid())
        track = node._tracks['robot1']
        track.state = 'RUNNING'
        track.active_goals = [(-0.517, 2.398, 1.662, 'zone_b')]
        failed = SimpleNamespace(
            result=SimpleNamespace(status=ExecuteRoute.Result.STATUS_FAILED))
        node._on_result(
            track, node._goal_seq['robot1'], SimpleNamespace(result=lambda: failed))
        assert node._grid is not None
        assert not node._grid._blocked_entries
        assert node._retry_after['robot1'] > 0
    finally:
        if node is not None:
            node.destroy_node()
        if owns:
            rclpy.try_shutdown()
