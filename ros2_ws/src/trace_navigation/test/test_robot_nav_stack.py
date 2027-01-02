"""`robot_nav_stack.launch.py`·`wait_initial_pose.py` 시험.

런치는 액션 객체만 검사, 스크립트는 실제 실행. 실제 시그널 전송 시험은 없음.
"""
import importlib.util  # 파일 경로 기반 동적 로드
import math  # 쿼터니언 기대값
import os  # 경로·환경 변수
import subprocess  # 별도 프로세스 실행
import sys  # 파이썬 실행 경로
import time  # 시간 제한
from types import SimpleNamespace  # 가짜 이벤트

from geometry_msgs.msg import PoseWithCovarianceStamped  # 초기 위치 메시지
from launch import LaunchContext  # 런치 인자·환경 평가
from launch.actions import (  # 검사할 액션 타입
    DeclareLaunchArgument,  # 인자 선언
    ExecuteProcess,  # 프로세스
    GroupAction,  # 액션 묶음
    IncludeLaunchDescription,  # 런치 포함
    RegisterEventHandler,  # 이벤트 감시
    SetEnvironmentVariable,  # 환경 변수
    TimerAction,  # 지연
)
from launch.utilities import perform_substitutions  # 치환 객체 → 문자열
from launch_ros.actions import Node as LaunchNode  # rclpy Node와 이름 구분
from launch_ros.descriptions import ParameterFile  # 컨테이너 파라미터 타입
import pytest  # 시험 도구
import rclpy  # ROS 2 통신
from rclpy.node import Node  # 시험 노드
import yaml  # 생성된 파라미터 파싱

BRINGUP_DIR = os.path.abspath(  # trace_bringup 소스 폴더
    os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'trace_bringup'))  # src/ 기준
LAUNCH_PATH = os.path.join(BRINGUP_DIR, 'launch', 'robot_nav_stack.launch.py')  # 런치 대상
WAIT_SCRIPT_PATH = os.path.join(BRINGUP_DIR, 'scripts', 'wait_initial_pose.py')  # 스크립트 대상
ZONES_PATH = os.path.join(BRINGUP_DIR, 'config', 'zones.yaml')  # 좌표 SSOT
NAV2_PATH = os.path.join(BRINGUP_DIR, 'config', 'nav2.yaml')  # 주행 설정 SSOT


def _load_launch_module():
    """런치 파일 동적 로드(이름의 점 때문에 `import` 불가).

    출력: 매번 새 모듈(`sys.modules` 미등록, 시험 간 격리).
    """
    spec = importlib.util.spec_from_file_location('robot_nav_stack_launch', LAUNCH_PATH)  # 명세
    module = importlib.util.module_from_spec(spec)  # 빈 모듈
    spec.loader.exec_module(module)  # 코드 실행으로 내용 채움
    return module  # 내부 함수도 접근 가능


def _make_files(tmp_path):
    """존재 검사용 임시 지도·설정 생성.

    출력: {`map_file`, `nav2_file`, `rviz_config`: 경로}. `**` 전달 가능.
    """
    (tmp_path / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')  # 1x1 이진 PGM
    (tmp_path / 'map.yaml').write_text('image: map.pgm\n', encoding='utf-8')  # 이미지 참조
    (tmp_path / 'nav2.yaml').write_text('{}\n', encoding='utf-8')  # 빈 주행 설정
    (tmp_path / 'view.rviz').write_text('{}\n', encoding='utf-8')  # 빈 화면 설정
    return {  # 인자명과 같은 키
        'map_file': str(tmp_path / 'map.yaml'),  # 지도
        'nav2_file': str(tmp_path / 'nav2.yaml'),  # Nav2
        'rviz_config': str(tmp_path / 'view.rviz'),  # RViz
    }


def _make_context(module, tmp_path, monkeypatch, **overrides):
    """TB4 없이 `_launch_setup`을 평가할 `LaunchContext` 생성.

    입력: `overrides`(문자열 런치 인자). 주의: 패치는 시험 후 자동 복원.
    """
    monkeypatch.setenv('TRACE_ROOT', str(tmp_path))  # 실제 환경 차단
    monkeypatch.setattr(  # 모듈이 import한 이름 교체
        module, 'get_package_share_directory', lambda name: str(tmp_path))  # 임시 share
    context = LaunchContext()  # 빈 컨텍스트
    context.launch_configurations.update({  # 런치 인자 직접 주입
        'robot_ns': 'robot1',  # 로봇
        'rviz_delay_sec': '3.0',  # RViz 지연
        'wait_for_initial_pose': 'true',  # 대기 모드
        'post_pose_delay_sec': '2.5',  # 안정화
        'nav2_fixed_delay_sec': '8.0',  # 고정 지연
        'include_rviz': 'true',  # RViz 사용
        'auto_undock': 'false',  # 자동 언독 끔
        'auto_initial_pose': 'false',  # 자동 위치 끔
        'zones_file': ZONES_PATH,  # 좌표 YAML
        'initial_pose_x': '',  # 직접 좌표 없음
        'initial_pose_y': '',
        'initial_pose_yaw': '',
        **_make_files(tmp_path),  # 임시 경로
        **overrides,  # 뒤의 값이 우선
    })
    return context  # 평가 준비 완료


def _flatten(actions):
    """`TimerAction`·`GroupAction` 내부까지 순서대로 펼친 목록(자신 포함)."""
    result = []  # 누적
    for action in actions:  # 순회
        result.append(action)  # 자신 포함
        if isinstance(action, TimerAction):  # 타이머 발견
            result.extend(_flatten(action.actions))  # 재귀
        elif isinstance(action, GroupAction):  # 그룹 발견
            result.extend(_flatten(action.get_sub_entities()))  # 재귀
    return result  # 평탄화 결과


def _include_names(actions):
    """포함 액션의 런치 위치 문자열 목록(파일 로드 없음).

    주의: `launch` 비공개 속성 의존.
    """
    names = []  # 위치 모음
    for action in actions:  # 액션별
        if not isinstance(action, IncludeLaunchDescription):  # 포함 외
            continue  # 제외
        raw_loc = action.launch_description_source._LaunchDescriptionSource__location  # 맹글링 이름
        names.append(''.join(getattr(item, 'text', str(item)) for item in raw_loc))  # 조각 결합
    return names  # 문자열 목록


def _assert_composed_nav2(actions):
    """Nav2 런치 1개와 `nav2_container` 1개가 포함됐는지 확인.

    주의: 컨테이너 이름·파라미터 확인은 `launch_ros` 비공개 속성 의존.
    """
    flat = _flatten(actions)  # 그룹 내부 포함
    names = _include_names(flat)  # 포함 런치
    assert len(names) == 1 and 'navigation_launch.py' in names[0]  # Nav2만
    nodes = [action for action in flat if isinstance(action, LaunchNode)]  # 노드만
    assert [(node.node_package, node.node_executable) for node in nodes] == [
        ('rclcpp_components', 'component_container_isolated')]  # 컨테이너 하나
    assert nodes[0]._Node__node_name == 'nav2_container'  # 적재 대상 이름
    assert any(isinstance(item, ParameterFile) for item in nodes[0]._Node__parameters)  # 설정 전달


def test_robot_nav_stack_container_params_are_namespaced(tmp_path, monkeypatch):
    """실제 `nav2.yaml`이 컨테이너에 `/<ns>` 아래로 전달돼 `voxel_layer`가 유지되는지 확인."""
    module = _load_launch_module()  # 런치 로드
    monkeypatch.setattr(  # TB4·Nav2 share 조회 대체
        module, 'get_package_share_directory', lambda name: str(tmp_path))
    group = module._build_nav2_include('robot1', NAV2_PATH)  # 액션 구성
    node = next(item for item in _flatten([group]) if isinstance(item, LaunchNode))  # 컨테이너
    param_file = next(  # 컨테이너 파라미터 파일
        item for item in node._Node__parameters if isinstance(item, ParameterFile))
    with open(param_file.evaluate(LaunchContext()), encoding='utf-8') as stream:  # 실제 생성
        params = yaml.safe_load(stream)  # 변환 결과

    costmap = params['/robot1']['local_costmap']['local_costmap']['ros__parameters']  # 지역 지도
    assert 'voxel_layer' in costmap['plugins']  # 기본값 `obstacle_layer` 대체 방지


def test_robot_nav_stack_validation_rejects_missing_files(tmp_path):
    """필수 파일 누락 시 `_validate_files` 실패 확인. RViz를 끄면 그 설정은 면제."""
    module = _load_launch_module()  # 대상 로드
    files = _make_files(tmp_path)  # 정상 세트
    missing = str(tmp_path / 'missing')  # 없는 경로

    module._validate_files(include_rviz=True, **files)  # 정상 통과
    for key in ('map_file', 'nav2_file', 'rviz_config'):  # 하나씩 누락
        with pytest.raises(RuntimeError):  # 예외 기대
            module._validate_files(include_rviz=True, **{**files, key: missing})  # 해당 키 교체
    with pytest.raises(RuntimeError):  # 스크립트 누락도 실패
        module._validate_files(include_rviz=True, wait_script=missing, **files)  # 없는 스크립트
    module._validate_files(  # 미사용 RViz는 통과
        include_rviz=False, **{**files, 'rviz_config': missing})  # 설정 없음

    (tmp_path / 'map.pgm').unlink()  # 이미지만 삭제
    with pytest.raises(RuntimeError):  # 거부 기대
        module._validate_files(include_rviz=True, **files)  # 깨진 지도


def test_robot_nav_stack_wait_pose_flow_and_nonzero_exit_guard(tmp_path, monkeypatch):
    """대기 모드 구성·탐색 노드 미포함·비정상 종료 시 Nav2 차단 확인."""
    module = _load_launch_module()  # 런치 로드
    declared = [  # 선언 인자명
        entity.name for entity in module.generate_launch_description().entities  # 최상위 액션
        if isinstance(entity, DeclareLaunchArgument)  # 선언만
    ]
    assert len(declared) == 15  # 인자 수
    context = _make_context(module, tmp_path, monkeypatch)  # 기본 대기 모드

    actions = module._launch_setup(context)  # 프로세스 실행 없이 구성
    flat = _flatten(actions)  # 지연분 포함

    assert any(isinstance(action, SetEnvironmentVariable) for action in flat)  # 루트 전달
    includes = _include_names(flat)  # 초기 포함 런치
    assert len(includes) == 1 and 'localization_launch.py' in includes[0]  # Nav2는 아직 없음
    nodes = [action for action in flat if isinstance(action, LaunchNode)]  # 노드만
    assert [(node.node_package, node.node_executable) for node in nodes] == [
        ('rclcpp_components', 'component_container_isolated'),  # 위치 추정 컨테이너
        ('rviz2', 'rviz2'),  # 화면
    ]  # 탐색 노드 없음
    assert nodes[0]._Node__node_name == 'localization_container'  # 적재 대상 이름
    assert any(  # 컨테이너 파라미터 전달
        isinstance(item, ParameterFile) for item in nodes[0]._Node__parameters)
    processes = [  # 순수 프로세스
        action for action in flat  # 전체에서
        if isinstance(action, ExecuteProcess) and not isinstance(action, LaunchNode)  # 노드 제외
    ]
    assert len(processes) == 1  # 대기 스크립트뿐
    command = [perform_substitutions(context, part) for part in processes[0].cmd]  # cmd 문자열화
    assert command[1].endswith('wait_initial_pose.py')  # 0번은 파이썬
    assert command[2:] == ['--robot-ns', 'robot1', '--post-pose-delay-sec', '2.5']  # 전달 인자

    handlers = [action for action in actions if isinstance(action, RegisterEventHandler)]  # 감시
    assert len(handlers) == 1  # 하나
    handler = handlers[0].event_handler  # `OnProcessExit` 객체
    for code in (130, 1, -2):  # 중단·오류·SIGINT 강제 종료
        assert handler.handle(SimpleNamespace(returncode=code), context) == []  # 콜백 반환 없음
    started = handler.handle(SimpleNamespace(returncode=0), context)  # 성공 모사
    _assert_composed_nav2(started)  # 컨테이너 기반 Nav2


def test_robot_nav_stack_fixed_delay_mode(tmp_path, monkeypatch):
    """`wait_for_initial_pose:=false`의 타이머 구성 확인(대기 없음)."""
    module = _load_launch_module()  # 새 모듈
    context = _make_context(  # 고정 지연 모드
        module, tmp_path, monkeypatch,  # 공통 준비
        wait_for_initial_pose='false', nav2_fixed_delay_sec='7.5')  # 덮어쓰기

    actions = module._launch_setup(context)  # 구성

    assert not any(isinstance(action, RegisterEventHandler) for action in actions)  # 감시 없음
    nav2_timers = [  # Nav2 타이머
        action for action in actions  # 최상위에서
        if isinstance(action, TimerAction)  # 타이머 중
        and any(  # Nav2 포함
            'navigation_launch.py' in name
            for name in _include_names(_flatten(action.actions)))
    ]
    assert len(nav2_timers) == 1  # 중복 없음
    assert nav2_timers[0].period == 7.5  # 지정 초
    _assert_composed_nav2(nav2_timers[0].actions)  # 컨테이너 구성


def _load_wait_module():
    """대기 스크립트를 모듈로 로드(`main`은 실행하지 않음)."""
    spec = importlib.util.spec_from_file_location('wait_initial_pose', WAIT_SCRIPT_PATH)  # 명세
    module = importlib.util.module_from_spec(spec)  # 빈 모듈
    spec.loader.exec_module(module)  # 정의 로드
    return module


def test_robot_nav_stack_auto_undock_and_initial_pose(tmp_path, monkeypatch):
    """자동 옵션의 CLI 전달과 정상 종료 후 Nav2 연결 확인."""
    module = _load_launch_module()  # 런치 로드
    context = _make_context(  # 수동 대기를 꺼도 헬퍼는 실행
        module, tmp_path, monkeypatch, wait_for_initial_pose='false',
        auto_undock='true', auto_initial_pose='true')

    actions = module._launch_setup(context)  # 구성
    processes = [
        action for action in _flatten(actions)
        if isinstance(action, ExecuteProcess) and not isinstance(action, LaunchNode)
    ]
    assert len(processes) == 1  # 헬퍼 하나
    command = [perform_substitutions(context, part) for part in processes[0].cmd]
    assert command[1].endswith('wait_initial_pose.py')
    assert command[2:] == [
        '--robot-ns', 'robot1', '--post-pose-delay-sec', '2.5',
        '--auto-undock', '--auto-initial-pose', '--zones-file', ZONES_PATH,
        '--map-file', str(tmp_path / 'map.yaml'),
    ]
    assert not any('navigation_launch.py' in name for name in _include_names(_flatten(actions)))

    handlers = [action for action in actions if isinstance(action, RegisterEventHandler)]
    assert len(handlers) == 1
    handler = handlers[0].event_handler
    assert handler.handle(SimpleNamespace(returncode=1), context) == []  # 실패 시 차단
    _assert_composed_nav2(handler.handle(SimpleNamespace(returncode=0), context))


def test_robot_nav_stack_rejects_partial_initial_pose(tmp_path, monkeypatch):
    """초기 좌표 일부만 지정하면 실패."""
    module = _load_launch_module()
    context = _make_context(module, tmp_path, monkeypatch, initial_pose_x='0.1')
    with pytest.raises(RuntimeError):
        module._launch_setup(context)


def test_robot_nav_stack_rejects_missing_zones_file(tmp_path, monkeypatch):
    """자동 초기 위치에 좌표 파일이 없으면 실패."""
    module = _load_launch_module()
    context = _make_context(
        module, tmp_path, monkeypatch,
        auto_initial_pose='true', zones_file=str(tmp_path / 'missing.yaml'))
    with pytest.raises(RuntimeError):
        module._launch_setup(context)


def test_load_pose_from_zones():
    """실제 `zones.yaml`의 로봇별 좌표 읽기와 없는 로봇 거부."""
    module = _load_wait_module()
    expected = {
        ('robot1', 'dock_poses'): (0.002, 0.038, 0.067),
        ('robot2', 'dock_poses'): (0.021, -1.297, -0.090),
        ('robot1', 'post_undock_poses'): (-0.146, -0.011, -2.861),
        ('robot2', 'post_undock_poses'): (-0.097, -1.199, -3.107),
    }
    for (ns, section), pose in expected.items():
        assert module.load_pose_from_zones(ZONES_PATH, ns, section) == pytest.approx(pose)
    with pytest.raises(ValueError):
        module.load_pose_from_zones(ZONES_PATH, 'robot9', 'dock_poses')


def test_refine_pose_with_scan_recovers_yaw(tmp_path):
    """합성 직사각형 방에서 22° 틀어진 yaw를 복원하는지 확인(LiDAR 90° 회전 장착)."""
    module = _load_wait_module()
    pixels = bytearray([254]) * (80 * 60)  # 4 m x 3 m 빈 공간(0.05 m 셀)
    for row in range(60):  # 벽 그리기
        for col in range(80):
            if row in (0, 59) or col in (0, 79):  # 바깥 테두리
                pixels[row * 80 + col] = 0  # 점유
    (tmp_path / 'room.pgm').write_bytes(b'P5\n# test room\n80 60\n255\n' + bytes(pixels))
    (tmp_path / 'room.yaml').write_text(
        'image: room.pgm\nresolution: 0.05\norigin: [-2.0, -1.5, 0.0]\n', encoding='utf-8')
    score_map, resolution, origin_x, origin_y = module.load_occupancy_score_map(
        str(tmp_path / 'room.yaml'))

    x, y, yaw = 0.3, -0.2, 0.4  # 실제 자세
    laser_x, laser_yaw = -0.04, math.pi / 2  # 장착 자세
    sensor_x = x + laser_x * math.cos(yaw)  # LiDAR 월드 x
    sensor_y = y + laser_x * math.sin(yaw)  # LiDAR 월드 y
    angle_increment = math.tau / 360  # 1° 간격
    ranges = []  # 벽 중심선까지의 거리
    for index in range(360):
        angle = yaw + laser_yaw - math.pi + index * angle_increment  # 월드 빔 각도
        dx, dy = math.cos(angle), math.sin(angle)  # 진행 방향
        hits = []  # 세로벽·가로벽 후보 거리
        if abs(dx) > 1e-9:
            hits.append(((1.975 if dx > 0 else -1.975) - sensor_x) / dx)
        if abs(dy) > 1e-9:
            hits.append(((1.475 if dy > 0 else -1.475) - sensor_y) / dy)
        ranges.append(min(hits))  # 먼저 만나는 벽

    best_x, best_y, best_yaw, score = module.refine_pose_with_scan(
        x, y, yaw + math.radians(22.0), ranges, -math.pi, angle_increment, 0.1, 12.0,
        score_map, resolution, origin_x, origin_y, laser_x=laser_x, laser_yaw=laser_yaw)

    assert abs(math.degrees(best_yaw - yaw)) <= 3.0
    assert (best_x, best_y) == pytest.approx((x, y), abs=0.08)
    assert score >= 0.8


def test_build_initial_pose_msg():
    """프레임·위치·쿼터니언·공분산 확인."""
    module = _load_wait_module()
    stamp = PoseWithCovarianceStamped().header.stamp  # 빈 시각
    msg = module.build_initial_pose_msg(1.5, -2.0, -2.861, stamp)

    assert msg.header.frame_id == 'map'
    assert (msg.pose.pose.position.x, msg.pose.pose.position.y) == (1.5, -2.0)
    assert msg.pose.pose.orientation.z == pytest.approx(math.sin(-2.861 / 2))
    assert msg.pose.pose.orientation.w == pytest.approx(math.cos(-2.861 / 2))
    assert [msg.pose.covariance[i] for i in (0, 7, 35)] == pytest.approx([0.05, 0.05, 0.02])


def test_wait_initial_pose_auto_retries_until_amcl_pose(monkeypatch):
    """amcl_pose 수신 전까지 0 시각으로 재발행하고, 미수신이면 실패하는지 확인."""
    module = _load_wait_module()
    assert module.AMCL_POSE_RETRY_SEC == 1.0
    assert module.AMCL_POSE_ACK_TIMEOUT_SEC == 15.0

    received = []  # amcl_pose 수신 표시
    published = []  # 발행 메시지
    publisher = SimpleNamespace(publish=published.append)  # 가짜 발행자

    def _fake_spin(node, done, timeout_sec, stop_event):
        """두 번째 발행 후 수신된 것처럼 동작."""
        if len(published) >= 2:
            received.append(True)
        return done()

    monkeypatch.setattr(module, '_spin_until', _fake_spin)
    stop_event = module.threading.Event()

    assert module._publish_until_amcl_pose(
        None, publisher, 1.0, 2.0, 0.0, received, stop_event)
    assert len(published) == 2
    assert all((m.header.stamp.sec, m.header.stamp.nanosec) == (0, 0) for m in published)

    monkeypatch.setattr(module, 'AMCL_POSE_ACK_TIMEOUT_SEC', 0.05)  # 시험 시간 단축
    assert not module._publish_until_amcl_pose(
        None, publisher, 1.0, 2.0, 0.0, [], stop_event)


def test_wait_initial_pose_script_exits_zero_on_pose_message():
    """실제 스크립트의 초기 위치 수신 후 0 종료 확인.

    주의: ROS 2 필요, 최대 약 20초. 도메인 199는 임시 포트와 겹칠 수 있음.
    """
    isolation = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '199'}  # 실물과 격리
    previous = {key: os.environ.get(key) for key in isolation}  # 원래 값 백업
    os.environ.update(isolation)  # 자식 프로세스에도 적용
    context = rclpy.Context()  # 전역과 분리
    node = None  # 정리 대상
    process = None  # 자식 프로세스
    try:
        rclpy.init(context=context)  # 전용 초기화
        node = Node('initial_pose_test_publisher', context=context)  # 발행 노드
        node.create_subscription(  # 가짜 AMCL(구독 수 충족용)
            PoseWithCovarianceStamped, '/robot1/initialpose', lambda msg: None, 1)  # 콜백 무동작
        publisher = node.create_publisher(  # RViz 역할
            PoseWithCovarianceStamped, '/robot1/initialpose', 10)  # QoS 깊이 10
        process = subprocess.Popen([  # 비차단 실행
            sys.executable, WAIT_SCRIPT_PATH,  # 대상 스크립트
            '--robot-ns', 'robot1', '--post-pose-delay-sec', '0.2',  # 짧은 안정화
        ])
        deadline = time.monotonic() + 20.0  # 시험 제한(초)
        while process.poll() is None and time.monotonic() < deadline:  # 실행 중
            if publisher.get_subscription_count() >= 2:  # 스크립트 구독 발견
                publisher.publish(PoseWithCovarianceStamped())  # 영점 좌표 발행
            time.sleep(0.1)  # 재시도 간격
        assert process.poll() == 0  # 시간 초과(None)도 실패
    finally:
        if process is not None and process.poll() is None:  # 잔존 시
            process.kill()  # SIGKILL 강제 종료
            process.wait(timeout=5.0)  # 좀비 방지
        if node is not None:  # 생성분
            node.destroy_node()  # 노드 해제
        if context.ok():  # 유효 컨텍스트
            rclpy.shutdown(context=context)  # 종료
        for key, value in previous.items():  # 환경 복원
            if value is None:  # 원래 미설정
                os.environ.pop(key, None)  # 제거
            else:
                os.environ[key] = value  # 원복
