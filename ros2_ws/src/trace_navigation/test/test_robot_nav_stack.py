"""`robot_nav_stack.launch.py` 및 `wait_initial_pose.py` 단위·통신 테스트 모음."""
import importlib.util  # 런치 파일 모듈 동적 로드
import os  # 파일 경로 처리
import subprocess  # 대기 스크립트 실동작 검증
import sys  # Python 실행 파일 경로
import time  # 대기 시간
from types import SimpleNamespace  # 가짜 종료 이벤트

from geometry_msgs.msg import PoseWithCovarianceStamped  # initialpose 테스트 발행
from launch import LaunchContext  # 런치 인자 평가 컨텍스트
from launch.actions import (  # 런치 액션 타입 검사
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.utilities import perform_substitutions  # 명령 문자열 평가
from launch_ros.actions import Node as LaunchNode  # 런치 노드 액션 검사
import pytest  # 테스트 프레임워크
import rclpy  # ROS 2 통신 검증
from rclpy.node import Node  # 테스트 발행 노드

BRINGUP_DIR = os.path.abspath(  # trace_bringup 패키지 소스 폴더
    os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'trace_bringup'))
LAUNCH_PATH = os.path.join(BRINGUP_DIR, 'launch', 'robot_nav_stack.launch.py')
WAIT_SCRIPT_PATH = os.path.join(BRINGUP_DIR, 'scripts', 'wait_initial_pose.py')


def _load_launch_module():
    """`robot_nav_stack.launch.py`를 파이썬 모듈로 불러온다."""
    spec = importlib.util.spec_from_file_location('robot_nav_stack_launch', LAUNCH_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _make_files(tmp_path):
    """검증을 통과하는 임시 지도·설정 파일을 만들고 경로를 반환한다."""
    (tmp_path / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')  # 최소 지도 이미지
    (tmp_path / 'map.yaml').write_text('image: map.pgm\n', encoding='utf-8')
    (tmp_path / 'nav2.yaml').write_text('{}\n', encoding='utf-8')
    (tmp_path / 'view.rviz').write_text('{}\n', encoding='utf-8')
    return {
        'map_file': str(tmp_path / 'map.yaml'),
        'nav2_file': str(tmp_path / 'nav2.yaml'),
        'rviz_config': str(tmp_path / 'view.rviz'),
    }


def _make_context(module, tmp_path, monkeypatch, **overrides):
    """TB4 패키지 없이 `_launch_setup`을 평가할 컨텍스트를 만든다."""
    monkeypatch.setenv('TRACE_ROOT', str(tmp_path))  # 실제 환경값 영향 차단
    monkeypatch.setattr(  # TB4 share 경로를 임시 폴더로 대체
        module, 'get_package_share_directory', lambda name: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_ns': 'robot1',
        'rviz_delay_sec': '3.0',
        'wait_for_initial_pose': 'true',
        'post_pose_delay_sec': '2.5',
        'nav2_fixed_delay_sec': '8.0',
        'include_rviz': 'true',
        **_make_files(tmp_path),
        **overrides,
    })
    return context


def _flatten(actions):
    """`TimerAction` 내부까지 펼친 액션 목록을 반환한다."""
    result = []
    for action in actions:
        result.append(action)
        if isinstance(action, TimerAction):
            result.extend(_flatten(action.actions))
    return result


def _include_names(actions):
    """포함 액션이 가리키는 런치 위치 문자열 목록을 반환한다."""
    names = []
    for action in actions:
        if not isinstance(action, IncludeLaunchDescription):
            continue
        raw_loc = action.launch_description_source._LaunchDescriptionSource__location
        names.append(''.join(getattr(item, 'text', str(item)) for item in raw_loc))
    return names


def test_robot_nav_stack_validation_rejects_missing_files(tmp_path):
    """없는 `map.yaml`, 내부 `.pgm`, `nav2.yaml`, `rviz` 입력 시 즉시 `RuntimeError`를 낸다."""
    module = _load_launch_module()
    files = _make_files(tmp_path)
    missing = str(tmp_path / 'missing')

    module._validate_files(include_rviz=True, **files)  # 정상 입력은 통과
    for key in ('map_file', 'nav2_file', 'rviz_config'):  # 파일별 누락 확인
        with pytest.raises(RuntimeError):
            module._validate_files(include_rviz=True, **{**files, key: missing})
    with pytest.raises(RuntimeError):  # 대기 스크립트 누락
        module._validate_files(include_rviz=True, wait_script=missing, **files)
    module._validate_files(  # RViz를 끄면 설정 파일은 검사하지 않음
        include_rviz=False, **{**files, 'rviz_config': missing})

    (tmp_path / 'map.pgm').unlink()  # 지도 이미지 누락
    with pytest.raises(RuntimeError):
        module._validate_files(include_rviz=True, **files)


def test_robot_nav_stack_wait_pose_flow_and_nonzero_exit_guard(tmp_path, monkeypatch):
    """수동 2D Pose 대기 모드 구성, 주행 노드 미포함, 비정상 종료 시 Nav2 기동 차단을 검증한다."""
    module = _load_launch_module()
    declared = [
        entity.name for entity in module.generate_launch_description().entities
        if isinstance(entity, DeclareLaunchArgument)
    ]
    assert len(declared) == 9
    context = _make_context(module, tmp_path, monkeypatch)

    actions = module._launch_setup(context)
    flat = _flatten(actions)

    assert any(isinstance(action, SetEnvironmentVariable) for action in flat)
    includes = _include_names(flat)
    assert len(includes) == 1 and 'localization.launch.py' in includes[0]
    nodes = [action for action in flat if isinstance(action, LaunchNode)]
    assert [node.node_package for node in nodes] == ['rviz2']  # 주행 노드 미포함
    processes = [
        action for action in flat
        if isinstance(action, ExecuteProcess) and not isinstance(action, LaunchNode)
    ]
    assert len(processes) == 1
    command = [perform_substitutions(context, part) for part in processes[0].cmd]
    assert command[1].endswith('wait_initial_pose.py')
    assert command[2:] == ['--robot-ns', 'robot1', '--post-pose-delay-sec', '2.5']

    handlers = [action for action in actions if isinstance(action, RegisterEventHandler)]
    assert len(handlers) == 1
    handler = handlers[0].event_handler
    for code in (130, 1, -2):  # 중단·오류 종료
        assert handler.handle(SimpleNamespace(returncode=code), context) == []
    started = handler.handle(SimpleNamespace(returncode=0), context)
    names = _include_names(started)
    assert len(names) == 1 and 'nav2.launch.py' in names[0]


def test_robot_nav_stack_fixed_delay_mode(tmp_path, monkeypatch):
    """`wait_for_initial_pose:=false`일 때 고정 `TimerAction(period=nav2_fixed_delay_sec)`으로 Nav2를 구성한다."""
    module = _load_launch_module()
    context = _make_context(
        module, tmp_path, monkeypatch,
        wait_for_initial_pose='false', nav2_fixed_delay_sec='7.5')

    actions = module._launch_setup(context)

    assert not any(isinstance(action, RegisterEventHandler) for action in actions)
    nav2_timers = [
        action for action in actions
        if isinstance(action, TimerAction)
        and any('nav2.launch.py' in name for name in _include_names(action.actions))
    ]
    assert len(nav2_timers) == 1
    assert nav2_timers[0].period == 7.5


def test_wait_initial_pose_script_exits_zero_on_pose_message():
    """격리 도메인에서 실제 `wait_initial_pose.py`가 `/robot1/initialpose` 수신 후 0으로 종료한다."""
    isolation = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '199'}
    previous = {key: os.environ.get(key) for key in isolation}  # 원래 환경 보관
    os.environ.update(isolation)
    context = rclpy.Context()
    node = None
    process = None
    try:
        rclpy.init(context=context)
        node = Node('initial_pose_test_publisher', context=context)
        node.create_subscription(  # AMCL 역할의 가짜 구독자
            PoseWithCovarianceStamped, '/robot1/initialpose', lambda msg: None, 1)
        publisher = node.create_publisher(
            PoseWithCovarianceStamped, '/robot1/initialpose', 10)
        process = subprocess.Popen([
            sys.executable, WAIT_SCRIPT_PATH,
            '--robot-ns', 'robot1', '--post-pose-delay-sec', '0.2',
        ])
        deadline = time.monotonic() + 20.0  # 무한 대기 방지
        while process.poll() is None and time.monotonic() < deadline:
            if publisher.get_subscription_count() >= 2:  # 가짜 구독자와 스크립트
                publisher.publish(PoseWithCovarianceStamped())
            time.sleep(0.1)
        assert process.poll() == 0
    finally:
        if process is not None and process.poll() is None:  # 남은 프로세스 정리
            process.kill()
            process.wait(timeout=5.0)
        if node is not None:
            node.destroy_node()
        if context.ok():
            rclpy.shutdown(context=context)
        for key, value in previous.items():  # 환경 복원
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
