"""`robot_nav_stack.launch.py`·`wait_initial_pose.py` 시험.

런치는 액션 객체만 검사, 스크립트는 실제 실행. 실제 시그널 전송 시험은 없음.
"""
import importlib.util  # 파일 경로 기반 동적 로드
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
    IncludeLaunchDescription,  # 런치 포함
    RegisterEventHandler,  # 이벤트 감시
    SetEnvironmentVariable,  # 환경 변수
    TimerAction,  # 지연
)
from launch.utilities import perform_substitutions  # 치환 객체 → 문자열
from launch_ros.actions import Node as LaunchNode  # rclpy Node와 이름 구분
import pytest  # 시험 도구
import rclpy  # ROS 2 통신
from rclpy.node import Node  # 시험 노드

BRINGUP_DIR = os.path.abspath(  # trace_bringup 소스 폴더
    os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'trace_bringup'))  # src/ 기준
LAUNCH_PATH = os.path.join(BRINGUP_DIR, 'launch', 'robot_nav_stack.launch.py')  # 런치 대상
WAIT_SCRIPT_PATH = os.path.join(BRINGUP_DIR, 'scripts', 'wait_initial_pose.py')  # 스크립트 대상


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
        **_make_files(tmp_path),  # 임시 경로
        **overrides,  # 뒤의 값이 우선
    })
    return context  # 평가 준비 완료


def _flatten(actions):
    """`TimerAction` 내부까지 순서대로 펼친 목록(타이머 포함)."""
    result = []  # 누적
    for action in actions:  # 순회
        result.append(action)  # 자신 포함
        if isinstance(action, TimerAction):  # 타이머 발견
            result.extend(_flatten(action.actions))  # 재귀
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
    assert len(declared) == 9  # 인자 수
    context = _make_context(module, tmp_path, monkeypatch)  # 기본 대기 모드

    actions = module._launch_setup(context)  # 프로세스 실행 없이 구성
    flat = _flatten(actions)  # 지연분 포함

    assert any(isinstance(action, SetEnvironmentVariable) for action in flat)  # 루트 전달
    includes = _include_names(flat)  # 초기 포함 런치
    assert len(includes) == 1 and 'localization.launch.py' in includes[0]  # Nav2는 아직 없음
    nodes = [action for action in flat if isinstance(action, LaunchNode)]  # 노드만
    assert [node.node_package for node in nodes] == ['rviz2']  # 탐색 노드 없음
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
    names = _include_names(started)  # 후속 런치
    assert len(names) == 1 and 'nav2.launch.py' in names[0]  # Nav2만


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
        and any('nav2.launch.py' in name for name in _include_names(action.actions))  # Nav2 포함
    ]
    assert len(nav2_timers) == 1  # 중복 없음
    assert nav2_timers[0].period == 7.5  # 지정 초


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
