"""로봇 전담 PC(PC A / PC B)용 원클릭 내비게이션 스택 브링업 런치 파일.

실행 순서 (주행 노드 `trace_navigation_node`는 옵션을 바꿔 별도 실행하므로 제외):
    1. t = 0s: Localization (`turtlebot4_navigation/launch/localization.launch.py`)
    2. t = rviz_delay_sec (기본 3.0s): TopDownOrtho 2D RViz2 실행
    3. 사용자 대기: `wait_initial_pose.py`가 RViz `2D Pose Estimate` 수신을 기다린 뒤
       `post_pose_delay_sec` (기본 2.5s) 안정화 텀을 두고 종료(exit 0)
    4. 자동 기동: `OnProcessExit(returncode == 0)` 확인 시 `nav2.launch.py` 기동
       (`Ctrl+C` 중단 등으로 returncode != 0이면 Nav2를 기동하지 않음)

사용 예:
    ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
    ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2
    ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1 \
        wait_for_initial_pose:=false nav2_fixed_delay_sec:=8.0
"""
import math  # NaN·무한대 검사
import os  # 경로·파일 존재 확인
import sys  # Python 실행 파일 경로
from typing import List, Optional  # 타입 표기

from ament_index_python.packages import (  # ROS 패키지 경로 탐색
    get_package_prefix,
    get_package_share_directory,
    PackageNotFoundError,
)
from launch import LaunchDescription  # 런치 기술 객체
from launch.actions import (  # 런치 액션
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit  # 대기 스크립트 종료 이벤트
from launch.launch_description_sources import PythonLaunchDescriptionSource  # TB4 런치 포함
from launch.substitutions import LaunchConfiguration  # 인자 읽기
from launch_ros.actions import Node  # RViz2 노드
import yaml  # map.yaml 내 image 경로 확인


def _detect_repo_root(anchor_file: str = __file__) -> str:
    """`anchor_file` 상위에서 `ros2_ws/` 또는 `share/trace_bringup` 기준 저장소 루트를 찾는다."""
    directory = os.path.dirname(os.path.abspath(anchor_file))  # 탐색 시작 위치
    while True:  # 상위 폴더로 반복 이동
        if os.path.isdir(os.path.join(directory, 'ros2_ws')):  # 저장소 루트의 표식
            return directory
        parent = os.path.dirname(directory)  # 한 단계 위
        if parent == directory:  # 파일시스템 루트까지 없음
            return os.environ.get('TRACE_ROOT', '')  # 환경 변수로 대체
        directory = parent  # 상위에서 다시 확인


def _resolve_bringup_path(subdir: str, filename: str) -> str:
    """이 런치 파일 위치(`../<subdir>/<filename>`) 기준 기본 파일 경로를 반환한다."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))  # launch/ 폴더
    bringup_dir = os.path.dirname(launch_dir)  # trace_bringup/ 폴더
    return os.path.join(bringup_dir, subdir, filename)  # 대상 경로


def _parse_bool(raw_value: str, default: bool) -> bool:
    """문자열 런치 인자를 bool 값으로 변환한다(오타 시 RuntimeError)."""
    normalized = str(raw_value).strip().lower()  # 공백·대소문자 정리
    if not normalized:  # 빈 값은 기본값
        return default
    if normalized in ('true', '1', 'yes', 'on'):  # 참 표기
        return True
    if normalized in ('false', '0', 'no', 'off'):  # 거짓 표기
        return False
    raise RuntimeError(f'불리언 인자 형식이 올바르지 않습니다: {raw_value!r}')


def _parse_non_negative_float(raw_value: str, name: str) -> float:
    """0 이상의 실수 대기 시간 인자를 파싱한다(음수·형식 오류 시 RuntimeError)."""
    try:  # 실수 변환 시도
        value = float(raw_value)
    except (TypeError, ValueError) as error:  # 숫자가 아닌 입력
        raise RuntimeError(f'{name} 인자는 숫자여야 합니다: {raw_value!r}') from error
    if not math.isfinite(value) or value < 0.0:  # 음수·NaN·무한대 거부
        raise RuntimeError(f'{name} 인자는 0 이상의 유한한 값이어야 합니다: {raw_value!r}')
    return value  # 검증된 시간(초)


def _validate_files(
    map_file: str,
    nav2_file: str,
    rviz_config: str,
    include_rviz: bool,
    wait_script: Optional[str] = None,
) -> None:
    """필수 파일(`map.yaml`, 내부 `image` `.pgm`, `nav2.yaml`, `rviz`, 대기 스크립트) 존재를 검증한다.

    불변조건: 하나라도 없거나 형식이 잘못되면 명확한 한글 메시지와 함께 `RuntimeError`를 발생시킨다.
    """
    if not os.path.isfile(map_file):  # 지도 설정 파일 확인
        raise RuntimeError(f'지도 파일(map_file)이 없습니다: {map_file!r}')
    try:  # 지도 YAML 읽기
        with open(map_file, encoding='utf-8') as stream:
            map_data = yaml.safe_load(stream)
    except (OSError, UnicodeError, yaml.YAMLError) as error:  # 읽기·문법 오류
        raise RuntimeError(f'지도 파일을 읽을 수 없습니다: {map_file!r} ({error})') from error
    image = map_data.get('image') if isinstance(map_data, dict) else None  # 지도 이미지 경로
    if not isinstance(image, str) or not image.strip():  # image 항목 누락
        raise RuntimeError(f'지도 파일에 image 항목이 없습니다: {map_file!r}')
    # 절대 경로면 join이 그대로 유지하고, 상대 경로면 map.yaml 폴더 기준이 된다.
    image_path = os.path.join(os.path.dirname(os.path.abspath(map_file)), image.strip())
    if not os.path.isfile(image_path):  # 지도 이미지 확인
        raise RuntimeError(f'지도 이미지(.pgm)가 없습니다: {image_path!r}')
    if not os.path.isfile(nav2_file):  # Nav2 파라미터 확인
        raise RuntimeError(f'Nav2 설정 파일(nav2_file)이 없습니다: {nav2_file!r}')
    if include_rviz and not os.path.isfile(rviz_config):  # RViz 사용 시에만 확인
        raise RuntimeError(f'RViz 설정 파일(rviz_config)이 없습니다: {rviz_config!r}')
    if wait_script is not None and not os.path.isfile(wait_script):  # 대기 모드에서만 확인
        raise RuntimeError(f'초기 위치 대기 스크립트가 없습니다: {wait_script!r}')


def _build_tb4_include(robot_ns: str, filename: str, extra: dict) -> IncludeLaunchDescription:
    """`turtlebot4_navigation`의 런치 파일 하나를 네임스페이스와 함께 포함한다."""
    ns_clean = robot_ns.strip().strip('/')  # 앞뒤 슬래시 제거
    path = os.path.join(  # TB4 런치 파일 경로
        get_package_share_directory('turtlebot4_navigation'), 'launch', filename)
    return IncludeLaunchDescription(  # 런치 포함 액션
        PythonLaunchDescriptionSource(path),
        launch_arguments={'namespace': f'/{ns_clean}', **extra}.items(),
    )


def _build_localization_include(robot_ns: str, map_file: str):
    """`turtlebot4_navigation/launch/localization.launch.py` 포함 액션을 생성한다."""
    return _build_tb4_include(robot_ns, 'localization.launch.py', {'map': map_file})


def _build_nav2_include(robot_ns: str, nav2_file: str):
    """`turtlebot4_navigation/launch/nav2.launch.py` 포함 액션을 생성한다."""
    return _build_tb4_include(robot_ns, 'nav2.launch.py', {'params_file': nav2_file})


def _build_rviz_node(robot_ns: str, rviz_config: str) -> Node:
    """로봇 네임스페이스별 TopDownOrtho 2D 설정으로 `rviz2` 노드를 생성한다."""
    ns_clean = robot_ns.strip().strip('/')  # 앞뒤 슬래시 제거
    return Node(
        package='rviz2',  # RViz2 패키지
        executable='rviz2',  # 실행 파일
        name='rviz2',  # 노드 이름
        namespace=f'/{ns_clean}',  # 로봇별 네임스페이스
        output='screen',  # 터미널에 로그 표시
        arguments=['-d', rviz_config],  # 2D 지도 설정 로드
        remappings=[  # 로봇별 토픽으로 연결
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/initialpose', 'initialpose'),
            ('/goal_pose', 'goal_pose'),
        ],
    )


def _resolve_wait_script() -> str:
    """`wait_initial_pose.py` 실행 경로를 소스/설치 트리에서 찾아 반환한다."""
    local_path = _resolve_bringup_path('scripts', 'wait_initial_pose.py')  # 소스/share 위치
    if os.path.isfile(local_path):  # 있으면 우선 사용
        return local_path
    try:  # 설치된 lib 폴더 확인
        prefix = get_package_prefix('trace_bringup')
    except PackageNotFoundError:  # 빌드 전이면 소스 경로를 돌려 검증에서 오류 처리
        return local_path
    installed_path = os.path.join(prefix, 'lib', 'trace_bringup', 'wait_initial_pose.py')
    return installed_path if os.path.isfile(installed_path) else local_path  # 찾은 경로 반환


def _launch_setup(context, *args, **kwargs) -> list:
    """인자 검증 후 Localization -> (텀) RViz -> (수동 2D Pose 대기 + 텀) -> Nav2 시퀀스를 반환한다.

    주의:
    - 주행 노드(`trace_navigation_node`)는 절대 포함하지 않는다.
    - `wait_for_initial_pose=True`일 때 `OnProcessExit` 콜백은 `event.returncode == 0`인
      경우에만 `nav2.launch.py`를 반환하고, 비정상/중단 종료(`!= 0`) 시 빈 리스트 `[]`를 반환한다.
    """
    def _read(name: str) -> str:
        """런치 인자를 공백 없는 문자열로 읽는다."""
        return LaunchConfiguration(name).perform(context).strip()

    ns = _read('robot_ns').strip('/')  # 로봇 네임스페이스
    if not ns:  # 빈 네임스페이스는 허용하지 않음
        raise RuntimeError('robot_ns가 비어 있습니다. 예: robot_ns:=robot1')
    map_file = _read('map_file')  # 지도 파일
    nav2_file = _read('nav2_file')  # Nav2 파라미터
    rviz_config = _read('rviz_config')  # RViz 설정
    include_rviz = _parse_bool(_read('include_rviz'), True)  # RViz 실행 여부
    wait_pose = _parse_bool(_read('wait_for_initial_pose'), True)  # 수동 초기 위치 대기 여부
    rviz_delay = _parse_non_negative_float(_read('rviz_delay_sec'), 'rviz_delay_sec')
    post_delay = _parse_non_negative_float(
        _read('post_pose_delay_sec'), 'post_pose_delay_sec')
    fixed_delay = _parse_non_negative_float(
        _read('nav2_fixed_delay_sec'), 'nav2_fixed_delay_sec')

    wait_script = _resolve_wait_script() if wait_pose else None  # 대기 모드에서만 탐색
    _validate_files(map_file, nav2_file, rviz_config, include_rviz, wait_script)  # 필수 파일 확인

    trace_root = context.environment.get('TRACE_ROOT') or _detect_repo_root()  # 저장소 루트
    if trace_root:  # 루트를 아는 경우에만 행동 트리 확인
        with open(nav2_file, encoding='utf-8') as stream:  # Nav2 설정 내용 읽기
            uses_trace_root = 'TRACE_ROOT' in stream.read()
        bt_path = os.path.join(  # 기본 nav2.yaml이 참조하는 행동 트리
            trace_root, 'ros2_ws', 'src', 'trace_bringup', 'config', 'replan_2hz_smooth.xml')
        if uses_trace_root and not os.path.isfile(bt_path):  # 참조하는데 파일이 없음
            raise RuntimeError(f'행동 트리 파일이 없습니다: {bt_path!r} (TRACE_ROOT 확인)')

    actions: List = []  # t=0에 처리할 액션
    if trace_root:  # 빈 값은 설정하지 않음
        actions.append(SetEnvironmentVariable('TRACE_ROOT', trace_root))
    actions.append(LogInfo(msg=f'/{ns} Localization을 시작합니다.'))
    actions.append(_build_localization_include(ns, map_file))  # 위치 추정 먼저 기동

    delayed: List = []  # rviz_delay_sec 뒤에 실행할 액션
    if include_rviz:  # RViz 사용 시
        delayed.append(_build_rviz_node(ns, rviz_config))

    if wait_pose:  # 수동 초기 위치 대기 모드
        wait_proc = ExecuteProcess(  # 대기 스크립트 프로세스
            cmd=[
                sys.executable, wait_script,
                '--robot-ns', ns,
                '--post-pose-delay-sec', str(post_delay),
            ],
            output='screen',
        )

        def _on_wait_exit(event, context):
            """대기 스크립트가 정상 종료한 경우에만 Nav2를 반환한다."""
            if event.returncode != 0:  # 중단·오류면 Nav2 차단
                return []
            return [
                LogInfo(msg=f'/{ns} Nav2를 시작합니다.'),
                _build_nav2_include(ns, nav2_file),
            ]

        actions.append(RegisterEventHandler(  # 프로세스 시작 전에 종료 감시 등록
            OnProcessExit(target_action=wait_proc, on_exit=_on_wait_exit)))
        delayed.append(wait_proc)  # RViz와 같은 시점에 대기 시작

    if delayed:  # 지연 실행할 대상이 있을 때만 타이머 추가
        actions.append(TimerAction(period=rviz_delay, actions=delayed))

    if not wait_pose:  # 고정 지연 모드
        actions.append(TimerAction(
            period=fixed_delay,  # 시작 시점 기준 대기 시간
            actions=[
                LogInfo(msg=f'/{ns} 고정 대기 후 Nav2를 시작합니다.'),
                _build_nav2_include(ns, nav2_file),
            ],
        ))
    return actions  # 주행 노드는 포함하지 않음


def generate_launch_description() -> LaunchDescription:
    """원클릭 브링업 런치 인자 선언과 `_launch_setup` 등록을 반환한다."""
    arguments = (  # (이름, 기본값, 설명)
        ('robot_ns', 'robot1', '로봇 네임스페이스(robot1, robot2)'),
        ('map_file', _resolve_bringup_path('maps', 'map.yaml'), '지도 map.yaml 경로'),
        ('nav2_file', _resolve_bringup_path('config', 'nav2.yaml'), 'Nav2 파라미터 경로'),
        ('rviz_config', _resolve_bringup_path('config', 'nav2_topdown.rviz'), 'RViz 설정 경로'),
        ('rviz_delay_sec', '3.0', 'RViz와 초기 위치 대기를 시작하기까지 시간(초)'),
        ('wait_for_initial_pose', 'true', '2D Pose Estimate 수신 후 Nav2 기동 여부'),
        ('post_pose_delay_sec', '2.5', '초기 위치 수신 후 안정화 시간(초)'),
        ('nav2_fixed_delay_sec', '8.0', '대기 모드를 끈 경우 Nav2 기동 지연(초)'),
        ('include_rviz', 'true', 'RViz2 실행 여부'),
    )
    return LaunchDescription(
        [  # 인자 선언 후 설정 함수 등록
            DeclareLaunchArgument(name, default_value=default, description=description)
            for name, default, description in arguments
        ] + [OpaqueFunction(function=_launch_setup)]
    )
