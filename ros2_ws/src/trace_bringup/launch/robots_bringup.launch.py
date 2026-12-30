"""TRACE 파트 1 분산 주행 제어 노드(`trace_navigation_node`) 실행 런치 파일.

지원 실행 방식:
    # PC A (/robot1, 전역 /navigation/validate_path 활성)
    ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py \
        mode:=single robot_ns:=robot1

    # PC B (/robot2, 전역 /navigation/validate_path 비활성 대기)
    ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py \
        mode:=single robot_ns:=robot2

    # 개발/통합 테스트용 2대 동시 실행 (/robot1 + /robot2)
    ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py \
        mode:=dual

특징:
- `trace_bringup`이 ROS 2 패키지로 빌드되지 않은 상태에서도 `__file__` 기준 상대 경로로
  `../config/zones.yaml` 및 `../config/trace_params.yaml`을 자동 탐색한다.
- `trace_params.yaml`에 `/**` 와일드카드가 없어 네임스페이스 노드(`/robot1/...`)가
  파라미터를 놓치는 문제를 피하려고, YAML에서 `trace_navigation_node.ros__parameters`를
  직접 읽어 dict로 주입한 뒤 런치 인자로 덮어쓴다.
"""
import os
from typing import Dict, List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _detect_repo_root(anchor_file: str = __file__) -> str:
    """`anchor_file` 상위 경로에서 `ros2_ws/`를 포함한 저장소 루트 절대 경로를 반환한다.

    찾지 못하면 빈 문자열을 반환한다.
    """
    directory = os.path.dirname(os.path.abspath(anchor_file))  # 탐색 시작 위치
    while True:
        if os.path.isdir(os.path.join(directory, 'ros2_ws')):  # 저장소 루트의 표식
            return directory
        parent = os.path.dirname(directory)  # 한 단계 위
        if parent == directory:  # 파일시스템 루트까지 없음
            return ''
        directory = parent


def _resolve_bringup_path(subdir: str, filename: str) -> str:
    """이 런치 파일 위치(`../<subdir>/<filename>`) 기준 기본 파일 경로를 반환한다."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    bringup_dir = os.path.dirname(launch_dir)
    return os.path.join(bringup_dir, subdir, filename)


def _resolve_bringup_config_path(filename: str) -> str:
    """이 런치 파일 위치(`../config/<filename>`) 기준 기본 설정 파일 경로를 반환한다."""
    return _resolve_bringup_path('config', filename)


def _build_tb4_includes(
    robot_ns: str,
    include_localization: bool,
    include_nav2: bool,
    map_file: str,
    nav2_file: str,
) -> List[IncludeLaunchDescription]:
    """선택 시 `turtlebot4_navigation`의 `localization.launch.py`/`nav2.launch.py` 포함 액션을 생성한다.

    불변조건:
    - `include_localization`과 `include_nav2`가 모두 False이면 `get_package_share_directory`를 호출하지 않는다.
    - 둘 중 하나라도 True이면 `turtlebot4_navigation` share 경로를 찾아 해당 런치를 `namespace:=/<ns>`로 포함한다.
    - `map_file`/`nav2_file`은 `map:=<map_file>`, `params_file:=<nav2_file>` 인자로 넘긴다.
    """
    if not (include_localization or include_nav2):  # 둘 다 꺼지면 TB4 패키지를 찾지 않음
        return []
    ns_clean = robot_ns.strip().strip('/')  # 앞뒤 슬래시 정리
    launch_dir = os.path.join(  # TB4 내비게이션 런치 폴더
        get_package_share_directory('turtlebot4_navigation'), 'launch')
    selected = (  # (사용 여부, 런치 파일, 추가 인자) - 위치 추정을 먼저 포함
        (include_localization, 'localization.launch.py', {'map': map_file}),
        (include_nav2, 'nav2.launch.py', {'params_file': nav2_file}),
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, filename)),
            launch_arguments={'namespace': f'/{ns_clean}', **extra}.items(),
        )
        for enabled, filename, extra in selected
        if enabled
    ]


def _build_rviz_node(robot_ns: str, rviz_config: str) -> Node:
    """로봇 네임스페이스별 TopDownOrtho 2D 지도 설정으로 `rviz2` 노드를 생성한다.

    입력: 로봇 네임스페이스(`robot_ns`), RViz 설정 파일 절대 경로(`rviz_config`)
    출력: `/tf`, `/tf_static`, `/initialpose`, `/goal_pose`가 리매핑된 `Node`
    """
    ns_clean = robot_ns.strip().strip('/')  # 앞뒤 슬래시 제거
    return Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=f'/{ns_clean}',
        output='screen',
        arguments=['-d', rviz_config],  # TopDownOrtho 2D 지도 기본 설정 로드
        remappings=[  # 네임스페이스별 토픽으로 격리 연결
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/initialpose', 'initialpose'),
            ('/goal_pose', 'goal_pose'),
        ],
    )


def _parse_bool(raw_value: str, default: bool) -> bool:
    """문자열 런치 인자를 bool 값으로 변환한다(비어 있으면 기본값 반환)."""
    normalized = str(raw_value).strip().lower()
    if not normalized:
        return default
    if normalized in ('true', '1', 'yes', 'on'):
        return True
    if normalized in ('false', '0', 'no', 'off'):
        return False
    raise ValueError(f'불리언 인자 형식이 올바르지 않습니다: {raw_value!r}')


def _load_nav_params_from_yaml(params_file: str) -> Dict[str, object]:
    """`trace_params.yaml`에서 `trace_navigation_node.ros__parameters` dict를 읽는다.

    파일이 없거나 키가 비어 있으면 빈 dict를 반환해 노드 내부 기본값을 사용하게 한다.
    """
    if not params_file or not os.path.isfile(params_file):
        return {}
    with open(params_file, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    section = data.get('trace_navigation_node', {}) or {}
    params = section.get('ros__parameters', {}) or {}
    return dict(params)


def _build_node_for_robot(
    robot_ns: str,
    enable_validator: bool,
    zones_file: str,
    base_params: Dict[str, object],
    override_params: Dict[str, object],
) -> Node:
    """단일 로봇 네임스페이스용 `trace_navigation_node` 액션을 생성한다."""
    # 네임스페이스 문자열 앞뒤 슬래시를 정리해 일관된 `/robotX` 형태를 만든다.
    ns_clean = robot_ns.strip().strip('/')
    if not ns_clean:
        raise ValueError('robot_ns가 비어 있습니다.')

    # YAML 기본값 위에 런치 인자 값을 정확한 파이썬 타입으로 덮어쓴다.
    node_params = dict(base_params)
    node_params.update(override_params)
    node_params['robot_id'] = ns_clean
    node_params['enable_path_validator'] = bool(enable_validator)
    if zones_file:
        node_params['zones_file'] = zones_file

    return Node(
        package='trace_navigation',
        executable='navigation_node',
        name='trace_navigation_node',
        namespace=f'/{ns_clean}',
        output='screen',
        # 실물 로봇은 네임스페이스별 `/robotX/tf`, `/robotX/tf_static`을 사용한다.
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
        parameters=[node_params],
    )


def _launch_setup(context, *args, **kwargs) -> list:
    """런치 인자를 평가해 `TRACE_ROOT` 설정, 선택 TB4 런치, 단일(`single`)/2대(`dual`) 주행 노드를 반환한다."""
    # 실행 모드 및 네임스페이스 인자를 문자열로 읽는다.
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    robot_ns = LaunchConfiguration('robot_ns').perform(context).strip().strip('/')
    validator_arg = (
        LaunchConfiguration('enable_path_validator').perform(context).strip().lower()
    )
    zones_file = LaunchConfiguration('zones_file').perform(context).strip()
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    map_file = LaunchConfiguration('map_file').perform(context).strip()
    nav2_file = LaunchConfiguration('nav2_file').perform(context).strip()
    include_loc = _parse_bool(LaunchConfiguration('include_localization').perform(context), False)
    include_nav2 = _parse_bool(LaunchConfiguration('include_nav2').perform(context), False)
    include_rviz = _parse_bool(LaunchConfiguration('include_rviz').perform(context), False)
    rviz_config = LaunchConfiguration('rviz_config').perform(context).strip()
    retry_limit_raw = LaunchConfiguration('nav_retry_limit').perform(context).strip()
    retry_wait_raw = LaunchConfiguration('nav_retry_wait_sec').perform(context).strip()
    dwell_raw = LaunchConfiguration('waypoint_dwell_sec').perform(context).strip()
    scan_raw = LaunchConfiguration('enable_waypoint_scan').perform(context).strip()
    verify_stop_raw = LaunchConfiguration('verify_odom_stop').perform(context).strip()

    # YAML에서 기본 파라미터를 먼저 불러온다.
    base_params = _load_nav_params_from_yaml(params_file)

    # 런치 인자로 명시된 값만 정확한 타입(int/float/bool)으로 오버라이드한다.
    overrides: Dict[str, object] = {}
    if retry_limit_raw:
        overrides['nav_retry_limit'] = int(retry_limit_raw)
    elif 'nav_retry_limit' not in base_params:
        overrides['nav_retry_limit'] = 3

    if retry_wait_raw:
        overrides['nav_retry_wait_sec'] = float(retry_wait_raw)
    elif 'nav_retry_wait_sec' not in base_params:
        overrides['nav_retry_wait_sec'] = 2.0

    overrides['waypoint_dwell_sec'] = float(dwell_raw) if dwell_raw else 2.0
    overrides['enable_waypoint_scan'] = _parse_bool(scan_raw, True)  # 기본 360도 회전 스캔 활성화
    overrides['verify_odom_stop'] = _parse_bool(verify_stop_raw, True)

    # 실행 모드에 따라 대상 로봇 목록을 정한다.
    if mode == 'dual':
        target_robots = ['robot1', 'robot2']
    elif mode == 'single':
        target_robots = [robot_ns or 'robot1']
    else:
        raise ValueError(f"mode는 'single' 또는 'dual'이어야 합니다: {mode!r}")

    nodes: List[Node] = []
    for ns in target_robots:
        # 'auto'일 때는 robot1 인스턴스에만 전역 /navigation/validate_path를 노출한다.
        if validator_arg in ('', 'auto'):
            enable_validator = (ns == 'robot1')
        else:
            # dual 모드에서 명시적으로 true를 주더라도 중복 노출을 막기 위해 경고 대신 지정값을 따른다.
            enable_validator = _parse_bool(validator_arg, ns == 'robot1')
        nodes.append(
            _build_node_for_robot(
                robot_ns=ns,
                enable_validator=enable_validator,
                zones_file=zones_file,
                base_params=base_params,
                override_params=overrides,
            )
        )

    actions: list = []  # 환경 변수 -> TB4 런치 -> 주행 노드 순서
    if not context.environment.get('TRACE_ROOT'):  # 사용자가 지정한 값은 유지
        trace_root = _detect_repo_root()  # 런치 파일 위치에서 탐색
        if trace_root:  # 못 찾으면 빈 값을 설정하지 않음
            actions.append(SetEnvironmentVariable('TRACE_ROOT', trace_root))
    for ns in target_robots:  # 선택한 경우에만 로봇별 TB4 런치 추가
        actions += _build_tb4_includes(ns, include_loc, include_nav2, map_file, nav2_file)
    rviz_nodes = (  # 선택한 경우에만 로봇별 TopDownOrtho RViz2 실행
        [_build_rviz_node(ns, rviz_config) for ns in target_robots]
        if include_rviz
        else []
    )
    return actions + nodes + rviz_nodes


def generate_launch_description() -> LaunchDescription:
    """런치 인자 선언과 `OpaqueFunction` 기반 노드 생성기를 반환한다."""
    # 기본 설정·지도 파일 경로는 런치 파일 상대 위치(../config/, ../maps/)를 사용한다.
    default_zones = _resolve_bringup_config_path('zones.yaml')
    default_params = _resolve_bringup_config_path('trace_params.yaml')
    default_map = _resolve_bringup_path('maps', 'map.yaml')
    default_nav2 = _resolve_bringup_config_path('nav2.yaml')
    default_rviz = _resolve_bringup_config_path('nav2_topdown.rviz')
    default_trace_root = os.environ.get('TRACE_ROOT') or _detect_repo_root()

    return LaunchDescription([
        SetEnvironmentVariable('TRACE_ROOT', default_trace_root),
        DeclareLaunchArgument(
            'mode',
            default_value='single',
            description="실행 모드: 'single'(한 대) 또는 'dual'(robot1+robot2 동시 기동)",
        ),
        DeclareLaunchArgument(
            'robot_ns',
            default_value='robot1',
            description="mode:=single일 때 사용할 로봇 네임스페이스(예: robot1, robot2)",
        ),
        DeclareLaunchArgument(
            'enable_path_validator',
            default_value='auto',
            description="전역 /navigation/validate_path 노출 여부: 'auto'(robot1만 true) | 'true' | 'false'",
        ),
        DeclareLaunchArgument(
            'include_localization',
            default_value='false',
            description="true면 turtlebot4_navigation/localization.launch.py를 함께 기동(기본 false)",
        ),
        DeclareLaunchArgument(
            'include_nav2',
            default_value='false',
            description="true면 turtlebot4_navigation/nav2.launch.py를 함께 기동(기본 false)",
        ),
        DeclareLaunchArgument(
            'map_file',
            default_value=default_map,
            description='SLAM 지도 map.yaml 절대 경로',
        ),
        DeclareLaunchArgument(
            'nav2_file',
            default_value=default_nav2,
            description='Nav2 파라미터 nav2.yaml 절대 경로',
        ),
        DeclareLaunchArgument(
            'include_rviz',
            default_value='false',
            description='true면 TopDownOrtho 2D 지도 설정의 rviz2를 함께 기동(기본 false)',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='RViz2 기본 설정 파일 절대 경로(기본 nav2_topdown.rviz)',
        ),
        DeclareLaunchArgument(
            'zones_file',
            default_value=default_zones,
            description='zones.yaml 절대 경로',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='trace_params.yaml 절대 경로',
        ),
        DeclareLaunchArgument(
            'nav_retry_limit',
            default_value='',
            description='ABORTED 재시도 횟수(비어 있으면 trace_params.yaml 값 또는 3)',
        ),
        DeclareLaunchArgument(
            'nav_retry_wait_sec',
            default_value='',
            description='재시도 전 대기 시간(초, 비어 있으면 trace_params.yaml 값 또는 2.0)',
        ),
        DeclareLaunchArgument(
            'waypoint_dwell_sec',
            default_value='2.0',
            description='웨이포인트 도착 후 정지 관찰 시간(초)',
        ),
        DeclareLaunchArgument(
            'enable_waypoint_scan',
            default_value='true',
            description='웨이포인트 도착 후 단계별 회전 스캔 활성화 여부(기본 true)',
        ),
        DeclareLaunchArgument(
            'verify_odom_stop',
            default_value='true',
            description='취소 시 odom 속도 0 수렴까지 정지 확인 여부(기본 true)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
