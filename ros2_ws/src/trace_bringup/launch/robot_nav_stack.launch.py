"""로봇 PC용 내비게이션 스택 원클릭 런치(탐색 노드는 별도 실행).

순서: Localization → RViz·(선택: 자동 언독)·초기 위치 → 정상 종료 시 Nav2.
예: ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1
"""
import math  # 유한값 검사
import os  # 경로·환경 변수
import sys  # 현재 파이썬 경로
from typing import List, Optional  # 타입 힌트

from ament_index_python.packages import (  # 설치 패키지 위치 검색
    get_package_prefix,  # 설치 prefix(`lib/`, `share/` 상위)
    get_package_share_directory,  # `share/<패키지>` 폴더
    PackageNotFoundError,  # 패키지 미설치 예외
)
from launch import LaunchDescription  # 런치가 처리할 액션 목록
from launch.actions import (  # 액션: launch가 방문할 때 실행되는 작업
    DeclareLaunchArgument,  # `이름:=값` 인자 선언
    ExecuteProcess,  # 외부 프로세스
    GroupAction,  # 네임스페이스·리맵 범위 묶음
    IncludeLaunchDescription,  # 다른 런치 포함
    LogInfo,  # 터미널 안내
    OpaqueFunction,  # 실행 시점에 함수 호출
    RegisterEventHandler,  # 이벤트 감시 등록
    SetEnvironmentVariable,  # 후속 프로세스용 환경 변수
    TimerAction,  # 지연 실행
)
from launch.event_handlers import OnProcessExit  # 프로세스 종료 이벤트
from launch.launch_description_sources import PythonLaunchDescriptionSource  # .launch.py 소스
from launch.substitutions import LaunchConfiguration  # 런치 인자 치환 객체
from launch_ros.actions import (  # ROS 전용 액션
    Node,  # 노드 실행(`ExecuteProcess` 하위)
    PushRosNamespace,  # 그룹 내 네임스페이스 적용
    SetRemap,  # 그룹 내 토픽 리맵
)
from launch_ros.descriptions import ParameterFile  # 치환 가능한 파라미터 파일
from nav2_common.launch import RewrittenYaml  # 네임스페이스를 덧붙인 YAML 생성
import yaml  # 지도 YAML 파싱


def _detect_repo_root(anchor_file: str = __file__) -> str:
    """`anchor_file` 상위에서 `ros2_ws/`가 있는 저장소 루트 탐색.

    출력: 절대 경로. 실패 시 환경 변수 `TRACE_ROOT`, 없으면 ''.
    """
    directory = os.path.dirname(os.path.abspath(anchor_file))  # 탐색 시작 폴더
    while True:  # 상위로 반복
        if os.path.isdir(os.path.join(directory, 'ros2_ws')):  # 루트 표식
            return directory  # 가장 가까운 루트
        parent = os.path.dirname(directory)  # 한 단계 위
        if parent == directory:  # `/` 도달
            return os.environ.get('TRACE_ROOT', '')  # 환경 변수 대체
        directory = parent  # 계속 탐색


def _resolve_bringup_path(subdir: str, filename: str) -> str:
    """`launch/` 상위 기준 `<subdir>/<filename>` 절대 경로 조합.

    주의: 소스·share 구조 공용. 존재 확인은 `_validate_files` 담당.
    """
    launch_dir = os.path.dirname(os.path.abspath(__file__))  # 현재 launch/
    bringup_dir = os.path.dirname(launch_dir)  # 패키지 폴더
    return os.path.join(bringup_dir, subdir, filename)  # 대상 경로


def _parse_bool(raw_value: str, default: bool) -> bool:
    """true/1/yes/on, false/0/no/off를 bool로 변환(대소문자 무시).

    입력: 빈 값이면 `default`. 주의: 그 외 표기는 `RuntimeError`.
    """
    normalized = str(raw_value).strip().lower()  # `bool('false')`는 True라 직접 해석
    if not normalized:  # 값 없음
        return default  # 기본값
    if normalized in ('true', '1', 'yes', 'on'):  # 참 표기
        return True  # 활성
    if normalized in ('false', '0', 'no', 'off'):  # 거짓 표기
        return False  # 비활성
    raise RuntimeError(f'불리언 인자 형식이 올바르지 않습니다: {raw_value!r}')  # 오타 차단


def _parse_non_negative_float(raw_value: str, name: str) -> float:
    """0 이상 유한 실수(초) 파싱. `name`: 오류 표시용 인자명.

    주의: 음수·NaN·무한대·비숫자는 `RuntimeError`.
    """
    try:
        value = float(raw_value)  # 'nan', 'inf'도 통과
    except (TypeError, ValueError) as error:  # 타입·형식 오류
        raise RuntimeError(f'{name} 인자는 숫자여야 합니다: {raw_value!r}') from error  # 원인 보존
    if not math.isfinite(value) or value < 0.0:  # 비정상 값 거부
        raise RuntimeError(f'{name} 인자는 0 이상의 유한한 값이어야 합니다: {raw_value!r}')  # 중단
    return value  # 검증된 초


def _validate_files(
    map_file: str,  # 지도 YAML
    nav2_file: str,  # Nav2 파라미터
    rviz_config: str,  # RViz 설정
    include_rviz: bool,  # RViz 검사 여부
    wait_script: Optional[str] = None,  # None이면 검사 생략
) -> None:
    """프로세스 기동 전 필수 파일 확인(반쪽 기동 방지).

    주의: 누락·지도 YAML 오류는 `RuntimeError`. 나머지는 존재만 확인.
    """
    if not os.path.isfile(map_file):  # 지도 설정 누락
        raise RuntimeError(f'지도 파일(map_file)이 없습니다: {map_file!r}')  # 경로 표시
    try:
        with open(map_file, encoding='utf-8') as stream:  # 자동 닫기
            map_data = yaml.safe_load(stream)  # 임의 객체 생성 차단
    except (OSError, UnicodeError, yaml.YAMLError) as error:  # 권한·인코딩·문법
        raise RuntimeError(f'지도 파일을 읽을 수 없습니다: {map_file!r} ({error})') from error  # 변환
    image = map_data.get('image') if isinstance(map_data, dict) else None  # 빈 파일·목록 대비
    if not isinstance(image, str) or not image.strip():  # 이미지 항목 확인
        raise RuntimeError(f'지도 파일에 image 항목이 없습니다: {map_file!r}')  # 형식 오류
    # 상대 image 경로는 지도 YAML 폴더 기준, 절대 경로는 그대로
    image_path = os.path.join(os.path.dirname(os.path.abspath(map_file)), image.strip())  # 지도 이미지 절대 경로
    if not os.path.isfile(image_path):  # 지도 이미지 누락
        raise RuntimeError(f'지도 이미지(.pgm)가 없습니다: {image_path!r}')  # 이미지 경로
    if not os.path.isfile(nav2_file):  # Nav2 설정 누락
        raise RuntimeError(f'Nav2 설정 파일(nav2_file)이 없습니다: {nav2_file!r}')  # 인자명 표시
    if include_rviz and not os.path.isfile(rviz_config):  # 사용할 때만
        raise RuntimeError(f'RViz 설정 파일(rviz_config)이 없습니다: {rviz_config!r}')  # RViz 오류
    if wait_script is not None and not os.path.isfile(wait_script):  # 대기 모드만
        raise RuntimeError(f'초기 위치 대기 스크립트가 없습니다: {wait_script!r}')  # 스크립트 오류


def _build_localization_include(robot_ns: str, map_file: str) -> GroupAction:
    """단일 컨테이너에 Localization을 올리는 액션 묶음. 입력: 네임스페이스, 검증된 지도 경로.

    주의: `map_server`·`amcl`·lifecycle manager를 별도 프로세스로 띄우면 discovery server
    동시 연결로 `Configuring map_server`가 실패해 `component_container_isolated` 하나로 합성.
    파라미터는 `turtlebot4_navigation`의 `localization.yaml` 사용.
    """
    ns_clean = robot_ns.strip().strip('/')  # 이름 정리
    ns_slash = f'/{ns_clean}'  # 절대 네임스페이스
    loc_params = os.path.join(  # TB4 위치 추정 설정 경로
        get_package_share_directory('turtlebot4_navigation'), 'config', 'localization.yaml')  # TB4 기본값
    loc_launch = os.path.join(  # Nav2 위치 추정 런치 경로
        get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')  # 합성 지원 런치
    configured_params = ParameterFile(  # 컨테이너 파라미터
        RewrittenYaml(  # 최상위 키를 `/<ns>` 아래로 이동
            source_file=loc_params,  # 원본 설정
            root_key=ns_slash,  # 합성 노드 이름과 일치
            param_rewrites={'autostart': 'true'},  # 기존 `autostart` 키 덮어쓰기
            convert_types=True),  # 문자열 → 숫자·불리언
        allow_substs=True)  # `$(env ...)` 치환 허용
    return GroupAction([  # 네임스페이스를 그룹 안으로 한정
        PushRosNamespace(ns_clean),  # 컨테이너를 `/<ns>` 아래 배치
        Node(  # 합성 노드를 담는 컨테이너
            name='localization_container',  # `container_name`과 일치해야 함
            package='rclcpp_components',  # 소속 패키지
            executable='component_container_isolated',  # 컴포넌트별 전용 executor
            parameters=[configured_params],  # 합성 노드에도 전달
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],  # TF 네임스페이스 적용
            output='screen',  # 터미널 출력
        ),
        IncludeLaunchDescription(  # 컨테이너에 서버 적재
            PythonLaunchDescriptionSource(loc_launch),  # 파이썬 형식 지정
            launch_arguments={  # 위치 추정 런치 인자
                'namespace': ns_slash,  # 대상 로봇
                'map': map_file,  # 검증된 지도
                'use_sim_time': 'false',  # 실물 시계
                'use_composition': 'True',  # 컨테이너 합성
                'container_name': 'localization_container',  # 적재 대상
                'params_file': loc_params,  # 위치 추정 설정
            }.items(),  # (이름, 값) 쌍
        ),
    ])


def _build_nav2_include(robot_ns: str, nav2_file: str) -> GroupAction:
    """단일 컨테이너에 Nav2를 올리는 액션 묶음. 입력: 네임스페이스, Nav2 파라미터 경로.

    주의: 서버를 별도 프로세스로 띄우면 discovery server 응답 타임아웃이 발생해
    `component_container_isolated` 하나로 합성. 기동 시점은 `_launch_setup` 담당.
    """
    ns_clean = robot_ns.strip().strip('/')  # 이름 정리
    ns_slash = f'/{ns_clean}'  # 절대 네임스페이스
    nav2_launch = os.path.join(  # Nav2 런치 경로
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')  # share 아래
    configured_params = ParameterFile(  # `bringup_launch.py`와 같은 컨테이너 파라미터
        RewrittenYaml(  # 최상위 키를 `/<ns>` 아래로 이동
            source_file=nav2_file,  # 원본 설정
            root_key=ns_slash,  # costmap 등 내부 노드 이름과 일치
            param_rewrites={'autostart': 'true'},  # 기존 `autostart` 키 덮어쓰기
            convert_types=True),  # 문자열 → 숫자·불리언
        allow_substs=True)  # `$(env ...)` 치환 허용
    return GroupAction([  # 네임스페이스·리맵을 그룹 안으로 한정
        PushRosNamespace(ns_clean),  # 컨테이너를 `/<ns>` 아래 배치
        SetRemap(f'{ns_slash}/global_costmap/scan', f'{ns_slash}/scan'),  # 전역 costmap 스캔
        SetRemap(f'{ns_slash}/local_costmap/scan', f'{ns_slash}/scan'),  # 지역 costmap 스캔
        Node(  # 합성 노드를 담는 컨테이너
            name='nav2_container',  # `container_name`과 일치해야 함
            package='rclcpp_components',  # 소속 패키지
            executable='component_container_isolated',  # 컴포넌트별 전용 executor
            parameters=[configured_params],  # costmap 등 내부 노드에도 전달
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],  # TF 네임스페이스 적용
            output='screen',  # 터미널 출력
        ),
        IncludeLaunchDescription(  # 컨테이너에 서버 적재
            PythonLaunchDescriptionSource(nav2_launch),  # 파이썬 형식 지정
            launch_arguments={  # Nav2 런치 인자
                'namespace': ns_slash,  # 대상 로봇
                'use_sim_time': 'false',  # 실물 시계
                'use_composition': 'True',  # 컨테이너 합성
                'container_name': 'nav2_container',  # 적재 대상
                'params_file': nav2_file,  # 주행 설정
            }.items(),  # (이름, 값) 쌍
        ),
    ])


def _build_rviz_node(robot_ns: str, rviz_config: str) -> Node:
    """로봇 네임스페이스에 연결한 TopDownOrtho 2D `rviz2` 노드 생성."""
    ns_clean = robot_ns.strip().strip('/')  # 로봇 이름
    return Node(  # RViz2 실행 액션
        package='rviz2',  # 소속 패키지
        executable='rviz2',  # 실행 파일
        name='rviz2',  # 노드 이름
        namespace=f'/{ns_clean}',  # 상대 이름의 접두사
        output='screen',  # 터미널 출력
        arguments=['-d', rviz_config],  # 설정 로드
        remappings=[  # 절대→상대 변환으로 네임스페이스 적용
            ('/tf', 'tf'),  # 동적 TF → `/<ns>/tf`
            ('/tf_static', 'tf_static'),  # 정적 TF
            ('/initialpose', 'initialpose'),  # 2D Pose Estimate
            ('/goal_pose', 'goal_pose'),  # 목표 자세
        ],
    )


def _resolve_wait_script() -> str:
    """`wait_initial_pose.py` 경로 탐색(소스/share → 설치 `lib`).

    주의: 없어도 소스 기준 경로 반환, 오류는 `_validate_files`가 발생.
    """
    local_path = _resolve_bringup_path('scripts', 'wait_initial_pose.py')  # 1순위
    if os.path.isfile(local_path):  # 존재 시
        return local_path  # 즉시 사용
    try:
        prefix = get_package_prefix('trace_bringup')  # 2순위 설치 위치
    except PackageNotFoundError:  # 빌드·source 전
        return local_path  # 검증 단계로 위임
    installed_path = os.path.join(prefix, 'lib', 'trace_bringup', 'wait_initial_pose.py')  # 실행용
    return installed_path if os.path.isfile(installed_path) else local_path  # 설치본 우선


def _launch_setup(context, *args, **kwargs) -> list:
    """인자 검증 후 Localization → RViz·초기 위치 대기 → Nav2 액션 구성.

    입력: `context`(LaunchContext). 출력: 액션 목록. 주의: 오류는 `RuntimeError`.
    """
    def _read(name: str) -> str:
        """런치 인자 `name`의 실제 값 반환(공백 제거)."""
        return LaunchConfiguration(name).perform(context).strip()  # 실행 중에만 평가 가능

    ns = _read('robot_ns').strip('/')  # 로봇 네임스페이스
    if not ns:  # 빈 값 금지
        raise RuntimeError('robot_ns가 비어 있습니다. 예: robot_ns:=robot1')  # 예시 안내
    map_file = _read('map_file')  # 지도
    nav2_file = _read('nav2_file')  # 주행 설정
    rviz_config = _read('rviz_config')  # 화면 설정
    include_rviz = _parse_bool(_read('include_rviz'), True)  # RViz 사용
    wait_pose = _parse_bool(_read('wait_for_initial_pose'), True)  # 수동 초기 위치 모드
    rviz_delay = _parse_non_negative_float(_read('rviz_delay_sec'), 'rviz_delay_sec')  # RViz 지연
    post_delay = _parse_non_negative_float(  # 수신 후 안정화
        _read('post_pose_delay_sec'), 'post_pose_delay_sec')  # 초 단위
    fixed_delay = _parse_non_negative_float(  # 고정 모드 Nav2 지연
        _read('nav2_fixed_delay_sec'), 'nav2_fixed_delay_sec')  # 기본 8초

    auto_undock = _parse_bool(_read('auto_undock'), False)  # 자동 언독
    auto_pose = _parse_bool(_read('auto_initial_pose'), False)  # 초기 위치 자동 발행
    zones_file = _read('zones_file')  # 좌표 YAML
    pose_values = [_read(f'initial_pose_{key}') for key in ('x', 'y', 'yaw')]  # 직접 지정 좌표
    explicit_pose = all(pose_values)  # 3개 모두 지정
    if any(pose_values) and not explicit_pose:  # 부분 지정
        raise RuntimeError('initial_pose_x/y/yaw는 모두 함께 지정해야 합니다.')  # 중단
    if explicit_pose:  # 숫자·유한값 확인
        try:  # 변환 시도
            finite = all(math.isfinite(float(value)) for value in pose_values)  # NaN·inf 검사
        except ValueError:  # 비숫자
            finite = False  # 거부 대상
        if not finite:  # 비정상 값
            raise RuntimeError(f'initial_pose_x/y/yaw는 유한한 숫자여야 합니다: {pose_values!r}')  # 중단
    if auto_pose and not explicit_pose and not os.path.isfile(zones_file):  # YAML 사용 시
        raise RuntimeError(f'구역 파일(zones_file)이 없습니다: {zones_file!r}')  # 중단
    run_wait = wait_pose or auto_undock or auto_pose  # 헬퍼 실행 여부

    wait_script = _resolve_wait_script() if run_wait else None  # 필요할 때만 탐색
    _validate_files(map_file, nav2_file, rviz_config, include_rviz, wait_script)  # 사전 검증

    trace_root = context.environment.get('TRACE_ROOT') or _detect_repo_root()  # 환경 우선
    if trace_root:  # 루트 확보 시
        with open(nav2_file, encoding='utf-8') as stream:  # Nav2 설정 열기
            uses_trace_root = 'TRACE_ROOT' in stream.read()  # 참조 여부(문자열 검색)
        bt_path = os.path.join(  # 행동 트리 경로
            trace_root, 'ros2_ws', 'src', 'trace_bringup', 'config', 'replan_2hz_smooth.xml')  # XML
        if uses_trace_root and not os.path.isfile(bt_path):  # 참조 대상 누락
            raise RuntimeError(f'행동 트리 파일이 없습니다: {bt_path!r} (TRACE_ROOT 확인)')  # 중단

    actions: List = []  # 즉시 처리 액션(앞 액션 종료를 기다리지 않음)
    if trace_root:  # 빈 값 제외
        actions.append(SetEnvironmentVariable('TRACE_ROOT', trace_root))  # 상속 위해 맨 앞
    actions.append(LogInfo(msg=f'/{ns} Localization을 시작합니다.'))  # 시작 안내
    actions.append(_build_localization_include(ns, map_file))  # 위치 추정 선기동

    delayed: List = []  # 지연 액션
    if include_rviz:  # 화면 사용
        delayed.append(_build_rviz_node(ns, rviz_config))  # RViz 예약

    if run_wait:  # 수동 대기 또는 자동 기능
        command = [  # 인자 단위 목록(셸 미경유)
            sys.executable, wait_script,  # 동일 파이썬 사용
            '--robot-ns', ns,  # 대상 로봇
            '--post-pose-delay-sec', str(post_delay),  # 문자열 필수
        ]
        if auto_undock:  # 언독 요청
            command.append('--auto-undock')  # 언독 플래그
        if auto_pose:  # 자동 발행 요청
            command += ['--auto-initial-pose', '--zones-file', zones_file]  # 좌표 파일 전달
            command += ['--map-file', map_file]  # 스캔 정합용 지도 전달
            if explicit_pose:  # `=` 형식은 음수·지수 표기도 값으로 해석
                command += [  # 직접 좌표
                    f'--initial-{key}={value}'  # 인자 조립
                    for key, value in zip(('x', 'y', 'yaw'), pose_values)  # 축별 순회
                ]
        wait_proc = ExecuteProcess(  # 대기 프로세스
            cmd=command,  # 구성한 명령
            output='screen',  # 안내 표시
        )

        def _on_wait_exit(event, context):
            """대기 종료 처리. 0이면 Nav2 액션, 아니면 [] 반환.

            주의: 실패도 호출됨(중단 130, 시그널 강제 종료는 음수).
            """
            if event.returncode != 0:  # 종료 코드 가드
                return []  # Ctrl+C 시 Nav2 차단
            return [  # 성공 후속 액션
                LogInfo(msg=f'/{ns} Nav2를 시작합니다.'),  # 기동 안내
                _build_nav2_include(ns, nav2_file),  # 주행 스택
            ]

        actions.append(RegisterEventHandler(  # 프로세스 시작 전에 감시 등록
            OnProcessExit(target_action=wait_proc, on_exit=_on_wait_exit)))  # 대상·콜백
        delayed.append(wait_proc)  # RViz와 동시 시작

    if delayed:  # 지연 대상 존재
        actions.append(TimerAction(period=rviz_delay, actions=delayed))  # 비차단 타이머(초)

    if not run_wait:  # 수신 확인 없는 고정 모드
        actions.append(TimerAction(  # 시간 기반 기동
            period=fixed_delay,  # launch 시작 기준(rviz_delay와 비합산)
            actions=[  # 만료 시 실행
                LogInfo(msg=f'/{ns} 고정 대기 후 Nav2를 시작합니다.'),  # 모드 안내
                _build_nav2_include(ns, nav2_file),  # Nav2 포함
            ],
        ))
    return actions  # launch에 전달


def generate_launch_description() -> LaunchDescription:
    """인자 선언과 `_launch_setup` 등록.

    주의: 함수명은 `ros2 launch` 규약.
    """
    arguments = (  # (이름, 기본 문자열, 설명)
        ('robot_ns', 'robot1', '로봇 네임스페이스(robot1, robot2)'),  # 대상
        ('map_file', _resolve_bringup_path('maps', 'map.yaml'), '지도 map.yaml 경로'),  # 지도
        ('nav2_file', _resolve_bringup_path('config', 'nav2.yaml'), 'Nav2 파라미터 경로'),  # 주행
        ('rviz_config', _resolve_bringup_path('config', 'nav2_topdown.rviz'), 'RViz 설정 경로'),  # 뷰
        ('rviz_delay_sec', '3.0', 'RViz와 초기 위치 대기를 시작하기까지 시간(초)'),  # 시작 지연
        ('wait_for_initial_pose', 'true', '2D Pose Estimate 수신 후 Nav2 기동 여부'),  # 모드
        ('post_pose_delay_sec', '2.5', '초기 위치 수신 후 안정화 시간(초)'),  # 안정화
        ('nav2_fixed_delay_sec', '8.0', '대기 모드를 끈 경우 Nav2 기동 지연(초)'),  # 고정 지연
        ('include_rviz', 'true', 'RViz2 실행 여부'),  # 화면
        ('auto_undock', 'false', '자동 언독과 LiDAR 확인 여부'),  # 언독
        ('auto_initial_pose', 'false', '초기 위치 자동 발행 여부'),  # 자동 위치
        ('zones_file', _resolve_bringup_path('config', 'zones.yaml'), '초기 좌표 YAML 경로'),  # 좌표
        ('initial_pose_x', '', '초기 x(m), x/y/yaw 함께 지정'),  # 직접 x
        ('initial_pose_y', '', '초기 y(m)'),  # 직접 y
        ('initial_pose_yaw', '', '초기 yaw(rad)'),  # 직접 yaw
    )
    return LaunchDescription(  # 목록 순서대로 처리
        [  # 인자 선언부
            DeclareLaunchArgument(name, default_value=default, description=description)  # 선언
            for name, default, description in arguments  # `--show-args`에 노출
        ] + [OpaqueFunction(function=_launch_setup)]  # 선언 뒤라야 값 읽기 가능
    )
