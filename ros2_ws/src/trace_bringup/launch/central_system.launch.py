"""관제 노드와 시험용 가짜 노드를 명령 하나로 켜는 launch 파일이다.

기본값은 모두 꺼짐이며 옵션으로 켤 노드를 고른다.
"""

import os  # 파일 경로와 실행 권한을 확인한다.

from ament_index_python.packages import (  # 설치된 ROS 패키지의 위치를 찾는다.
    PackageNotFoundError,  # 패키지가 없을 때 나는 오류다.
    get_package_prefix,  # 실행 파일이 있는 설치 위치를 구한다.
    get_package_share_directory,  # 설정 파일이 있는 위치를 구한다.
)
from launch import LaunchDescription  # launch가 실행할 내용을 담는다.
from launch.actions import DeclareLaunchArgument  # 명령행 옵션을 선언한다.
from launch.actions import LogInfo  # 화면에 안내를 출력한다.
from launch.actions import OpaqueFunction  # 옵션 값을 읽은 뒤 Python 함수를 실행한다.
from launch.actions import Shutdown  # launch 전체를 끝낸다.
from launch.substitutions import LaunchConfiguration  # 옵션 값을 가져온다.
from launch_ros.actions import Node  # ROS 노드를 켠다.

# 옵션마다 켤 노드를 모은 표다. 패키지나 실행 파일 이름이 바뀌면 여기만 고친다.
# 노드 이름은 설계 문서 기준이며, coordinator_node·perception_node는 각 패키지 setup.py와 일치 확정됐다.
CENTRAL_NODES = {
    # 관제: 미션 진행과 두 로봇의 역할을 관리한다.
    'use_coordinator': {
        'package': 'trace_coordinator',  # 패키지 이름
        'executable': 'coordinator_node',  # trace_coordinator/setup.py 확정 진입점
        'name': 'trace_coordinator_node',  # 노드 이름
    },
    # 비전: 물품을 찾는다. 별도 PC에서 켤 수 있다.
    'use_perception': {
        'package': 'trace_perception',  # 패키지 이름
        'executable': 'perception_node',  # trace_perception/setup.py 확정 진입점
        'name': 'trace_perception_node',  # 노드 이름
    },
    # Monitor: 통신과 센서 상태를 감시하는 선택 기능이다.
    'use_health_monitor': {
        'package': 'trace_monitor',  # 패키지 이름
        'executable': 'health_monitor_node',  # trace_monitor 미구현 골격(제안 이름)
        'name': 'trace_health_monitor_node',  # 노드 이름
    },
}

# 옵션마다 로봇별로 하나씩 켤 시험용 가짜 노드를 모은 표다.
FAKE_NODES = {
    # 가짜 주행: 실제 로봇 없이 위치와 경로 결과를 보낸다.
    'use_fake_navigation': {
        'package': 'trace_fakes',  # 패키지 이름
        'executable': 'fake_navigation_node',  # 실행 파일 이름
        'name': 'fake_navigation_node',  # 실제 노드와 구분되는 이름
    },
    # 가짜 비전: 카메라 없이 후보와 상태를 보낸다.
    'use_fake_perception': {
        'package': 'trace_fakes',  # 패키지 이름
        'executable': 'fake_perception_node',  # 실행 파일 이름
        'name': 'fake_perception_node',  # 실제 노드와 구분되는 이름
    },
}
# 가짜 노드를 켤 로봇 이름이다.
ROBOTS = ('robot1', 'robot2')

# 시험 상황마다 (가짜 노드 옵션, 로봇)에 전달할 값을 모은 표다. 없는 값은 노드의 기본값을 쓴다.
SCENARIOS = {
    # 두 로봇 모두 물품을 찾지 못한다.
    'not_found': {},
    # 로봇 1이 zone_a에서 물품을 찾는다.
    'robot1_finds': {
        ('use_fake_perception', 'robot1'): {'has_item': True, 'item_zone': 'zone_a'},
    },
    # 로봇 2가 zone_b에서 물품을 찾는다. 설계의 구역 배정에서 로봇 2가 맡는 구역이다.
    # 두 지점을 4초 만에 지나가므로 그 전에 발견하도록 3초로 줄인다.
    'robot2_finds': {
        ('use_fake_perception', 'robot2'): {
            'has_item': True,  # 물품 있음
            'item_zone': 'zone_b',  # 물품 구역
            'detect_after_sec': 3.0,  # 발견까지의 시간(초)
        },
    },
    # 로봇 1이 첫 지점으로 가다가 길이 막힌다.
    'robot1_blocked': {
        ('use_fake_navigation', 'robot1'): {'block_at': 0},
    },
    # 로봇 2가 첫 지점으로 가다가 길이 막힌다.
    'robot2_blocked': {
        ('use_fake_navigation', 'robot2'): {'block_at': 0},
    },
}


# 기능: true/false 옵션 값을 읽는다.
# 입력: launch 실행 정보, 옵션 이름. 출력: 켜면 True, 끄면 False.
# 주의: 오타를 꺼짐으로 처리하지 않도록 다른 값이면 오류를 낸다.
def read_switch(context, option):
    # 옵션 값을 문자열로 가져온다.
    value = LaunchConfiguration(option).perform(context)
    # True처럼 대문자로 적어도 받는다.
    if value.lower() not in ('true', 'false'):
        raise RuntimeError(f'{option} 값은 true 또는 false여야 합니다. 입력값: {value}')
    # 켜짐 여부를 돌려준다.
    return value.lower() == 'true'


# 기능: 설정 파일 경로를 읽고 파일이 있는지 확인한다.
# 입력: launch 실행 정보, 옵션 이름. 출력: 설정 파일의 절대 경로.
# 주의: 파일이 없으면 오류를 낸다.
def read_file_path(context, option):
    # 옵션 값을 문자열로 가져온다.
    value = LaunchConfiguration(option).perform(context)
    # ~와 상대 경로를 풀어 노드의 실행 위치와 상관없게 만든다.
    path = os.path.abspath(os.path.expanduser(value))
    # 없는 경로나 폴더로는 노드를 켜지 않는다.
    if not os.path.isfile(path):
        raise RuntimeError(f'{option} 파일이 없습니다: {value}. 경로를 확인하세요.')
    # 확인한 경로를 돌려준다.
    return path


# 기능: 켤 노드의 패키지와 실행 파일이 설치돼 있는지 확인한다.
# 입력: 옵션 이름, CENTRAL_NODES의 노드 정보. 출력: 없음(없으면 오류 발생).
def check_installed(option, node):
    # 오류 문구에 쓸 패키지 이름이다.
    package = node['package']
    # 패키지의 설치 위치를 찾는다.
    try:
        prefix = get_package_prefix(package)
    # 빌드하지 않았거나 아직 만들지 않은 패키지다.
    except PackageNotFoundError:
        # 원래의 영어 오류는 숨기고 해결 방법을 알려 준다.
        raise RuntimeError(
            f'{package} 패키지가 없습니다. '
            f'빌드했는지 확인하거나 {option}:=false로 실행하세요.'
        ) from None
    # ROS 2 실행 파일은 lib/<패키지 이름>/ 아래에 설치된다.
    executable_path = os.path.join(prefix, 'lib', package, node['executable'])
    # 파일이 있고 실행할 수 있는지 확인한다.
    if not (os.path.isfile(executable_path) and os.access(executable_path, os.X_OK)):
        raise RuntimeError(
            f"{package} 패키지에 실행 파일 {node['executable']}이(가) 없습니다. "
            f'실행 파일 이름을 확인하거나 {option}:=false로 실행하세요.'
        )


# 기능: 시험 상황 이름을 읽는다.
# 입력: launch 실행 정보. 출력: SCENARIOS에 있는 이름.
# 주의: 없는 이름이면 쓸 수 있는 이름을 알려 주고 오류를 낸다.
def read_scenario(context):
    # 옵션 값을 문자열로 가져온다.
    value = LaunchConfiguration('scenario').perform(context)
    # 오타가 기본 상황으로 실행되지 않게 한다.
    if value not in SCENARIOS:
        raise RuntimeError(f"scenario는 {', '.join(SCENARIOS)} 중 하나여야 합니다. 입력값: {value}")
    # 확인한 이름을 돌려준다.
    return value


# 기능: 노드 하나를 켜는 동작을 만든다.
# 입력: 노드 정보, 설정값 파일, 파일보다 우선할 값, 그 밖의 Node 인자. 출력: Node 동작.
def make_node(node, params_file, values, **options):
    # 값을 명령행 형식으로 바꾼다. True는 true로 적어야 한다.
    texts = {key: str(value).lower() if isinstance(value, bool) else value for key, value in values.items()}
    # 공통 항목(/**)에 적힌 같은 값보다도 우선하게 할 명령행 인자다.
    overrides = [item for key, text in texts.items() for item in ('-p', f'{key}:={text}')]
    # 노드를 켜는 동작을 돌려준다.
    return Node(
        package=node['package'],  # 패키지 이름
        executable=node['executable'],  # 실행 파일 이름
        name=node['name'],  # params_file의 항목 이름과 같아야 한다.
        output='screen',  # 노드의 로그를 터미널에 보여 준다.
        # params_file의 노드 전용 항목에 적힌 값보다 우선하게 뒤에 둔다.
        parameters=[params_file, values],
        ros_arguments=overrides,  # 공통 항목보다 우선하게 한 번 더 전달한다.
        **options,  # 네임스페이스처럼 노드마다 다른 인자
    )


# 기능: 옵션을 모두 검사한 뒤 켤 노드 목록을 만든다.
# 입력: launch 실행 정보. 출력: launch가 실행할 동작 목록.
# 주의: 검사가 하나라도 실패하면 목록을 돌려주지 않으므로 노드가 하나도 켜지지 않는다.
def start_nodes(context):
    # 켜기로 한 관제 PC 노드를 고른다.
    enabled = [option for option in CENTRAL_NODES if read_switch(context, option)]
    # 켜기로 한 가짜 노드를 고른다.
    fakes = [option for option in FAKE_NODES if read_switch(context, option)]
    # 실제 비전과 가짜 비전이 같은 이름으로 동시에 켜지지 않게 한다.
    if 'use_perception' in enabled and 'use_fake_perception' in fakes:
        raise RuntimeError('use_perception과 use_fake_perception은 함께 켤 수 없습니다. 하나만 true로 하세요.')
    # 가짜 노드에 적용할 시험 상황이다.
    scenario = read_scenario(context)
    # 전체 노드의 설정값 파일을 확인한다.
    params_file = read_file_path(context, 'params_file')
    # 구역 좌표 파일을 확인한다.
    zones_file = read_file_path(context, 'zones_file')
    # 노드를 만들기 전에 모든 패키지를 먼저 확인한다.
    for option in enabled + fakes:
        check_installed(option, {**CENTRAL_NODES, **FAKE_NODES}[option])
    # 켤 노드가 없으면 안내만 출력하고 끝낸다.
    if not enabled and not fakes:
        # 옵션을 켜는 방법을 함께 알려 준다.
        message = '켤 노드가 없습니다. 예: use_coordinator:=true (옵션 확인: --show-args)'
        return [LogInfo(msg=message)]
    # 관제 PC 노드를 켠다. 네임스페이스를 적어야 값이 노드 전용 항목으로 전달된다.
    actions = [
        make_node(CENTRAL_NODES[option], params_file, {'zones_file': zones_file}, namespace='/')
        for option in enabled
    ]
    # 가짜 노드를 켤 때는 어떤 상황인지 먼저 알린다.
    if fakes:
        actions.append(LogInfo(msg=f'가짜 노드를 켭니다. scenario: {scenario}'))
    # 가짜 노드는 로봇마다 하나씩 켠다.
    for option in fakes:
        for robot in ROBOTS:
            # 모든 가짜 노드에 같은 구역 파일을 전달한다.
            values = {'zones_file': zones_file}
            # 두 로봇이 함께 쓰는 경로 확인 서비스는 로봇 1만 연다.
            if option == 'use_fake_navigation':
                values['enable_path_validator'] = robot == 'robot1'
            # 시험 상황에서 정한 값을 더한다.
            values.update(SCENARIOS[scenario].get((option, robot), {}))
            # 실제 로봇이 켜져 있어 가짜 노드가 꺼지면, 관제 명령이 가지 않도록 전체를 끝낸다.
            stop_all = Shutdown(reason=f'{robot}의 {option} 노드가 종료됨')
            # 로봇 이름을 네임스페이스로 써서 실제 노드와 같은 토픽 이름을 만든다.
            actions.append(make_node(
                FAKE_NODES[option], params_file, values, namespace=robot, on_exit=stop_all))
    # 모은 동작을 모두 실행하게 한다.
    return actions


# 기능: 옵션을 선언하고 노드를 켜는 함수를 등록한다.
# 입력: 없음(ros2 launch가 호출). 출력: LaunchDescription.
def generate_launch_description():
    # 설치된 설정 폴더의 위치다.
    config_dir = os.path.join(get_package_share_directory('trace_bringup'), 'config')
    # 옵션을 선언한 순서대로 --show-args에 보인다.
    return LaunchDescription([
        # 관제 노드를 켤지 정한다.
        DeclareLaunchArgument(
            'use_coordinator',
            default_value='false',
            description='관제 노드를 켠다 (true/false)',
        ),
        # 비전 노드를 켤지 정한다.
        DeclareLaunchArgument(
            'use_perception',
            default_value='false',
            description='비전 노드를 켠다. 별도 비전 PC에서도 쓸 수 있다 (true/false)',
        ),
        # 선택 기능인 Monitor 노드를 켤지 정한다.
        DeclareLaunchArgument(
            'use_health_monitor',
            default_value='false',
            description='선택 기능인 Monitor 노드를 켠다 (true/false)',
        ),
        # 두 로봇의 가짜 주행 노드를 켤지 정한다.
        DeclareLaunchArgument(
            'use_fake_navigation',
            default_value='false',
            description='시험용: 두 로봇의 가짜 주행 노드를 켠다 (true/false)',
        ),
        # 두 로봇의 가짜 비전 노드를 켤지 정한다.
        DeclareLaunchArgument(
            'use_fake_perception',
            default_value='false',
            description='시험용: 두 로봇의 가짜 비전 노드를 켠다. use_perception과 함께 쓸 수 없다 (true/false)',
        ),
        # 가짜 노드가 흉내 낼 상황을 정한다.
        DeclareLaunchArgument(
            'scenario',
            default_value='not_found',
            description='시험용: 가짜 노드의 상황 (' + ', '.join(SCENARIOS) + ')',
        ),
        # 켠 노드에 전달할 설정값 파일이다.
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(config_dir, 'trace_params.yaml'),
            description='켠 노드에 전달할 설정값 파일',
        ),
        # 켠 노드에 전달할 구역 좌표 파일이다.
        DeclareLaunchArgument(
            'zones_file',
            default_value=os.path.join(config_dir, 'zones.yaml'),
            description='켠 노드에 전달할 구역 좌표 파일. params_file의 값보다 우선한다',
        ),
        # 옵션 값을 읽은 뒤 검사하고 노드를 켠다.
        OpaqueFunction(function=start_nodes),
    ])
