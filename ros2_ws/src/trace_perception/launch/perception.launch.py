"""로봇마다 비전 노드를 하나씩 켠다.

예: ros2 launch trace_perception perception.launch.py robots:=robot1,robot2 item_model:=~/item_result/item_model_base.pt
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nodes(context):
    """명령에 적은 값을 읽어 로봇마다 노드 하나를 만든다."""
    # 'robot1,robot2'를 나눠 로봇 수만큼 같은 노드를 만든다. 다른 것은 네임스페이스뿐이다.
    robots = LaunchConfiguration('robots').perform(context).split(',')
    # 뒤에 더한 설정이 앞의 설정을 덮어쓴다. 그래서 설정 파일을 맨 앞에 둔다.
    parameters = [LaunchConfiguration('config').perform(context)]
    model = LaunchConfiguration('item_model').perform(context)
    if model:
        model = os.path.abspath(os.path.expanduser(model))
        if not os.path.isfile(model):  # 틀린 경로로 켜져서 지갑·여권을 YOLOE로 찾는 일을 막는다
            raise RuntimeError(f'item_model 파일이 없습니다: {model}')
        parameters.append({'finetuned_weights': model})
    log = LaunchConfiguration('log').perform(context)
    if log:
        if '{robot}' not in log:  # 두 로봇이 한 파일에 겹쳐 쓰지 않게 한다
            folder, name = os.path.split(log)
            log = os.path.join(folder, '{robot}_' + name)
        parameters.append({'log_csv': log})
    return [
        Node(package='trace_perception', executable='perception_node', name='trace_perception_node',
             namespace=robot.strip(), parameters=parameters, output='screen')
        for robot in robots
    ]


def generate_launch_description():
    """명령에 적을 수 있는 이름(robots, item_model 등)과 기본값을 정한다."""
    default = os.path.join(get_package_share_directory('trace_perception'), 'config', 'perception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2'),
        DeclareLaunchArgument('config', default_value=default),
        DeclareLaunchArgument('item_model', default_value='', description='지갑·여권 모델 파일 경로'),
        DeclareLaunchArgument('log', default_value='', description='검증 기록 파일 이름(CSV). 로봇 이름이 앞에 붙는다'),
        OpaqueFunction(function=start_nodes),
    ])
