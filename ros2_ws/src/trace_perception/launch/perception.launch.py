"""로봇마다 비전 노드를 하나씩 켠다. 예: ros2 launch trace_perception perception.launch.py robots:=robot2"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nodes(context):
    # 'robot1,robot2'를 나눠 로봇 수만큼 같은 노드를 만든다. 다른 것은 네임스페이스뿐이다.
    robots = LaunchConfiguration('robots').perform(context).split(',')
    config = LaunchConfiguration('config').perform(context)
    return [
        Node(package='trace_perception', executable='perception_node', name='trace_perception_node',
             namespace=robot.strip(), parameters=[config], output='screen')
        for robot in robots
    ]


def generate_launch_description():
    default = os.path.join(get_package_share_directory('trace_perception'), 'config', 'perception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2'),
        DeclareLaunchArgument('config', default_value=default),
        OpaqueFunction(function=start_nodes),
    ])
