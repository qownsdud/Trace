"""안내 중 이용객 확인 노드를 켠다.

노트북에 꽂은 웹캠: ros2 launch trace_perception follow.launch.py robot:=robot1 device:=0
로봇에 단 웹캠:     ros2 launch trace_perception follow.launch.py robot:=robot1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_node(context):
    """명령에 적은 값을 읽어 노드를 만든다."""
    value = {name: LaunchConfiguration(name).perform(context)
             for name in ('robot', 'config', 'device', 'log', 'reid', 'keep', 'guide')}
    changes = {}  # 켤 때 적은 것만 설정 파일의 값을 바꾼다
    if value['device']:
        changes['camera_device'] = int(value['device'])
    if value['log']:
        changes['log_csv'] = value['log']
    if value['reid']:
        changes['use_reid'] = value['reid'].lower() == 'true'
    if value['keep']:
        changes['keep_guest'] = value['keep'].lower() == 'true'
    if value['guide']:
        changes['guide_report'] = value['guide'].lower() == 'true'
    return [Node(package='trace_perception', executable='follow_node', name='trace_follow_node',
                 namespace=value['robot'], parameters=[value['config'], changes], output='screen')]


def generate_launch_description():
    """명령에 적을 수 있는 이름(robot, device 등)과 기본값을 정한다."""
    default = os.path.join(get_package_share_directory('trace_perception'), 'config', 'follow.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='robot1'),
        DeclareLaunchArgument('config', default_value=default),
        DeclareLaunchArgument('device', default_value='', description='노트북에 꽂은 웹캠 번호'),
        DeclareLaunchArgument('log', default_value='', description='기록 파일 이름(CSV)'),
        DeclareLaunchArgument('reid', default_value='', description='true: 같은 사람 구분, false: 아무나'),
        DeclareLaunchArgument('keep', default_value='', description='true: 계속 보이면 옷이 바뀌어도 이어 보기'),
        DeclareLaunchArgument('guide', default_value='', description='true: 관제에 추적 상태(GuideTrackingStatus) 보내기'),
        OpaqueFunction(function=start_node),
    ])
