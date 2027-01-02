"""비전 노트북에서 이 파일 하나로 물품 찾기와 이용객 확인을 모두 켠다.

예: ros2 launch trace_perception vision.launch.py item_model:=~/item_result/item_model_base.pt
웹캠을 단 로봇이 한 대면 webcams:=robot2 처럼 적는다. 웹캠 영상은 로봇에서 webcam_pub.py를 켜야 온다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start_all(context):
    """물품 찾기 launch 한 번과, 웹캠이 있는 로봇마다 이용객 확인 launch를 부른다."""
    value = {name: LaunchConfiguration(name).perform(context)
             for name in ('robots', 'webcams', 'item_model', 'keep', 'guide', 'log_dir')}
    folder = os.path.join(get_package_share_directory('trace_perception'), 'launch')

    def include(name, **arguments):
        """다른 launch 파일을 부른다."""
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(folder, name)),
                                        launch_arguments=arguments.items())

    def log(name):
        """log_dir를 준 경우에만 기록 파일 이름을 만든다."""
        return os.path.join(value['log_dir'], name) if value['log_dir'] else ''

    # webcams를 안 적으면 모든 로봇에 웹캠이 있는 것으로 본다. none이면 이용객 확인을 켜지 않는다.
    webcams = value['webcams'] or value['robots']
    followers = [] if webcams == 'none' else [robot.strip() for robot in webcams.split(',')]
    return [include('perception.launch.py', robots=value['robots'], item_model=value['item_model'],
                    log=log('vision.csv'))] + [
        include('follow.launch.py', robot=robot, device='', reid='', keep=value['keep'],
                guide=value['guide'], log=log(f'{robot}_follow.csv'))
        for robot in followers]


def generate_launch_description():
    """명령에 적을 수 있는 이름과 기본값을 정한다."""
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2', description='물품을 찾을 로봇'),
        DeclareLaunchArgument('webcams', default_value='', description='웹캠을 단 로봇. 비우면 robots와 같고, none이면 안 켠다'),
        DeclareLaunchArgument('item_model', default_value='', description='지갑·여권 모델 파일 경로'),
        DeclareLaunchArgument('keep', default_value='', description='true: 옷이 바뀌어도 이어 보기'),
        DeclareLaunchArgument('guide', default_value='', description='true: 관제에 이용객 추적 상태 보내기'),
        DeclareLaunchArgument('log_dir', default_value='', description='검증 기록을 남길 폴더'),
        OpaqueFunction(function=start_all),
    ])
