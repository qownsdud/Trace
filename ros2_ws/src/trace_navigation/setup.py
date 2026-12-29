"""trace_navigation 패키지 설치 설정."""
from setuptools import setup

# 패키지 이름은 폴더와 package.xml의 이름과 같아야 한다.
package_name = 'trace_navigation'

setup(
    name=package_name,
    version='0.1.0',
    # 설치할 Python 폴더를 지정한다.
    packages=[package_name],
    # ROS 2가 패키지를 찾을 때 쓰는 파일을 함께 설치한다.
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRACE Part 1',
    maintainer_email='maintainer@example.com',
    description='TRACE 로봇의 Nav2 이동 요청, 취소와 재시도를 처리한다.',
    license='TODO',
)
