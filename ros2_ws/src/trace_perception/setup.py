"""trace_perception 패키지 설치 설정이다."""
from setuptools import find_packages, setup

package_name = 'trace_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', ['config/perception.yaml', 'config/follow.yaml']),
        ('share/' + package_name + '/launch', ['launch/vision.launch.py', 'launch/perception.launch.py',
                                                   'launch/follow.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRACE Part 2',
    maintainer_email='trace@example.com',
    description='TRACE 파트 2 비전 노드',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = trace_perception.item.perception_node:main',
            'follow_node = trace_perception.follow.follow_node:main',
            'follow_calibrate = trace_perception.follow.follow_calibrate:main',
            'photo_test = trace_perception.item.photo_test:main',
            'field_test = trace_perception.item.field_test:main',
        ],
    },
)
