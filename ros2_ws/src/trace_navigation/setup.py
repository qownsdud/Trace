"""trace_navigation ROS 2 Python 패키지 설치 설정 파일."""
from glob import glob
import os
from setuptools import find_packages, setup

# 패키지 이름 상수
package_name = 'trace_navigation'

setup(
    name=package_name,
    version='0.1.0',
    # test 폴더는 설치 대상 패키지에서 제외한다.
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament 인덱스 등록용 빈 마커 파일
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        # package.xml 설치
        ('share/' + package_name, ['package.xml']),
        # README 및 추후 launch/config 파일이 생길 때 확장 가능하도록 구성
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRACE Part 1',
    maintainer_email='trace@example.com',
    description='TRACE 파트 1 분산 주행 제어 노드 패키지',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # PC A(/robot1) · PC B(/robot2)가 동일 실행 파일로 네임스페이스만 바꿔 기동한다.
            'navigation_node = trace_navigation.navigation_node:main',
            # 파트 1 통합 테스트(T1~T6) 실행 및 실험 기록 생성 CLI
            'part1_integration_test = trace_navigation.part1_integration_runner:main',
            # 공유 커버리지 격자 기반 동적 전역 바닥 탐색 노드
            'coverage_search_node = trace_navigation.coverage_coordinator_node:main',
            # 사전 점검 -> 탐색·발견 -> 정지 -> 안내(T5) -> 순차 복귀(T7) E2E 자동 실행 CLI
            'e2e_mission_test = trace_navigation.e2e_mission_runner:main',
            # PC A(robot1) / PC B(robot2)용 시간 단위 실시간 로그 모니터 CLI
            'robot_log_monitor = trace_navigation.robot_log_monitor:main',
        ],
    },
)
