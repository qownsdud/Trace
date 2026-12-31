"""trace_coordinator 패키지 설치 설정이다."""

from setuptools import find_packages, setup  # Python 패키지 설치 도구다.

# ROS 2 패키지와 실행 파일 등록에 공통으로 쓰는 이름이다.
package_name = 'trace_coordinator'

# 패키지 모듈, 메타데이터, 실행 파일(console_scripts)을 등록한다.
setup(
    name=package_name,  # 패키지 이름
    version='0.1.0',  # package.xml과 동일한 버전
    packages=find_packages(exclude=['test']),  # 시험 폴더는 설치 대상에서 제외한다.
    package_data={package_name: ['zone_areas.yaml']},  # 임시 구역 범위를 함께 설치한다.
    data_files=[
        # ROS 2 ament 인덱스에 패키지를 등록한다.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # 패키지 정의서와 README를 공유 폴더에 설치한다.
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],  # 기본 설치 의존성
    zip_safe=True,  # 압축 설치 허용
    maintainer='TRACE Team',  # 유지보수 담당
    maintainer_email='trace@example.com',  # 공개 저장소용 예시 이메일
    description='TRACE 두 로봇 협업 분실물 탐색·안내 중앙 관제 노드',  # 패키지 요약
    license='Apache-2.0',  # 저장소 공통 라이선스
    tests_require=['pytest'],  # 자동 시험 도구
    entry_points={
        'console_scripts': [
            # central_system.launch.py의 CENTRAL_NODES['use_coordinator'] 계약과 일치시킨다.
            'coordinator_node = trace_coordinator.coordinator_node:main',
        ],
    },
)
