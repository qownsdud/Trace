"""trace_navigation 설치 설정. `colcon build`가 `setup()`을 읽어 `install/`에 설치.

상대 경로는 패키지 루트 기준. 변경 후 재빌드와 `install/setup.bash` source 필요.
"""
from setuptools import find_packages, setup  # `__init__.py` 폴더 탐색, 설치 정보 등록

package_name = 'trace_navigation'  # package.xml <name>·파이썬 폴더명과 일치

setup(  # 설치 규칙 선언
    name=package_name,  # 배포 이름
    version='0.2.0',  # 버전
    packages=find_packages(exclude=['test']),  # 시험 폴더 제외
    data_files=[  # (prefix 기준 설치 위치, 원본 목록)
        ('share/ament_index/resource_index/packages',  # ROS 2의 패키지 검색 색인
         ['resource/' + package_name]),  # 빈 마커 파일
        ('share/' + package_name, ['package.xml', 'README.md']),  # 메타정보·문서
    ],
    install_requires=['setuptools'],  # pip 의존성(ROS 의존성은 package.xml)
    zip_safe=True,  # zip 설치 허용 선언
    maintainer='TRACE Part 1',  # 유지보수 담당
    maintainer_email='trace@example.com',  # 예시 주소
    description='TRACE 파트 1 순정 Nav2 직결 동적 바닥 커버리지 탐색 패키지',  # 설명
    license='Apache-2.0',  # 라이선스
    tests_require=['pytest'],  # 시험 도구(최신 setuptools 비권장 인수)
    entry_points={  # 설치 시 만들 실행 진입점
        'console_scripts': [  # `ros2 run`용 실행 파일 그룹(이름 고정)
            # 실행명 = 모듈:함수, Nav2 직결 단일 탐색 노드
            'coverage_search_node = trace_navigation.coverage_node:main',
        ],
    },
)
