"""trace_fakes 패키지 설치 설정이다."""
from setuptools import find_packages, setup  # Python 패키지 설치 도구다.

# 여러 곳에서 쓰는 패키지 이름이다.
package_name = 'trace_fakes'

# 설치할 코드와 파일을 정한다.
setup(
    name=package_name,  # 패키지 이름
    version='0.1.0',  # package.xml과 같은 버전
    packages=find_packages(exclude=['test']),  # 시험 코드는 설치하지 않는다.
    data_files=[
        # ROS 2가 이 패키지를 찾을 수 있게 등록한다.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # 패키지 정보와 사용 설명을 설치한다.
        ('share/' + package_name, ['package.xml', 'README.md']),
        # 가짜 후보 사진을 설치한다.
        ('share/' + package_name + '/resource', ['resource/test_item.jpg']),
    ],
    install_requires=['setuptools'],  # 설치에 필요한 도구
    zip_safe=True,  # 압축된 상태로 설치해도 된다.
    maintainer='TRACE Team',  # 관리 담당
    maintainer_email='trace@example.com',  # 공개용 예시 주소
    description='로봇과 카메라 없이 관제를 시험하는 가짜 주행·비전 노드',  # 패키지 설명
    license='Apache-2.0',  # 다른 TRACE 패키지와 같은 라이선스
    tests_require=['pytest'],  # 시험 도구
    entry_points={
        'console_scripts': [
            # 실행 파일 이름 = 모듈:함수
            'fake_navigation_node = trace_fakes.fake_navigation_node:main',
            'fake_perception_node = trace_fakes.fake_perception_node:main',
            'fake_guide_tracking_node = trace_fakes.fake_guide_tracking_node:main',
        ],
    },
)
