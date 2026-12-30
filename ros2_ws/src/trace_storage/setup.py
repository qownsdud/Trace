"""trace_storage를 ROS 2 워크스페이스에서 설치하기 위한 설정."""

from setuptools import setup

NAME = "trace_storage"

setup(
    name=NAME,
    version="0.1.0",
    packages=[NAME],
    # 스키마 파일은 파이썬 코드와 같은 폴더에 설치한다.
    package_data={NAME: ["schema.sql"]},
    data_files=[
        # colcon이 패키지를 찾을 때 쓰는 표식과 설명 파일이다.
        ("share/ament_index/resource_index/packages", ["resource/" + NAME]),
        ("share/" + NAME, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="TRACE Team",
    maintainer_email="trace@example.com",
    description="순찰 관측 물품과 미해결 요청 저장소",
    license="Apache-2.0",
)
