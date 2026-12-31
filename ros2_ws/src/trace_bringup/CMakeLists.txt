# ROS 2 Jazzy에서 쓰는 최소 CMake 버전
cmake_minimum_required(VERSION 3.8)
# 컴파일할 코드가 없으므로 언어를 지정하지 않는다
project(trace_bringup NONE)

# ROS 2 패키지 빌드 도구를 찾는다
find_package(ament_cmake REQUIRED)

# 설정, launch, 지도, 보조 스크립트를 share/trace_bringup/ 아래에 같은 폴더 이름으로 설치한다
install(
  DIRECTORY config launch maps scripts
  DESTINATION share/${PROJECT_NAME}
  # 빈 폴더를 Git에 남기려고 둔 파일은 설치하지 않는다
  PATTERN ".gitkeep" EXCLUDE
  # Python이 만든 캐시는 설치하지 않는다
  PATTERN "__pycache__" EXCLUDE
)

# 2D Pose 대기 헬퍼를 실행 파일로 설치한다
install(
  PROGRAMS scripts/wait_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

# 패키지 정보를 등록해 다른 노드가 이 패키지를 찾을 수 있게 한다
ament_package()
