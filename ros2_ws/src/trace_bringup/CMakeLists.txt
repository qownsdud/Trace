cmake_minimum_required(VERSION 3.8) # Jazzy 최소 CMake 버전
project(trace_bringup NONE) # 컴파일 없는 설정·런치 패키지

find_package(ament_cmake REQUIRED) # ament 빌드 매크로 로드

install( # share/trace_bringup/ 아래로 리소스 복사
  DIRECTORY config launch maps scripts # 설치할 폴더 목록
  DESTINATION share/${PROJECT_NAME} # 설치 목적지
  PATTERN ".gitkeep" EXCLUDE # 빈 폴더 마커 제외
  PATTERN "__pycache__" EXCLUDE # Python 캐시 제외
)

install( # 대기 스크립트를 실행 가능 경로에 설치
  PROGRAMS scripts/wait_initial_pose.py # 실행 권한 포함 설치
  DESTINATION lib/${PROJECT_NAME} # lib/trace_bringup/
)

ament_package() # 패키지 메타데이터 등록
