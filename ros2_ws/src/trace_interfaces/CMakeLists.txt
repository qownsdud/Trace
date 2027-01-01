cmake_minimum_required(VERSION 3.8)
project(trace_interfaces)

# 컴파일러 경고 옵션 설정
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 필수 ROS 2 빌드 및 표준 메시지 의존성 탐색
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(action_msgs REQUIRED)

# TRACE 시스템 커스텀 ROS 2 인터페이스 16종 등록 (msg 8, srv 7, action 1)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotPose.msg"
  "msg/DetectionEvent.msg"
  "msg/GuardAlert.msg"
  "msg/SystemHealth.msg"
  "msg/PerceptionStatus.msg"
  "msg/MissionUiState.msg"
  "msg/GuideTrackingStatus.msg"
  "msg/GuideKioskAuthorized.msg"
  "srv/SubmitLostItem.srv"
  "srv/ConfirmCandidate.srv"
  "srv/ConfirmDeparture.srv"
  "srv/ControlMission.srv"
  "srv/SetPerceptionMode.srv"
  "srv/NavControl.srv"
  "srv/ValidatePath.srv"
  "action/ExecuteRoute.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs sensor_msgs action_msgs
)

# 하위 패키지에서 생성된 인터페이스를 사용할 수 있도록 런타임 의존성 내보내기
ament_export_dependencies(rosidl_default_runtime)

ament_package()
