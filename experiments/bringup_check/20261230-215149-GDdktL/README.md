# 파트 1 로봇 1 주행 노드 기동 점검
2026-12-30 21:51:49 KST부터 10초, ROS 2 Jazzy PC, main 8f4f020. 기존 AGENTS.md와 노트 build.py 변경 있음. 로봇 제어 없이 설치본 검사.
실제 도메인 6에서 일반 클라이언트로 5초 후 server_is_ready() 조회 결과 navigate_to_pose, spin, execute_route 모두 False. AMCL은 목록에 보임. 별도 로컬 도메인에서 아래 명령 실행 중 다른 터미널에서 같은 환경으로 파라미터 조회.
```bash
source ros2_ws/install/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 ROS_SUPER_CLIENT=False
ros2 launch ros2_ws/src/trace_bringup/launch/robots_bringup.launch.py mode:=single robot_ns:=robot1 enable_waypoint_scan:=true
# 다른 터미널에서 위 환경 설정 후 조회
ros2 param get /robot1/trace_navigation_node enable_waypoint_scan --no-daemon
```
기동 및 Boolean value is: True 확인 통과. timeout -s INT -k 3 10 사용 시 종료 중 KeyboardInterrupt(-2). 실제 회전·이동 미실행.
원본 /tmp/trace-launch-GDdktL/check.log 로컬 보관. launch.log는 사용자 경로와 호스트를 가린 사본. 미업로드.
