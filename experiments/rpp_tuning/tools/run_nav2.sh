#!/bin/bash
# 단계별 설정으로 로봇 1의 Nav2를 켠다. 로봇을 움직이는 명령은 보내지 않는다.
# 사용: bash run_nav2.sh A        또는 여러 단계를 겹쳐서: bash run_nav2.sh A B C
# ROBOT_NS로 로봇을 바꿀 수 있다. 기본값은 robot1
here="$(dirname "$(readlink -f "$0")")"                       # 이 파일이 있는 폴더
[ $# -ge 1 ] || { echo "사용: bash $0 A [B C D]"; exit 1; }     # 단계를 넣지 않으면 중단
file=$(/usr/bin/python3 "$here/build_config.py" "$@") || exit 1 # 팀 설정에 변경 값만 겹친 파일을 만든다
echo "설정: $* -> $file"
# TurtleBot 4가 제공하는 기존 launch를 그대로 쓴다
exec ros2 launch turtlebot4_navigation nav2.launch.py namespace:="/${ROBOT_NS:-robot1}" params_file:="$file"
