#!/bin/bash
# 실물과 분리된 통신망에서 Nav2 전체와 가상 로봇을 실행한다.
# 사용: bash run_sim.sh <시나리오> <통신 번호> <결과 폴더> <단계...>   예: bash run_sim.sh zone_a 41 /tmp/a A B
scenario=$1; domain=$2; out=$3; shift 3
here="$(dirname "$(readlink -f "$0")")"; mkdir -p "$out"; out=$(readlink -f "$out")
[ "$domain" = 6 ] && { echo "6번은 실물 로봇이 쓰는 번호입니다."; exit 1; }              # 실물 통신 번호는 거부
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE  # 실물 연결 정보 제거
source /opt/ros/jazzy/setup.bash; source ~/turtlebot4_ws/install/setup.bash; 
export ROS_DOMAIN_ID=$domain ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/log"  # 이 PC 안에서만 통신
file=$(/usr/bin/python3 "$here/build_config.py" "$@" --out "$out/nav2.yaml") || exit 1
map="$here/../../../ros2_ws/src/trace_bringup/maps/map.yaml"
set -m; pids=()                                                                        # 끝날 때 이 스크립트가 켠 것만 종료
/opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __ns:=/robot1 -p yaml_filename:="$(readlink -f "$map")" > "$out/map.txt" 2>&1 & pids+=($!)
/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __ns:=/robot1 -r __node:=lifecycle_manager_map -p autostart:=true -p node_names:="[map_server]" > /dev/null 2>&1 & pids+=($!)
/usr/bin/python3 "$here/sim_robot.py" "$scenario" "$out" > "$out/sim.txt" 2>&1 & sim=$!
sleep 2; ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot1 params_file:="$file" > "$out/nav2.txt" 2>&1 & pids+=($!)
for _ in $(seq 180); do grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$out/nav2.txt" 2>/dev/null && break; sleep 0.5; done
OUT_DIR="$out" SOURCE=sim bash "$here/record_run.sh" "$(IFS=_; echo "$*")" "$scenario" > "$out/record.txt" 2>&1 & rec=$!
for _ in $(seq 60); do grep -q "Subscribed to topic '/robot1/odom'" "$out/record.txt" 2>/dev/null && break; sleep 0.5; done
sleep 1; touch "$out/ready"; wait $sim                                                 # 녹화가 시작된 뒤 출발
sleep 1; kill -INT -- -$rec; wait $rec 2>/dev/null
for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -KILL -- -$p 2>/dev/null; done
rm -f "$out/ready"; cat "$out/sim.txt"
