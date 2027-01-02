#!/bin/bash
# S04의 첫 명령 조건(데몬 없음)에서 `ros2 param get`이 가짜 비전 노드를 찾는 비율을 커밋별로 잰다.
# 사용: s04_probe.sh <빌드 SHA> <도메인> <횟수>. 노드는 모두 켜진 상태이며 파라미터는 읽기만 한다.
B=~/trace-final-202701/trace-tests/builds/$1; L=<SCRATCH>/logs
source /opt/ros/jazzy/setup.bash; source $B/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$2 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_LOCALHOST_ONLY
cd $B; D=$(mktemp -d)
setsid ros2 launch trace_bringup central_system.launch.py use_coordinator:=true use_health_monitor:=true use_fake_navigation:=true use_fake_perception:=true scenario:=not_found patrol_db_path:=$D/p.sqlite3 > $L/s04_$1.log 2>&1 &
P=$!; sleep 15; ok=0; miss=0; other=0
for i in $(seq $3); do
  r=$(ros2 param get --no-daemon /robot1/fake_perception_node item_zone 2>&1)
  case "$r" in *"Node not found"*) miss=$((miss+1));; *value*) ok=$((ok+1));; *) other=$((other+1)); echo "$r" | tail -1;; esac
done
echo "${1:0:7} 찾음=$ok 못찾음=$miss 기타=$other (총 $3)"
kill -INT -- -$P; wait $P 2>/dev/null
