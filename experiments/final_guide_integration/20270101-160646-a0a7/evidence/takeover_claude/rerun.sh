#!/usr/bin/env bash
# 실패한 시험만 저장소 밖 임시 경로에서 다시 실행한다. 사용법: rerun.sh <작업폴더> <증거폴더> <이름> <pytest 대상>
cd "$1"; out=$2; name=$3; shift 3
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_LOCALHOST_ONLY
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=106 PYTHONDONTWRITEBYTECODE=1
tmp=$(mktemp -d /tmp/trace-takeover.XXXXXX); export ROS_LOG_DIR="$tmp/ros-logs"
python3 -m pytest -q -p no:cacheprovider "$@" --basetemp "$tmp/base" --junitxml "$out/$name.xml" > "$out/$name.log" 2>&1
code=$?; cp -r "$tmp" "$out/$name.tmp"; printf '%s,%s\n' "$name" "$code" >> "$out/exit_codes.csv"; tail -1 "$out/$name.log"
