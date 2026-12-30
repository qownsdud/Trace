#!/bin/bash
# 주행 데이터를 rosbag2로 녹화하고 CPU 사용량을 함께 기록한다. 로봇을 움직이지 않는다.
# 사용: bash record_run.sh <설정 이름> <시나리오 이름>   예: bash record_run.sh A 6to1
# 결과: experiments/rpp_tuning/<날짜-시각>-<설정>-<시나리오>/  (bag/은 크기가 커서 Git에 올리지 않는다)
[ $# -eq 2 ] || { echo "사용: bash $0 <설정> <시나리오>"; exit 1; }
here="$(dirname "$(readlink -f "$0")")"; ns="/${ROBOT_NS:-robot1}"               # 도구 폴더와 로봇 이름
out="${OUT_DIR:-$here/../$(date +%Y%m%d-%H%M%S)-$1-$2}"; mkdir -p "$out"          # 실행마다 새 폴더를 쓴다
{ echo "label: $1"; echo "scenario: $2"; echo "source: ${SOURCE:-real}"; echo "namespace: $ns"   # 실물(real)과 가상(sim)을 구분
  echo "start: $(date '+%F %T')"; echo "commit: $(git -C "$here" rev-parse --short HEAD)"; } > "$out/meta.yaml"
# 실제로 적용된 값을 남긴다. 실행 중에 바꾼 값도 확인할 수 있다
for node in controller_server velocity_smoother collision_monitor bt_navigator global_costmap/global_costmap local_costmap/local_costmap; do
  timeout 15 ros2 param dump "$ns/$node" > "$out/params_$(basename "$node").yaml" 2>/dev/null &
done; wait
# 동시에 물어보면 답을 못 받을 때가 있어, 비어 있는 것만 한 번 더 읽는다
for node in controller_server velocity_smoother bt_navigator global_costmap/global_costmap local_costmap/local_costmap; do
  file="$out/params_$(basename "$node").yaml"; grep -q ros__parameters "$file" || timeout 8 ros2 param dump "$ns/$node" > "$file" 2>/dev/null
done
sed -i "s#$HOME#~#g" "$out"/params_*.yaml                                       # 공개 저장소에 개인 PC 경로를 남기지 않는다
/usr/bin/python3 "$here/cpu_log.py" "$out/cpu.csv" & cpu=$!                       # CPU 기록을 따로 실행
trap 'kill $cpu 2>/dev/null; echo "end: $(date "+%F %T")" >> "$out/meta.yaml"; echo "저장: $out"' EXIT
echo "녹화 중입니다. 주행이 끝나면 Ctrl+C를 누르세요."
topics=(cmd_vel_nav cmd_vel_smoothed cmd_vel odom tf tf_static scan plan plan_smoothed received_global_plan
  is_rotating_to_heading collision_monitor_state behavior_tree_log amcl_pose map global_costmap/costmap
  local_costmap/costmap navigate_to_pose/_action/status follow_path/_action/status)
ros2 bag record -s mcap -o "$out/bag" --include-hidden-topics "${topics[@]/#/$ns/}" /rosout
