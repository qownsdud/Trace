#!/bin/bash
# inflation 비교 시험: 적용값 확인 -> rosbag 녹화 -> 지점 이동 테스트 -> 녹화 종료
# 사용: bash experiments/inflation_compare/run.sh team|wide    (team: 변경 전 0.2, wide: 전역 0.45, shim: 0.45+제자리 회전). 설정은 각 폴더의 nav2.yaml
case "${1:-}" in
  team) want=0.2 ;;
  wide) want=0.45 ;;
  shim) want=0.45 ;;                                                   # wide + 제자리 회전 보조
  *) echo "사용: bash $0 team|wide|shim"; exit 1 ;;
esac
dir="$(dirname "$(readlink -f "$0")")/20261230-145741-$1"                      # 설정별 결과 폴더
node=/robot2/global_costmap/global_costmap
kind=$(ros2 param get /robot2/controller_server FollowPath.plugin 2>/dev/null | grep -c RotationShim)   # shim 적용 여부
want_kind=0; [ "$1" = shim ] && want_kind=1
if [ "$kind" != "$want_kind" ]; then
  echo "3번 터미널의 Nav2 설정이 '$1'과 다릅니다."; exit 1
fi
got=$(ros2 param get $node inflation_layer.inflation_radius 2>/dev/null | awk '/value is/{print $NF}')
if [ "$got" != "$want" ]; then                                        # 다른 설정으로 녹화되는 것을 막음
  echo "Nav2의 inflation_radius가 '$got'입니다. $1은 $want여야 합니다. 3번 터미널을 확인하세요."
  exit 1
fi
if ! ros2 lifecycle get /robot2/bt_navigator 2>/dev/null | grep -q '^active'; then   # 시작이 멈춘 Nav2로 녹화하지 않음
  echo "Nav2가 아직 active가 아닙니다. 3번 터미널에서 'Managed nodes are active'가 떴는지 확인하고, 멈췄으면 다시 켜세요."
  exit 1
fi
set -m                                                                 # 녹화를 별도 작업으로 실행해 Ctrl+C와 분리
ros2 bag record -o "$dir/bag_$(date +%H%M%S)" \
  /robot2/tf /robot2/tf_static /robot2/scan /robot2/odom /robot2/amcl_pose \
  /robot2/map /robot2/plan /robot2/robot_description \
  /robot2/global_costmap/costmap /robot2/local_costmap/costmap /robot2/local_costmap/published_footprint \
  > "$dir/bag_record.log" 2>&1 < /dev/null &
bag=$!
trap 'kill -INT $bag 2>/dev/null; wait $bag 2>/dev/null; echo "녹화 저장: $dir"' EXIT
/usr/bin/python3 "$dir/check_waypoints.py"
