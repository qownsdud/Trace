#!/bin/bash
# P0 시나리오를 커밋 빌드 안의 스크립트로 실행한다(저장소 쪽 스크립트는 install이 없어 노드가 켜지지 않는다).
T=~/trace-final-202701; SHA=$(git -C $T/work rev-parse HEAD); B=$T/trace-tests/builds/$SHA; O=$T/evidence/followup_${SHA:0:7}/p0
[ -e $O ] && { echo "이미 있음: $O"; exit 1; }; mkdir -p $O
source /opt/ros/jazzy/setup.bash; source $B/ros2_ws/install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
cd $B; python3 $(echo $B/experiments/safety_p0_20270102/*/scripts/p0_scenarios.py) $O 81 > $O/run.log 2>&1; echo "rc=$?"
grep -E "^[a-z_]+: (PASS|FAIL)" $O/run.log | cut -c1-500
