#!/bin/bash
# 지시서의 순서로 시험한다: 관련 단위 → 관제 → 주행 → P0 장애 주입 → FAKE 통합 → 전체 회귀.
# 실패해도 재시도하지 않고 로그를 남긴 뒤 다음 단계로 간다.
T=~/trace-final-202701; W=$T/work; SHA=$(git -C $W rev-parse HEAD); B=$T/trace-tests/builds/$SHA
O=$T/evidence/followup_${SHA:0:7}; R=bash\ $T/tools/run_safety_followup.sh
ros() { ( source /opt/ros/jazzy/setup.bash; source $B/ros2_ws/install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1; cd "$1"; shift; "$@" ); }
mkdir -p $O/unit $O/p0 $O/shutdown
ROS_DOMAIN_ID=71 ros $B/ros2_ws/src/trace_coordinator python3 -m pytest -q -p no:cacheprovider test/test_safety_races.py test/test_health_reconfirm.py test/test_fault_recovery.py test/test_stop_confirmation.py > $O/unit/coordinator.log 2>&1; echo "rc=$? unit-coordinator $(tail -1 $O/unit/coordinator.log)"
ROS_DOMAIN_ID=72 ros $B/ros2_ws/src/trace_navigation python3 -m pytest -q -p no:cacheprovider test/test_command_serialization.py test/test_stop_evidence.py test/test_control_link.py test/test_coverage_stop_gate.py > $O/unit/navigation.log 2>&1; echo "rc=$? unit-navigation $(tail -1 $O/unit/navigation.log)"
$R coordinator navigation fault_injection
S=$(echo $W/experiments/safety_p0_20270102/*/scripts/p0_scenarios.py)
ros $B python3 $S $O/p0 81 > $O/p0/run.log 2>&1; echo "rc=$? p0_scenarios $(tail -1 $O/p0/run.log | cut -c1-200)"
ros $B python3 $B/experiments/additional_validation/scripts/shutdown.py $O/shutdown > $O/shutdown/run.log 2>&1; echo "rc=$? shutdown $(tail -1 $O/shutdown/run.log | cut -c1-200)"
$R fake_integration regression
echo 끝 $(date +%T)
