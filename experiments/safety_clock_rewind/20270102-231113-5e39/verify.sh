#!/usr/bin/env bash
# 두 시간 판정의 표적 시험을 빌드와 함께 실행한다. 입력은 빌드 경로와 새 로그 경로다.
set -eo pipefail
scratch=$(realpath -m "${1:?빌드 경로}")
out=$(realpath -m "${2:?로그 경로}")
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
mkdir -p "$out"
set -o noclobber
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_SUPER_CLIENT
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
XDG_STATE_HOME=$(mktemp -d "$scratch/state.XXXXXX")  # 매 실행의 시계·목표 기록을 로봇 운영과 분리한다.
export XDG_STATE_HOME

colcon --log-base "$scratch/log" build --base-paths "$root/ros2_ws/src" \
    --build-base "$scratch/build" --install-base "$scratch/install" \
    --packages-up-to trace_navigation trace_coordinator > "$out/build.log" 2>&1
source "$scratch/install/setup.bash"

# ROS 없는 시계 저장 시험, 관제 시간 판정, 주행의 STOP 시간·재시작 경로만 검증한다.
(
    cd "$root/ros2_ws/src/trace_storage"
    python3 -m pytest -q -p no:cacheprovider test/test_safety_clock.py
) > "$out/clock.log" 2>&1 &
clock_pid=$!
(
    cd "$root/ros2_ws/src/trace_coordinator"
    ROS_DOMAIN_ID=83 python3 -m pytest -q -p no:cacheprovider test/test_safety_races.py \
        test/test_health_reconfirm.py test/test_fault_recovery.py test/test_stop_confirmation.py
) > "$out/coordinator.log" 2>&1 &
coordinator_pid=$!
(
    cd "$root/ros2_ws/src/trace_navigation"
    ROS_DOMAIN_ID=84 python3 -m pytest -q -p no:cacheprovider test/test_stop_clock.py test/test_stop_evidence.py
) > "$out/navigation.log" 2>&1 &
navigation_pid=$!
(
    cd "$root/ros2_ws/src/trace_navigation"
    ROS_DOMAIN_ID=85 python3 -m pytest -q -p no:cacheprovider \
        test/test_goal_evidence.py -k restart
) > "$out/restart.log" 2>&1 &
restart_pid=$!

rc=0  # 실패한 시험이 있어도 나머지 시험이 결과를 남길 때까지 기다린다.
wait "$clock_pid" || rc=1
wait "$coordinator_pid" || rc=1
wait "$navigation_pid" || rc=1
wait "$restart_pid" || rc=1
exit "$rc"
