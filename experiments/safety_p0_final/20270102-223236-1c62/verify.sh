#!/usr/bin/env bash
# 로봇 없이 수정된 두 P0의 빌드와 관련 시험을 실행한다.
# 입력: 이 검증 전용 빌드 경로와 새 로그 경로. 기존 로그 파일에는 쓰지 않는다.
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
export XDG_STATE_HOME="$scratch/state"  # 시험용 목표 기록을 로봇 운용 기록과 분리한다.

colcon --log-base "$scratch/log" build --base-paths "$root/ros2_ws/src" \
    --build-base "$scratch/build" --install-base "$scratch/install" \
    --packages-up-to trace_navigation trace_coordinator > "$out/build.log" 2>&1
source "$scratch/install/setup.bash"

# 서로 다른 ROS 도메인에서 관제, 주행 단위, 명령과 주행 프로세스의 표적 회귀를 실행한다.
(
    cd "$root/ros2_ws/src/trace_coordinator"
    ROS_DOMAIN_ID=76 python3 -m pytest -q -p no:cacheprovider test/test_safety_races.py \
        test/test_health_reconfirm.py test/test_fault_recovery.py test/test_stop_confirmation.py
) > "$out/coordinator.log" 2>&1 &
coordinator_pid=$!
(
    cd "$root/ros2_ws/src/trace_navigation"
    ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider test/test_nav_client_wrapper.py \
        test/test_stop_evidence.py test/test_stop_clock.py test/test_goal_evidence.py
) > "$out/navigation_evidence.log" 2>&1 &
evidence_pid=$!
(
    cd "$root/ros2_ws/src/trace_navigation"
    ROS_DOMAIN_ID=78 python3 -m pytest -q -p no:cacheprovider test/test_command_serialization.py \
        test/test_route_executor.py
) > "$out/navigation_routes.log" 2>&1 &
routes_pid=$!

# 실패가 있어도 나머지 자식 종료와 결과 보존까지 기다린다.
rc=0
wait "$coordinator_pid" || rc=1
wait "$evidence_pid" || rc=1
wait "$routes_pid" || rc=1

# 같은 로봇 이름을 쓰는 내장 FAKE 하네스는 무주행 사전 점검만 확인한다.
(
    cd "$root/ros2_ws/src/trace_navigation"
    ROS_DOMAIN_ID=79 python3 -m pytest -q -p no:cacheprovider test/test_part1_integration.py \
        -k preflight_zero_movement
) > "$out/fake_harness_preflight.log" 2>&1 || rc=1
exit "$rc"
