#!/usr/bin/env bash
# 새 격리 작업 폴더에서만 실행한다. 실행 잠금과 결과 저장 위치는 호출자가 확보한다.
set -eo pipefail
result_dir=${1:?실행 증거 경로를 입력하세요}
ui_python=${2:-python3}
test -d "$result_dir"
mkdir -p "$result_dir/tmp"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source ros2_ws/install/setup.bash
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT ROS_LOCALHOST_ONLY
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=106
export ROS_LOG_DIR="$result_dir/ros-logs" PYTHONDONTWRITEBYTECODE=1

# 기존 7개 패키지를 한 번씩 수집한다. 신규 GUIDE 동적 사례는 별도 결과가 있다.
failed=0
shift "$(( $# > 1 ? 2 : $# ))"
if (( $# == 0 )); then set -- trace_coordinator trace_fakes trace_monitor trace_storage trace_ui trace_navigation trace_perception; fi
for package in "$@"; do
    runner=python3
    if [[ "$package" == trace_ui ]]; then runner=$ui_python; fi
    code=0
    "$runner" -m pytest -q -p no:cacheprovider "ros2_ws/src/$package/test" \
         -k "not test_guide_tracking_integration" \
        --basetemp "$result_dir/tmp/$package" --junitxml "$result_dir/$package.xml" \
        > "$result_dir/$package.log" 2>&1 || code=$?
    printf '%s,%s\n' "$package" "$code" >> "$result_dir/exit_codes.csv"
    if ((code != 0)); then failed=1; fi
done
exit "$failed"
