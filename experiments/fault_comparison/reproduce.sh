#!/usr/bin/env bash
set -euo pipefail

# 실물 로봇과 완전히 분리된 로컬 격리 환경 설정
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE || true
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-80}"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO_ROOT"

set +u
source /opt/ros/jazzy/setup.bash
if [ -f "ros2_ws/install/setup.bash" ]; then
  source ros2_ws/install/setup.bash
fi
set -u

python3 experiments/fault_comparison/run_fault_eval.py \
  --label baseline \
  --trials 3 \
  --domain-id "$ROS_DOMAIN_ID" \
  --output-dir experiments/fault_comparison/baseline

python3 experiments/fault_comparison/plot_fault_comparison.py \
  --baseline-csv experiments/fault_comparison/baseline/metrics.csv \
  --output-dir experiments/fault_comparison/plots
