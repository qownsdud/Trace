#!/usr/bin/env bash
# 조건 B(Monitor 끔) / C(Monitor 켬) 각 15회를 같은 빌드에서 측정하고 v3로 채점한다. FAKE 시험이다.
set -eo pipefail
H=~/trace-ai
OUT="$H/qa/measure_b_vs_c"
[ -e "$OUT" ] && { echo "기존 결과 폴더가 있어 중단: $OUT"; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$H/final-integration/ros2_ws/install/setup.bash"
mkdir -p "$OUT"
git -C "$H/final-integration" rev-parse HEAD > "$OUT/commit.txt"
git -C "$H/final-integration" status --porcelain >> "$OUT/commit.txt"
python3 "$H/run_fault_eval_v2.py" --label B_monitor_off --trials 3 --output-dir "$OUT/B"
python3 "$H/run_fault_eval_v2.py" --label C_monitor_on --trials 3 --use-health-monitor --output-dir "$OUT/C"
for c in B C; do
  python3 "$H/qa/eval_v3/judge_v3.py" --input-dir "$OUT/$c" --output-csv "$OUT/${c}_v3.csv" --label "$c"
done
