#!/bin/bash
# 설정별 가상 주행을 한 번에 실행하고 비교표를 만든다. 실물에는 연결하지 않는다.
# 사용: bash run_all_sim.sh <결과 폴더>    한 번에 JOBS개(기본 5)씩 실행한다. 약 10분 걸린다
here="$(dirname "$(readlink -f "$0")")"; root=${1:?결과 폴더를 넣으세요}; n=0
source /opt/ros/jazzy/setup.bash
jobs=()                                                                       # "시나리오|단계" 목록
for s in route_1to6 zone_a zone_c straight; do for c in A "A B" "A C" "A D" E; do jobs+=("$s|$c"); done; done   # 단계별 비교
for s in box_static box_popup blocked; do for c in A E; do jobs+=("$s|$c"); done; done                         # 장애물 비교
for s in zone_a zone_c; do jobs+=("$s|E F_inflation03"); done                                                  # 벽 여유 0.3 m
for s in route_1to6 box_popup; do for c in cmp_team cmp_mppi; do jobs+=("$s|$c"); done; done                   # 다른 제어기
for job in "${jobs[@]}"; do
  scenario=${job%%|*}; layers=${job#*|}; out="$root/$scenario-${layers// /_}"
  (timeout 240 bash "$here/run_sim.sh" "$scenario" $((30 + n % 60)) "$out" $layers > /dev/null 2>&1            # 통신 번호를 다르게 쓴다
   /usr/bin/python3 "$here/analyze_run.py" "$out" > /dev/null 2> "$out/analyze_error.txt"; [ -s "$out/analyze_error.txt" ] || rm -f "$out/analyze_error.txt") &
  n=$((n + 1)); [ $((n % ${JOBS:-5})) = 0 ] && wait                          # 정한 개수마다 끝나기를 기다린다
done; wait
done_runs=(); for d in "$root"/*/; do [ -f "$d/drives.csv" ] && done_runs+=("$d") || echo "기록 없음: $d"; done
/usr/bin/python3 "$here/analyze_run.py" "${done_runs[@]}" --compare "$root" > /dev/null
