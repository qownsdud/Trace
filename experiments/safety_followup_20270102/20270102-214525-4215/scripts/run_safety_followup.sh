#!/bin/bash
# 후속 수정 커밋의 시험을 하나씩 실행한다. 로그는 커밋별 새 폴더에 쓰고 기존 파일이 있으면 중단한다.
cd ~/trace-final-202701/work || exit 1
O=../evidence/followup_$(git rev-parse --short=7 HEAD); mkdir -p $O
for t in "$@"; do
  [ -e $O/$t.log ] && { echo "이미 있음: $O/$t.log"; exit 1; }
  l="--lock ros2"; case $t in static|contract) l="";; esac
  python3 ../tools/trace_tests_safety_followup.py $t $l > $O/$t.log 2>&1; echo "rc=$? $t $(date '+%T') | $(tail -1 $O/$t.log | cut -c1-250)"
done
