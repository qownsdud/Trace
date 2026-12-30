#!/usr/bin/env bash
# ROS와 로봇 없이 이용객·직원 화면을 실행한다. 사용법: ./run_mock.sh [포트] [--fault] [--blocked]
set -euo pipefail
cd "$(dirname "$0")"
port=3105
fault=0
blocked=0
for argument in "$@"; do
  # --fault를 주면 탐색 중 가상 통신 장애가 한 번 발생한다.
  if [[ "$argument" == "--fault" ]]; then fault=1
  # --blocked를 주면 탐색과 안내 중에 길 막힘이 한 번씩 발생한다.
  elif [[ "$argument" == "--blocked" ]]; then blocked=1
  else port="$argument"; fi
done
# ROS 환경이 켜진 터미널에서도 가상환경의 패키지만 쓰게 한다.
unset PYTHONPATH
if [[ ! -x .venv/bin/uvicorn ]]; then
  python3 -m venv .venv
  .venv/bin/pip install -q -r backend/requirements.txt
fi
echo "이용객 화면: http://127.0.0.1:$port"
echo "직원 화면:   http://127.0.0.1:$port/staff"
echo "계정 추가:   python3 -m backend.accounts add 아이디"
echo "끝내기:      Ctrl+C"
# 눈으로 볼 수 있게 가상 단계 사이를 기본 3초로 둔다.
ROS_MODE=mock TRACE_FAKE_FAULT="$fault" TRACE_FAKE_BLOCKED="$blocked" TRACE_FAKE_STEP="${TRACE_FAKE_STEP:-3}" \
  exec .venv/bin/python -m uvicorn backend.main:app --host 127.0.0.1 --port "$port" --log-level warning
