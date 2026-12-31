#!/usr/bin/env bash
# ROS와 로봇 없이 이용객·직원 화면을 실행한다. 사용법: ./run_mock.sh [포트] [--fault] [--blocked[=횟수]] [--guard]
set -euo pipefail
cd "$(dirname "$0")"
port=3105
fault=0
blocked=0
guard=0
for argument in "$@"; do
  # --fault를 주면 탐색 중 가상 통신 장애가 한 번 발생한다.
  if [[ "$argument" == "--fault" ]]; then fault=1
  # --blocked를 주면 첫 신고에서 길이 막힌다. --blocked=4면 네 번 연속 막혀 다시 찾기 제한까지 볼 수 있다.
  elif [[ "$argument" == "--blocked" ]]; then blocked=1
  elif [[ "$argument" == --blocked=* ]]; then blocked="${argument#*=}"
  # --guard를 주면 안내 로봇이 오는 동안 물건 확인 불가 알림이 켜졌다가 꺼진다.
  elif [[ "$argument" == "--guard" ]]; then guard=1
  else port="$argument"; fi
done
# ROS 환경이 켜진 터미널에서도 가상환경의 패키지만 쓰게 한다.
unset PYTHONPATH
if [[ ! -x .venv/bin/uvicorn ]]; then
  python3 -m venv .venv
  .venv/bin/pip install -q -r backend/requirements.txt
fi
echo "이용객 화면: http://127.0.0.1:$port"
echo "직원 화면:   http://127.0.0.1:$port/staff   (공항 직원)"
echo "관리자 화면: http://127.0.0.1:$port/admin   (로봇 유지보수)"
echo "계정 추가:   python3 -m backend.accounts add 아이디 --role staff  (관리자는 --role admin)"
.venv/bin/python - <<'PY'
from backend.accounts import ROLE_NAMES, AccountStore, account_path
store = AccountStore(account_path())
for role, name in ROLE_NAMES.items():
    if not store.signup_open(role):
        print(f"{name} 가입: 꺼짐 (관리자 화면의 '회원가입 인증코드'에서 정하면 켜짐)")
PY
echo "끝내기:      Ctrl+C"
# 눈으로 볼 수 있게 가상 단계 사이를 기본 3초로 둔다.
ROS_MODE=mock TRACE_FAKE_FAULT="$fault" TRACE_FAKE_BLOCKED="$blocked" TRACE_FAKE_GUARD="$guard" \
  TRACE_FAKE_STEP="${TRACE_FAKE_STEP:-3}" \
  exec .venv/bin/python -m uvicorn backend.main:app --host 127.0.0.1 --port "$port" --log-level warning
