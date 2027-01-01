#!/usr/bin/env bash
# Mock으로 가능한 시험을 모두 실행한다. 사용법: ./check_mock.sh [결과 폴더]
set -uo pipefail
output="$(realpath -m "${1:-$(mktemp -d /tmp/trace_check.XXXXXX)}")"
cd "$(dirname "$0")"
mkdir -p "$output"
unset PYTHONPATH
python=.venv/bin/python
if ! "$python" -c "import fastapi, httpx, playwright, pytest, websockets" 2>/dev/null; then
  python3 -m venv .venv
  .venv/bin/pip install -q -r backend/requirements.txt -r test/requirements.txt || exit 1
fi

# 회원가입 시험에만 쓰는 값이다. 실제 인증코드를 쓰지 않는다.
export TRACE_SIGNUP_CODE=test-code TRACE_ADMIN_SIGNUP_CODE=test-admin-code
servers=()
# 이 스크립트가 켠 서버만 끝낸다.
trap 'kill "${servers[@]}" 2>/dev/null' EXIT

# 입력: 이름, 통신 장애 여부(0/1), 길이 막히는 미션 수. 물건 확인 불가 알림은 길 막힘 서버에서만 켠다.
# 빈 포트에 임시 DB를 쓰는 시나리오 서버를 켜고 주소를 address에 담는다.
start_server() {
  local port
  port="$("$python" -c 'import socket; s = socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')"
  address="http://127.0.0.1:$port"
  # 시험 계정은 임시 DB에만 만든다.
  export TRACE_ADMIN_DB="$output/data_$1/admin.sqlite3"
  for role in staff admin; do echo test-pw | "$python" -m backend.accounts add tester --role "$role" >/dev/null; done
  TRACE_UI_DATA="$output/data_$1" TRACE_PATROL_DB="$output/data_$1/patrol.sqlite3" \
    ROS_MODE=mock TRACE_FAKE_FAULT="$2" TRACE_FAKE_BLOCKED="$3" TRACE_FAKE_GUARD="$(( $3 > 0 ))" TRACE_FAKE_STEP=1 \
    "$python" -m uvicorn backend.main:app --host 127.0.0.1 --port "$port" --log-level warning \
    >"$output/server_$1.log" 2>&1 &
  servers+=("$!")
  for _ in $(seq 50); do
    if "$python" -c "import urllib.request as u; u.urlopen('$address/api/zones', timeout=1)" 2>/dev/null; then return; fi
    sleep 0.2
  done
  echo "서버를 켜지 못했습니다: $output/server_$1.log"
  exit 1
}

# 미션은 한 번에 하나만 가능하므로 시험마다 다른 서버를 쓰고 동시에 실행한다.
declare -A jobs
run() { local name="$1"; shift; "$@" >"$output/$name.log" 2>&1 & jobs[$name]=$!; }
run storage env PYTHONPATH=../trace_storage "$python" -m pytest ../trace_storage/test -q -p no:cacheprovider
run gateway "$python" -m pytest test -q -p no:cacheprovider
start_server api 1 0; run roundtrip "$python" test/verify_gateway.py "$address" --transport mock --fault
start_server old 1 0; run old_view "$python" test/verify_browser.py "$address" --fault
start_server views 1 0; run views "$python" test/verify_views.py "$address" --screenshots "$output/screenshots"
start_server language 0 0; run language "$python" test/verify_language.py "$address" --screenshots "$output/screenshots"
start_server blocked 0 4; run blocked "$python" test/verify_gateway.py "$address" --transport mock --blocked
start_server retry 0 4; run retry "$python" test/verify_retry.py "$address" --screenshots "$output/screenshots"

failed=0
declare -A titles=([storage]="순찰·미해결 DB 단위테스트" [gateway]="Gateway API 단위테스트"
  [roundtrip]="Gateway 전체 흐름" [blocked]="길 막힘 횟수와 연락처" [old_view]="기존 검증 화면" [views]="이용객·직원 화면" [language]="이용객 화면 6개 언어" [retry]="길 막힘·물건 확인 불가 화면")
for name in storage gateway roundtrip blocked old_view views language retry; do
  if wait "${jobs[$name]}"; then result="통과"; else result="실패"; failed=1; fi
  echo "[$result] ${titles[$name]}"
  if [[ "$result" == "실패" ]]; then tail -n 25 "$output/$name.log"; else grep -E "PASS|passed" "$output/$name.log" | sed 's/^/    /'; fi
done
echo "기록: $output"
exit "$failed"
