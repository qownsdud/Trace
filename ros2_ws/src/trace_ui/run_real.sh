#!/usr/bin/env bash
# 실제 ROS 토픽과 서비스에 연결해 화면을 실행한다. 사용법: ./run_real.sh [포트] [--check]
# --check는 로봇 토픽이 보이는지만 확인하고 서버는 켜지 않는다.
set -eo pipefail   # ROS의 setup.bash가 빈 변수를 읽으므로 -u는 쓰지 않는다.
cd "$(dirname "$0")"
here="$PWD"
workspace="$(cd ../.. && pwd)"
port=3105
check=0
coordinator=0
for argument in "$@"; do
  if [[ "$argument" == "--check" ]]; then check=1
  elif [[ "$argument" =~ ^[0-9]+$ ]]; then port="$argument"
  else echo "모르는 옵션입니다: $argument (사용법: ./run_real.sh [포트] [--check])" >&2; exit 2; fi
done

# 1. ROS와 메시지를 준비한다. 이미 불러온 터미널에서는 그대로 쓴다.
if ! command -v ros2 >/dev/null; then
  [[ -f /opt/ros/jazzy/setup.bash ]] || { echo "ROS 2 Jazzy가 없습니다. 관제 PC에서 실행해 주세요." >&2; exit 1; }
  source /opt/ros/jazzy/setup.bash
fi
# 예전에 빌드한 메시지에는 결과 코드나 도크 복귀 번호가 없어 함께 확인한다.
ready() {
  python3 -c "
from trace_interfaces.action import ExecuteRoute
from trace_interfaces.msg import MissionUiState
from trace_interfaces.srv import SubmitLostItem
MissionUiState.RESULT_NOT_FOUND, ExecuteRoute.Goal.TASK_RETURN_DOCK, SubmitLostItem.Request().report_id" 2>/dev/null
}
if ! ready && [[ -f "$workspace/install/setup.bash" ]]; then source "$workspace/install/setup.bash"; fi
if ! ready; then
  echo "ROS 메시지(trace_interfaces)를 빌드합니다. 처음 한 번은 1분쯤 걸립니다."
  (cd "$workspace" && colcon build --packages-select trace_interfaces)
  source "$workspace/install/setup.bash"
  ready || { echo "메시지를 불러오지 못했습니다. 새 터미널에서 다시 실행해 주세요." >&2; exit 1; }
fi

# 2. 로봇 토픽을 찾는다. 오래된 목록을 피하려고 ROS 데몬을 쓰지 않는다.
echo "로봇 토픽을 찾는 중입니다. (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, Discovery 서버: ${ROS_DISCOVERY_SERVER:-사용 안 함})"
found="$(mktemp -d)"
trap 'rm -rf "$found"' EXIT
ros2 topic list -v --include-hidden-topics --no-daemon --spin-time 6 >"$found/all" 2>"$found/error" & topics=$!
ros2 service list --no-daemon --spin-time 6 >"$found/services" 2>/dev/null & services=$!
wait "$topics" || { cat "$found/error" >&2; exit 1; }
wait "$services" || true
# 관제처럼 듣기만 하는 노드가 있어도 이름이 나오므로, 실제로 보내는 토픽만 남긴다.
sed -n '/^Published topics:/,/^Subscribed topics:/s/^ \* \(.*\]\) .*/\1/p' "$found/all" >"$found/topics"

has() { grep -qE "^$1 " "$found/topics"; }
for robot in robot1 robot2; do
  echo "[$robot]"
  for item in "robot_pose:위치" "execute_route/_action/feedback:주행 진행" "plan:경로 계획" "perception/status:비전 상태" "dock_status:도킹 상태"; do
    if has "/$robot/${item%%:*}"; then echo "  보임   ${item#*:}"; else echo "  없음   ${item#*:}"; fi
  done
done

if grep -q '/dock_status ' "$found/topics" && ! python3 -c "from irobot_create_msgs.msg import DockStatus" 2>/dev/null; then
  echo "도킹 상태를 읽을 메시지가 이 PC에 없습니다. 설치: sudo apt install ros-jazzy-irobot-create-msgs"
fi

# 3. 카메라 토픽을 고른다. 직접 정한 값, 설정 파일의 값, 찾은 RGB 토픽 순서로 쓴다.
cameras="$(sed -nE 's#^/robot[12](/.*) \[sensor_msgs/msg/CompressedImage\]$#\1#p' "$found/topics" | grep -viE 'depth|stereo|left|right' | sort -u || true)"
if [[ -n "${TRACE_CAMERA_TOPIC:-}" ]]; then
  echo "카메라: $TRACE_CAMERA_TOPIC (직접 정한 값)"
elif [[ -n "$cameras" ]]; then
  configured="$(sed -nE 's#^ *camera(_rgb)?_topic_template: *"?/\{ns\}([^" ]*).*#\2#p' "$workspace/src/trace_bringup/config/trace_params.yaml" | head -1)"
  if grep -qxF -- "$configured" <<<"$cameras"; then chosen="$configured"
  else chosen="$(grep -iE 'rgb' <<<"$cameras" | head -1 || true)"; chosen="${chosen:-$(head -1 <<<"$cameras")}"; fi
  export TRACE_CAMERA_TOPIC="/{ns}$chosen"
  echo "카메라: $TRACE_CAMERA_TOPIC (자동으로 찾음)"
  if (( $(wc -l <<<"$cameras") > 1 )); then
    echo "  다른 후보: $(grep -vxF -- "$chosen" <<<"$cameras" | sed 's#^#/{ns}#' | paste -sd' ')"
    echo "  화면이 다르면 TRACE_CAMERA_TOPIC으로 직접 정해 주세요."
  fi
else
  echo "카메라: 토픽을 찾지 못했습니다. 카메라를 켠 뒤 이 스크립트를 다시 실행해 주세요."
fi

if ! grep -qE '^/robot[12]/' "$found/topics"; then
  echo
  echo "로봇 토픽이 하나도 보이지 않습니다. 로봇 전원과 이 터미널의 ROS 통신 설정(도메인, Discovery 서버)을 확인해 주세요."
  (( check )) && exit 1
  echo "화면은 켭니다. 로봇이 나중에 연결되면 위치와 경로는 자동으로 나옵니다."
fi
echo
if grep -qx '/ui/submit_request' "$found/services"; then
  echo "관제 노드: 연결됨"
  coordinator=1
  echo "주의! 이용객 화면에서 신고하면 실제 로봇이 움직일 수 있습니다."
else
  echo "관제 노드: 없음 (로봇 상태는 볼 수 있지만 신고는 접수되지 않습니다)"
fi

# 4. 순찰 DB를 관제와 맞춘다. 관제가 쓰는 파일을 읽어야 발견한 물품이 화면에 나온다.
# 가상 데이터와 섞이지 않게 신고 기록을 따로 둔다. 계정과 인증코드는 Mock과 같이 쓴다.
export TRACE_UI_DATA="${TRACE_UI_DATA:-$(cd "$workspace/.." && pwd)/runtime/logs/trace-ui-real}"
export TRACE_PATROL_DB="$(realpath -m "${TRACE_PATROL_DB:-$TRACE_UI_DATA/patrol.sqlite3}")"
if (( coordinator )); then
  used="$(ros2 param get --no-daemon --spin-time 4 --hide-type /trace_coordinator_node patrol_db_path 2>/dev/null | tail -1 || true)"
  if [[ -n "$used" && "$used" != /* ]]; then
    # 상대 경로는 관제를 켠 폴더가 기준이라 실행 중인 관제의 폴더를 찾는다.
    pid="$(pgrep -f 'trace_coordinator/coordinator_node' | head -1 || true)"
    folder="$([[ -n "$pid" ]] && readlink "/proc/$pid/cwd" || true)"
    used="${folder:+$(realpath -m "$folder/$used")}"
  fi
  if [[ -n "$used" && ( -f "$used" || "$used" == "$TRACE_PATROL_DB" ) ]]; then
    export TRACE_PATROL_DB="$used"
    echo "순찰 DB: 관제와 같은 파일을 씁니다. ($used)"
    [[ "$used" != */trace-ui-verification/* ]] || echo "  이 파일에는 Mock의 가상 물품이 섞여 있을 수 있습니다."
  else
    echo "순찰 DB: 관제가 쓰는 파일을 이 PC에서 찾지 못했습니다. 발견한 물품이 화면에 나오지 않을 수 있습니다."
  fi
else
  echo "순찰 DB: 관제를 켤 터미널에서 아래를 먼저 실행하면 같은 파일을 씁니다."
  echo "  export TRACE_PATROL_DB='$TRACE_PATROL_DB'"
fi
(( check )) && exit 0
rm -rf "$found"

# 5. 서버를 켠다. ROS 패키지는 시스템 Python에, 웹 패키지는 가상환경에 있어 함께 쓴다.
if python3 -c "import socket,sys; sys.exit(socket.socket().connect_ex(('127.0.0.1', $port)))"; then
  echo "$port 포트를 다른 서버가 쓰고 있습니다. Mock 서버가 켜져 있으면 Ctrl+C로 끄고 다시 실행해 주세요." >&2
  exit 1
fi
if [[ ! -x "$here/.venv/bin/uvicorn" ]]; then
  env -u PYTHONPATH python3 -m venv .venv
  env -u PYTHONPATH .venv/bin/pip install -q -r backend/requirements.txt
fi
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$(echo "$here"/.venv/lib/python*/site-packages)"
echo "이용객 화면: http://127.0.0.1:$port"
echo "직원 화면:   http://127.0.0.1:$port/staff"
echo "관리자 화면: http://127.0.0.1:$port/admin   (로봇 위치, 경로, 카메라)"
echo "끝내기:      Ctrl+C"
ROS_MODE=real exec python3 -m uvicorn backend.main:app --host 127.0.0.1 --port "$port" --log-level warning
