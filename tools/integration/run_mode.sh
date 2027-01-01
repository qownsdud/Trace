#!/usr/bin/env bash
# TRACE 표준 실행 래퍼 (FAKE / HYBRID / REAL, Monitor ON/OFF)
# 기본은 --dry-run으로 정적 preflight와 실행 명령만 출력한다.
# 실제 ROS 실행은 다른 통합 시험이 끝난 뒤 --execute를 명시할 때만 수행한다.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

MODE="fake"
MONITOR="off"
SCENARIO="robot1_finds"
DOMAIN_ID="${ROS_DOMAIN_ID:-220}"
PATROL_DB="${TRACE_PATROL_DB:-${REPO_ROOT}/runtime/logs/patrol.sqlite3}"
EXECUTE="false"

usage() {
  cat <<EOF
사용법: $0 --mode <fake|hybrid|real> [--monitor <on|off>] [--scenario <name>] [--domain-id <id>] [--execute]

옵션:
  --mode       fake | hybrid | real (기본: fake)
  --monitor    on | off (기본: off)
  --scenario   Fake 시나리오 (기본: robot1_finds)
  --domain-id  ROS_DOMAIN_ID (기본: 현재 환경변수 또는 220)
  --execute    실제로 central_system.launch.py를 실행 (미지정 시 dry-run)
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --monitor) MONITOR="$2"; shift 2 ;;
    --scenario) SCENARIO="$2"; shift 2 ;;
    --domain-id) DOMAIN_ID="$2"; shift 2 ;;
    --execute) EXECUTE="true"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "알 수 없는 옵션: $1" >&2; usage; exit 2 ;;
  esac
done

case "${MODE}" in
  fake|hybrid|real) ;;
  *) echo "mode는 fake, hybrid, real 중 하나여야 합니다: ${MODE}" >&2; exit 2 ;;
esac

case "${MONITOR}" in
  on|off) ;;
  *) echo "monitor는 on 또는 off여야 합니다: ${MONITOR}" >&2; exit 2 ;;
esac

USE_MONITOR="false"
if [[ "${MONITOR}" == "on" ]]; then
  USE_MONITOR="true"
fi

echo "[1/2] 정적 Preflight 실행 (mode=${MODE}, monitor=${MONITOR})"
ROS_DOMAIN_ID="${DOMAIN_ID}" TRACE_PATROL_DB="${PATROL_DB}" \
  python3 "${SCRIPT_DIR}/preflight.py" --mode "${MODE}" --monitor "${MONITOR}" || {
    echo "[중단] Preflight FAIL 항목이 있어 실행을 중지합니다." >&2
    exit 1
  }

echo ""
echo "[2/2] 모드별 표준 실행 명령 (mode=${MODE}, monitor=${MONITOR}, ROS_DOMAIN_ID=${DOMAIN_ID})"
if [[ "${MODE}" == "fake" ]]; then
  LAUNCH_CMD=(
    ros2 launch trace_bringup central_system.launch.py
    "use_coordinator:=true"
    "use_fake_navigation:=true"
    "use_fake_perception:=true"
    "use_health_monitor:=${USE_MONITOR}"
    "scenario:=${SCENARIO}"
    "patrol_db_path:=${PATROL_DB}"
  )
  echo "  # 터미널 A (관제 + 가짜 주행/비전):"
  echo "  export ROS_DOMAIN_ID=${DOMAIN_ID}"
  echo "  export TRACE_PATROL_DB=${PATROL_DB}"
  echo "  ${LAUNCH_CMD[*]}"
  echo ""
  echo "  # 터미널 B (실제 Web Gateway/UI):"
  echo "  export ROS_DOMAIN_ID=${DOMAIN_ID}"
  echo "  export TRACE_PATROL_DB=${PATROL_DB}"
  echo "  cd ${REPO_ROOT}/ros2_ws/src/trace_ui && ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106"
elif [[ "${MODE}" == "hybrid" ]]; then
  LAUNCH_CMD=(
    ros2 launch trace_bringup central_system.launch.py
    "use_coordinator:=true"
    "use_fake_perception:=true"
    "use_health_monitor:=${USE_MONITOR}"
    "scenario:=${SCENARIO}"
    "patrol_db_path:=${PATROL_DB}"
  )
  echo "  # [로봇 PC A/B 또는 관제 PC] 1) Localization + Nav2:"
  echo "  ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1"
  echo "  ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2"
  echo "  # 2) 실제 주행 노드 2대:"
  echo "  ros2 launch trace_bringup robots_bringup.launch.py mode:=dual"
  echo "  # 3) 관제 + 가짜 비전 (실물 로봇 보호: use_fake_navigation:=false 유지):"
  echo "  ${LAUNCH_CMD[*]}"
  echo "  # 4) 실제 Web Gateway/UI (ROS_MODE=real):"
  echo "  cd ${REPO_ROOT}/ros2_ws/src/trace_ui && ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106"
else
  LAUNCH_CMD=(
    ros2 launch trace_bringup central_system.launch.py
    "use_coordinator:=true"
    "use_perception:=true"
    "use_health_monitor:=${USE_MONITOR}"
    "patrol_db_path:=${PATROL_DB}"
  )
  echo "  # [로봇 PC A/B] 1) Localization + Nav2 + 실제 주행 노드:"
  echo "  ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot1"
  echo "  ros2 launch trace_bringup robot_nav_stack.launch.py robot_ns:=robot2"
  echo "  ros2 launch trace_bringup robots_bringup.launch.py mode:=dual"
  echo "  # [관제/비전 PC] 2) 관제 + 실제 비전 (로봇별 네임스페이스 + perception.yaml 자동 적용):"
  echo "  ${LAUNCH_CMD[*]}"
  echo "  # 3) 실제 Web Gateway/UI (ROS_MODE=real):"
  echo "  cd ${REPO_ROOT}/ros2_ws/src/trace_ui && ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106"
fi

if [[ "${EXECUTE}" != "true" ]]; then
  echo ""
  echo "[DRY-RUN 완료] 실제 실행을 원하면 기존 ROS 시험 종료 확인 후 --execute 옵션을 추가하세요."
  exit 0
fi

if [[ "${MODE}" != "fake" ]]; then
  echo "[안전 보호] HYBRID/REAL 모드는 실물 로봇 이동이 발생할 수 있으므로 래퍼 자동 실행을 차단합니다." >&2
  echo "위 출력 명령을 현장 안전 담당자 입회 하에 터미널별로 실행하세요." >&2
  exit 1
fi

export ROS_DOMAIN_ID="${DOMAIN_ID}"
export TRACE_PATROL_DB="${PATROL_DB}"
mkdir -p "$(dirname "${PATROL_DB}")"
exec "${LAUNCH_CMD[@]}"
