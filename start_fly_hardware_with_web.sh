#!/usr/bin/env bash
set -Ee -o pipefail
# 一键启动 PX4 实机连接 + Web 控制面板
#
# 用法:
#   ./start_fly_hardware_with_web.sh [drone_web 参数...]
#
# 例如:
#   ./start_fly_hardware_with_web.sh --port 8000
#
# 环境变量:
#   CONNECTION_URI  MAVLink 连接地址 (默认 serial:///dev/ttyACM0:921600)
#   LOG_DIR         日志目录 (默认 /tmp/drone_px4)
#
# Ctrl-C 会同时停止 drone_px4_node 和 Web 服务器。

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONNECTION_URI="${CONNECTION_URI:-serial:///dev/ttyACM0:921600}"
LOG_DIR="${LOG_DIR:-/tmp/drone_px4}"
mkdir -p "${LOG_DIR}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${LOG_DIR}/ros}"
mkdir -p "${ROS_LOG_DIR}"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"

source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

cleanup() {
  set +e
  trap - EXIT INT TERM
  [[ -n "${WEB_PID:-}" ]] && kill -INT "${WEB_PID}" 2>/dev/null
  [[ -n "${NODE_PID:-}" ]] && kill -INT "${NODE_PID}" 2>/dev/null
  # The ROS node is a child of ``ros2 run`` and the MAVSDK backend is its
  # grandchild, and the Flask dev server does not always exit on SIGINT, so
  # terminate the whole stack by command line.  Otherwise systemd waits for
  # its stop timeout and finally SIGKILLs the service.
  pkill -TERM -f "tools/drone_web/app.py" 2>/dev/null
  pkill -TERM -f "${CONNECTION_URI}" 2>/dev/null
  pkill -TERM -f "hardware.yaml" 2>/dev/null
  sleep 2
  pkill -KILL -f "tools/drone_web/app.py" 2>/dev/null
  pkill -KILL -f "${CONNECTION_URI}" 2>/dev/null
  pkill -KILL -f "hardware.yaml" 2>/dev/null
  wait "${WEB_PID:-}" 2>/dev/null
  wait "${NODE_PID:-}" 2>/dev/null
}
trap cleanup EXIT
trap 'exit 0' INT TERM

echo "Starting drone_px4_node (${CONNECTION_URI})"
"${ROOT_DIR}/run_hardware.sh" \
  >"${LOG_DIR}/drone_px4_node.log" 2>&1 &
NODE_PID=$!

echo "Waiting for PX4 MAVLink connection..."
CONNECTED=0
for _ in $(seq 1 60); do
  if ! kill -0 "${NODE_PID}" 2>/dev/null; then
    echo "drone_px4_node exited; see ${LOG_DIR}/drone_px4_node.log" >&2
    exit 1
  fi
  if grep -q "connected to ${CONNECTION_URI}" "${LOG_DIR}/drone_px4_node.log" 2>/dev/null; then
    CONNECTED=1
    break
  fi
  sleep 1
done
if [[ "${CONNECTED}" != "1" ]]; then
  echo "Still waiting for PX4 MAVLink; inspect ${LOG_DIR}/drone_px4_node.log" >&2
else
  echo "PX4 MAVLink connected; ROS 2 interfaces are ready"
fi

echo "Starting web control panel..."
"${ROOT_DIR}/drone_web.sh" "$@" &
WEB_PID=$!

echo ""
echo "============================================"
echo "  Web control panel: http://localhost:8000"
echo "  Hardware link:     ${CONNECTION_URI}"
echo "  Node log:          ${LOG_DIR}/drone_px4_node.log"
echo "  Stop:              Ctrl-C"
echo "============================================"

wait "${WEB_PID}"
