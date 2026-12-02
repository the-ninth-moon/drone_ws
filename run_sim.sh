#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_ROOT="${PX4_ROOT:-/home/nvidia/PX4}"
PX4_INSTANCE="${PX4_INSTANCE:-0}"
HEADLESS="${HEADLESS:-0}"
CONNECTION_URI="${CONNECTION_URI:-udpin://0.0.0.0:14540}"
LOG_DIR="${LOG_DIR:-/tmp/drone_px4}"
PX4_MODEL_PATH="${PX4_MODEL_PATH:-}"
PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500}"
# Keep local SITL separate from a real vehicle's ROS graph on this computer.
# The v2.1 agent launcher uses the same default.
SITL_ROS_DOMAIN_ID="${SITL_ROS_DOMAIN_ID:-42}"
PX4_AUTOPILOT_DIR="${PX4_ROOT}/PX4-Autopilot"
PX4_BUILD_DIR="${PX4_AUTOPILOT_DIR}/build/px4_sitl_default"
PX4_BIN="${PX4_BUILD_DIR}/bin/px4"
PX4_SOCKET="/tmp/px4-sock-${PX4_INSTANCE}"
mkdir -p "${LOG_DIR}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${LOG_DIR}/ros}"
mkdir -p "${ROS_LOG_DIR}"
export ROS_DOMAIN_ID="${SITL_ROS_DOMAIN_ID}"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"

source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

if [[ ! -x "${PX4_BIN}" || ! -f "${PX4_BUILD_DIR}/rootfs/gz_env.sh" ]]; then
  echo "PX4 SITL build not found: ${PX4_BIN}" >&2
  exit 2
fi

# In this PX4/Gazebo Garden setup the motor plugins must use the concrete
# model instance namespace.  The camera experiment changed this to the
# literal ``__model__`` token, which left the vehicle on the ground while the
# motor topic still reported commands.  Validate the stock model before
# spawning background processes so the error is immediate and visible.
if [[ "${PX4_INSTANCE}" == "0" && "${PX4_SIM_MODEL}" == "gz_x500" ]]; then
  MODEL_SDF="${PX4_MODEL_PATH:-${PX4_AUTOPILOT_DIR}/Tools/simulation/gz/models}/x500/model.sdf"
  if [[ ! -f "${MODEL_SDF}" ]]; then
    echo "PX4 x500 model not found: ${MODEL_SDF}" >&2
    exit 2
  fi
  if ! grep -q '<robotNamespace>x500_0</robotNamespace>' "${MODEL_SDF}"; then
    echo "PX4 x500 model namespace is invalid; expected x500_0 in ${MODEL_SDF}" >&2
    echo "Restore the base model before running run_sim.sh (camera model is separate)." >&2
    exit 2
  fi
fi

# PX4 uses a local instance socket to prevent duplicate SITL instances. A
# forced/aborted launch can leave that socket behind even though no PX4
# process owns it; remove only that provably stale case.
if [[ -S "${PX4_SOCKET}" ]] && command -v fuser >/dev/null 2>&1 \
    && ! fuser "${PX4_SOCKET}" >/dev/null 2>&1; then
  echo "Removing stale PX4 instance socket: ${PX4_SOCKET}" >&2
  rm -f "${PX4_SOCKET}"
fi

cleanup() {
  set +e
  [[ -n "${NODE_PID:-}" ]] && kill -INT "${NODE_PID}" 2>/dev/null
  for _ in $(seq 1 10); do
    [[ -n "${NODE_PID:-}" ]] && kill -0 "${NODE_PID}" 2>/dev/null || break
    sleep 1
  done
  [[ -n "${NODE_PID:-}" ]] && kill "${NODE_PID}" 2>/dev/null
  [[ -n "${PX4_PID:-}" ]] && kill "${PX4_PID}" 2>/dev/null
  wait "${NODE_PID:-}" 2>/dev/null
  wait "${PX4_PID:-}" 2>/dev/null
  # Gazebo is started by PX4, so killing PX4 orphans it; a leftover world makes
  # the next launch reuse it and never open a window.
  if [[ "${PX4_INSTANCE}" == "0" ]]; then
    pkill -f "gz sim -g" 2>/dev/null
    pkill -f "gz sim .*${PX4_GZ_WORLD:-default}\.sdf" 2>/dev/null
  fi
  if [[ -S "${PX4_SOCKET}" ]] && command -v fuser >/dev/null 2>&1 \
      && ! fuser "${PX4_SOCKET}" >/dev/null 2>&1; then
    rm -f "${PX4_SOCKET}"
  fi
}
trap cleanup EXIT INT TERM

echo "Starting PX4 SITL (instance ${PX4_INSTANCE}, ROS domain ${ROS_DOMAIN_ID})"
(
  export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
  source "${PX4_BUILD_DIR}/rootfs/gz_env.sh"
  # The camera workspace adds an external x500 model with the same model name.
  # It has a different actuator/plugin layout and can make the stock PX4 x500
  # spin motors without producing stable thrust.  The base SITL must resolve
  # x500 from PX4's own model directory only.
  MODEL_PATH="${PX4_MODEL_PATH:-${PX4_GZ_MODELS}}"
  RESOURCE_PATH="${MODEL_PATH}"
  if [[ -n "${GZ_EXTRA_RESOURCE_PATH:-}" ]]; then
    RESOURCE_PATH="${RESOURCE_PATH}:${GZ_EXTRA_RESOURCE_PATH}"
  fi
  export GZ_SIM_RESOURCE_PATH="${RESOURCE_PATH}:${PX4_GZ_WORLDS}"
  export PX4_GZ_WORLD="${PX4_GZ_WORLD:-default}"
  export PX4_SIM_MODEL
  # PX4 starts the Gazebo GUI when HEADLESS is unset.  The old external
  # launcher treated HEADLESS=0 as still enabled, so launch PX4 directly.
  if [[ "${HEADLESS}" == "1" ]]; then
    export HEADLESS=1
  else
    unset HEADLESS
  fi
  cd "${PX4_AUTOPILOT_DIR}"
  exec "${PX4_BIN}" -i "${PX4_INSTANCE}" -w "${PX4_BUILD_DIR}"
) \
  > >(sed -u -e 's/\r/\n/g' -e '/pxh>/d' >>"${LOG_DIR}/px4.log") 2>&1 &
PX4_PID=$!

echo "Starting drone_px4_node (${CONNECTION_URI})"
ros2 run drone_px4_node drone_px4_node --ros-args \
  --params-file "${ROOT_DIR}/src/drone_bringup/config/sitl.yaml" \
  -p connection_uri:="${CONNECTION_URI}" \
  >"${LOG_DIR}/drone_px4_node.log" 2>&1 &
NODE_PID=$!

echo "Waiting for PX4 MAVLink connection (Gazebo GUI: HEADLESS=${HEADLESS})..."
CONNECTED=0
for _ in $(seq 1 90); do
  if ! kill -0 "${PX4_PID}" 2>/dev/null; then
    echo "PX4 SITL exited; see ${LOG_DIR}/px4.log" >&2
    exit 1
  fi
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

wait "${NODE_PID}"
