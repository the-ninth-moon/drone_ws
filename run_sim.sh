#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_ROOT="${PX4_ROOT:-/home/nvidia/PX4}"
PX4_INSTANCE="${PX4_INSTANCE:-0}"
HEADLESS="${HEADLESS:-1}"
CONNECTION_URI="${CONNECTION_URI:-udpin://0.0.0.0:14540}"
LOG_DIR="${LOG_DIR:-/tmp/drone_px4}"
PX4_SIM_MODEL_NAME="${PX4_SIM_MODEL_NAME:-iris}"
PX4_SIM_WORLD="${PX4_SIM_WORLD:-empty}"
PX4_SIM_MODEL="gazebo-classic_${PX4_SIM_MODEL_NAME}"

PX4_AUTOPILOT_DIR="${PX4_ROOT}/PX4-Autopilot"
PX4_BUILD_DIR="${PX4_AUTOPILOT_DIR}/build/px4_sitl_default"
PX4_BIN="${PX4_BUILD_DIR}/bin/px4"
PX4_ROOTFS="${PX4_BUILD_DIR}/rootfs"
PX4_SOCKET="/tmp/px4-sock-${PX4_INSTANCE}"
SETUP_GAZEBO="${PX4_AUTOPILOT_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash"
MODELS_DIR="${PX4_AUTOPILOT_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
WORLDS_DIR="${PX4_AUTOPILOT_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds"
MODEL_SDF="${MODELS_DIR}/${PX4_SIM_MODEL_NAME}/${PX4_SIM_MODEL_NAME}.sdf"
WORLD_PATH="${WORLDS_DIR}/${PX4_SIM_WORLD}.world"

mkdir -p "${LOG_DIR}" "${PX4_ROOTFS}"
export PYTHONUNBUFFERED=1
export ROS_LOG_DIR="${ROS_LOG_DIR:-${LOG_DIR}/ros}"
mkdir -p "${ROS_LOG_DIR}"

source /opt/ros/noetic/setup.bash
source "${ROOT_DIR}/devel/setup.bash"
set -u

if [[ ! -x "${PX4_BIN}" || ! -f "${SETUP_GAZEBO}" ]]; then
  echo "PX4 SITL Gazebo Classic build not found: ${PX4_BIN}" >&2
  exit 2
fi
if [[ ! -f "${MODEL_SDF}" ]]; then
  echo "PX4 Gazebo Classic model not found: ${MODEL_SDF}" >&2
  exit 2
fi
if [[ ! -f "${WORLD_PATH}" ]]; then
  echo "PX4 Gazebo Classic world not found: ${WORLD_PATH}" >&2
  exit 2
fi
if pgrep -x gzserver >/dev/null 2>&1; then
  echo "gzserver is already running; run ${ROOT_DIR}/stop_sim.sh first" >&2
  exit 2
fi

if [[ -S "${PX4_SOCKET}" ]] && command -v fuser >/dev/null 2>&1 \
    && ! fuser "${PX4_SOCKET}" >/dev/null 2>&1; then
  echo "Removing stale PX4 instance socket: ${PX4_SOCKET}" >&2
  rm -f "${PX4_SOCKET}"
fi
PX4_LOCK="/tmp/px4_lock-${PX4_INSTANCE}"
if [[ -f "${PX4_LOCK}" ]] && ! pgrep -x "px4" >/dev/null 2>&1; then
  rm -f "${PX4_LOCK}"
fi

GZSERVER_PID=""
GZCLIENT_PID=""
PX4_PID=""
NODE_PID=""

cleanup() {
  set +e
  [[ -n "${NODE_PID}" ]] && kill -INT "${NODE_PID}" 2>/dev/null
  for _ in $(seq 1 10); do
    [[ -n "${NODE_PID}" ]] && kill -0 "${NODE_PID}" 2>/dev/null || break
    sleep 1
  done
  [[ -n "${NODE_PID}" ]] && kill "${NODE_PID}" 2>/dev/null
  [[ -n "${PX4_PID}" ]] && kill "${PX4_PID}" 2>/dev/null
  [[ -n "${GZCLIENT_PID}" ]] && kill "${GZCLIENT_PID}" 2>/dev/null
  [[ -n "${GZSERVER_PID}" ]] && kill "${GZSERVER_PID}" 2>/dev/null
  wait "${NODE_PID}" 2>/dev/null
  wait "${PX4_PID}" 2>/dev/null
  wait "${GZCLIENT_PID}" 2>/dev/null
  wait "${GZSERVER_PID}" 2>/dev/null
  if [[ -S "${PX4_SOCKET}" ]] && command -v fuser >/dev/null 2>&1 \
      && ! fuser "${PX4_SOCKET}" >/dev/null 2>&1; then
    rm -f "${PX4_SOCKET}"
  fi
}
trap cleanup EXIT INT TERM

export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:-}"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"
set +u
source "${SETUP_GAZEBO}" "${PX4_AUTOPILOT_DIR}" "${PX4_BUILD_DIR}"
set -u
export PX4_SIM_MODEL
export PX4_SIM_WORLD

echo "Starting Gazebo Classic server (${PX4_SIM_WORLD}.world)"
gzserver "${WORLD_PATH}" >"${LOG_DIR}/gzserver.log" 2>&1 &
GZSERVER_PID=$!

SPAWNED=0
for _ in $(seq 1 30); do
  if ! kill -0 "${GZSERVER_PID}" 2>/dev/null; then
    echo "gzserver exited; see ${LOG_DIR}/gzserver.log" >&2
    exit 1
  fi
  if timeout 3 gz topic -l 2>/dev/null | grep -q "/factory"; then
    timeout 5 gz model --verbose --spawn-file="${MODEL_SDF}" --model-name="${PX4_SIM_MODEL_NAME}" -x 0 -y 0 -z 0.2 >>"${LOG_DIR}/gzserver.log" 2>&1 || true
    if timeout 3 gz model --info -m "${PX4_SIM_MODEL_NAME}" >/dev/null 2>&1; then
      SPAWNED=1
      break
    fi
  fi
  sleep 1
done
if [[ "${SPAWNED}" != "1" ]]; then
  echo "Timed out spawning ${PX4_SIM_MODEL_NAME} in Gazebo Classic; see ${LOG_DIR}/gzserver.log" >&2
  exit 1
fi

if [[ "${HEADLESS}" == "0" && -n "${DISPLAY:-}" ]]; then
  echo "Starting Gazebo Classic GUI"
  gzclient --gui-client-plugin libgazebo_user_camera_plugin.so >"${LOG_DIR}/gzclient.log" 2>&1 &
  GZCLIENT_PID=$!
fi

echo "Starting PX4 SITL (instance ${PX4_INSTANCE}, model ${PX4_SIM_MODEL})"
(
  cd "${PX4_ROOTFS}"
  exec "${PX4_BIN}" -i "${PX4_INSTANCE}" -d "${PX4_BUILD_DIR}/etc"
) > >(sed -u -e 's/\r/\n/g' -e '/pxh>/d' >"${LOG_DIR}/px4.log") 2>&1 &
PX4_PID=$!

echo "Starting drone_px4_node (${CONNECTION_URI})"
roslaunch drone_bringup drone_px4.launch \
  config:="${ROOT_DIR}/src/drone_bringup/config/sitl.yaml" \
  connection_uri:="${CONNECTION_URI}" \
  >"${LOG_DIR}/drone_px4_node.log" 2>&1 &
NODE_PID=$!

echo "Waiting for PX4 MAVLink connection (HEADLESS=${HEADLESS})..."
CONNECTED=0
for _ in $(seq 1 90); do
  if ! kill -0 "${GZSERVER_PID}" 2>/dev/null; then
    echo "gzserver exited; see ${LOG_DIR}/gzserver.log" >&2
    exit 1
  fi
  if ! kill -0 "${PX4_PID}" 2>/dev/null; then
    echo "PX4 SITL exited; see ${LOG_DIR}/px4.log" >&2
    exit 1
  fi
  if ! kill -0 "${NODE_PID}" 2>/dev/null; then
    echo "drone_px4_node exited; see ${LOG_DIR}/drone_px4_node.log" >&2
    exit 1
  fi
  if grep -q "connected to ${CONNECTION_URI}" "${LOG_DIR}/drone_px4_node.log" 2>/dev/null \
      || grep -q "connected to ${CONNECTION_URI}" "${ROS_LOG_DIR}/latest/rosout.log" 2>/dev/null; then
    CONNECTED=1
    break
  fi
  sleep 1
done
if [[ "${CONNECTED}" != "1" ]]; then
  echo "Still waiting for PX4 MAVLink; inspect ${LOG_DIR}/drone_px4_node.log" >&2
else
  echo "PX4 MAVLink connected; ROS 1 interfaces are ready"
fi

wait "${NODE_PID}"
