#!/usr/bin/env bash
set -Ee -o pipefail
# PX4 SITL + 深度相机 + drone_px4_node 一键启动脚本
#
# 相比 run_sim.sh 增加了：
# - gz_x500_depth 模型（集成 320×240 RGB + Depth 相机）
# - gz_camera_bridge 将 Gazebo 相机桥接到 ROS2 话题
# - /camera/gazebo/color 和 /camera/gazebo/depth

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_ROOT="${PX4_ROOT:-/home/nvidia/PX4}"
PX4_INSTANCE="${PX4_INSTANCE:-0}"
CONNECTION_URI="${CONNECTION_URI:-udpin://0.0.0.0:14540}"
LOG_DIR="${LOG_DIR:-/tmp/drone_px4}"
PX4_MODEL_PATH="${PX4_MODEL_PATH:-}"
PX4_AUTOPILOT_DIR="${PX4_ROOT}/PX4-Autopilot"
PX4_BUILD_DIR="${PX4_AUTOPILOT_DIR}/build/px4_sitl_default"
PX4_BIN="${PX4_BUILD_DIR}/bin/px4"
PX4_SOCKET="/tmp/px4-sock-${PX4_INSTANCE}"
CAMERA_WS="${PX4_ROOT}/ros2_ws"
CAMERA_MODEL_PATH="${PX4_MODEL_PATH:-${PX4_AUTOPILOT_DIR}/Tools/simulation/gz/models}"
CAMERA_MODEL_NAME="x500_depth_${PX4_INSTANCE}"
CAMERA_MODEL_OVERLAY="${LOG_DIR}/camera_models"
CAMERA_X500_SDF="${CAMERA_MODEL_OVERLAY}/x500/model.sdf"
mkdir -p "${LOG_DIR}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${LOG_DIR}/ros}"
mkdir -p "${ROS_LOG_DIR}"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
# Keep local SITL separate from a real vehicle's ROS graph, exactly like
# run_sim.sh.  Without this the camera SITL would share domain 0 with an
# onboard hardware stack.
SITL_ROS_DOMAIN_ID="${SITL_ROS_DOMAIN_ID:-42}"
export ROS_DOMAIN_ID="${SITL_ROS_DOMAIN_ID}"

source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
# Camera bridge lives in the PX4 ROS 2 workspace.
if [[ -f "${CAMERA_WS}/install/setup.bash" ]]; then
  source "${CAMERA_WS}/install/setup.bash"
fi
set -u

if [[ ! -x "${PX4_BIN}" || ! -f "${PX4_BUILD_DIR}/rootfs/gz_env.sh" ]]; then
  echo "PX4 SITL build not found: ${PX4_BIN}" >&2
  exit 2
fi

if [[ "${PX4_INSTANCE}" == "0" && "${PX4_SIM_MODEL:-gz_x500_depth}" == "gz_x500_depth" ]]; then
  CAMERA_MODEL_SDF="${CAMERA_MODEL_PATH}/x500_depth/model.sdf"
  CAMERA_X500_SOURCE="${CAMERA_MODEL_PATH}/x500/model.sdf"
  if [[ ! -f "${CAMERA_MODEL_SDF}" ]]; then
    echo "PX4 depth camera model not found: ${CAMERA_MODEL_SDF}" >&2
    exit 2
  fi
  if [[ ! -f "${CAMERA_X500_SOURCE}" ]] \
      || ! grep -q '<robotNamespace>x500_0</robotNamespace>' "${CAMERA_X500_SOURCE}"; then
    echo "PX4 base x500 model is not prepared with the x500_0 motor namespace:" >&2
    echo "  ${CAMERA_X500_SOURCE}" >&2
    exit 2
  fi
fi

# x500_depth includes the base x500 model, but Gazebo names the resulting
# vehicle x500_depth_<instance>.  Copy only the base model into a temporary
# overlay and rewrite its motor namespace for this camera instance.  The
# repository/PX4 base model is never modified, so run_sim.sh remains valid.
mkdir -p "$(dirname "${CAMERA_X500_SDF}")"
sed "s#<robotNamespace>x500_0</robotNamespace>#<robotNamespace>${CAMERA_MODEL_NAME}</robotNamespace>#g" \
  "${CAMERA_MODEL_PATH}/x500/model.sdf" >"${CAMERA_X500_SDF}"
cp "${CAMERA_MODEL_PATH}/x500/model.config" "$(dirname "${CAMERA_X500_SDF}")/model.config"
for asset_dir in materials meshes thumbnails; do
  ln -sfn "${CAMERA_MODEL_PATH}/x500/${asset_dir}" \
    "${CAMERA_MODEL_OVERLAY}/x500/${asset_dir}"
done

# PX4 uses a local instance socket to prevent duplicate SITL instances.  A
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
  [[ -n "${BRIDGE_PID:-}" ]] && kill -INT "${BRIDGE_PID}" 2>/dev/null
  for _ in $(seq 1 10); do
    [[ -n "${NODE_PID:-}" ]] && kill -0 "${NODE_PID}" 2>/dev/null || break
    sleep 1
  done
  [[ -n "${NODE_PID:-}" ]] && kill "${NODE_PID}" 2>/dev/null
  [[ -n "${BRIDGE_PID:-}" ]] && kill "${BRIDGE_PID}" 2>/dev/null
  [[ -n "${PX4_PID:-}" ]] && kill "${PX4_PID}" 2>/dev/null
  wait "${NODE_PID:-}" 2>/dev/null
  wait "${BRIDGE_PID:-}" 2>/dev/null
  wait "${PX4_PID:-}" 2>/dev/null
  if [[ -S "${PX4_SOCKET}" ]] && command -v fuser >/dev/null 2>&1 \
      && ! fuser "${PX4_SOCKET}" >/dev/null 2>&1; then
    rm -f "${PX4_SOCKET}"
  fi
}
trap cleanup EXIT INT TERM

echo "Starting PX4 SITL + depth camera (instance ${PX4_INSTANCE})"
(
  export GZ_IP=127.0.0.1
  # gz_env.sh appends to this variable and is sourced with nounset enabled.
  export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
  source "${PX4_BUILD_DIR}/rootfs/gz_env.sh"
  # Keep the camera model deterministic.  The external PX4-gazebo-models tree
  # may contain another x500_depth definition and must not override this one.
  export GZ_SIM_RESOURCE_PATH="${CAMERA_MODEL_OVERLAY}:${CAMERA_MODEL_PATH}:${PX4_GZ_WORLDS}"
  export PX4_GZ_WORLD="${PX4_GZ_WORLD:-default}"
  export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500_depth}"
  cd "${PX4_AUTOPILOT_DIR}"
  exec "${PX4_BIN}" -i "${PX4_INSTANCE}" -d -w "${PX4_BUILD_DIR}"
) \
  > >(sed -u -e 's/\r/\n/g' -e '/pxh>/d' >>"${LOG_DIR}/px4_camera.log") 2>&1 &
PX4_PID=$!

# Wait for the depth camera topic to appear in Gazebo before starting the
# bridge, otherwise the bridge exits immediately.
echo "Waiting for x500 depth camera model to spawn..."
CAMERA_READY=0
for _ in $(seq 1 30); do
  if ! kill -0 "${PX4_PID}" 2>/dev/null; then
    echo "PX4 SITL exited; see ${LOG_DIR}/px4_camera.log" >&2
    exit 1
  fi
  if gz topic -l 2>/dev/null | grep -q "depth_camera"; then
    echo "depth camera model ready"
    CAMERA_READY=1
    break
  fi
  sleep 2
done
if [[ "${CAMERA_READY}" != "1" ]]; then
  echo "Depth camera topic did not appear; see ${LOG_DIR}/px4_camera.log" >&2
  exit 1
fi

echo "Starting camera bridge (Gazebo → ROS 2)"
ros2 run gz_camera_bridge gz_camera_bridge_node \
  >"${LOG_DIR}/camera_bridge.log" 2>&1 &
BRIDGE_PID=$!

echo "Starting drone_px4_node (${CONNECTION_URI})"
ros2 run drone_px4_node drone_px4_node --ros-args \
  --params-file "${ROOT_DIR}/src/drone_bringup/config/sitl.yaml" \
  -p connection_uri:="${CONNECTION_URI}" \
  >"${LOG_DIR}/drone_px4_node.log" 2>&1 &
NODE_PID=$!

echo "Waiting for PX4 MAVLink connection..."
CONNECTED=0
for _ in $(seq 1 90); do
  if ! kill -0 "${PX4_PID}" 2>/dev/null; then
    echo "PX4 SITL exited; see ${LOG_DIR}/px4_camera.log" >&2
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

echo ""
echo "============================================"
echo "  Camera topics:"
echo "  /camera/gazebo/color  (320x240 RGB)"
echo "  /camera/gazebo/depth  (320x240 Depth)"
echo ""
echo "  Control:  ./drone_control.sh"
echo "  Web:      ./drone_web.sh"
echo "  Stop:     ./stop_sim.sh"
echo "============================================"

wait "${NODE_PID}"
