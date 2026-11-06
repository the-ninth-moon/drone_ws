#!/usr/bin/env bash
set -Ee -o pipefail
# PX4 SITL + 深度相机 + drone_px4_node 一键启动脚本
#
# 相比 run_sim.sh 增加了：
# - gz_x500_depth 模型（RGB + Depth 相机，默认按 D435i 的 480x270／88.7° 生成）
# - gz_camera_bridge 将 Gazebo 相机桥接到 ROS2 话题
# - /camera/gazebo/color 和 /camera/gazebo/depth
#
# 相机参数要和实机一致，否则 YOPO 在仿真里调出来的速度/增益拿到 D435i 上
# 会变味：实机默认 480x270@30（USB2 下唯一的低带宽 16:9 模式），
# HFOV 88.7°/VFOV 57.6°，也就是 16:9 下的接近满视场。用 CAM_* 覆盖。

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_ROOT="${PX4_ROOT:-/home/nvidia/PX4}"
PX4_INSTANCE="${PX4_INSTANCE:-0}"
CONNECTION_URI="${CONNECTION_URI:-udpin://0.0.0.0:14540}"
LOG_DIR="${LOG_DIR:-/tmp/drone_px4}"
HEADLESS="${HEADLESS:-0}"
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
CAMERA_DEPTH_SDF="${CAMERA_MODEL_OVERLAY}/x500_depth/model.sdf"
# Depth-camera profile.  Keep in sync with the hardware launcher
# (start_yopo_hardware.sh): 480x270@30, HFOV 88.7 deg.
CAM_WIDTH="${CAM_WIDTH:-480}"
CAM_HEIGHT="${CAM_HEIGHT:-270}"
CAM_FPS="${CAM_FPS:-30}"
CAM_HFOV_DEG="${CAM_HFOV_DEG:-88.7}"
CAM_HFOV_RAD="$(awk -v d="${CAM_HFOV_DEG}" 'BEGIN{printf "%.6f", d*3.141592653589793/180}')"
# The YOPO stack only consumes depth.  On this Jetson Gazebo falls back to
# Mesa's software EGL (no libEGL_nvidia), so every extra rendered sensor costs
# real time factor: dropping the unused RGB camera is what keeps SITL close to
# real time.  CAM_COLOR=1 restores it.
CAM_COLOR="${CAM_COLOR:-0}"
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

# The stock x500_depth renders 320x240 at HFOV 73 deg.  Real D435i depth is
# 480x270 at 88.7 deg, and YOPO's whole obstacle representation depends on
# that field of view, so render the sim at the same profile instead of
# calibrating it away in the bridge.  Same overlay trick: never edit PX4.
mkdir -p "$(dirname "${CAMERA_DEPTH_SDF}")"
sed -e "s#<width>320</width>#<width>${CAM_WIDTH}</width>#g" \
    -e "s#<height>240</height>#<height>${CAM_HEIGHT}</height>#g" \
    -e "s#<horizontal_fov>1.274</horizontal_fov>#<horizontal_fov>${CAM_HFOV_RAD}</horizontal_fov>#g" \
    -e "s#<update_rate>30</update_rate>#<update_rate>${CAM_FPS}</update_rate>#g" \
  "${CAMERA_MODEL_PATH}/x500_depth/model.sdf" >"${CAMERA_DEPTH_SDF}"
cp "${CAMERA_MODEL_PATH}/x500_depth/model.config" "$(dirname "${CAMERA_DEPTH_SDF}")/model.config"
if [[ "${CAM_COLOR}" != "1" ]]; then
  python3 - "${CAMERA_DEPTH_SDF}" <<'PY'
import re
import sys

path = sys.argv[1]
with open(path) as handle:
    text = handle.read()
stripped = re.sub(r"\n\s*<sensor name=\"IMX214\".*?</sensor>", "", text, flags=re.S)
if stripped == text:
    raise SystemExit("colour sensor block not found; refusing to guess")
with open(path, "w") as handle:
    handle.write(stripped)
PY
fi
echo "sim depth camera: ${CAM_WIDTH}x${CAM_HEIGHT}@${CAM_FPS} HFOV ${CAM_HFOV_DEG} deg (colour: ${CAM_COLOR})"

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
  [[ -n "${GZ_GUI_PID:-}" ]] && kill "${GZ_GUI_PID}" 2>/dev/null
  [[ -n "${GZ_PID:-}" ]] && kill "${GZ_PID}" 2>/dev/null
  # Gazebo is a *grandchild*: PX4 starts it, so killing PX4 orphans it.  A
  # leftover world makes the next launch reuse it silently (PX4 logs "gazebo
  # already running world") and never opens a new window -- which looks like
  # "the script does not start Gazebo at all".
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

echo "Starting PX4 SITL + depth camera (instance ${PX4_INSTANCE})"
# PX4 starts `gz sim -g` (the window) only when HEADLESS is unset, and it
# silently reuses a world that is already running -- no server, no window.
# Both behaviours are invisible until you wonder why nothing appears.
if [[ "${HEADLESS}" == "1" ]]; then
  export HEADLESS=1
  gui_state="disabled (HEADLESS=1)"
else
  unset HEADLESS
  gui_state="enabled"
fi
running_world="$(GZ_IP=127.0.0.1 gz topic -l 2>/dev/null \
  | grep -m1 -e "/world/.*/clock" | sed -e 's#/world/##' -e 's#/clock##' || true)"
if [[ -n "${running_world}" ]]; then
  echo "[run_sim_camera] WARNING: a Gazebo world is already running (${running_world})." >&2
  echo "[run_sim_camera]   PX4 will reuse it and will NOT start Gazebo or its window." >&2
  echo "[run_sim_camera]   Stop it first:  ./stop_sim.sh   (or pkill -f 'gz sim')" >&2
fi
echo "Gazebo window: ${gui_state}"
# Gazebo resource path.  gz_env.sh appends to GZ_SIM_RESOURCE_PATH and runs
# under nounset, so initialise it first.  Exported at this level because the
# server is started here (not by PX4, see below).
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
source "${PX4_BUILD_DIR}/rootfs/gz_env.sh"
# Keep the camera model deterministic.  The external PX4-gazebo-models tree may
# contain another x500_depth definition and must not override this one.
# GZ_EXTRA_RESOURCE_PATH lets a workspace add its own worlds (e.g. the YOPO
# obstacle course); it was previously exported but never consumed, so those
# worlds silently fell back to `default`.
RESOURCE_PATH="${CAMERA_MODEL_OVERLAY}:${CAMERA_MODEL_PATH}"
if [[ -n "${GZ_EXTRA_RESOURCE_PATH:-}" ]]; then
  RESOURCE_PATH="${RESOURCE_PATH}:${GZ_EXTRA_RESOURCE_PATH}"
fi
export GZ_SIM_RESOURCE_PATH="${RESOURCE_PATH}:${PX4_GZ_WORLDS}"
export PX4_GZ_WORLD="${PX4_GZ_WORLD:-default}"
export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500_depth}"
WORLD_FILE="${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf"

# Start Gazebo here instead of letting PX4 do it.  PX4 fires the create-model
# service the instant it spawns `gz sim -s`; on this Jetson (software EGL) the
# server needs 10-20 s to expose that service, so PX4 gave up with
# "gz_bridge: Service call timed out / Task start failed" and exited.  Starting
# the server first and waiting for /world/<name>/create makes it deterministic:
# PX4 then simply attaches to the running world.
GZ_PID=""
GZ_GUI_PID=""
if [[ -z "${running_world}" ]]; then
  echo "Starting Gazebo server: ${WORLD_FILE}"
  gz sim -r -s "${WORLD_FILE}" >"${LOG_DIR}/gz_server.log" 2>&1 &
  GZ_PID=$!
  printf 'Waiting for the Gazebo world '
  world_ready=0
  for _ in $(seq 1 60); do
    if ! kill -0 "${GZ_PID}" 2>/dev/null; then
      echo
      echo "Gazebo server exited; see ${LOG_DIR}/gz_server.log" >&2
      exit 2
    fi
    if gz service -l 2>/dev/null | grep -q "/world/${PX4_GZ_WORLD}/create"; then
      world_ready=1
      break
    fi
    printf '.'
    sleep 1
  done
  printf '\n'
  if [[ ${world_ready} -ne 1 ]]; then
    echo "Gazebo world did not come up; see ${LOG_DIR}/gz_server.log" >&2
    exit 2
  fi
  echo "Gazebo world ready"
fi
if [[ "${gui_state}" == "enabled" ]]; then
  echo "Starting Gazebo GUI"
  gz sim -g >"${LOG_DIR}/gz_gui.log" 2>&1 &
  GZ_GUI_PID=$!
fi

echo "Starting PX4 SITL"
cd "${PX4_AUTOPILOT_DIR}"
"${PX4_BIN}" -i "${PX4_INSTANCE}" -d -w "${PX4_BUILD_DIR}" \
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
echo "  /camera/gazebo/color  (${CAM_WIDTH}x${CAM_HEIGHT} RGB)"
echo "  /camera/gazebo/depth  (${CAM_WIDTH}x${CAM_HEIGHT} Depth, HFOV ${CAM_HFOV_DEG} deg)"
echo ""
echo "  Control:  ./drone_control.sh"
echo "  Web:      ./drone_web.sh"
echo "  Stop:     ./stop_sim.sh"
echo "============================================"

wait "${NODE_PID}"
