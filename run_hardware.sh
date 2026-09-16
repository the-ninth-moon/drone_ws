#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONNECTION_URI="${CONNECTION_URI:-serial:///dev/ttyACM0:921600}"
# Keep the physical ROS graph separate from local SITL even when this script
# is launched from a terminal that previously exported ROS_DOMAIN_ID=42.
# The matching V1 hardware bridge uses the same domain.
export ROS_DOMAIN_ID="${HARDWARE_ROS_DOMAIN_ID:-0}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/drone_px4/ros}"
mkdir -p "${ROS_LOG_DIR}"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

exec ros2 run drone_px4_node drone_px4_node --ros-args \
  --params-file "${ROOT_DIR}/src/drone_bringup/config/hardware.yaml" \
  -p connection_uri:="${CONNECTION_URI}"
