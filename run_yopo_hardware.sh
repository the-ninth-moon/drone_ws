#!/usr/bin/env bash
# Start the YOPO autonomy stack on the hardware ROS graph.
#
# run_hardware.sh pins the flight-controller graph to ROS_DOMAIN_ID=0.  Start
# YOPO through this wrapper (not ~/yopo_px4_ws/scripts/start_yopo_stack.sh
# directly) so the bridge and the policy node join the same domain as
# drone_px4_node.
#
# The D435i depth stream is shared with VINS: both launchers pin depth and the
# IR pair to 640x480 (the stereo module can only run one mode at a time) and
# reuse a camera that is already streaming, so start order does not matter.
# See docs/yopo_hardware.md.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
YOPO_WS="${YOPO_WS:-$HOME/yopo_px4_ws}"

# Must match run_hardware.sh (drone-hardware.service).
export ROS_DOMAIN_ID="${HARDWARE_ROS_DOMAIN_ID:-0}"
export DRONE_WS="${DRONE_WS:-$ROOT_DIR}"
export YOPO_DIR="${YOPO_DIR:-$HOME/YOPO}"
export LOG_DIR="${YOPO_LOG_DIR:-/tmp/opencode/yopo_logs}"

# Prefer the hardware launcher (D435i depth + hardware profile); fall back to
# the SITL launcher when the overlay has not been updated yet.
if [[ -x "${YOPO_WS}/scripts/start_yopo_hardware.sh" ]]; then
  LAUNCHER="${YOPO_WS}/scripts/start_yopo_hardware.sh"
elif [[ -x "${YOPO_WS}/scripts/start_yopo_stack.sh" ]]; then
  LAUNCHER="${YOPO_WS}/scripts/start_yopo_stack.sh"
else
  echo "ERROR: no YOPO launcher found under ${YOPO_WS}/scripts/" >&2
  echo "       Set YOPO_WS to the yopo_px4_ws overlay workspace." >&2
  exit 2
fi

echo "[run_yopo_hardware] ROS_DOMAIN_ID=${ROS_DOMAIN_ID} (must match run_hardware.sh)"
exec "${LAUNCHER}" "$@"