#!/usr/bin/env bash
# Start VINS-Fusion on the hardware ROS graph.
#
# run_hardware.sh pins the flight-controller graph to ROS_DOMAIN_ID=0.  Start
# VINS through this wrapper (not scripts/start_vins.sh directly) so the camera
# and estimator land on the same domain as drone_px4_node.
#
#   ./run_vins_hardware.sh            camera + vins_node
#   ./run_vins_hardware.sh --all      + RViz, loop closure, CSV recording
#   ./run_vins_hardware.sh --bag DIR  replay a bag
#
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VINS_REPO="${VINS_REPO:-$HOME/vins_ws/src/VINS-Fusion-ROS2-humble-arm}"

# Must match run_hardware.sh (drone-hardware.service).
export ROS_DOMAIN_ID="${HARDWARE_ROS_DOMAIN_ID:-0}"
export VINS_WS="${VINS_WS:-$HOME/vins_ws}"
export VINS_LOG_DIR="${VINS_LOG_DIR:-/tmp/opencode/vins_logs}"

if [[ ! -x "$VINS_REPO/scripts/start_vins.sh" ]]; then
  echo "ERROR: VINS launcher not found: $VINS_REPO/scripts/start_vins.sh" >&2
  echo "       Set VINS_REPO to the VINS-Fusion-ROS2-humble-arm checkout." >&2
  exit 2
fi

echo "[run_vins_hardware] ROS_DOMAIN_ID=$ROS_DOMAIN_ID (must match run_hardware.sh)"
exec "$VINS_REPO/scripts/start_vins.sh" "$@"
