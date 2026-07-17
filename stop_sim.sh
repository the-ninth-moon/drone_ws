#!/usr/bin/env bash
# Stop all PX4 SITL simulation processes launched by:
#   run_sim.sh / run_sim_camera.sh
set -Ee -o pipefail

echo "============================================"
echo "  Stopping drone simulation"
echo "============================================"

echo -n "[1/4] Stopping drone_px4_node..."
pkill -INT -f "drone_px4_node" 2>/dev/null || true
sleep 1
# Force-kill if still alive after SIGINT grace period.
pkill -f "drone_px4_node" 2>/dev/null && echo " done" || echo " not running"

echo -n "[2/4] Stopping camera bridge..."
pkill -INT -f "gz_camera_bridge_node" 2>/dev/null || true
sleep 0.5
pkill -f "gz_camera_bridge_node" 2>/dev/null && echo " done" || echo " not running"

echo -n "[3/4] Stopping PX4 SITL..."
pkill -INT -f "px4 -i" 2>/dev/null || true
sleep 2
pkill -f "px4 -i" 2>/dev/null && echo " done" || echo " not running"

echo -n "[4/4] Stopping Gazebo..."
pkill -INT -f "gz sim" 2>/dev/null || true
pkill -INT -f "gz-server" 2>/dev/null || true
sleep 1
pkill -f "gz sim" 2>/dev/null
pkill -f "gz-server" 2>/dev/null && echo " done" || echo " not running"

# Clean up stale socket
SOCKET="/tmp/px4-sock-0"
[[ -S "${SOCKET}" ]] && rm -f "${SOCKET}"

echo ""
echo "All stopped."
