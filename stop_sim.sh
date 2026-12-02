#!/usr/bin/env bash
# Stop all PX4 SITL simulation processes launched by run_sim.sh.
set -Ee -o pipefail

echo "============================================"
echo "  Stopping drone simulation"
echo "============================================"

echo -n "[1/4] Stopping drone_px4_node..."
pkill -INT -f "[d]rone_px4_node" 2>/dev/null || true
pkill -INT -f "[r]oslaunch drone_bringup drone_px4.launch" 2>/dev/null || true
sleep 1
if pkill -f "[d]rone_px4_node" 2>/dev/null || pkill -f "[r]oslaunch drone_bringup drone_px4.launch" 2>/dev/null; then
  echo " done"
else
  echo " not running"
fi

echo -n "[2/4] Stopping PX4 SITL..."
if pgrep -x "px4" >/dev/null 2>&1; then
  pkill -INT -x "px4" 2>/dev/null || true
  sleep 2
  pkill -TERM -x "px4" 2>/dev/null || true
  sleep 1
  pkill -KILL -x "px4" 2>/dev/null || true
  echo " done"
else
  echo " not running"
fi

echo -n "[3/4] Stopping Gazebo Classic..."
if pgrep -x "gzserver" >/dev/null 2>&1 || pgrep -x "gzclient" >/dev/null 2>&1; then
  pkill -INT -x "gzserver" 2>/dev/null || true
  pkill -INT -x "gzclient" 2>/dev/null || true
  sleep 1
  pkill -KILL -x "gzserver" 2>/dev/null || true
  pkill -KILL -x "gzclient" 2>/dev/null || true
  echo " done"
else
  echo " not running"
fi

echo -n "[4/4] Cleaning stale PX4 sockets/locks..."
rm -f /tmp/px4-sock-* /tmp/px4_lock-* 2>/dev/null || true
echo " done"

echo ""
echo "All stopped."
