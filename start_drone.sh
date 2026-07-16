#!/bin/bash
# ============================================================
#  PX4 机载电脑控制系统 — 一键启动/停止
#  启动所有节点，Ctrl+C 自动清理
# ============================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ── 清理函数 ──
cleanup() {
    echo ""
    echo "Shutting down..."
    pkill -f "px4_gateway_node" 2>/dev/null
    pkill -f "telemetry_node"   2>/dev/null
    pkill -f "control_node"     2>/dev/null
    echo "All nodes stopped."
    exit 0
}
trap cleanup SIGINT SIGTERM

# ── Source 环境 ──
source /opt/ros/humble/setup.bash
source ~/PX4/ros2_ws/install/local_setup.bash
source "${SCRIPT_DIR}/install/local_setup.bash"

# ── 清理旧节点 ──
pkill -f "px4_gateway_node" 2>/dev/null || true
pkill -f "telemetry_node"   2>/dev/null || true
pkill -f "control_node"     2>/dev/null || true
sleep 1

echo "============================================"
echo "  Starting Drone Control System"
echo "  Ctrl+C to stop all nodes"
echo "============================================"

# ── 启动节点 ──
ros2 run drone_px4_gateway px4_gateway_node --ros-args -p use_sim_time:=true &
GW_PID=$!
sleep 3

ros2 run drone_telemetry telemetry_node --ros-args -p use_sim_time:=true &
TEL_PID=$!
sleep 2

ros2 run drone_control control_node --ros-args -p use_sim_time:=true &
CTRL_PID=$!
sleep 2

# ── 验证 ──
echo ""
echo "  gateway PID: ${GW_PID}"
echo "  telemetry PID: ${TEL_PID}"
echo "  control PID: ${CTRL_PID}"
echo ""
echo "  Commands: drone status | drone acquire ... | drone arm | drone takeoff ..."
echo "============================================"
echo ""

# ── 等待 Ctrl+C ──
wait
