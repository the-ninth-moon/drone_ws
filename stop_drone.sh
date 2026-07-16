#!/bin/bash
# 停止所有 drone 节点
echo "Stopping all drone nodes..."
pkill -f "px4_gateway_node" 2>/dev/null && echo "  ✓ gateway stopped" || echo "  - gateway not running"
pkill -f "telemetry_node"   2>/dev/null && echo "  ✓ telemetry stopped" || echo "  - telemetry not running"
pkill -f "control_node"     2>/dev/null && echo "  ✓ control stopped"   || echo "  - control not running"
sleep 1
echo "Done."
