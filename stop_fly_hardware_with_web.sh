#!/usr/bin/env bash
set -Ee -o pipefail
# 只关闭当前运行的实机连接 + Web 控制面板。
#
# 仅停止服务，不改动开机自启：下次开机仍会自动启动。
# 如需取消开机自启请运行: ./disable_fly_hardware_autostart.sh
# 如需彻底卸载自启请运行: sudo ./install_autostart.sh uninstall
#
# 用法:
#   ./stop_fly_hardware_with_web.sh

SERVICE_NAME="drone-web"

echo "============================================"
echo "  Stopping drone hardware link + web panel"
echo "============================================"

STOPPED=0
if systemctl cat "${SERVICE_NAME}.service" >/dev/null 2>&1; then
  echo -n "[1/2] Stopping ${SERVICE_NAME}.service..."
  if systemctl stop "${SERVICE_NAME}" 2>/dev/null; then
    STOPPED=1
    echo " done"
  else
    echo " failed (try: sudo systemctl stop ${SERVICE_NAME})"
  fi
  # 清除上一次异常停止留下的 failed 状态。
  systemctl reset-failed "${SERVICE_NAME}" 2>/dev/null || true
else
  echo "[1/2] ${SERVICE_NAME}.service not installed; skipping"
fi

# 服务未安装或未成功停止时，按命令行精确清理手动启动的进程。
# 匹配 hardware.yaml / 连接地址，避免误杀仿真节点。
if [[ "${STOPPED}" != "1" ]]; then
  echo -n "[2/2] Stopping leftover processes..."
  pkill -INT -f "start_fly_hardware_with_web.sh" 2>/dev/null || true
  pkill -INT -f "tools/drone_web/app.py" 2>/dev/null || true
  pkill -INT -f "hardware.yaml" 2>/dev/null || true
  sleep 2
  pkill -f "start_fly_hardware_with_web.sh" 2>/dev/null || true
  pkill -f "tools/drone_web/app.py" 2>/dev/null || true
  pkill -f "hardware.yaml" 2>/dev/null || true
  pkill -f "serial:///dev/ttyACM0" 2>/dev/null || true
  echo " done"
else
  echo "[2/2] Service stopped; no leftover cleanup needed"
fi

echo ""
echo "Hardware link and web panel stopped."
