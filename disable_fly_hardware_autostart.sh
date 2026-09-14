#!/usr/bin/env bash
set -Ee -o pipefail
# 取消开机自启：停止 drone-web 服务并禁用自启（保留 unit 文件）。
#
# 需要 sudo。取消后下次开机不会自动启动实机连接和 Web 面板；
# 重新启用: sudo systemctl enable --now drone-web
# 彻底卸载: sudo ./install_autostart.sh uninstall
#
# 用法:
#   ./disable_fly_hardware_autostart.sh

SERVICE_NAME="drone-web"

if ! systemctl cat "${SERVICE_NAME}.service" >/dev/null 2>&1; then
  echo "${SERVICE_NAME}.service 未安装，无需取消。"
  exit 0
fi

echo "Disabling autostart and stopping ${SERVICE_NAME}..."
if sudo systemctl disable --now "${SERVICE_NAME}"; then
  sudo systemctl reset-failed "${SERVICE_NAME}" 2>/dev/null || true
  echo ""
  echo "已取消开机自启，服务已停止。"
  echo "重新启用: sudo systemctl enable --now ${SERVICE_NAME}"
else
  echo "取消失败，请检查 sudo 权限。" >&2
  exit 1
fi
