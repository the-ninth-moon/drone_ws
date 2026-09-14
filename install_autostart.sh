#!/usr/bin/env bash
set -Ee -o pipefail
# 安装/卸载开机自启服务：联网后自动启动 start_fly_hardware_with_web.sh
#
# 用法:
#   sudo ./install_autostart.sh            # 安装并立即启动
#   sudo ./install_autostart.sh uninstall  # 停止并卸载
#
# 安装后:
#   systemctl status drone-web
#   journalctl -u drone-web -f
#   systemctl restart drone-web

SERVICE_NAME="drone-web"
UNIT_PATH="/etc/systemd/system/${SERVICE_NAME}.service"

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_USER="${SUDO_USER:-${USER}}"
RUN_HOME="$(getent passwd "${RUN_USER}" | cut -d: -f6)"
RUN_GROUP="$(id -gn "${RUN_USER}" 2>/dev/null || echo "${RUN_USER}")"

if [[ "${EUID}" -ne 0 ]]; then
  echo "需要 root 权限，请使用: sudo $0 $*" >&2
  exit 1
fi

if [[ "${1:-}" == "uninstall" ]]; then
  systemctl disable --now "${SERVICE_NAME}.service" 2>/dev/null || true
  rm -f "${UNIT_PATH}"
  systemctl daemon-reload
  echo "已卸载 ${SERVICE_NAME}.service"
  exit 0
fi

if [[ -z "${RUN_HOME}" ]]; then
  echo "无法解析用户 ${RUN_USER} 的 HOME" >&2
  exit 1
fi
if [[ ! -x "${ROOT_DIR}/start_fly_hardware_with_web.sh" ]]; then
  echo "缺少可执行文件 ${ROOT_DIR}/start_fly_hardware_with_web.sh" >&2
  exit 1
fi
if ! id -nG "${RUN_USER}" | grep -qw dialout; then
  echo "警告: 用户 ${RUN_USER} 不在 dialout 组，可能无法访问串口飞控。" >&2
  echo "      修复: sudo usermod -aG dialout ${RUN_USER} && 重新登录" >&2
fi

cat >"${UNIT_PATH}" <<EOF
[Unit]
Description=Drone hardware MAVLink link + web control panel
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${RUN_USER}
Group=${RUN_GROUP}
WorkingDirectory=${ROOT_DIR}
Environment=HOME=${RUN_HOME}
Environment=PYTHONUNBUFFERED=1
ExecStart=${ROOT_DIR}/start_fly_hardware_with_web.sh
Restart=on-failure
RestartSec=5
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable "${SERVICE_NAME}.service"
systemctl restart "${SERVICE_NAME}.service"

echo "已安装并启动 ${SERVICE_NAME}.service (用户 ${RUN_USER}, 目录 ${ROOT_DIR})"
echo "查看状态: systemctl status ${SERVICE_NAME}"
echo "查看日志: journalctl -u ${SERVICE_NAME} -f"
echo "Web 面板: http://<机载电脑IP>:8000"
