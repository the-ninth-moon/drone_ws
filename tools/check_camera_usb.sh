#!/usr/bin/env bash
# Decide whether a RealSense USB cable keeps the camera off the SuperSpeed link.
#
# Background: on this aircraft the D435i shares a hub with the flight
# controller, and streaming depth over USB3 SuperSpeed jams the GPS (measured
# 17 -> 0 satellites; 15 fps did not help, an idle camera did not hurt).  The
# fix is to make the camera run at USB2 speed (480M): then the SuperSpeed
# differential pairs never carry data and the interference source is gone.
#
# A cable decides that: 4-wire "charging" USB cables carry no SuperSpeed pairs,
# so the camera enumerates at 480M.  Real USB3 cables enumerate at 5000M.
#
# Usage: tools/check_camera_usb.sh
set -Eeuo pipefail

echo "== D435i 的 USB 连接速度 =="
topology="$(lsusb -t 2>/dev/null || true)"
if [[ -z "${topology}" ]]; then
  echo "lsusb 不可用" >&2
  exit 2
fi

# Only the camera's own interface lines carry its negotiated speed; the parent
# hub lines report their own (10000M on this board), so they must not be read.
camera_speed="$(printf '%s\n' "${topology}" | grep 'Driver=uvcvideo' \
                | grep -oE '[0-9]+M$' | sort -n | tail -1 || true)"

if [[ -z "${camera_speed}" ]]; then
  echo "没找到相机（未插好，或被 realsense 节点占用到看不见）" >&2
  echo "先确认 lsusb | grep -i realsense 有输出" >&2
  exit 2
fi

printf '%s\n' "${topology}" | grep 'Driver=uvcvideo' | sed 's/^/  /'

case "${camera_speed}" in
  480M)
    echo "  ==> ${camera_speed}: USB2，SuperSpeed 未启用 —— 这根线可以用，去室外验证星数"
    ;;
  5000M|10000M)
    echo "  ==> ${camera_speed}: USB3 SuperSpeed 正在传输 —— 就是它压制 GPS，换线"
    ;;
  *)
    echo "  ==> ${camera_speed}: 未知速率，按 5000M 处理" >&2
    ;;
esac

echo
echo "== 当前链路下可用的深度档位 =="
echo "（USB2 和 USB3 支持的档位不同，换线后要重新确认）"
if pgrep -f realsense2_camera_node >/dev/null 2>&1; then
  echo "  相机正被 realsense 节点占用，先停掉再看（否则读不到档位表）"
elif command -v rs-enumerate-devices >/dev/null 2>&1; then
  timeout 30 rs-enumerate-devices 2>/dev/null | sed -n '/Depth/,/^$/p' | sed 's/^/  /' | head -12
else
  echo "  (rs-enumerate-devices 未安装)"
fi

echo
echo "提示："
echo "  · 目标是把相机跑到 480M。USB2 下如果没有 424x240@30，改用 480x270@30"
echo "    （也是 16:9、HFOV 约 88.7°），并同步设 YOPO_CAMERA_DEPTH_PROFILE=480,270,30"
echo "  · 判断线材不能只看粗细：很多「USB3 线」其实是 4 芯充电线，插上就是 480M，"
echo "    这种对我们是好事；反过来标着 3.0 的才会跑 5000M。"
