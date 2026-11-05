#!/usr/bin/env bash
# Serve the DeepSeek Harness web UI on the LAN so the vehicle can be watched
# from a phone on the same hotspot.
#
# `dsh web --host` accepts only one concrete local address (it rejects 0.0.0.0),
# so the LAN address is resolved here at start-up and re-resolved on restart.
# The UI itself needs the token that dsh prints on stdout; it is in the unit's
# journal (`drone_manager/scripts/drone-manager logs dsh_web`).
set -Eeuo pipefail

PORT="${DSH_WEB_PORT:-3080}"
# First non-loopback IPv4 of this host; falls back to loopback so the service
# still starts (and the page stays usable locally) on a machine with no LAN.
HOST_IP="${DSH_WEB_HOST:-$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$' | head -1)}"
HOST_IP="${HOST_IP:-127.0.0.1}"

DSH_BIN="${DSH_BIN:-$HOME/.local/bin/dsh}"
if [[ ! -x "${DSH_BIN}" ]]; then
  echo "[run_dsh_web] dsh not found at ${DSH_BIN}" >&2
  exit 2
fi

echo "[run_dsh_web] serving http://${HOST_IP}:${PORT}/ (LAN reachable)"
# --public-url makes the printed URL use the LAN address instead of 127.0.0.1;
# --trusted-host lets the /api browser-trust fence accept that same authority.
# --no-open: under systemd there is no browser to open.
exec "${DSH_BIN}" web \
  --host "${HOST_IP}" \
  --port "${PORT}" \
  --no-open \
  --public-url "http://${HOST_IP}:${PORT}/" \
  --trusted-host "${HOST_IP}:${PORT}"
