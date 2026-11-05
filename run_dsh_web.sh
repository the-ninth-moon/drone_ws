#!/usr/bin/env bash
# Serve the DeepSeek Harness web UI on the LAN so the vehicle can be watched
# from a phone on the same hotspot.
#
# `dsh web --host` accepts only one concrete local address (it rejects 0.0.0.0),
# so this wrapper resolves the address itself and re-binds when it changes
# (switching hotspots gives the machine a new address).
#
# Do not use `hostname -I | head -1`: this machine also runs docker, and the
# bridge address (172.17.0.1) can come back first — binding that makes the UI
# reachable only from the machine itself.
set -Eeuo pipefail

PORT="${DSH_WEB_PORT:-3080}"
DSH_BIN="${DSH_BIN:-$HOME/.local/bin/dsh}"

if [[ ! -x "${DSH_BIN}" ]]; then
  echo "[run_dsh_web] dsh not found at ${DSH_BIN}" >&2
  exit 2
fi

# The address the kernel would use to leave the machine: the real LAN address.
pick_ip() {
  local ip
  ip="$(ip -4 route get 1.1.1.1 2>/dev/null \
        | awk '{for (i = 1; i <= NF; i++) if ($i == "src") { print $(i + 1); exit }}')"
  if [[ -n "${ip}" && "${ip}" != 127.* ]]; then
    printf '%s' "${ip}"
    return 0
  fi
  # No default route (isolated network): first global IPv4 that is not a
  # loopback/docker/virtual bridge.
  ip -4 -o addr show scope global 2>/dev/null \
    | awk '{print $2, $4}' \
    | grep -vE '^(docker|br-|virbr|veth|lo)' \
    | awk '{split($2, a, "/"); print a[1]}' \
    | grep -vE '^(127\.|172\.1[7-9]\.|172\.2[0-9]\.|172\.3[01]\.)' \
    | head -1
}

while true; do
  IP="${DSH_WEB_HOST:-$(pick_ip)}"
  IP="${IP:-127.0.0.1}"
  echo "[run_dsh_web] serving http://${IP}:${PORT}/ (LAN reachable)"
  # --public-url makes the printed URL use the LAN address instead of 127.0.0.1;
  # --trusted-host lets the /api browser-trust fence accept that same authority.
  # --no-open: under systemd there is no browser to open.
  "${DSH_BIN}" web \
    --host "${IP}" \
    --port "${PORT}" \
    --no-open \
    --public-url "http://${IP}:${PORT}/" \
    --trusted-host "${IP}:${PORT}" &
  CHILD=$!

  # Re-bind when the machine changes networks, otherwise the socket stays on
  # an address the phone cannot reach any more.
  while kill -0 "${CHILD}" 2>/dev/null; do
    sleep 10
    NEW_IP="${DSH_WEB_HOST:-$(pick_ip)}"
    if [[ -n "${NEW_IP}" && "${NEW_IP}" != "${IP}" ]]; then
      echo "[run_dsh_web] LAN address changed ${IP} -> ${NEW_IP}; rebinding"
      kill -TERM "${CHILD}" 2>/dev/null || true
      break
    fi
  done
  wait "${CHILD}" 2>/dev/null || true
  sleep 2
done
