#!/usr/bin/env bash
# Connect the PX4 SITL ROS graph to the V1 Hub.
#
# Hub host/port are configured centrally in start_connect_server (or may be
# overridden with V1_HUB_HOST / V1_HUB_PORT when invoking this script).
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Keep SITL isolated from physical hardware and select its safe capability set.
export V1_ROS_DOMAIN_ID=42
export V1_AGENT_CONFIG="${ROOT_DIR}/tools/drone_client/config.v1.sitl.yaml"

exec "${ROOT_DIR}/start_connect_server" "$@"
