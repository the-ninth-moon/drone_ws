#!/usr/bin/env bash
# Connect the physical PX4 ROS graph to the V1 Hub.
#
# Hub host/port are configured centrally in start_connect_server (or may be
# overridden with V1_HUB_HOST / V1_HUB_PORT when invoking this script).
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# run_hardware.sh uses ROS Domain 0.  This configuration also declares the
# guarded physical-flight-controller reboot capability.
export V1_ROS_DOMAIN_ID=0
export V1_AGENT_CONFIG="${ROOT_DIR}/tools/drone_client/config.v1.hardware.yaml"

exec "${ROOT_DIR}/start_connect_server" "$@"
