#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-${V1_ROS_DOMAIN_ID:-42}}"
export AGENT_CONFIG="${AGENT_CONFIG:-${ROOT_DIR}/tools/drone_client/config.sitl.yaml}"
exec "${ROOT_DIR}/start_connect_server" "$@"
