#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

export PYTHONPATH="${ROOT_DIR}/tools:${PYTHONPATH:-}"
exec python3 -m drone_client --config "${ROOT_DIR}/tools/drone_client/config.yaml" "$@"
