#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u
exec python3 "${ROOT_DIR}/tools/simple_test/drone_control.py" "$@"
