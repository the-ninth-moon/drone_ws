#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
# Match run_sim.sh: local SITL uses domain 42. Override for a hardware graph.
export ROS_DOMAIN_ID="${SITL_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-42}}"
source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

exec python3 "${ROOT_DIR}/tools/drone_web/app.py" "$@"
