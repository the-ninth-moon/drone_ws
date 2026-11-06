#!/usr/bin/env bash
# Run tools/yopo_tune.py with the right environment.
#
# `quadrotor_msgs` (YOPO's PositionCommand) lives in the YOPO workspace, not in
# drone_ws/install, so a bare `source install/setup.bash` is not enough and the
# tool dies with ModuleNotFoundError.  This wrapper sources everything the tool
# needs and forwards all arguments.
#
#   ./tools/yopo_tune.sh --goal 0,9 --relative --duration 30 --csv /tmp/t.csv
#
# Environment: ROS_DOMAIN_ID (default 42 = SITL), YOPO_DIR (default ~/YOPO).
set -Eeo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
YOPO_DIR="${YOPO_DIR:-${HOME}/YOPO}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"

source /opt/ros/humble/setup.bash
if [[ -f "${YOPO_DIR}/Controller/install/setup.bash" ]]; then
  source "${YOPO_DIR}/Controller/install/setup.bash"
else
  echo "[yopo_tune] missing ${YOPO_DIR}/Controller/install/setup.bash" >&2
  echo "[yopo_tune] quadrotor_msgs comes from the YOPO Controller workspace" >&2
  exit 2
fi
source "${ROOT_DIR}/install/setup.bash"

exec python3 "${ROOT_DIR}/tools/yopo_tune.py" "$@"
