#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
source "${ROOT_DIR}/devel/setup.bash"
set -u
exec python3 "${ROOT_DIR}/tools/simple_test/drone_control.py" "$@"
