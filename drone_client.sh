#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
source "${ROOT_DIR}/devel/setup.bash"
set -u

export PYTHONPATH="${ROOT_DIR}/tools:${PYTHONPATH:-}"
exec python3 -m drone_client --config "${ROOT_DIR}/tools/drone_client/config.yaml" "$@"
