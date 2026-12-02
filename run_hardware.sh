#!/usr/bin/env bash
set -Ee -o pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONNECTION_URI="${CONNECTION_URI:-serial:///dev/ttyACM0:921600}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/drone_px4/ros}"
mkdir -p "${ROS_LOG_DIR}"
source /opt/ros/noetic/setup.bash
source "${ROOT_DIR}/devel/setup.bash"
set -u

exec roslaunch drone_bringup drone_px4.launch \
  config:="${ROOT_DIR}/src/drone_bringup/config/hardware.yaml" \
  connection_uri:="${CONNECTION_URI}"
