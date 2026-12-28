#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source /opt/ros/humble/setup.bash
source install/setup.bash
launch=lslidar_cx_rviz_launch.py
if [[ ${1:-} == --headless ]]; then
  launch=lslidar_cx_launch.py
  shift
fi
exec ros2 launch lslidar_driver "$launch" "$@"
