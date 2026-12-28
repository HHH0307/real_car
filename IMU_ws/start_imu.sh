#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source /opt/ros/humble/setup.bash
source install/setup.bash
exec ros2 launch fdilink_ahrs ahrs_driver.launch.py "$@"
