#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
exec 8>.preview.lock
flock -n 8 || { echo '已有规划预览进程，请先停止它。' >&2; exit 1; }
source /opt/ros/humble/setup.bash
source Multi_TARE/autoExpEnv_ws/install/local_setup.bash
source Multi_TARE/multi_Tare_planner/install/local_setup.bash
exec /usr/bin/python3 -u -m scripts.preview "$@"
