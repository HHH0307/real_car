#!/bin/bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
exec 9>.fastlio.lock
flock -n 9 || { echo '已有 FAST-LIO 进程持锁'; exit 1; }
if pgrep -x fastlio_mapping >/dev/null; then echo '已有 FAST-LIO 正在运行';exit 1;fi
if [[ ${1:-bag} == live ]]; then
  for f in "$PWD/../lslidar_ws/start_lslidar.sh" "$PWD/../IMU_ws/start_imu.sh"; do test -r "$f" || exit 2; done
  if pgrep -f "lib/(lslidar_driver|fdilink_ahrs)/|c16_time_adapter[.]py" >/dev/null; then echo "请退出已有的雷达、IMU 或转接程序再运行"; exit 2; fi
fi
export ROS_DOMAIN_ID=157 ROS_LOCALHOST_ONLY=1
export FASTLIO_BIN=$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping
test -x "$FASTLIO_BIN"
export OUT=$(mktemp -d "$PWD/perf/run-XXXXXXXX")
echo "$OUT"
export ROS_LOG_DIR="$OUT/ros"
mkdir -p "$ROS_LOG_DIR"
cp config/c16_n100_25cm.yaml "$OUT/config.yaml"
exec /usr/bin/python3 -u perf/bench.py "$@"
