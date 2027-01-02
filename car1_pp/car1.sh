#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0
case "${1:-}" in
  base) exec ./start.sh --vehicle car_1 --chassis ;;
  plan) exec ./start.sh --vehicle car_1 --plan-only ;;
  stop) exec ./wheeltec_ws/wheeltec-safe/chassis stop ;;
  check) exec ./start.sh check --vehicle car_1 --duration 15 ;;
  watch|drive)
    [[ $# -le 3 ]] || { echo "需要 OFFSET [SEC]" >&2; exit 2; }
    /usr/bin/python3 -c 'import yaml,numpy,sensor_msgs_py.point_cloud2 as pc
c=yaml.safe_load(open("config/preview.yaml"))["local_planner"]
if not (c["checkObstacle"] and c["useTerrainAnalysis"] and not c["twoWayDrive"] and c["sensorOffsetX"]==c["sensorOffsetY"]==0 and c["obstacleHeightThre"]<=.15):
    raise SystemExit("请复核 local_planner 障碍物、坐标偏移及前进模式")'
    args=()
    if [[ $1 == drive ]]; then args+=(--drive); fi
    if [[ $# -ge 2 ]]; then args+=(--offset "$2"); fi
    exec /usr/bin/python3 -u -m car1_pp.follow --seconds "${3:-5}" "${args[@]}" ;;
  *) echo 'bash car1_pp/car1.sh base|plan|check|stop|watch OFFSET SEC|drive OFFSET SEC'; exit 2 ;;
esac
