#!/usr/bin/env bash
set -eo pipefail
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
case "${1:-}" in
  topology)
    source /opt/ros/humble/setup.bash
    shift
    exec /usr/bin/python3 "$root/scripts/topology.py" "$@" ;;
  car1)
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0
    shift
    case "${1:-}" in
      slam|plan)
        mode=$1
        shift
        args=(--vehicle car_1)
        if [[ $mode == plan ]]; then
          args+=(--plan-only)
        else
          args+=(--foxglove)
        fi
        for option in "$@"; do
          case "$option" in
            --rviz|--check) args+=("$option") ;;
            *) echo "仅支持 --rviz 或 --check" >&2; exit 2 ;;
          esac
        done
        set -- "${args[@]}" ;;
      record)
        if [[ $# != 2 || ! $2 =~ ^[[:alnum:]_-]+$ ]]; then
          echo '用法：./start.sh car1 record 场景名，例如 corridor_01' >&2
          exit 2
        fi
        source /opt/ros/humble/setup.bash
        mkdir -p "$HOME/car1_scenes"
        dest="$HOME/car1_scenes/${2}_$(date +%Y%m%d_%H%M%S)"
        echo "录包目录 $dest"
        exec ros2 bag record -s sqlite3 -o "$dest" \
          /cx/lslidar_point_cloud /imu /fastlio/points /Odometry /cloud_registered \
          /robot_1/{state_estimation,registered_scan,state_estimation_at_scan,sensor_scan,terrain_map,terrain_map_ext} \
          /robot_1/preview/{topology,graph_audit,collision_cloud,way_point,waypoint_valid,global_path,local_path,path_map,path} \
          /robot_1/preview/{feasible_waypoint,rejected_waypoint,runtime,runtime_breakdown,exploration_finish} \
          /tf /tf_static /rosout ;;
      *) echo '用法：./start.sh car1 slam | plan | record 场景名' >&2; exit 2 ;;
    esac ;;
esac
cd "$root"
exec /usr/bin/python3 -u -m scripts.start_car "$@"
