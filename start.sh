#!/usr/bin/env bash
set -eo pipefail
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
case "${1:-}" in
  topology)
    source /opt/ros/humble/setup.bash
    shift
    exec /usr/bin/python3 "$root/scripts/topology.py" "$@" ;;
  car1)
    shift
    exec bash "$root/car1_pp/car1.sh" "$@" ;;
esac
cd "$root"
exec /usr/bin/python3 -u -m scripts.start_car "$@"
