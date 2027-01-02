#!/usr/bin/env bash
set -eo pipefail
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
case "${1:-}" in
  check|record|replay)
    source /opt/ros/humble/setup.bash
    export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
    if [[ $1 == replay ]]; then
      shift
      exec /usr/bin/python3 -u -m scripts.replay "$@"
    fi
    exec /usr/bin/python3 -u -m scripts.field "$@" ;;
  car1)
    shift
    exec bash "$root/car1_pp/car1.sh" "$@" ;;
esac
cd "$root"
exec /usr/bin/python3 -u -m scripts.start_car "$@"
