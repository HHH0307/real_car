#!/usr/bin/env bash
set -eo pipefail
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
source /opt/ros/humble/setup.bash
export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -u -m scripts.field record "$@"
