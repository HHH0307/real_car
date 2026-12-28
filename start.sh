#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
exec /usr/bin/python3 -u scripts/start_car.py "$@"
