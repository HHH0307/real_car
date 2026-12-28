#!/usr/bin/env bash
set -e
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)
exec "$root/build.sh" perception
