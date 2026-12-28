#!/bin/bash
set -eo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
test "$(hostname)" = nvidia-desktop
test "$(id -un)" = nvidia
test -x install/fast_lio/lib/fast_lio/fastlio_mapping
test -r config/c16_n100_static.yaml
test -r c16_time_adapter.py
cd perf
python3 -m py_compile bench.py analyze.py
bash -n test.sh
bash -n fastlio-15cm
for file in ../config/c16_n100_15cm.yaml ../fastlio-15cm; do
 if [[ -e "$file" ]]; then cmp "$file" "${file##*/}" || exit 2; fi
done
install -m 644 c16_n100_15cm.yaml ../config/
install -m 755 fastlio-15cm ../
sha256sum ../config/*.yaml ../fastlio-15cm
mkdir -p saved
cp -an ../src/FAST_LIO/Log saved/
