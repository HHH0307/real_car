#!/usr/bin/env bash
# 各工作空间在独立子进程中构建，避免两个 serial 包互相覆盖。
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
target=${1:-all}
jobs=${JOBS:-1}
fail() { echo "$*" >&2; exit 1; }
usage() {
  echo '用法：JOBS=1 ./build.sh [car|lidar|imu|wheeltec|fastlio|perception|planner|tare|all]'
  echo '默认 all 编译驱动、定位、地形分析、局部规划和 TARE。car 仅编译驱动和定位。'
}
[[ $# -le 1 ]] || { usage; exit 2; }
case "$target" in
  car|lidar|imu|wheeltec|fastlio|perception|planner|tare|all) ;;
  -h|--help) usage; exit 0 ;;
  *) usage; exit 2 ;;
esac
[[ $jobs =~ ^[1-9][0-9]*$ ]] || fail 'JOBS 必须为正整数'
[[ -r /opt/ros/humble/setup.bash ]] || fail '未找到 ROS 2 Humble'
[[ -z ${CONDA_PREFIX:-} && -z ${VIRTUAL_ENV:-} ]] || fail '请先退出 Python 虚拟环境'
source /opt/ros/humble/setup.bash
for tool in cmake colcon; do
  command -v "$tool" >/dev/null || fail "缺少 $tool"
done
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs" MAKEFLAGS="-j$jobs"

build_ws() (
  cd "$root/$1"
  shift
  local selection=()
  if [[ $PWD == "$root/Multi_TARE/autoExpEnv_ws" ]]; then
    selection=(--packages-select loam_interface sensor_scan_generation terrain_analysis terrain_analysis_ext local_planner)
  fi
  echo "正在编译 $PWD（并行度 $jobs）"
  colcon build --base-paths src "${selection[@]}" --executor sequential --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
  [[ -r install/local_setup.bash ]] || fail "未生成 $PWD/install/local_setup.bash"
)

build_fastlio() (
  sdk="$root/fastlio_deps/Livox-SDK2"
  prefix="$sdk/install"
  cmake -S "$sdk" -B "$sdk/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$prefix"
  cmake --build "$sdk/build" --parallel "$jobs" --target livox_lidar_sdk_shared livox_lidar_sdk_static
  cmake --install "$sdk/build/sdk_core"
  build_ws fastlio_deps/livox_ws -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
    -DLIVOX_LIDAR_SDK_LIBRARY="$prefix/lib/liblivox_lidar_sdk_shared.so" \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$prefix/include" -DCMAKE_INSTALL_RPATH="$prefix/lib"
  source "$root/fastlio_deps/livox_ws/install/local_setup.bash"
  build_ws fast_lio2_ws '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG'
  test -x "$root/fast_lio2_ws/install/fast_lio/lib/fast_lio/fastlio_mapping"
)

build_planner() (
  local ws=Multi_TARE/multi_Tare_planner
  local ortools=${ORTOOLS_ROOT:-"$root/$ws/src/tare_planner/or-tools"}
  [[ -d "$ortools/include/ortools" && -r "$ortools/lib/libortools.so.9" && -r "$ortools/lib/libortools.so" ]] ||
    fail "找不到 OR-Tools 9.8 C++ 头文件或动态库：$ortools"
  ortools=$(cd "$ortools" && pwd -P)
  build_ws "$ws" "-DORTOOLS_ROOT=$ortools" "-DCMAKE_INSTALL_RPATH=$ortools/lib"
  source "$root/$ws/install/local_setup.bash"
  for node in tare_planner_node multi_tare_planner_node navigationBoundary; do
    [[ -x "$root/$ws/install/tare_planner/lib/tare_planner/$node" ]] || fail "未生成 $node"
    local links
    links=$(LC_ALL=C ldd "$root/$ws/install/tare_planner/lib/tare_planner/$node")
    if grep -q "not found" <<<"$links"; then
      grep "not found" <<<"$links" >&2
      fail "$node 缺少运行库"
    fi
  done
)

build_perception() {
  build_ws Multi_TARE/autoExpEnv_ws
}

build_car() {
  build_ws lslidar_ws
  build_ws IMU_ws
  build_ws wheeltec_ws
  build_fastlio
}

case "$target" in
  planner|tare|all)
    [[ $(uname -m) == aarch64 || -n ${ORTOOLS_ROOT:-} ]] ||
      fail '仓库自带 OR-Tools 仅支持 ARM64。请指定本机 ORTOOLS_ROOT 或执行 ./build.sh car。' ;;
esac
echo "编译目标：$target"
case "$target" in
  car) build_car ;;
  lidar) build_ws lslidar_ws ;;
  imu) build_ws IMU_ws ;;
  wheeltec) build_ws wheeltec_ws ;;
  fastlio) build_fastlio ;;
  perception) build_perception ;;
  planner) build_planner ;;
  tare) build_perception; build_planner ;;
  all) build_car; build_perception; build_planner ;;
esac
echo "编译完成：$target"
