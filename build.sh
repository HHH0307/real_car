#!/usr/bin/env bash
# 各工作空间在独立子进程中构建，避免两个 serial 包互相覆盖。
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
target=${1:-car}
jobs=${JOBS:-1}
fail() { echo "$*" >&2; exit 1; }
usage() {
  echo '用法：JOBS=1 ./build.sh [car|lidar|imu|wheeltec|fastlio|tare|all]'
  echo '默认 car 编译雷达、IMU、底盘与定位。all 额外编译 Multi_TARE。'
}
[[ $# -le 1 ]] || { usage; exit 2; }
case "$target" in
  car|lidar|imu|wheeltec|fastlio|tare|all) ;;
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
  echo "正在编译 $PWD（并行度 $jobs）"
  colcon build --base-paths src --executor sequential --cmake-args \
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

build_tare() (
  [[ $(uname -m) == aarch64 ]] || fail '仓库自带的 OR-Tools 需要 ARM64'
  if [[ -r "$HOME/gazebo_ros_ws/install/local_setup.bash" ]]; then
    source "$HOME/gazebo_ros_ws/install/local_setup.bash"
  fi
  mkdir -p "$root/Multi_TARE/autoExpEnv_ws/src/vehicle_simulator/log"
  build_ws Multi_TARE/autoExpEnv_ws
  source "$root/Multi_TARE/autoExpEnv_ws/install/local_setup.bash"
  build_ws Multi_TARE/multi_Tare_planner
)

build_car() {
  build_ws lslidar_ws
  build_ws IMU_ws
  build_ws wheeltec_ws
  build_fastlio
}

case "$target" in
  car) build_car ;;
  lidar) build_ws lslidar_ws ;;
  imu) build_ws IMU_ws ;;
  wheeltec) build_ws wheeltec_ws ;;
  fastlio) build_fastlio ;;
  tare) build_tare ;;
  all) build_car; build_tare ;;
esac
echo "编译完成：$target"
