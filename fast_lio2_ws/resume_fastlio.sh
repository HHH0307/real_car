#!/usr/bin/env bash
# Build only. Does not start any ROS nodes, change .bashrc, or edit the C16/N100 drivers.
set -eo pipefail
trap 'echo "失败，行号 $LINENO，请保留前面的第一条错误信息。" >&2' ERR
fail(){ echo "$*" >&2; exit 1; }
[[ $EUID != 0 ]] || fail '请用普通用户运行脚本，不要 sudo bash。'
[[ -r /opt/ros/humble/setup.bash ]] || fail '找不到 ROS 2 Humble'
[[ -z "${CONDA_PREFIX:-}" && -z "${VIRTUAL_ENV:-}" ]] || fail '请先退出 Conda 或 Python 虚拟环境'
source /opt/ros/humble/setup.bash
script_dir="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
root="${script_dir%/*}"
ws="$root/fast_lio2_ws"
deps="$root/fastlio_deps"
driver="$deps/livox_ws"
fast="$ws/src/FAST_LIO"
export CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1
echo "平台 $(uname -m)，FAST-LIO 工作空间 $ws"
free -h
df -h "$HOME"
if [[ -f "$driver/install/local_setup.bash" ]]; then source "$driver/install/setup.bash"; fi
[[ -f "$fast/CMakeLists.txt" ]] || fail "未找到 $fast/CMakeLists.txt，请检查路径。"
git -C "$fast" status -sb
git -C "$fast" submodule status
grep -Eq 'find_package[(]ament_cmake[[:space:]]+REQUIRED' "$fast/CMakeLists.txt" && [[ -f "$fast/launch/mapping.launch.py" ]] || fail '当前不是预期的 ROS 2 源码，请先在 FAST_LIO 目录执行 git switch ROS2，再同步子模块。'
if [[ ${1:-} == --check ]]; then
  for p in pcl_ros pcl_conversions livox_ros_driver2; do ros2 pkg prefix "$p" || true; done
  if [[ -f "$driver/install/local_setup.bash" ]]; then echo "找到独立依赖目录 $driver"; fi
  
  exit 0
fi
[[ $# == 0 ]] || fail '支持的参数只有 --check'
echo '继续上次构建，跳过已完成的 apt 步骤。'
for p in pcl_ros pcl_conversions ament_cmake_auto; do ros2 pkg prefix "$p"; done
pkg-config --modversion apr-1
mkdir -p "$ws/src" "$deps"
git -C "$fast" remote get-url origin
git -C "$fast" log -1 --oneline
git -C "$fast" submodule update --init --recursive
test -s "$fast/include/ikd-Tree/ikd_Tree.cpp" || fail 'ikd-Tree 子模块不完整'
if ! ros2 pkg prefix livox_ros_driver2 >/dev/null 2>&1; then
  sdk="$deps/Livox-SDK2"
  if [[ ! -f /usr/local/lib/liblivox_lidar_sdk_shared.so || ! -f /usr/local/include/livox_lidar_api.h ]]; then
    if [[ ! -e "$sdk" ]]; then git clone "https://github.com/Livox-SDK/Livox-SDK2.git" "$sdk"; fi
    git -C "$sdk" log -1 --oneline
    cmake -S "$sdk" -B "$sdk/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$sdk/build" --parallel 1
    sudo cmake --install "$sdk/build"
    sudo ldconfig
  fi
  mkdir -p "$driver/src"
  pkg="$driver/src/livox_ros_driver2"
  if [[ ! -e "$pkg" ]]; then git clone "https://github.com/Livox-SDK/livox_ros_driver2.git" "$pkg"; fi
  git -C "$pkg" log -1 --oneline
  # Prepare Humble manifests like upstream build.sh without removing build/install.
  cd "$pkg"
  if [[ ! -e package.xml ]]; then cp package_ROS2.xml package.xml; fi
  cmp -s package_ROS2.xml package.xml || fail 'Livox package.xml 已存在且内容不同，未覆盖。'
  if [[ ! -d launch ]]; then cp -R launch_ROS2 launch; fi
  cd "$driver"
  colcon build --base-paths src --packages-select livox_ros_driver2 --executor sequential --event-handlers console_direct+ --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble -DBUILD_TESTING=OFF
  source "$driver/install/setup.bash"
fi
ros2 pkg prefix livox_ros_driver2
ros2 interface show livox_ros_driver2/msg/CustomMsg >/dev/null
cd "$ws"
colcon build --base-paths "$fast" --packages-select fast_lio --executor sequential --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG"
source "$ws/install/local_setup.bash"
ros2 pkg prefix fast_lio
ros2 pkg executables fast_lio
bin="$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping"
test -x "$bin"
links=$(ldd "$bin")
if grep -F 'not found' <<<"$links"; then fail '动态库缺失'; fi
echo '编译及动态链接检查通过，未启动定位节点。'
