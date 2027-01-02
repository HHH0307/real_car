#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble 实车依赖。系统安装和硬件配置按需使用 sudo。
set -eo pipefail
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
fail() { echo "$*" >&2; exit 1; }
usage() {
  cat <<'HELP'
用法：./install_deps.sh [--check | --build | --deploy [--vehicle car_2] [--rviz]]
  无参数    安装实车依赖，不编译、不启动
  --check   利用本机 APT 索引模拟安装，不联网、不修改系统
  --build   安装并编译，适合未接硬件的板卡
  --deploy  安装、首次自动识别串口、配置硬件、编译并启动 C16、N100 和 FAST-LIO2
  --vehicle 部署时指定车辆，如 2 或 car_2。默认沿用本机选择，首次默认为 car_1
  --rviz    配合 --deploy 打开雷达可视化窗口
HELP
}

mode=install
start_args=()
vehicle_args=()
while (( $# )); do
  arg=$1
  shift
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --check|--build|--deploy)
      [[ $mode == install ]] || { usage; exit 2; }
      mode=${arg#--} ;;
    --vehicle)
      [[ $# -gt 0 && ${#vehicle_args[@]} == 0 && $1 =~ ^(car_?)?[1-9][0-9]*$ ]] || { usage; exit 2; }
      vehicle_args=(--vehicle "$1")
      number=${1#car}
      [[ -f "$root/config/vehicles/car_${number#_}.yaml" ]] || fail "找不到车辆配置 $1"
      shift ;;
    --rviz) start_args=(--rviz) ;;
    *) usage; exit 2 ;;
  esac
done
[[ $mode == deploy || ( ${#start_args[@]} == 0 && ${#vehicle_args[@]} == 0 ) ]] || { usage; exit 2; }

source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || fail '仅支持 Ubuntu 22.04（Jammy）和 ROS 2 Humble'
arch=$(dpkg --print-architecture)
[[ $arch == arm64 || $arch == amd64 ]] || fail "不支持的架构 $arch"
echo "系统 $PRETTY_NAME，架构 $arch，仓库 $root"

packages=(
  build-essential cmake pkg-config git python3-dev python3-numpy python3-yaml
  python3-colcon-common-extensions libpcap-dev libapr1-dev libeigen3-dev
  libboost-dev libpcl-dev util-linux psmisc iproute2 udev
  ros-humble-ros-base ros-humble-ament-cmake-auto ros-humble-rosidl-default-generators
  ros-humble-angles ros-humble-pcl-ros ros-humble-pcl-conversions
  ros-humble-tf2-geometry-msgs ros-humble-tf2-ros ros-humble-turtlesim
  ros-humble-rviz2 ros-humble-launch-ros ros-humble-ros2launch ros-humble-foxglove-bridge
  ros-humble-rclcpp-components ros-humble-visualization-msgs
  ros-humble-message-filters ros-humble-rosidl-typesupport-cpp libgoogle-glog-dev
  ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins ros-humble-tf2-ros-py
)
if [[ $mode == check ]]; then
  echo '仅模拟安装。新系统尚未配置软件源时，请运行 ./install_deps.sh。'
  exec apt-get --simulate --no-remove install "${packages[@]}"
fi

[[ $EUID != 0 ]] || fail '请用普通用户运行，脚本会按需调用 sudo'
[[ -z ${CONDA_PREFIX:-} && -z ${VIRTUAL_ENV:-} ]] || fail '请先退出 Conda 或 Python 虚拟环境'
[[ ${JOBS:-1} =~ ^[1-9][0-9]*$ ]] || fail 'JOBS 必须为正整数'
command -v sudo >/dev/null || fail '需要能使用 sudo 的普通用户'
export LC_ALL=C.UTF-8
update_index() {
  # 临时网络故障由 APT 告警并沿用可用索引，签名、锁等错误仍会终止脚本。
  echo '软件源临时连接失败时将继续使用可用索引，安装依赖失败则停止。'
  sudo apt-get -o Acquire::Retries=3 -o APT::Update::Error-Mode=persistent update
}
install_packages() {
  sudo apt-get -o Acquire::Retries=3 --no-remove install -y "$@"
}
has_package() {
  [[ -n $(apt-cache madison "$1") ]]
}

configure_ros_source() (
  tmp=$(mktemp -d)
  trap 'rm -f "$tmp/ros2-apt-source.deb"; rmdir "$tmp"' EXIT
  url=https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb
  sha=110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76
  curl --proto '=https' -fsSL --retry 3 --connect-timeout 15 "$url" -o "$tmp/ros2-apt-source.deb"
  echo "$sha  $tmp/ros2-apt-source.deb" | sha256sum --check -
  sudo dpkg -i "$tmp/ros2-apt-source.deb"
)

echo '正在检查 Ubuntu 和 ROS 2 软件源'
update_index
if ! has_package libpcl-dev; then
  install_packages software-properties-common
  sudo add-apt-repository -y -n universe
  update_index
fi
if ! has_package ros-humble-ros-base; then
  echo '未找到 ROS 2 Humble 软件源，正在配置 ros2-apt-source'
  install_packages ca-certificates curl
  configure_ros_source
  update_index
  has_package ros-humble-ros-base || fail '未找到 Humble 软件包，请检查 ROS 软件源及网络'
fi

echo '正在安装实车依赖'
install_packages "${packages[@]}"
[[ -r /opt/ros/humble/setup.bash ]] || fail '安装后未找到 ROS 2 Humble'
(
  source /opt/ros/humble/setup.bash
  for tool in colcon cmake ros2 flock fuser; do
    command -v "$tool" >/dev/null || fail "安装后缺少 $tool"
  done
  /usr/bin/python3 -c 'import rclpy, launch, launch_ros, numpy, sensor_msgs.msg'
)
echo '实车依赖已就绪'
if [[ $mode == deploy ]]; then
  "$root/setup_hardware.py" --require-imu "${vehicle_args[@]}"
fi
if [[ $mode == build || $mode == deploy ]]; then
  "$root/build.sh"
fi
if [[ $mode == deploy ]]; then
  /usr/bin/python3 "$root/scripts/vehicle.py" --remember "${vehicle_args[@]}"
  exec "$root/start.sh" "${start_args[@]}"
fi
