#!/bin/bash
set -eo pipefail
ws="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source /opt/ros/humble/setup.bash
source "$ws/install/setup.bash"
export WT_DRIVER="$ws/install/turn_on_wheeltec_robot/lib/turn_on_wheeltec_robot/wheeltec_direct_node"
port=/dev/wheeltec_controller
[[ -x "$WT_DRIVER" && -c "$port" && -r "$port" && -w "$port" ]] || {
    echo '驱动或底盘串口不可用，请检查编译结果、设备和 dialout 权限'; exit 1; }
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/wheeltec-$UID.lock"
flock -n 9 || { echo 'chassis 已经运行'; exit 1; }
command -v fuser >/dev/null || { echo '缺少 fuser，请安装 psmisc'; exit 1; }
if fuser -s "$(readlink -f "$port")"; then
    echo '底盘串口已被占用，请先停止旧驱动'; exit 1
fi
exec "$WT_DRIVER" --ros-args -p usart_port_name:="$port" -p serial_baud_rate:=115200 \
  -p car_mode:=senior_akm -p robot_frame_id:=base_footprint \
  -p odom_frame_id:=odom_combined -p gyro_frame_id:=chassis_imu_link
