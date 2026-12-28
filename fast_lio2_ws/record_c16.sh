#!/usr/bin/env bash
# Jetson: run lidar and imu separately. No chassis, control, or SLAM nodes.
set -eo pipefail
source /opt/ros/humble/setup.bash
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
out="${PWD%/*}/calib_bags/c16_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$(dirname "$out")"
df -h "$(dirname "$out")"
[[ -f c16_time_adapter.py ]] || exit 1
exec /usr/bin/python3 - "$out" <<'PY'
import sys, time, rclpy
from sensor_msgs.msg import Imu, PointCloud2
from rclpy.qos import qos_profile_sensor_data
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, Shutdown
rclpy.init()
n=rclpy.create_node('c16_bag_probe')
seen=set()
for t,k in [('/imu',Imu),('/cx/lslidar_point_cloud',PointCloud2)]:
    n.create_subscription(k,t,lambda m,t=t:seen.add(t),qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<8:
    rclpy.spin_once(n,timeout_sec=.1)
    if len(seen)==2 and time.monotonic()-start>2: break
busy=n.count_publishers('/fastlio/points') or 'c16_time_adapter' in n.get_node_names()
n.destroy_node()
rclpy.shutdown()
if busy: sys.exit('请先退出 slam 或已有的时间戳转换节点。')
if len(seen)!=2: sys.exit('请先分别启动 lidar 和 imu 并检查消息。')
print('录包目录',sys.argv[1],flush=True)
s=LaunchService()
s.include_launch_description(LaunchDescription([
    ExecuteProcess(cmd=cmd, output='screen', on_exit=[Shutdown(reason='录制或转接已停止')])
    for cmd in [[sys.executable,'-u','c16_time_adapter.py'],
                ['ros2','bag','record','-o',sys.argv[1],'/imu','/fastlio/points','/cx/lslidar_point_cloud']]]))
sys.exit(s.run())
PY
