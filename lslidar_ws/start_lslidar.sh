#!/bin/bash
# 启动 lslidar 驱动和 RViz

# 加载 ROS2 环境（如果 setup.bash 依赖 ROS2 基础环境）
source /opt/ros/$ROS_DISTRO/setup.bash 2>/dev/null

# 进入工作空间并加载
cd ~/projects/lslidar_ws
source install/setup.bash

# 启动 launch
ros2 launch lslidar_driver lslidar_cx_rviz_launch.py
