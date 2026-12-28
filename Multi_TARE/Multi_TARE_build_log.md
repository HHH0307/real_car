# Multi_TARE 构建记录

## 环境准备
### 系统信息
```
Ubuntu 22.04
```
### ROS 2 Humble 环境
宿主机已预装 ROS 2 Humble，路径：/opt/ros/humble/setup.bash
Docker 中需使用带 ROS 2 Humble 的基础镜像（如 osrf/ros:humble-desktop）
### 环境确认
- 宿主机已预装 ROS 2 Humble（/opt/ros/humble/setup.bash）
- colcon: /usr/bin/colcon 已存在
- rosdep: /usr/bin/rosdep 已存在
- 验证命令: ros2 --help 正常输出
### 编译项目
```bash
git checkout humble  # 已在此分支
```
#### 编译 autoExpEnv_ws
```bash
cd autoExpEnv_ws && bash colcon_build_shell.sh
```
### 补充安装 pcl_ros 依赖
```bash
sudo apt install -y ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-pcl-msgs
```
### 补充安装 gazebo_msgs 依赖
```bash
sudo apt install -y ros-humble-gazebo-msgs ros-humble-gazebo-ros ros-humble-gazebo-ros-pkgs
```
### 补充安装 gazebo_msgs（arm64 可用）
```bash
sudo apt install -y ros-humble-gazebo-msgs
```
### 解决 gazebo_ros_pkgs 克隆网络问题
```bash
export http_proxy=http://127.0.0.1:7890; export https_proxy=http://127.0.0.1:7890
# 若仍报 GnuTLS 错误，临时执行: git config --global http.sslVerify false
git clone https://github.com/ros-simulation/gazebo_ros_pkgs -b ros2
cd ~/gazebo_ros_ws && colcon build
```
### 解决 gazebo_ros_pkgs 编译 setuptools 兼容问题
```bash
pip install setuptools==68.0.0
```
### 补充安装 Gazebo 开发包
```bash
sudo apt install -y libgazebo-dev
```
### 解决 gazebo_plugins 编译内存不足（增加 Swap）
```bash
sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile
colcon build --parallel-workers 1
```
### autoExpEnv_ws 编译完成
所有 12 个功能包编译成功（含 vehicle_simulator、velodyne_simulator、waypoint_rviz_plugin 等）
### 替换 OR-Tools 为 arm64 版本
- 问题: 项目自带 or-tools 为 x86_64 架构，链接报错 file in wrong format
- 解决: 下载并解压 or-tools_aarch64_Debian-11_cpp_v9.8.3296，替换 tare_planner/src/tare_planner/or-tools 下的 include 和 lib
### multi_Tare_planner 编译完成
替换 arm64 版 OR-Tools 后，tare_planner 编译成功（含大量无害警告）
### 运行仿真
```bash
cd start_shell && bash start_multi_indoor_3.sh
```
### 补充安装 xacro 依赖
```bash
sudo apt install ros-humble-xacro -y
```
### 补充安装 TF2 工具包
```bash
sudo apt install ros-humble-tf2-tools ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-tf-transformations -y
```
### 复制环境模型到项目源码
```bash
mkdir -p ~/projects/Multi_TARE/autoExpEnv_ws/src/vehicle_simulator/mesh
cp -r ~/Downloads/env/* ~/projects/Multi_TARE/autoExpEnv_ws/src/vehicle_simulator/mesh/
```
