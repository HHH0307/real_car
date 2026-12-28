# real_car

NVIDIA Jetson 实车端 ROS 2 工作空间快照。目标环境为 Ubuntu 22.04、ROS 2 Humble、ARM64。传感器为 C16 激光雷达和 N100 IMU，底盘为轮趣阿克曼小车。

| 目录 | 用途 |
| --- | --- |
| [lslidar_ws](lslidar_ws) | C16 驱动和启动脚本 |
| [IMU_ws](IMU_ws) | IMU 驱动与串口依赖 |
| [fastlio_deps](fastlio_deps) | Livox SDK2 和 ROS 2 消息依赖 |
| [fast_lio2_ws](fast_lio2_ws) | 点云时间转换、FAST-LIO2、标定配置与测试脚本 |
| [wheeltec_ws](wheeltec_ws) | 底盘驱动、消息和[架空调试说明](wheeltec_ws/wheeltec-safe/README.md) |
| [Multi_TARE](Multi_TARE) | 板卡上的探索规划与仿真环境代码 |

## 在 Jetson 上编译

在已安装 ROS 2 Humble 和项目依赖的板卡上，用普通用户打开新终端，避免加载其他工作空间。首次克隆后直接运行 `./build.sh`。后续更新可执行以下命令。

```bash
cd ~/real_car
git pull --ff-only && ./build.sh
```

默认依次构建 C16、N100、轮趣底盘、Livox SDK2、Livox ROS 2 驱动和 FAST-LIO2。各工作空间独立生成 `install/`，再次执行会增量编译。SDK2 安装到仓库内的 `fastlio_deps/Livox-SDK2/install/`。脚本不会安装系统软件、修改 shell 配置或启动车辆节点。

```bash
./build.sh lidar       # 只编译 C16
./build.sh imu         # 只编译 N100
./build.sh wheeltec    # 只编译底盘
./build.sh fastlio     # 定位及其 Livox 依赖
./build.sh tare        # 仅 Multi_TARE 仿真环境与规划器
./build.sh all         # 实车与 Multi_TARE 全部编译
JOBS=2 ./build.sh      # 内存充足时增加并行度，默认 1
```

新板卡先准备 Ubuntu 22.04 和 ROS 2 Humble Desktop。实车部分常用的额外依赖可用以下命令安装。

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config python3-colcon-common-extensions \
  libpcap-dev libapr1-dev libeigen3-dev python3-dev ros-humble-angles \
  ros-humble-ament-cmake-auto ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-turtlesim ros-humble-tf2-geometry-msgs
```

Multi_TARE 另需 ARM64、Gazebo 和 RViz 等依赖，参见[构建记录](Multi_TARE/Multi_TARE_build_log.md)。若存在 `~/gazebo_ros_ws/install/local_setup.bash`，脚本会在编译 Multi_TARE 时加载它。

## 使用说明

- 构建脚本按自身位置定位仓库。部分旧启动脚本仍依赖 `$HOME/projects` 或板卡绝对路径，运行前请检查路径、网卡、串口和设备权限。
- 雷达驱动及 ikd-Tree 源码已直接收录，无需拉取子模块。IMU 和底盘分别包含同名的 `serial`，请勿在仓库根目录统一执行 colcon。使用时在不同终端分别加载对应工作空间，例如 `source IMU_ws/install/setup.bash`。
- 当前定位基准为 [25 cm 配置](fast_lio2_ws/config/c16_n100_25cm.yaml)，对应 [fastlio-25cm](fast_lio2_ws/fastlio-25cm)。外参及时间补偿针对本车。15 cm、20 cm 和静态配置用于对照。
- 未收录 ROS 录包、运行日志、构建目录、性能测试输出、旧 x86 库和部分上游演示媒体。回放测试需另备数据。Multi_TARE 保留了 CMake 所引用的 ARM64 OR-Tools 头文件和动态库，x86 主机需换用匹配架构的依赖。
- 保留上游许可证和作者说明。第三方 serial-ros2 的 tests/proof_of_concepts/python_serial_test.py 是 Python 2 示例，不属于 ROS 2 启动流程。

## 实车验证范围

本快照来自板卡。电脑上的离线规划实验补丁未合并。25 cm 配置已进行人工遥控动态定位测试。探索状态、目标超时、阿克曼转向约束和闭环控制仍需验证，请勿直接将仿真速度输出接入实车。
