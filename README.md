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

## Jetson 首次部署

目标系统为 Ubuntu 22.04 ARM64。使用能执行 `sudo` 的普通用户，确保板卡已联网，退出 Conda 或 Python 虚拟环境。已拉取代码的板卡直接进入仓库运行最后一行即可。

```bash
git clone git@github.com:HHH0307/real_car.git ~/real_car
cd ~/real_car
./install_deps.sh --deploy
```

克隆命令需要 Git 和可访问该仓库的 GitHub SSH 密钥。部署脚本按顺序安装依赖、执行 `./build.sh`、执行 `./start.sh`。前一步出错就停止。默认无界面运行，启动 C16、N100 和 FAST-LIO2，不启动底盘。按 **Ctrl+C** 退出。

首次启动前，确认雷达网卡能接收 [C16 配置](lslidar_ws/src/Lslidar_ROS2_driver/lslidar_driver/params/lslidar_cx.yaml) 中的设备数据（默认雷达 IP 为 `192.168.1.200`），且当前用户可读写 `/dev/fdilink_ahrs`。脚本不会修改网卡、udev 规则、串口权限或用户组。若尚未连接硬件，建议先运行 `./install_deps.sh --build`，接线后运行 `./start.sh --check` 和 `./start.sh`。

| 命令 | 用途 |
| --- | --- |
| `./install_deps.sh` | 只安装实车依赖，可重复执行 |
| `./install_deps.sh --check` | 用本地 APT 索引模拟安装，不联网、不修改系统 |
| `./install_deps.sh --build` | 安装并编译，不启动节点 |
| `./install_deps.sh --deploy --rviz` | 安装、编译、启动并显示雷达点云，需要图形桌面 |

[安装脚本](install_deps.sh) 使用 APT 安装 ROS 2 Humble、colcon、编译工具、PCL、RViz 和实车驱动依赖。只有系统安装步骤使用 `sudo`。脚本优先使用已有软件源，必要时启用 Ubuntu Universe，并从 [ROS 官方发布页](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0) 下载并核验 Jammy 的 `ros2-apt-source` 包。新系统尚无软件源或索引时，`--check` 可能提示找不到包，请先运行安装命令。若更新索引失败，请检查网络和报错的软件源后重试。

## 日常更新与编译

已有依赖时无需重复安装。在仓库根目录执行以下命令即可更新、编译和启动。

```bash
git pull --ff-only && ./build.sh && ./start.sh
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

首次部署脚本仅安装实车依赖。Multi_TARE 另需 ARM64、Gazebo 和 RViz 等依赖，参见[构建记录](Multi_TARE/Multi_TARE_build_log.md)。若存在 `~/gazebo_ros_ws/install/local_setup.bash`，脚本会在编译 Multi_TARE 时加载它。

## 一键启动实车定位

在仓库根目录执行，也可以从任意目录通过脚本的完整路径调用。若移动了已经编译过的仓库，请在新位置重新构建，旧的 CMake 缓存和 ROS 安装文件可能仍指向原路径。

```bash
./start.sh --check     # 离线检查启动文件，串口缺失会告警，不启动节点
./start.sh             # 无界面启动 C16、N100 和 FAST-LIO2，适合 SSH
./start.sh --rviz      # 需要图形桌面，额外显示 C16 雷达点云
```

请先停止旧驱动，确认雷达网卡配置正确，当前用户能读写 `/dev/fdilink_ahrs`。脚本保留当前 ROS_DOMAIN_ID，分别加载各工作空间。25 cm 定位入口最多等待 20 秒，收到 `/cx/lslidar_point_cloud` 和 `/imu` 后再启动时间转换和建图。未收到数据时请检查网卡、供电、串口和 ROS 域。

按 **Ctrl+C** 停止本次启动的模块。任一受管启动进程提前退出时，脚本会停止其余模块。此检查不监测运行中断流。默认不启动底盘、规划器或仿真。

仅限架空调试时，可在确认硬件急停可用后执行 `./start.sh --chassis`。需能读写 `/dev/wheeltec_controller`，并已安装 `psmisc`。底盘沿用[保护程序](wheeltec_ws/wheeltec-safe/README.md)，保持锁定，不自动解锁。可在另一个终端执行 `./wheeltec_ws/wheeltec-safe/chassis stop` 请求零速并锁定。软件停止不能替代硬件急停。

## 使用说明

- 实车启动、录包、检查和性能测试脚本按自身位置定位仓库。Livox 示例的离线文件可通过 `LIVOX_LVX_FILE` 指定，默认在启动文件旁查找 `livox_test.lvx`。
- 雷达驱动及 ikd-Tree 源码已直接收录，无需拉取子模块。IMU 和底盘分别包含同名的 `serial`，请勿在仓库根目录统一执行 colcon。使用时在不同终端分别加载对应工作空间，例如 `source IMU_ws/install/setup.bash`。
- 当前定位基准为 [25 cm 配置](fast_lio2_ws/config/c16_n100_25cm.yaml)，对应 [fastlio-25cm](fast_lio2_ws/fastlio-25cm)。外参及时间补偿针对本车。15 cm、20 cm 和静态配置用于对照。
- 未收录 ROS 录包、运行日志、构建目录、性能测试输出、旧 x86 库和部分上游演示媒体。回放测试需另备数据。Multi_TARE 保留了 CMake 所引用的 ARM64 OR-Tools 头文件和动态库，x86 主机需换用匹配架构的依赖。
- 保留上游许可证和作者说明。第三方 serial-ros2 的 tests/proof_of_concepts/python_serial_test.py 是 Python 2 示例，不属于 ROS 2 启动流程。

## 实车验证范围

本快照来自板卡。电脑上的离线规划实验补丁未合并。25 cm 配置已进行人工遥控动态定位测试。探索状态、目标超时、阿克曼转向约束和闭环控制仍需验证，请勿直接将仿真速度输出接入实车。
