# real_car

NVIDIA Jetson 实车端 ROS 2 工作空间快照。目标环境为 Ubuntu 22.04、ROS 2 Humble、ARM64。传感器为 C16 激光雷达和 N100 IMU，底盘为轮趣阿克曼小车。

| 目录 | 用途 |
| --- | --- |
| [lslidar_ws](lslidar_ws) | C16 驱动和启动脚本 |
| [IMU_ws](IMU_ws) | IMU 驱动与串口依赖 |
| [fastlio_deps](fastlio_deps) | Livox SDK2 和 ROS 2 消息依赖 |
| [fast_lio2_ws](fast_lio2_ws) | 点云时间转换、FAST-LIO2、标定配置与测试脚本 |
| [wheeltec_ws](wheeltec_ws) | 底盘驱动、消息和[架空调试说明](wheeltec_ws/wheeltec-safe/README.md) |
| [Multi_TARE](Multi_TARE) | FAST-LIO2 桥接、地形分析和探索规划 |

## 每辆车的配置

每台 Jetson 使用同一仓库。首次部署时指定车号，以后执行 `./start.sh` 即可。下表中的 Jetson 地址也是雷达的 UDP 目的 IP。请用厂商上位机设置雷达本体的 IP、目的 IP 和端口，脚本只配置板卡和 ROS 驱动。

| 配置文件 | 雷达 IP | Jetson 雷达网口 IP | ROS_DOMAIN_ID |
| --- | --- | --- | --- |
| [car_1](config/vehicles/car_1.yaml)（现车） | 192.168.1.200 | 192.168.1.102 | 0 |
| [car_2](config/vehicles/car_2.yaml) | 192.168.1.201 | 192.168.1.103 | 2 |
| [car_3](config/vehicles/car_3.yaml) | 192.168.1.202 | 192.168.1.104 | 3 |

三辆车均使用 /24 掩码，MSOP 和 DIFOP 端口分别为 2368、2369。后两辆车的 IMU、底盘序列号和 FAST-LIO2 配置暂沿用现车，部署前请核实每车的 USB 序列号、外参和时间补偿。不同 ROS 域用于单车隔离，未配置跨域协同。驱动和定位使用原话题，规划按车号使用 /robot_N 前缀。

## Jetson 首次部署

目标系统为 Ubuntu 22.04 ARM64。使用能执行 `sudo` 的普通用户，确保板卡已联网，退出 Conda 或 Python 虚拟环境。已拉取代码的板卡直接进入仓库运行最后一行即可。

```bash
git clone git@github.com:HHH0307/real_car.git ~/real_car
cd ~/real_car
./install_deps.sh --deploy --vehicle car_1
```

克隆命令需要 Git 和可访问该仓库的 GitHub SSH 密钥。部署脚本依次安装依赖、运行 `./setup_hardware.py` 配置硬件、执行 `./build.sh` 编译，最后运行 `./start.sh`。前一步出错就停止。默认无界面运行，启动 C16、N100 和 FAST-LIO2，不启动底盘。按 **Ctrl+C** 退出。

首次部署前请停止旧驱动，接好 C16 专用网线和 N100，板卡通过其他网口或 Wi-Fi 联网。底盘可以不接。未接硬件时用 `./install_deps.sh --build`，接线后再执行带车号的部署命令。只有 `--deploy` 自动执行硬件配置。

| 命令 | 用途 |
| --- | --- |
| `./install_deps.sh` | 只安装实车依赖，可重复执行 |
| `./install_deps.sh --check` | 用本地 APT 索引模拟安装，不联网、不修改系统 |
| `./install_deps.sh --build` | 安装并编译，不启动节点 |
| `./install_deps.sh --deploy --rviz` | 安装、配置硬件、编译、启动并显示雷达点云，需要图形桌面 |

[安装脚本](install_deps.sh) 使用 APT 安装 ROS 2 Humble、colcon、编译工具、PCL、RViz 和实车驱动依赖。系统安装和硬件配置按需使用 `sudo`，编译与启动使用普通用户。脚本优先使用已有软件源，必要时启用 Ubuntu Universe，并从 [ROS 官方发布页](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0) 下载并核验 Jammy 的 `ros2-apt-source` 包。新系统尚无软件源或索引时，`--check` 可能提示找不到包，请先运行安装命令。

**Docker 等第三方源暂时连不上时**，APT 重试后会显示警告，跳过本次失败的索引下载或沿用已有索引。脚本继续用可用索引安装实车依赖，不修改或禁用第三方源。即使看到单个源报错，也可以等待脚本输出“实车依赖已就绪”。执行 `./install_deps.sh --build` 时，随后会自动编译。

该处理适用于所有源的临时网络故障。若 APT 返回致命错误（如软件源签名校验失败、无法获取锁），或必需依赖无法解析、下载或安装，脚本仍会停止。请按报错检查 Ubuntu、ROS 2 等相关源和网络，解决后重新运行原命令。

## 选择、记忆和切换车辆

```bash
# 在第二辆车的 Jetson 上执行，--vehicle 2 和 --vehicle car_2 等价
./install_deps.sh --deploy --vehicle car_2

# 此后在同一用户下使用
./start.sh --check                 # 显示车号、ROS 域、IP、端口和定位配置
./start.sh                         # 直接启动已记住的车
./start.sh --vehicle car_3 --check # 临时检查另一辆车，不改本机记录
```

硬件配置和编译成功后、启动节点前，部署脚本将车号写入 `~/.config/real_car/vehicle`（设置了 `XDG_CONFIG_HOME` 时使用该目录）。文件在仓库外，按板卡上的 Linux 用户保存。安装、硬件配置或编译失败不会覆盖原记录。首次未选车时默认 `car_1`。已记住的配置缺失或无效时会报错。每次启动重新读取 YAML，`git pull` 后仍沿用原车号。

- 永久切换用 `./install_deps.sh --deploy --vehicle car_3`。旧网口地址与新配置不符时脚本会停止，请核对并调整专用连接后再部署。
- 临时切换用 `./start.sh --vehicle car_2`，只更改本次运行参数，不修改网卡或 udev。单独执行 `./setup_hardware.py --vehicle car_2 --check` 可预览硬件配置。
- 新增车辆时复制 `config/vehicles/car_1.yaml` 为 `car_4.yaml`，同步修改 `vehicle.name` 和 `robot_id`，配置 ROS 域、雷达地址、端口、网口及两路串口。序列号必须加引号。将每车标定文件放入 `fast_lio2_ws/config/`，在 `fastlio.config` 中填写文件名。
- 旧版本升级后先执行一次 `./build.sh` 更新雷达启动文件。仅修改 YAML 无需重编译。更改网口或串口参数后需重新配置硬件。独立运行厂商雷达启动脚本仍使用原厂配置，车辆参数由 `./start.sh` 注入。

## 单独配置硬件

[硬件配置脚本](setup_hardware.py) 可独立运行，不会启动驱动、解锁底盘或发送运动指令。

```bash
./setup_hardware.py --check   # 只读预览网口、IP、USB 序列号和规则，不修改系统
./setup_hardware.py           # 写入配置，验证已连接串口的别名和读写权限
./start.sh --check            # 编译后检查启动文件和 IMU 权限
```

### C16 专用网口

硬件配置和启动共用所选车辆的 `lidar` 参数。`interface: auto` 自动选择独立有线网口，也可填实际接口名。已配置的地址必须与 `host_ip` 一致。启动时将所选 IP 和端口合并到 [C16 基础参数](lslidar_ws/src/Lslidar_ROS2_driver/lslidar_driver/params/lslidar_cx.yaml) 的临时副本，不改源码。若收不到数据，请检查上位机中的 UDP 目的地址和端口。

新网口要求 NetworkManager 正在运行并管理该接口。脚本创建 `real-car-c16-网口名` 持久连接，启用 IPv4 地址冲突检测，不设置网关或默认路由。已有同网段地址会原样保留，临时地址仍需自行持久化。默认路由、当前 SSH 连接、无线网卡和无链路端口均不参与选择。多网口无法区分时用 `ip -br addr` 查看接口名，再显式指定。若其他网卡与雷达网段重叠，请先解决冲突。

```bash
# 示例，按板卡实际网口和雷达目的 IP 修改，环境变量也适用于单独配置
LIDAR_IFACE=eth1 LIDAR_HOST_IP=192.168.1.102 ./setup_hardware.py --vehicle car_1 --check
```

### IMU 与底盘串口

脚本写入 `/etc/udev/rules.d/70-real-car.rules`，重新触发匹配的串口及本项目旧规则遗留的别名对应设备。匹配 USB 型号 `10c4:ea60`、`1a86:55d4` 或 `1a86:7523` 和设备序列号。串口所有者为运行脚本的用户，组为 `dialout`，权限为 `0660`，当前用户无需重新登录。不会修改其他用户组或运行原厂的宽权限脚本。

| 设备 | car_1 USB 型号 / 序列号 | 固定设备名 |
| --- | --- | --- |
| N100 IMU | `1a86:55d4 / 0003` | `/dev/fdilink_ahrs` |
| 轮趣底盘 | `10c4:ea60 / 0002` | `/dev/wheeltec_controller` |

**第二辆车先确认串口。** 在停止驱动、底盘断开控制的情况下，分别只接 IMU、只接底盘 USB 转接器，各运行一次 `./setup_hardware.py --list-serial`。该命令只枚举，不写规则。不要按 ttyUSB0、ttyACM0 的编号判断设备用途。car_2 曾仅出现 `10c4:ea60 / 0003`，尚未确认用途，默认模板不会把它绑定到任一设备。旧版生成的别名可能仍在系统中，拉取代码不会自动修改它。新版启动会核验型号、序列号及实际指向。

将确认的 `usb_id` 和带引号的 `serial` 分别写入 `config/vehicles/car_2.yaml` 的 `imu`、`chassis`。两种型号可以有相同序列号，同型号同序列号的重复设备会被拒绝。无可靠序列号时请更换可区分的转接器。旧 YAML 缺少型号时使用上表默认值。IMU_SERIAL 和 CHASSIS_SERIAL 可临时覆盖序列号，启动核验时也要保持相同环境，建议永久配置使用 YAML。

```bash
./setup_hardware.py --vehicle car_2 --check --require-imu
# 确认映射且所有旧驱动停止后再写入。已有项目规则会被更新。
./setup_hardware.py --vehicle car_2 --require-imu
ls -l /dev/fdilink_ahrs /dev/wheeltec_controller
```

只接 IMU 时底盘别名可以不存在。用 `--require-imu` 时，IMU 身份未确认会在写入前停止。若旧别名冲突仍在，请检查其他 udev 规则并重新插拔设备。上述硬件配置不会记住车号，首次部署仍使用 `./install_deps.sh --deploy --vehicle car_2`。

如需撤销，仅删除本脚本创建的 NetworkManager 连接和 `70-real-car.rules`，再运行 `sudo udevadm control --reload-rules` 并重新插拔串口。请先用 `nmcli connection show` 确认连接名，保留原有网络配置。

## 日常更新与编译

已有依赖时无需重复安装。在仓库根目录执行以下命令即可更新、编译和启动。

```bash
git pull --ff-only && ./build.sh && ./start.sh
```

默认依次构建 C16、N100、轮趣底盘、Livox SDK2、Livox ROS 2 驱动、FAST-LIO2、感知与局部规划、TARE 探索规划。各工作空间独立生成 `install/`，再次执行会增量编译。SDK2 安装到仓库内的 `fastlio_deps/Livox-SDK2/install/`。脚本不会安装系统软件、修改 shell 配置或启动车辆节点。

```bash
./build.sh lidar       # 只编译 C16
./build.sh imu         # 只编译 N100
./build.sh wheeltec    # 只编译底盘
./build.sh fastlio     # 定位及其 Livox 依赖
./build.sh car         # 驱动与定位
./build.sh perception  # 桥接、扫描、地形和局部规划
./build.sh planner     # TARE 探索规划
./build.sh tare        # perception 和 planner
./build.sh all         # 默认目标，编译全部实车模块
JOBS=2 ./build.sh      # 内存充足时增加并行度，默认 1
```

安装脚本已包含规划依赖，无需 Gazebo。Jetson 默认使用随仓库提供的 ARM64 OR-Tools。其他架构需要指定匹配的 OR-Tools 9.8 C++ 安装目录，例如 `ORTOOLS_ROOT=/opt/or-tools ./build.sh`。

## 一键启动实车定位

在仓库根目录执行，也可以从任意目录通过脚本的完整路径调用。若移动了已经编译过的仓库，请在新位置重新构建，旧的 CMake 缓存和 ROS 安装文件可能仍指向原路径。

```bash
./start.sh --check     # 离线检查启动文件，串口缺失会告警，不启动节点
./start.sh             # 无界面启动 C16、N100 和 FAST-LIO2，适合 SSH
./start.sh --rviz      # 需要图形桌面，额外显示 C16 雷达点云
```

请先停止旧驱动，确认雷达网卡配置正确，当前用户能读写 `/dev/fdilink_ahrs`。脚本使用车辆 YAML 的 `ros_domain_id` 覆盖当前启动进程的 ROS_DOMAIN_ID，分别加载各工作空间。定位入口最多等待 20 秒，收到 `/cx/lslidar_point_cloud` 和 `/imu` 后再启动时间转换和建图。未收到数据时请检查网卡、供电、串口和 ROS 域。

按 **Ctrl+C** 停止本次启动的模块。任一受管启动进程提前退出时，脚本会停止其余模块。此检查不监测运行中断流。默认不启动底盘、规划器或仿真。

仅限架空调试时，可在确认硬件急停可用后执行 `./start.sh --chassis`。需能读写 `/dev/wheeltec_controller`，并已安装 `psmisc`。底盘沿用[保护程序](wheeltec_ws/wheeltec-safe/README.md)，保持锁定，不自动解锁。可在另一个终端执行 `./wheeltec_ws/wheeltec-safe/chassis stop` 请求零速并锁定。底盘独立命令优先使用当前终端的 `ROS_DOMAIN_ID`，未设置时读取本机车号对应的域。临时切车时请在第二个终端显式设置同一域。软件停止不能替代硬件急停。

## 手动遥控验证规划

已有定位环境的 Jetson 首次升级时，先停止旧进程，在仓库根目录执行

```bash
git pull --ff-only
./install_deps.sh --build
./start.sh --plan --check
./start.sh --plan --rviz
```

- `--plan` 同时启动 C16、N100、FAST-LIO2 和规划预览。SSH 无桌面时省略 `--rviz`。已运行 `./start.sh` 时，在另一终端执行 `./start.sh --plan-only --rviz`，只启动规划，不重复打开硬件。
- 两种预览均与 `--chassis` 互斥，不启动底盘驱动或路径跟踪器，不发布速度指令。请停止其他控制程序，由人工遥控，先静止检查定位和地面，再低速直行、转弯观察障碍物附近的路径。Ctrl+C 只停止本次启动的进程。
- RViz 固定坐标系为 `robot_1/map`，显示注册点云、地形、里程计、TARE 全局与局部路径、航点及局部规划器的路径。初始航点需要等待有效数据和规划结果。路径仅供观察，不代表实车能按该曲率行驶。
- `--check` 只检查文件和权限。运行后在同一辆车的另一终端分别检查下列话题，按 Ctrl+C 切换。临时切车时给 vehicle.py 传入相同的 `--vehicle`，话题中的 robot_1 同步替换为对应编号。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=$(/usr/bin/python3 scripts/vehicle.py --domain)
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
ros2 topic hz /robot_1/registered_scan
ros2 topic hz /robot_1/terrain_map
ros2 topic hz /robot_1/preview/way_point
ros2 topic hz /robot_1/preview/path_map
```

若前两个话题有数据但没有 registered_scan，请检查扫描时间戳是否完全一致、坐标系是否为 camera_init 和 body。若只有地形没有路径，请检查航点、障碍阈值与可通行空间。详见 [Multi_TARE 接口与限制](Multi_TARE/README.md) 和 [预览参数](config/preview.yaml)。

### 更新规划预览并验证航点

本次修改了两个工作空间的 C++ 节点。已完成定位部署的 Jetson 先停掉旧进程，在仓库根目录执行

```bash
git pull --ff-only
./build.sh tare
./start.sh --plan --check
./start.sh --plan --rviz
```

在另一终端运行 `./check.sh`。确认当前车号、定位和 TF 后，先运行 `./record.sh`，待录包订阅完成再人工遥控。建议保留出发前静止、直行、转弯、返回后静止几个阶段。按 Ctrl+C 等待保存完成后再复制整个目录，包括 metadata.yaml 和全部 db3 文件。预览不运行路径跟踪器，不启动底盘，也不发布速度命令。

以 car_1 为例，`/robot_1/preview/waypoint_valid` 是每轮规划的有效性状态。正常输入下约 1 Hz。查看时要区分三种情况。

- `true` 表示本轮计算出通过几何检查的预览航点。目标取自本轮路线，默认距规划时的车辆位置 0.25 至 2 m。局部覆盖有收益时优先使用局部路径，全局路径此时可以为空。全局路径可能包含返航段，返航段不作为探索目标。
- `false` 表示本轮没有有效目标。可能是没有新关键帧、缺少可达视点、当前覆盖已完成，或目标不满足视线、碰撞、距离条件。此时取消旧目标，RViz 移除航点，局部规划器清空两条避障路径。单点或无候选的覆盖结果用空路径表示。不要用消息频率代替有效路径数量。
- 状态本身停止更新时，检查节点和输入。即使 TARE 异常退出且未发送撤销，局部规划器仍会在最后有效航点超时后停用该目标。若整个启动组退出，相关节点随之关闭。默认超时 2.5 秒，在 [preview.yaml](config/preview.yaml) 的 `local_planner.goalTimeout` 设置，单位为秒，范围为 (0, 60]。重启预览生效。此机制只控制规划预览，不承担停车或硬件急停功能。

这套室内参数使用 car_1 的历史数据离线调试。车体尺寸、传感器安装位置、可通行宽度和转向半径仍须实测。多点路线仅表示规划器生成了候选路线。

## 实车规划诊断与录包

两个脚本自动加载 ROS 2 Humble，读取与 `start.sh` 相同的本机车号、ROS 域及 `robot_N` 前缀。首次未选车时使用 car_1。临时切车时，三个命令都加上同一个 `--vehicle 2`，不会改写本机记录。诊断与录包不会启动驱动、底盘或跟踪器。旧环境如缺少 ros2 bag 或 TF Python 模块，先运行 `./install_deps.sh` 补齐依赖，无需为这两个脚本重新编译。

在仓库根目录打开两个终端。第一个终端保持定位和规划运行，第二个终端先诊断，再开始录包。

```bash
# 终端 1，SSH 无桌面时去掉 --rviz
./start.sh --plan --rviz

# 终端 2，等待初始化完成
./check.sh
./record.sh
```

### 看懂诊断结果

`./check.sh` 默认同时采样 10 秒，可用 `./check.sh --duration 20` 延长。它列出 19 个话题的发布节点、实收频率、距末帧时间、坐标系和点数，检查 FAST-LIO2 同时间戳配对与 5 组 TF 连通性。与 `./start.sh --plan --check` 的离线文件检查不同，诊断需要运行中的节点。

- **异常**（退出码 1）包括发布端缺失或重复、传感器或定位等非规划话题超过 2.5 秒未更新、航点有效性状态停更、预期坐标系不符、没有可配对的定位与点云、TF 不通。请从最早异常的上游话题开始排查。
- **提示**（单独出现时退出码 0）包括暂无多点路径、已有规划发布端但暂未更新、时间戳回退、配对率低于 90%、雷达与 IMU 末帧相差超过 200 ms，或发现 cmd_vel 发布端。末帧差包含传输延迟，不可直接当作标定补偿。发现速度发布端请先查明来源。诊断不能替代人工检查或急停。

### 保存和回放

```bash
./record.sh --duration 60                      # 从启动录制进程开始计时
./record.sh --output /mnt/ssd/real_car_bags     # 指定已有挂载盘上的父目录
```

默认持续录制，按 **Ctrl+C** 后等到显示“已保存”再停止定位或关机。默认目录为 `bags/car_车号_日期_时间_微秒/`，已加入 Git 忽略。录包只订阅原始 C16、IMU、转接点云、FAST-LIO2 里程计与配准点云、当前车的位姿、扫描、地形、航点、航点有效性、全局和局部路径、拓扑快照、碰撞输入点云以及 /tf 和 /tf_static，共 21 个话题。点云占用较大，建议先短录。可用空间降至 2 GiB 时脚本请求停止，缓存写盘还需空间。结束时列出未录到的话题，空包或缺少 /Odometry、/cloud_registered 时返回非零。

查看数据包或离线重算规划时，把下面的路径改成脚本打印的实际目录。先停掉实时驱动和原规划进程。在终端 1 运行 `./start.sh --plan-only --rviz`，等待节点就绪后，在终端 2 只回放两个 FAST-LIO2 输入，以免重复发布已有规划和 TF。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=$(/usr/bin/python3 scripts/vehicle.py --domain)
bag="bags/替换为实际录包目录名"
ros2 bag info "$bag"
ros2 bag play "$bag" --topics /Odometry /cloud_registered
```

临时选车时也要给 `scripts/vehicle.py` 加同一 `--vehicle` 参数。仅回放这两个输入时，不会产生原始雷达、IMU 等数据，完整实车诊断会报告这些缺项。

## 使用说明

- 实车启动、录包、检查和性能测试脚本按自身位置定位仓库。Livox 示例的离线文件可通过 `LIVOX_LVX_FILE` 指定，默认在启动文件旁查找 `livox_test.lvx`。
- 雷达驱动及 ikd-Tree 源码已直接收录，无需拉取子模块。IMU 和底盘分别包含同名的 `serial`，请勿在仓库根目录统一执行 colcon。使用时在不同终端分别加载对应工作空间，例如 `source IMU_ws/install/setup.bash`。
- 当前定位基准为 [25 cm 配置](fast_lio2_ws/config/c16_n100_25cm.yaml)，对应 [fastlio-25cm](fast_lio2_ws/fastlio-25cm)。外参及时间补偿针对本车。15 cm、20 cm 和静态配置用于对照。
- 未收录 ROS 录包、运行日志、构建目录、性能测试输出、旧 x86 库和部分上游演示媒体。回放测试需另备数据。Multi_TARE 保留了 CMake 所引用的 ARM64 OR-Tools 头文件和动态库，x86 主机需换用匹配架构的依赖。
- 保留上游许可证和作者说明。第三方 serial-ros2 的 tests/proof_of_concepts/python_serial_test.py 是 Python 2 示例，不属于 ROS 2 启动流程。

## 实车验证范围

25 cm 配置已进行人工遥控动态定位测试。探索状态和航点超时已做本机离线验证，仍需在板卡复测。阿克曼转向约束和闭环控制尚未验证，当前仅用于人工遥控下的规划观察。

### car_1 离线对照（2026-12-28 录包）

使用可恢复的约 192.65 秒数据，只将里程计和配准点云按 1 倍速送入 x86 主机的预览节点。原板卡记录的 113 帧局部覆盖路径全为单点，最后约 52.5 秒没有更新。本次重算的 193 帧中有 106 帧为多点，64 个航点均位于当轮路径上。最后一个航点出现在 106.55 秒，之后状态仍更新到 192.49 秒，约 141.54 秒后未再形成多点局部覆盖路径。后段仍有无候选视点的情况，需用新包核查，不能据此认定探索已完成。运行时序和视点采样会影响复测计数。

原参数可能将近场地面计入碰撞，并把较大范围内的视点直接标成已访问。当前预览的视点网格为 0.3 m，水平碰撞余量为 0.45 m，下方碰撞范围为 0.12 m。减小下方范围可能漏掉低矮障碍，请按实际安装高度、路面坡度和车体包络复核。

### 拓扑骨架与历史路线

拉取后执行 `./build.sh planner` 更新 TARE。若尚未构建实车项目，先执行 `./build.sh`。用 `./start.sh --plan --rviz` 人工遥控观察，在另外两个终端分别运行 `./check.sh` 和 `./record.sh`。没有新增控制节点。启动前请关闭旧的规划进程。

RViz 的 **Topology and dashed history** 订阅当前车辆的 `preview/topology`。展开 Namespaces 可单独开关融合骨架、关键位姿图、候选视点和网格中心。紫色实线表示本轮求解路线，可能包含返航段。浅紫色虚线仅供复盘，显示最近 8 条已被替换的路线。路线清空时仍能检查骨架。航点是否有效请看 `waypoint_valid`，不能依据骨架边或历史路线控制车辆。

诊断会报告节点数、去重后的无向边数、锚点编号、连通节点数和候选视点数。锚点 -1 表示未找到当前关键位姿对应的融合节点。**连通节点明显少于总数**时，先查看橙色节点及车辆附近的断边。候选数为零时检查障碍阈值、视线和视点连通性。快照超过 2.5 秒未更新会报异常。快照仍有更新但显示等待关键帧时，检查传感器和定位输入。[图层语义及维护过程](Multi_TARE/README.md#拓扑骨架的维护与观测)。

#### 导出可拖动的离线 HTML

在装有 ROS 2 Humble 的电脑上执行以下命令。替换为实际录包目录，导出后可将单个 HTML 复制到电脑上用新版 Chrome 或 Edge 打开。

```bash
./replay.sh bags/实际目录名 -o /tmp/car-replay.html
```

脚本只读 rosbag2 SQLite 文件，自动识别车号。多车混录可用 `--robot robot_1` 选择预览话题，两个 FAST-LIO2 输入仍使用公共名称。左图显示录制的规划，右图在相同时间轴上叠加骨架。点击路线转空、锚点切换或候选清零等事件跳转。历史虚线、车迹和骨架可分别开关。旧包没有快照时不会用轨迹补造拓扑，需离线重算才能观察图变化。对照导出可用 `--recomputed 文件.jsonl` 加载相对同一包起点的重算结果，每行为 `[秒数, 预览话题末段, 数据]`，拓扑数据格式见 `scripts/topology.py`，路径使用 XY 数组。导出会在内存中保存筛选后的数据，长包建议在工作站处理。

#### 拓扑版本复测

同一段 192.65 秒的 car_1 数据在 x86 本机 1 倍速重算，得到 193 帧拓扑快照，其中 162 帧全局路线为空但融合图仍有边。70.48 秒到 71.43 秒，全局路线由有到无，骨架一直有 19 个节点和 14 条边。末帧 54 个节点、47 条边，锚点连通 28 个节点，候选视点为零。此时仍需检查视点筛选及图中分离区域。旧包没有拓扑话题，这些数字只代表重算结果。

针对本次平面场景的重算文件，可运行 `python3 tests/topology_replay.py car1-topology.jsonl` 独立遍历每一帧的边，核查锚点连通分量、路线转空后的历史保留和多点路径输出。测试数据不随仓库分发。


### 近场碰撞与骨架排查

升级后停止旧节点，执行 `./build.sh tare`。用 `source /opt/ros/humble/setup.bash` 后执行 `/usr/bin/python3 tests/waypoint_timeout.py`。脚本等待参数服务实际响应，再开始 0.6 秒超时测试，无需提前启动。实车预览用 `./start.sh --plan --rviz`，另开终端运行 `./check.sh` 和 `./record.sh --duration 60`。不运行路径跟踪或底盘控制。

- 检查局部规划器的 waitForGoal、goalTimeout 和撤销状态订阅。持续无效超过 0.5 秒后仍在发布新的非空避障路径，会报异常。该时间是诊断容差，未改变 2.5 秒航点保护。
- `preview/collision_cloud` 是实际碰撞检测输入。RViz 的 Collision input 显示橙色点。Topology 的 origin 是车辆所在网格中心，origin_hits 是本轮直接触发该视点碰撞的点，seed 是连通搜索起点。若车辆视点碰撞且无可见空闲相邻起点，本轮可能没有候选。历史碰撞和边界也可能使视点被挡，直接命中数可以为零。
- blocked、separated、hidden、candidates 分别表示碰撞、空闲但不连通、已连通但严格模式视线不通过、最终候选。四项互斥，空闲可见为额外统计。没有新关键帧时跳过统计。锚点度数表示与车辆锚点直接相邻的节点数，区别于局部视点搜索起点。连通分量、孤立节点和最大分量按融合图索引计算。
- 旧包缺少分级诊断时只显示已有数据。新版 HTML 的“近场”按钮可放大查看车辆视点、种子及命中点。点云为地图平面投影，重叠不等于确实发生碰撞。

在已经编译的工作站上对单个 SQLite 文件离线重算。先关闭其他预览并留空本机 ROS 域 187。只注入两路 FAST-LIO2 输出，重算文件需使用新文件名，所有输入会预载入内存。

```bash
source /opt/ros/humble/setup.bash
db=/实际路径/录包名_0.db3
/usr/bin/python3 tests/recompute_preview.py "$db" /tmp/diag.jsonl --robot robot_1
./replay.sh "$db" --recomputed /tmp/diag.jsonl -o /tmp/compare.html
```

2026-12-29 car_1 静止包，本机重算 56 个周期，55 个有新关键帧，52 个直接命中车辆视点。15 个无候选周期都没有搜索起点，另有 34 个返航分支、6 个有效航点周期。车辆锚点始终无边。重算从空地图启动，原车录包在规划启动后开始，不能把两侧差异全部归因于改动。保持碰撞参数不变，在开阔位置重启并采集同样时长，对比命中点、搜索起点和锚点度数，再判断是否需要调整模型。
