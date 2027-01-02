# real_car

[双车 Car-link 自组网与 Chrony 部署指南](docs/car-link.md) · 更换上位机、网桥接线、双车校时和通信验收

NVIDIA Jetson 实车端 ROS 2 工作空间快照。目标环境为 Ubuntu 22.04、ROS 2 Humble、ARM64。传感器为 C16 激光雷达和 N100 IMU，底盘为轮趣阿克曼小车。

| 目录 | 用途 |
| --- | --- |
| [lslidar_ws](lslidar_ws) | C16 驱动和启动脚本 |
| [IMU_ws](IMU_ws) | IMU 驱动与串口依赖 |
| [fastlio_deps](fastlio_deps) | Livox SDK2 和 ROS 2 消息依赖 |
| [fast_lio2_ws](fast_lio2_ws) | 点云时间转换、FAST-LIO2、标定配置 |
| [wheeltec_ws](wheeltec_ws) | 厂商底盘驱动及消息，手机采集不加载 |
| [Multi_TARE](Multi_TARE) | FAST-LIO2 桥接、地形分析和探索规划 |

## 每辆车的配置

每台 Jetson 使用同一仓库。首次部署时指定车号，以后执行 `./start.sh` 即可。下表中的 Jetson 地址也是雷达的 UDP 目的 IP。请用厂商上位机设置雷达本体的 IP、目的 IP 和端口，脚本只配置板卡和 ROS 驱动。

| 配置文件 | 雷达 IP | Jetson 雷达网口 IP | ROS_DOMAIN_ID |
| --- | --- | --- | --- |
| [car_1](config/vehicles/car_1.yaml)（现车） | 192.168.1.200 | 192.168.1.102 | 0 |
| [car_2](config/vehicles/car_2.yaml) | 192.168.1.201 | 192.168.1.103 | 2 |
| [car_3](config/vehicles/car_3.yaml) | 192.168.1.202 | 192.168.1.104 | 3 |

三辆车均使用 /24 掩码，MSOP 和 DIFOP 端口分别为 2368、2369。串口在各板卡首次部署时自动识别。三车目前共用 FAST-LIO2 参数模板，部署前请分别核实外参和时间补偿。不同 ROS 域用于单车隔离，未配置跨域协同。驱动和定位使用原话题，规划按车号使用 /robot_N 前缀。

## Jetson 首次部署

目标系统为 Ubuntu 22.04 ARM64。使用能执行 `sudo` 的普通用户，确保板卡已联网，退出 Conda 或 Python 虚拟环境。已拉取代码的板卡直接进入仓库运行最后一行即可。

```bash
git clone -b develop git@github.com:HHH0307/real_car.git ~/real_car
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
- 新增车辆时复制 `config/vehicles/car_3.yaml` 为 `car_4.yaml`，同步修改 `vehicle.name` 和 `robot_id`，配置 ROS 域、雷达地址、端口及网口。无需填写串口或序列号。将每车标定文件放入 `fast_lio2_ws/config/`，在 `fastlio.config` 中填写文件名。
- 旧版本升级后先执行一次 `./build.sh` 更新雷达启动文件。仅修改 YAML 无需重编译。网口变化后重新配置硬件，串口换件用 `--auto-detect`。独立运行厂商雷达启动脚本仍使用原厂配置，车辆参数由 `./start.sh` 注入。

## 单独配置硬件

[硬件配置脚本](setup_hardware.py) 可独立运行，不会启动驱动、解锁底盘或发送运动指令。

```bash
./setup_hardware.py --check   # 预览网口与规则，临时读取匹配串口，不写入配置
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

停止占用串口的驱动，保持车辆静止、底盘控制禁用，给设备供电。以下命令用普通用户运行，探测时可能要求 sudo。仅查看 USB 型号和序列号用 `--list-serial`，不打开串口。

```bash
./setup_hardware.py --list-serial
./setup_hardware.py --detect-serial        # 扫描支持的 USB 串口，只识别，不写配置
./scripts/serial_probe.py /dev/ttyUSB0     # 可选，只测一个实际端口
```

| 设备 | car_1 型号 / 序列号 | car_2 型号 / 序列号 | 固定别名 |
| --- | --- | --- | --- |
| 外置 N100 | `1a86:55d4 / 0003` | `10c4:ea60 / 0003` | `/dev/fdilink_ahrs` |
| WheelTec 底盘 | `10c4:ea60 / 0002` | `10c4:ea60 / 0002` | `/dev/wheeltec_controller` |

car_2 两个 CP210x 都由 cp210x 驱动管理，显示为 ttyUSB0 和 ttyUSB1，插拔后编号可能交换。car_1 外置 IMU 使用另一种转接器，显示为 ttyACM0。换线后实测 car_1 和 car_2 的外置 IMU 分别收到 1804 和 1809 个有效 FDILink 帧，两车底盘各收到 60 个有效 WheelTec 帧。无需将 ttyUSB 改名为 ttyACM。

**新车首次部署**只需在板卡上运行一次（以 car_3 为例）：

```bash
./install_deps.sh --deploy --vehicle car_3
```

本机没有该车记录时，脚本自动扫描支持的转接器、识别协议、生成并核验 udev 规则、保存硬件记录，再编译和启动定位。硬件记录在仓库外的 `~/.config/real_car/hardware/car_3.yaml`，按登录用户和车号区分。若设置了 XDG_CONFIG_HOME，使用其下的 `real_car/hardware/`。文件权限 0600，记录车号和 `ports` 下各设备的 `usb_id`、`serial`、`baudrate`，不记 tty 编号。硬件记录在串口验证成功时保存，默认车号仍在编译成功后记住。之后直接运行 `./start.sh`。

**已部署板卡升级或更换硬件**时，停止驱动，连接要登记的全部设备。以下以 car_2 为例，car_1 请替换车号。仅更新这些脚本不需要重新编译。

```bash
git pull --ff-only
./setup_hardware.py --vehicle car_2 --auto-detect --check  # 可选，只预览
./setup_hardware.py --vehicle car_2 --auto-detect          # 重新识别、应用并保存
cat ~/.config/real_car/hardware/car_2.yaml
ls -l /dev/fdilink_ahrs /dev/wheeltec_controller
```

- `--auto-detect` 只更新串口，不配置雷达网卡、不启动节点、不切换默认车号。已记住正确车号时可以省略 `--vehicle`。设备变更、补接底盘或修复损坏的本机记录时都用此命令。重新识别只保存本次确认的设备。只接外置 IMU 可以部署，只有底盘时拒绝登记。每台系统只有一份生效的 udev 规则，同一板卡切车需重新配置硬件。
- 再次普通部署或运行 `./setup_hardware.py` 时优先核对本机记录。外置 IMU 不匹配、出现未登记的受支持串口或已登记的设备协议发生变化时停止，避免静默覆盖。已有车缺少本机记录时，启动兼容 car_1、car_2 旧 YAML 的串口字段及临时序列号环境变量。自动配置和已有本机记录不使用这些覆盖值。损坏或车号不符的本机文件不会回退到旧配置。
- 首次扫描和换件会打开所有支持的 USB 串口（10c4:ea60、1a86:55d4、1a86:7523），请先断开无关转接器。脚本先用 fuser 检查占用，独占打开串口，按 921600 和 115200 各采样 3 秒，再恢复原串口参数。只接收，不发送串口命令。打开串口及临时改变波特率可能影响其他程序，检测时请勿插拔。
- FDILink 按帧头、类型、长度、CRC8、CRC16、帧尾校验，WheelTec 按 24 字节反馈帧头尾和 BCC 校验。在对应波特率至少收到 5 个有效帧且没有另一协议的有效帧才确认。底盘反馈中的惯性数据属于 WheelTec 帧，不是外置 FDILink 数据。无数据、冲突、串口占用或协议与配置不符时停止，不猜测设备身份，也不自动改写车辆 YAML。
- 同一角色出现多个设备、缺少可靠序列号或 USB 型号与序列号组合重复时拒绝登记。只为当前已验证的设备生成 `/etc/udev/rules.d/70-real-car.rules`，权限为当前用户、dialout、0660。旧别名冲突时检查其他 udev 文件。写入或核验失败时保留原本机记录，并尝试恢复本脚本替换的规则。若底盘无反馈，请先检查供电和数据线。

**定位只用外置 IMU。** 正常启动前按预期波特率对所需端口再采样 1.5 秒，`./start.sh --check` 与 `--plan-only` 不探测串口。默认定位和 `--plan` 不启动底盘。底盘驱动的 `/imu/data_raw` 与外置驱动的 `/imu` 分开。FAST-LIO2 启动时检查配置、唯一发布节点 `/ahrs_driver` 及帧名 `gyro_link`。启动检查不持续拦截后加入的发布者。请勿把其他 IMU 重映射到 `/imu`。

如需撤销，仅删除本脚本创建的 NetworkManager 连接和 `70-real-car.rules`，再运行 `sudo udevadm control --reload-rules` 并重新插拔串口。如需清除本机登记，另行备份并移走对应车号的硬件记录。请先用 `nmcli connection show` 确认连接名，保留原有网络配置。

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

## car_1 手机遥控采集

手机 App 独立控制车辆。先退出旧的底盘和跟踪进程。三个终端分别进入 `~/real_car`，每条命令独立运行，固定本机 ROS 域 0。

1. 终端 1 执行 `./start.sh car1 slam`，启动 C16、N100、FAST-LIO2 和 Foxglove Bridge。车静止约 20 秒，确认有连续位姿和配准点云。
2. 终端 2 执行 `./start.sh car1 record corridor_01`，先开始录包以捕获第一帧骨架。不同场地更换名称。目录位于 `~/car1_scenes/`，自动附加时间。
3. 终端 3 执行 `./start.sh car1 plan`，不重复启动 Foxglove Bridge，只启动规划数据桥接、扫描转换、地形分析、Multi-TARE 与局部规划。板卡桌面可追加 `--rviz`。等待初始化后再用手机行驶。

首次使用在板卡安装 `sudo apt install ros-humble-foxglove-bridge`，用 `./start.sh car1 slam --check` 检查。上位机选择 Foxglove WebSocket，输入 `ws://192.168.88.11:8765`（Car-link）或将地址换成板卡当前 Wi-Fi IP。3D 固定坐标系选 `camera_init`，显示 `/cloud_registered` 和 `/Odometry`。无需 SSH 隧道。桥接监听全部 IPv4 网卡，仅开放话题订阅和连接图，无认证、无加密，仅在可信网络使用。桥接缺失或异常退出时 SLAM 继续运行，退出 SLAM 会一并关闭桥接。无需网络可视化时用 `ROS_LOCALHOST_ONLY=1 ./start.sh --vehicle car_1`。

上位机可在仓库根目录执行 `./jetson-foxglove`（沿用 Wi-Fi 地址 `10.47.103.44`），或执行 `./jetson-foxglove 192.168.88.11` 连接 Car-link。可选 `./jetson-foxglove --tunnel 板卡IP` 转发到 `ws://127.0.0.1:18765`，再手动连接。隧道不会关闭板卡的局域网监听。

在上位机的 Foxglove 中选择 **Layout → Import from file**，导入 [car_1 SLAM 与 Multi-TARE 布局](config/car1-foxglove.json)。左侧 3D 面板以 `camera_init` 为固定坐标系，显示配准点云、轨迹和里程计。右侧两个面板分别显示 `/Odometry` 和 `/imu` 原始消息。

启动 `./start.sh car1 plan` 后，规划结果通过 `camera_init → robot_1/map` 静态变换叠加到同一视图。更新布局文件后需要在 Foxglove 中重新导入。

| 规划结果 | 3D 显示 | 话题 |
| --- | --- | --- |
| 拓扑骨架 | 青色连边，默认隐藏原始关键帧图 | `/robot_1/preview/topology` |
| 全局规划路径 | 紫色线 | `/robot_1/preview/global_path` |
| Multi-TARE 局部规划路径 | 黄色线 | `/robot_1/preview/local_path` |
| 探索目标点 | 橙红色球体，目标失效时清除 | `/robot_1/preview/waypoint_marker` |

回放只录制了目标坐标的旧数据包时，可手动开启 `/robot_1/preview/way_point`。该话题仅在目标有效时发布，最后一条坐标可能已过期。

每个场景独立建图。用手机停稳后继续录制约 10 秒，先在录包终端按 Ctrl+C 等待落盘，再退出规划和 SLAM。保留整个 bag 目录、所有 db3 和 metadata.yaml。下一场景重新启动三项。若只需要 SLAM，跳过规划，录包中将没有骨架快照。

采集入口不启动底盘串口、速度发布器或停车服务。旧的 car1 base、drive、watch、stop 和 --chassis 不再提供。底盘源码恢复厂商版本，仅保留供单独开发。此处的轨迹是人工遥控轨迹，规划路径仅供对照。独立手机控制是使用前提。

## 离线生成拓扑图

将 SQLite3 录包目录复制到装有 ROS 2 Humble 的电脑，在仓库根目录执行 `./start.sh topology ~/car1_scenes/corridor_01_实际时间 ~/scene.html`。用浏览器打开生成的文件即可拖动回放。使用单次连续建图的录包，不能混合重置坐标系前后的场次。导出器读取 car_1 的原始骨架边索引，兼容分片 db3，背景使用整段碰撞点云投影。
