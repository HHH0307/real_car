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

三辆车均使用 /24 掩码，MSOP 和 DIFOP 端口分别为 2368、2369。串口在各板卡首次部署时自动识别。三车目前共用 FAST-LIO2 参数模板，部署前请分别核实外参和时间补偿。不同 ROS 域用于单车隔离，未配置跨域协同。驱动和定位使用原话题，规划按车号使用 /robot_N 前缀。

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

**定位只用外置 IMU。** 正常启动前按预期波特率对所需端口再采样 1.5 秒，`./start.sh --check` 与 `--plan-only` 不探测串口。默认定位和 `--plan` 不启动底盘。底盘驱动的 `/imu/data_raw` 与外置驱动的 `/imu` 分开。FAST-LIO2 启动时检查配置、唯一发布节点 `/ahrs_driver` 及帧名 `gyro_link`。运行中可用 `./check.sh` 在规划预览时复查，启动检查不持续拦截后加入的发布者。请勿把其他 IMU 重映射到 `/imu`。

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

### 定位断流、跳变和规划越界保护

从旧版本升级需同时重编定位和规划。先停止所有旧进程，保持车辆静止。

```bash
cd ~/real_car
git pull --ff-only && ./build.sh fastlio && ./build.sh tare
./start.sh --vehicle car_1 --plan --check
./start.sh --vehicle car_1 --plan --rviz
```

**出现 `Localization locked` 或 `Preview localization locked` 时，请人工遥控停车。** 保留启动日志，先停止录包，再用 Ctrl+C 停止整个启动组。若分别启动定位与规划，两个终端都要停止。确认传感器、板卡负载和磁盘写入恢复后，在静止状态重启整组，复查 `./check.sh --vehicle car_1 --duration 15`。不要在旧地图上单独重启定位。锁定后不会自动重定位或拼接新旧坐标系，进程仍在运行不代表定位有效。保护只限制数据和规划预览，无法制动车辆。

| 环节 | 检查和处理 |
| --- | --- |
| C16 时间适配 | 保留 40～60 ms 周期及点时间校验。`/fastlio/points` 改用 ROS 2 SensorDataQoS（best effort），避免等待可靠订阅端确认。自定义订阅端也需兼容 best effort。回调间隔或雷达时间戳间隔超过 200 ms 时同时打印两者，发布耗时超过 100 ms 单独告警。 |
| FAST-LIO2 | 本项目 `/fastlio/points` + `/imu` 配置启用。C16 时间戳不递增或跨越 0.5 秒、首轮同步后 IMU 回退或跨越 0.1 秒、同步时扫描过旧 0.5 秒或超前 0.1 秒、缺少扫描末端 IMU 覆盖会锁定。IMU 订阅深度 200，内部队列上限 800 条 IMU、20 帧扫描，防止单侧持续积压。位移超过 2 米/帧、相对起点高度绝对值超过 10 米或位姿非有限时中止输出。 |
| 规划桥接 | 按相同时间戳配对。丢弃乱序、超过 0.5 秒或超前超过 0.1 秒的输入。建立定位后超过 1 秒没有新鲜配对、时间戳间隔超过 1 秒、相邻三维位移超过 `0.35 m + 4 m/s × Δt` 或高度绝对值超过 10 米时锁定，停止向规划转发位姿、动态 TF 和点云。 |
| Multi_TARE | 按实际栅格尺寸在坐标转整数前拒绝非有限或越界位置，访问单元状态前再次检查索引。预览输入超过 1 秒或超前超过 0.1 秒时暂停，在规划周期发布空路径和无效航点，保留此前骨架。耗时规划完成后再次检查，局部规划器保留原有独立航点超时。 |

这些限值用于当前低速、近地、单层场景，与碰撞阈值无关。若场地高差超过 10 米，需先评估定位保护范围。诊断时对比原始 C16、适配点云、IMU 和里程计的消息头及接收时间。录包缓存丢帧不等于算法收到了相同缺口。保留随包记录的 [板卡性能日志](#随包保存板卡性能)、启动和录包终端日志，重点对照首次间断前后的 CPU、内存、温度与写盘情况。

**离线回归**使用本机隔离域，不需要启动硬件。使用有连续起始数据的 SQLite 包，测试脚本在开头 8 秒内分别模拟雷达、IMU 各中断 1 秒。规划测试单独注入延迟、跳变和越界位置。需先停止其他预览进程。

```bash
source /opt/ros/humble/setup.bash
source fast_lio2_ws/install/setup.bash
db=$(find bags/car_1_20261230_104017_516114 -name '*.db3' -print -quit)
/usr/bin/python3 tests/c16_guard.py "$db"
/usr/bin/python3 tests/preview_smoke.py
```

下文的 `tests/recompute_preview.py` 用同一偏移量将里程计和点云时间戳平移到当前 ROS 时钟，保留原始延迟和断流。它验证的是规划链路，不能代替重算 FAST-LIO2。直接用旧时间戳向实时时钟节点回放会触发过期保护。

### 更新规划预览并验证航点

本次修改了两个工作空间的 C++ 节点。已完成定位部署的 Jetson 先停掉旧进程，在仓库根目录执行

```bash
git pull --ff-only
./build.sh tare
./start.sh --plan --check
./start.sh --plan --rviz
```

在另一终端运行 `./check.sh`。确认当前车号、定位和 TF 后，先运行 `./record.sh`，待录包订阅完成再人工遥控。建议保留出发前静止、直行、转弯、返回后静止几个阶段。按 Ctrl+C 等待保存完成后再复制整个目录，包括 metadata.yaml、全部 db3 文件和 performance 目录。预览不运行路径跟踪器，不启动底盘，也不发布速度命令。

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

`./check.sh` 默认同时采样 10 秒，可用 `./check.sh --duration 20` 延长。它列出 20 个话题的发布节点、实收频率、距末帧时间、坐标系和点数，检查 FAST-LIO2 同时间戳配对与 5 组 TF 连通性。与 `./start.sh --plan --check` 的离线文件检查不同，诊断需要运行中的节点。

- **异常**（退出码 1）包括发布端缺失或重复、传感器或定位等非规划话题超过 2.5 秒未更新、航点有效性状态停更、预期坐标系不符、没有可配对的定位与点云、TF 不通。请从最早异常的上游话题开始排查。
- **提示**（单独出现时退出码 0）包括暂无多点路径、已有规划发布端但暂未更新、时间戳回退、配对率低于 90%、雷达与 IMU 末帧相差超过 200 ms，或发现 cmd_vel 发布端。末帧差包含传输延迟，不可直接当作标定补偿。发现速度发布端请先查明来源。诊断不能替代人工检查或急停。

### 保存和回放

```bash
./record.sh --duration 60                      # 从启动录制进程开始计时
./record.sh --output /mnt/ssd/real_car_bags     # 指定已有挂载盘上的父目录
```

默认持续录制，按 **Ctrl+C** 后等到显示“已保存”再停止定位或关机。默认目录为 `bags/car_车号_日期_时间_微秒/`，已加入 Git 忽略。录包只订阅原始 C16、IMU、转接点云、FAST-LIO2 里程计与配准点云、当前车的位姿、扫描、地形、航点、航点有效性、全局和局部路径、拓扑快照、骨架事件、碰撞输入点云以及 /tf 和 /tf_static，共 22 个话题。点云占用较大，建议先短录。可用空间降至 2 GiB 时脚本请求停止，缓存写盘还需空间。结束时列出未录到的话题，空包或缺少 /Odometry、/cloud_registered 时返回非零。

#### 随包保存板卡性能

`./record.sh` 默认每秒采样，无需另开终端或用 sudo 录包。更新脚本后不必重新编译。性能日志随 `--output` 保存，请复制整个 bag 目录，保留其中的 `performance/`。不增加 ROS 话题，也不启动驱动。

```bash
./record.sh --vehicle car_1                       # 记住车号后可省略 --vehicle
./record.sh --duration 60 --monitor-interval 0.5  # 每 500 ms 采样，支持 0.2～60 秒
./record.sh --no-monitor                          # 需要对照监控开销时使用
```

| 文件 | 用途 |
| --- | --- |
| `performance/system.csv` | CPU 总体及各核忙碌率、I/O 等待、内存总量和可用量、已用内存（总量减可用量）、交换区用量、脏页、回写量、各温区与最高温度、磁盘读写速率和忙碌率、录包文件系统剩余空间 |
| `performance/tegrastats.log` | 本次启动的 tegrastats 原始输出及错误，每行前加接收时的 Unix 纳秒时间戳。可对照 Jetson 的 GPU、EMC、温度、频率和功耗等实际可读字段 |
| `performance/summary.json` | 正常保存后记录 bag 起始时间、消息数、采样间隔、样本数、磁盘名及监控错误 |

**对齐断流时间**时，用 `(unix_ns - bag_start_ns) / 1e9` 得到与回放一致的相对秒数。前者来自 CSV 首列或 tegrastats 每行首列，后者来自 summary.json。先按整数相减以保留精度。监控从 rosbag 创建目录后开始，可能早于第一条消息，也会覆盖停止时的缓存写盘。CSV 的 `elapsed_s` 从监控开始计时，`interval_s` 是单调时钟测得的实际采样间隔。若间隔明显变长，应同时检查系统调度和 I/O 等待。

首行没有差分速率。CPU 忙碌率不含空闲与 I/O 等待。磁盘根据录包目录自动选择，分区取所属整盘，统计所有进程的 I/O（MiB/s），不是 db3 文件增长速度。网络盘或无法识别的块设备、不可读温区及缺失指标留空或省略。没有 tegrastats、权限不足或工具提前退出时请查看提示和日志，其他可用采样及录包继续。脚本不会请求 sudo，也不会停止其他会话的 tegrastats。

排查 FAST-LIO2 时，先找 `/Odometry`、`/fastlio/points`、原始点云和 IMU 首次出现间断的时刻，再对照前后数秒的单核占用、`iowait_pct`、`Dirty_MiB`、`Writeback_MiB`、`write_MiB_s`、`busy_pct` 与温度、频率。高负载与断流同时出现只能说明时间相关，仍需结合启动日志和录包缓存丢帧提示判断。

#### 离线重算

查看数据包或离线重算规划时，先停止原规划进程，将路径和车号替换为实际值。下面的重算脚本自行启动隔离的规划预览，只输入定位及注册点云。示例适用于单个 SQLite 文件的包。

```bash
source /opt/ros/humble/setup.bash
bag="bags/替换为实际录包目录名"
ros2 bag info "$bag"
out=$(mktemp -d)
db=$(find "$bag" -name '*.db3' -print -quit)
/usr/bin/python3 tests/recompute_preview.py "$db" "$out/preview.jsonl" --robot robot_1
./replay.sh "$db" --recomputed "$out/preview.jsonl" -o "$out/compare.html"
```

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

### 动态实验前检查骨架

更新板卡后执行 `git pull --ff-only && ./build.sh planner`。先停止旧预览，再运行 `./start.sh --plan --rviz`。另开终端尽早运行 `./record.sh`，再开一个终端运行 `./check.sh --duration 20`。仅运行预览，不启动底盘或路径跟踪。先静止，随后在安全开阔区域人工遥控直行数米、缓慢转弯、停车，最后先停止录包。检查真实关键位姿数是否从 1 增长、锚点是否切换以及度数和连通分量是否恢复。当前关键位姿最小添加距离为 1 m，距离按最近关键位姿计算，累计行驶距离不能替代它。

`preview/graph_audit` 和 `preview/topology` 同时间戳，前者是每轮一个 MarkerArray，后者保持兼容。check 和 record 共享 scripts/field.py 的车辆话题表。check 汇总采样期内两图的增删次数、原因及孤立帧数。没有新操作时仍会发布快照。诊断话题缺失、格式错误或超过 2.5 秒未更新视为异常。

- RViz 的 Graph audit 中红球表示融合锚点度为 0，黄线仅关键图有，紫线仅融合图有。绿线和红线分别是本轮添加和删除，默认显示融合图事件，可切换 key_added、key_removed。空层用 DELETE 清除。同轮增删可能重叠，按事件查看顺序。
- 当前关键位姿编号、映射编号和融合锚点分别显示，-1 表示缺失。关键位姿图也含路径辅助节点。双图按实际映射后的无向端点去重，未映射和折叠到同一点的边单独统计，多条边映到相同端点只算一条。仅融合图表示无可比的本地对应边，不能据此推断本地曾删边。
- 增删记录来自实际邻接表操作。每层 text 按 `图内本轮序号,较小端点,较大端点,原因;` 编码，端点使用各自图的编号。pose、grid、path 分别为位姿、网格及路径补边，sync 为共享图同步，remote、bridge 为其他机器人更新和跨车连接，node、segment 为节点碰撞及边采样碰撞。操作次数包含同轮反复增删及重复连接，不能直接当作去重后的净边数。未尝试连边或被添加条件拦截不会产生删边记录。
- HTML 按 ROS 时间戳配对。右图红环表示孤立，持续时间从本段首次观测算起。选择“骨架事件”可暂停并白色高亮具体边，或跳到首次孤立、恢复和双图差异。老包没有事件时不推测原因。使用上节重算命令后，执行 `python3 tests/graph_audit_replay.py /tmp/diag.jsonl`，从空图逐轮重建两张图，核对边、锚点度数及快照配对。此检查需要完整的冷启动重算文件。

**两组静止包离线核验（2026-12-29，car_1）**

| 开始时刻 | 原车末帧边数（关键 / 融合） | 冷启动重算帧数 | 重算锚点孤立 | 重算双图有差异 | 重算末帧边数（关键 / 融合） |
| --- | --- | ---: | ---: | ---: | --- |
| 20:25 | 8 / 8 | 57 | 57 | 0 | 6 / 6 |
| 21:23 | 13 / 5 | 58 | 58 | 58 | 17 / 8 |

两次重算都只有一个真实关键位姿，编号 0 映射到 0，两图均未发生涉及 0 的增删边。第一组约 2.92 秒关键图因边采样碰撞删除 6↔8，融合图同步删除。第二组约 2.18 秒融合图同步添加 3↔8、10↔13 后因边采样碰撞又删除。约 2.98 秒关键图先删后补 1↔2，而融合图处理共享数据时先加后删，最终缺少此边。

第二组关键图先删后补合计 335 次，融合图先加后删合计 354 次（按每轮、每图、每种顺序对端点对去重，同一条边可能跨轮重复）。check 和 HTML 同时显示顺序统计和原始操作。两组原包都未录制事件，以上原因只对应本次 x86 离线重算。不能据此确定原车每次删边的原因，静止结果也不能验证移动车辆的锚点切换。本次只添加观测，不改变同步顺序、碰撞阈值或控制方式。

### car_1 动态包定位与规划保护复测（2026-12-30）

使用 `car_1_20261230_104017_516114` 在 x86 ROS 2 Humble 上按数据库接收时间 1 倍速回放。时间从首条消息起算。两项实验独立进行。

- 录制的 `/fastlio/points` 与 `/imu` 同时驱动旧版 fb9c2c2 和新版 FAST-LIO2。共同的 6996 帧最大位置差约 2.9 mm。新版最后一帧时间戳 354.508 秒，此后点云中断，800 条 IMU 积压触发锁定。旧版继续输出 280 帧，约 381.2 秒出现 3.69 米单帧跳变。原车的 41.94 米跳变来自板端记录，复算未重现同等幅度。不能将锁定后无输出解读成定位已恢复。
- 将原车 6970 对里程计和配准点云送进新版预览。351.26 秒起航点持续无效，351.30 秒避障路径清空。规划节点完成整包，375 对拓扑与诊断快照通过一致性检查，末段保留 152 节点、301 边。未修改碰撞阈值或骨架维护逻辑，不以两次运行的图规模差异评价连通性改善。

原车在 350.19 秒后约 10 秒没有录到新里程计，适配点云记录在 354.51 秒后中断。缺口内 80 帧原始 C16 离线均能通过原校验。长缺口会使旧版继续跨缺口传播，但现有数据不足以确定首次停顿来自调度、传输还是录制负载。仍需在 Jetson 复测。
