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

## 使用说明

- 保留板卡目录结构。部分脚本依赖 `$HOME/projects` 或板卡上的绝对路径，请先检查路径、网卡、串口和设备权限。各工作空间独立构建，避免在仓库根目录统一执行 colcon。
- 雷达驱动及 ikd-Tree 源码已直接收录。无需单独拉取子模块。FAST-LIO2 构建辅助脚本为 [resume_fastlio.sh](fast_lio2_ws/resume_fastlio.sh)，其中包含系统依赖安装操作，使用前请阅读脚本。
- 当前定位基准为 [25 cm 配置](fast_lio2_ws/config/c16_n100_25cm.yaml)，对应 [fastlio-25cm](fast_lio2_ws/fastlio-25cm)。外参及时间补偿针对本车。15 cm、20 cm 和静态配置用于对照。
- 未收录 ROS 录包、运行日志、构建目录、性能测试输出、旧 x86 库和部分上游演示媒体。回放测试需另备数据。Multi_TARE 保留了 CMake 所引用的 ARM64 OR-Tools 头文件和动态库，x86 主机需换用匹配架构的依赖。
- 保留上游许可证和作者说明。第三方 serial-ros2 的 tests/proof_of_concepts/python_serial_test.py 是 Python 2 示例，不属于 ROS 2 启动流程。

## 实车验证范围

本快照来自板卡。电脑上的离线规划实验补丁未合并。25 cm 配置已进行人工遥控动态定位测试。探索状态、目标超时、阿克曼转向约束和闭环控制仍需验证，请勿直接将仿真速度输出接入实车。
