# 轮趣高配阿克曼架空调试

适用于本次 wheeltec_ws 的 ROS 2 Humble 原版驱动。未更改 C++ 或 STM32 固件。停用旧底盘进程，确认串口空闲、车体可靠架空和独立硬件断电可用。安装只复制程序和追加一个 Bash 别名，不会启动车辆。

    tar -xzf wheeltec-safe.tar.gz
    bash wheeltec-safe/install.sh

新开终端运行 chassis，保持前台运行。第二个终端执行 chassis stop 请求零速并锁定。chassis arm 只允许无速度发布者且 /odom 正常时解锁，15 秒内要有第一条输入。每次故障后都需停止速度源，再手动解锁。不要并行启动旧底盘驱动。所有终端使用相同的 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY。

## 无运动验证
先执行 chassis stop，确认 success=True。然后在无发布者时执行 chassis arm，再立即执行下列只发零速的命令。停止发送后约 0.3 秒，主终端应提示指令超时并锁定。若直接提示 15 秒等待超时，请检查命令是否及时送达。可用 ros2 node info /wheeltec_guard 找到本次随机输出话题。观察输出不会发送控制指令。不要向该话题发布，它会绕开保护。

    source ~/projects/wheeltec_ws/install/setup.bash
    chassis arm
    ros2 topic pub --rate 20 --times 20 /chassis_test/cmd_vel geometry_msgs/msg/Twist '{}'

## 架空实车验收
先按实车说明验证独立急停确实能切断驱动，恢复前关闭所有控制源并保持锁定。若只有遥控器，先确认其在 ROS 模式的优先级与停机功能。没有独立停车方式时不要解锁做运动测试。确认车辆已架空、人员远离车轮，急停由专人掌握。用先前低速程序验证 chassis stop 后即使发布持续也不会恢复。下一项验证须重新停止发布者再解锁。下列有限次数测试只停发，不补零速，可能导致固件保持转动。仅在独立急停已经确认、车轮可靠悬空且人员准备立即断电时执行。任何未停车或异常运动都应立即硬件急停。不可在地面测试失联。

    chassis arm
    ros2 topic pub --rate 20 --times 20 /chassis_test/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}}'

确认轮速确实先非零，然后回零，并观察实际车轮、/odom 和锁定日志。若 0.05 未克服死区，不能判定通过。急停验证时不要依赖 ROS 速度反馈，断电后可能不再有反馈。解除急停前须确认无控制源、锁定和无残留运动指令。手册还提示上电可能自检运动。

## 限制
输入 /chassis_test/cmd_vel，类型 geometry_msgs/msg/Twist。20 Hz 检查，接收超时 0.30 秒，里程计超时 0.35 秒。幅值上限 0.20 m/s 和 0.10 rad/s，|ω| ≤ 0.5|v|。其他轴必须为零。越限锁定，非限幅。仅适合台架。连续收到零速仍属于有效输入，操作结束使用 chassis stop 锁定。无时间戳的 Twist 只能检查本地接收时间，不能识别重复发送的过期值。

只保护命令源停发等上位机故障。监控进程被杀、驱动阻塞、系统崩溃、串口断线或断电时可能无法停车。原驱动读取串口后才处理 ROS 回调。不要用拔线来验证上位机保护。必须核实或实现 STM32 独立超时停车、失联锁定与人工复位，验证硬件急停，之后再评估落地。服务响应表示软件请求已处理，不证明车轮静止。Ctrl+C 正常退出先请求约 1 秒零速，原驱动退出时可能报告 ROS context 无效。

bench.py 是开发用虚拟串口测试，限隔离的开发机，禁止在实车 ROS 网络运行。卸载时先停车并退出，在 ~/.bashrc 移除安装程序追加的 alias chassis 行，保留原有工作空间。
