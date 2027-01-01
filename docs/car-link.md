# 双车 Car-link 自组网与 Chrony 部署

适用于 Ubuntu 22.04、NetworkManager、ROS 2 Humble 和现有 MikroTik GrooveA 52 ac 网桥。只更换上位机时，先断开旧电脑，保留三台网桥和两车配置，完成第 1、2、4、5 节即可。新电脑沿用 192.168.88.10，车端无需更改时间源。两台电脑不能同时占用该地址。

## 1. 接线和地址

这是一个 5 GHz 单 AP、多站点的二层桥接网络。上位机和 Jetson 的 Wi-Fi 可接互联网，不必再连 Car-link。所有表内 IPv4 地址使用 /24 掩码。网桥 IP 用于管理，不能当作本方案的互联网网关。

```text
上位机 .10 ── 网线 ── PoE 注入器 ── 主网桥 .1
                                     ├╌╌ Car-link ╌╌ 车端网桥 .2 ── PoE ── 交换机 ─┬─ car_1 板卡 .11 ── USB ── N100
                                     │                                          └─ C16 192.168.1.200
                                     └╌╌ Car-link ╌╌ 车端网桥 .3 ── PoE ── 交换机 ─┬─ car_2 板卡 .12 ── USB ── N100
                                                                                └─ C16 192.168.1.201
```

| 设备 | Car-link 地址 | 车内雷达数据 | ROS_DOMAIN_ID |
|---|---|---|---|
| 上位机 | 192.168.88.10 | 无需雷达子网 IP | 用两个终端分别加入 0、2 |
| 主网桥 | 192.168.88.1 | AP | — |
| car_1 网桥 | 192.168.88.2 | station-bridge | — |
| car_2 网桥 | 192.168.88.3 | station-bridge | — |
| car_1 板卡 | 192.168.88.11 | 192.168.1.200 → 192.168.1.102 | 0 |
| car_2 板卡 | 192.168.88.12 | 192.168.1.201 → 192.168.1.103 | 2 |

两车雷达均向本车板卡单播 UDP 2368/2369。每块板卡在同一个物理网口保留两个地址。交换机只需二层转发，USB IMU 无需 IP。PoE 注入器的 LAN/Data 端接电脑或交换机，PoE 输出端接网桥。核对供电规格，勿将被动 PoE 输出接电脑。

## 2. 新上位机设置有线网络

先安装网络工具，确认插拔网线时哪个接口的链路状态发生变化。下文的 enp7s0 只是示例，USB 网卡可能叫 enx… 。在新电脑本地终端运行，先记下原连接名以便恢复。

```bash
ip -br link
nmcli -f DEVICE,TYPE,STATE,CONNECTION device
ip -4 route
IFACE=enp7s0  # 改成新电脑的实际有线接口，后续命令在同一终端执行
nmcli -g GENERAL.CONNECTION device show "$IFACE"
```

如果其他 Wi-Fi、VPN 或网口也使用 192.168.88.0/24，请先消除冲突。首次创建专用连接时执行下方命令。若已有同名配置，先用 nmcli connection show car-link-host 核对，不重复创建。不要在正在使用的 SSH 链路上切换网络。

```bash
sudo nmcli connection add type ethernet ifname "$IFACE" con-name car-link-host \
  ipv4.method manual ipv4.addresses 192.168.88.10/24 ipv4.never-default yes \
  ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 50
sudo nmcli connection up car-link-host
ip -br -4 addr show dev "$IFACE"
ip route get 192.168.88.12
ip route show default
```

预期到车端经过有线接口，源地址为 192.168.88.10。上网默认路由仍走原 Wi-Fi。若获得 .253 或其他 DHCP 地址，核对当前激活的连接。若显示 linkdown，先检查网线、PoE 供电和网口灯。

## 3. 首次部署网桥和板卡

已有正常配置可跳过本节。新网桥逐台接入，使用 WinBox 的 Neighbors 按 MAC 登录，先导出配置。修改管理 IP 时使用本地有线连接，避免断开唯一管理通道。

| WinBox 项目 | 主网桥 | 两台车端网桥 |
|---|---|---|
| Wireless → wlan1 | ap bridge，允许至少 2 个站点，开启 Default Forward | station bridge |
| SSID、安全配置 | Car-link，WPA2-PSK、AES-CCM | SSID 大小写和密钥完全一致 |
| 频段 | 5GHz-A/N/AC，自动选频 | 5GHz-A/N/AC，扫描列表覆盖 AP 主信道 |
| 现场参考 | 20/40/80MHz XXXX | 20/40/80MHz Ceee，实测主频 5500 MHz |
| Bridge → Ports | ether1 和 wlan1 加入 bridge1 | 同左 |
| IP → Addresses | 192.168.88.1/24 | 分别为 192.168.88.2/24、192.168.88.3/24 |

按实际地区、场地和设备支持选择合法信道与带宽，现场频率仅供参考。新建时管理 IP 只配在 bridge1，避免重复 /32。已有正常工作的旧设备不必在线迁移地址。关闭多余 DHCP 服务或确保地址池不与静态地址重叠。请单独安全传递无线密钥，勿提交到仓库。若开启 Safe Mode，确认成功后主动退出再拔线，重启后复查。以下为 RouterOS 6 只读核对命令。

```text
/interface wireless monitor wlan1 once
/interface wireless registration-table print stats
/interface bridge port print
/ip address print
/log print where topics~"wireless"
```

主网桥应同时看到两台站点。车端应为 connected-to-ess，两个桥端口均无 I 标记。若只有一车在线，优先查 SSID、密钥、供电、频段、访问列表和日志。

板卡先按仓库 README 配好本车雷达。仅在雷达静态地址已经正确、缺少 88 网段地址时，在车端本地终端追加地址。下面以 car_1 为例，car_2 把地址改为 192.168.88.12/24。

```bash
DEV=enP8p1s0  # 核对车端接口
CON=$(nmcli -g GENERAL.CONNECTION device show "$DEV")
nmcli -f ipv4.method,ipv4.addresses connection show "$CON"
# 确认是本车的手动连接，且已有 .1.102 或 .1.103
sudo nmcli connection modify "$CON" +ipv4.addresses 192.168.88.11/24 ipv4.never-default yes
sudo nmcli connection up "$CON"
ip -br -4 addr show dev "$DEV"
ip route get 192.168.88.10
ip route get 192.168.1.200  # car_2 改为 192.168.1.201
```

## 4. Chrony 统一授时

停掉定位和录包后配置，初次校时可能跳变。安装时 Ubuntu 通常会替换 systemd-timesyncd。先备份原配置，已有企业授时策略的电脑应先协调。每台需要配置的设备执行一次。

```bash
sudo apt-get update
sudo apt-get install chrony
sudo cp -a /etc/chrony/chrony.conf "/etc/chrony/chrony.conf.bak.$(date +%Y%m%d-%H%M%S)"
sudoedit /etc/chrony/chrony.conf
```

**上位机**将文件内容设置为下方配置。允许的客户端仅为两块板卡。上位机失去外网时，local stratum 10 可以提供共同的本地时间基准，但不保证 UTC 准确。离线冷启动前先检查上位机日期。

```conf
pool ntp.ubuntu.com iburst maxsources 3
pool cn.pool.ntp.org iburst maxsources 3
local stratum 10
allow 192.168.88.11/32
allow 192.168.88.12/32
driftfile /var/lib/chrony/chrony.drift
rtcsync
makestep 0.05 3
logdir /var/log/chrony
leapsectz right/UTC
```

若上位机启用了 UFW，在已设置 IFACE 的终端执行。其他防火墙按相同来源、网口、目的地址放行 UDP 123。

```bash
sudo ufw status
for n in 11 12; do
  sudo ufw allow in on "$IFACE" proto udp from 192.168.88.$n to 192.168.88.10 port 123
done
```

**两台 Jetson** 使用以下相同的完整配置。不要再加载其他 pool、DHCP 授时源或上位机的 local 指令。

```conf
server 192.168.88.10 iburst minpoll 3 maxpoll 5
driftfile /var/lib/chrony/chrony.drift
rtcsync
makestep 0.05 3
logdir /var/log/chrony
leapsectz right/UTC
```

先在上位机执行，再在每台新配置的车上执行。校验失败时恢复备份，不要继续重启。

```bash
sudo chronyd -p -f /etc/chrony/chrony.conf &&
  sudo systemctl enable --now chrony &&
  sudo systemctl restart chrony
systemctl is-enabled chrony
systemctl is-active chrony
chronyc -n sources -v
chronyc -n tracking
```

## 5. 每次开机与换机验收

先开上位机和主网桥，再开两台车。上位机运行以下命令，测试仅走有线网口。两分钟并发检查期间不要移动小车。

```bash
IFACE=enp7s0  # 按实际网口修改
for n in 1 2 3 11 12; do
  ping -I "$IFACE" -c 120 -i 1 -W 1 -q 192.168.88.$n &
done
wait
```

每台车启动定位前检查下列三项。仅看到系统同步标志 yes 不足以确认选中了上位机。

```bash
ip route get 192.168.88.10
chronyc -n sources
chronyc waitsync 30 0.005 0 2 && chronyc -n tracking
```

- 路由应选择有线接口和本车 .11 或 .12 地址。两车互测时，car_1 ping .12，car_2 ping .11。
- 车端应出现 `^* 192.168.88.10`，Reach 逐渐达到 377。若为 ^?，先查链路、上位机 allow 规则、防火墙和 UDP 123。
- waitsync 检查剩余校正量小于 5 ms，最长约 60 秒。两车均通过后再启动定位。该命令不能直接证明真实钟差。换机后如有必要，停掉定位再重启车端 chrony。
- 新电脑只用于授时时无需 ROS。要查看定位，请安装 ROS 2 Humble。按 README 在各板卡分别运行 `./start.sh --vehicle car_1` 和 `./start.sh --vehicle car_2`，不加底盘或规划参数。

上位机在两个终端分别执行，第二个终端将域改为 2。每个域应只有一个定位发布者。RViz 的 Fixed Frame 设为 camera_init，添加 /cloud_registered 和 /Odometry，QoS 选 Best Effort。两车各自的局部原点尚未对齐。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=0  # car_2 改为 2
ros2 topic list --no-daemon --spin-time 5
ros2 topic info /Odometry -v --no-daemon --spin-time 5
ros2 topic hz /Odometry  # 观察后按 Ctrl+C
rviz2
```

若 ping 通但 ROS 发现失败，核对域、DDS 网卡、组播和防火墙。两端也接入同一互联网 Wi-Fi 时，ROS 可能走其他接口。仅绑定 ping 不能证明 DDS 的实际路径。若出现 IMU 发布者 UNKNOWN，先确认没有重复驱动，等待发现完成后再试，保留发布者校验。若出现 Localization locked，保持静止，记录原因，停止整套定位后排查并重启。

## 6. 恢复原设置

在本地终端操作。恢复原 Chrony 配置可将本机备份复制回 /etc/chrony/chrony.conf，校验后重启服务。原来使用 systemd-timesyncd 的电脑可重新安装该包并启用对应服务。用 `sudo ufw status numbered` 确认后仅删除本次新增的规则。用 `sudo nmcli connection down car-link-host` 停用专用连接，取消其自动连接或删除该专用配置，再激活原连接。车端如需撤销，仅从原连接减去本次追加的地址，保留雷达地址。接回旧上位机前先确认 .10 已释放。
