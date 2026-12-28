#!/usr/bin/python3
"""为 Jetson 配置独立的 C16 网口和两路 USB 串口。"""
import argparse
import grp
import json
import os
from ipaddress import IPv4Address, IPv4Interface
from pathlib import Path
import re
import shutil
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / 'lslidar_ws/src/Lslidar_ROS2_driver/lslidar_driver/params/lslidar_cx.yaml'
RULES = Path('/etc/udev/rules.d/70-real-car.rules')
MARKER = '# Managed by real_car/setup_hardware.py'
USB_IDS = [('10c4', 'ea60'), ('1a86', '55d4'), ('1a86', '7523')]
TTY = 'ttyUSB[0-9]*|ttyACM[0-9]*|ttyCH343USB[0-9]*'


def read(*cmd):
    return subprocess.check_output(cmd, text=True).strip()


def apply(*cmd, text=None):
    subprocess.run(['sudo', *cmd], input=text, text=True, check=True)


def serial_plan(serials, devices, uid):
    if len(set(serials.values())) != len(serials):
        raise ValueError('IMU 和底盘不能使用同一序列号')
    lines = [MARKER]
    found = {}
    for alias, serial in serials.items():
        if not re.fullmatch(r'[a-zA-Z0-9_.-]{1,128}', serial):
            raise ValueError(f'{alias} 的 USB 序列号无效')
        matches = [name for name, pair, sn in devices if pair in USB_IDS and sn == serial]
        if len(matches) > 1:
            raise ValueError(f'{alias} 序列号 {serial} 匹配多个设备 {matches}，请先排除冲突')
        if matches:
            found[alias] = matches[0]
        print(f'/dev/{alias} ← {serial}，{matches[0] if matches else "未连接或未识别"}')
        for vendor, product in USB_IDS:
            lines.append(
                f'SUBSYSTEM=="tty", KERNEL=="{TTY}", ATTRS{{idVendor}}=="{vendor}", '
                f'ATTRS{{idProduct}}=="{product}", ATTRS{{serial}}=="{serial}", '
                f'OWNER:="{uid}", GROUP:="dialout", MODE:="0660", SYMLINK+="{alias}"')
    return '\n'.join(lines) + '\n', found


def usb_devices():
    for tty in Path('/sys/class/tty').iterdir():
        if not re.fullmatch(r'tty(USB|ACM|CH343USB)[0-9]+', tty.name):
            continue
        for parent in tty.resolve().parents:
            if (parent / 'idVendor').is_file() and (parent / 'idProduct').is_file():
                pair = tuple((parent / key).read_text().strip() for key in ('idVendor', 'idProduct'))
                serial = parent / 'serial'
                yield tty.name, pair, serial.read_text().strip() if serial.is_file() else ''
                break


def configure_serial(rules, found):
    if not RULES.exists() or RULES.read_text() != rules:
        apply('install', '-m', '0644', '/dev/stdin', str(RULES), text=rules)
    apply('udevadm', 'control', '--reload-rules')
    for alias, tty in found.items():
        apply('udevadm', 'trigger', '--settle', '--action=change', '--subsystem-match=tty',
              '--sysname-match=' + tty)
        link = Path('/dev') / alias
        if not link.is_char_device() or link.resolve() != Path('/dev') / tty:
            raise ValueError(f'{link} 未正确生成，请检查旧 udev 规则并重新插拔设备')
        info = link.stat()
        if (info.st_uid != os.getuid() or info.st_gid != grp.getgrnam('dialout').gr_gid
                or info.st_mode & 0o777 != 0o660 or not os.access(link, os.R_OK | os.W_OK)):
            raise ValueError(f'{link} 权限异常，请检查冲突的 udev 规则')


def ip_rows(*args):
    return json.loads(read('ip', '-j', *args))


def network_state():
    blocked = {r.get('dev') for family in ('-4', '-6')
               for r in ip_rows(family, 'route', 'show', 'default')}
    ssh = os.getenv('SSH_CONNECTION', '').split()
    if ssh:
        blocked.update(r.get('dev') for r in ip_rows('route', 'get', ssh[0]))
    rows = ip_rows('address', 'show')
    candidates = []
    addresses = {}
    for row in rows:
        dev = row['ifname']
        path = Path('/sys/class/net') / dev
        entries = row.get('addr_info', [])
        addresses[dev] = [IPv4Interface(f"{a['local']}/{a['prefixlen']}")
                          for a in entries if a['family'] == 'inet']
        if (dev in blocked or 'master' in row or row.get('link_type') != 'ether'
                or not (path / 'device').exists() or (path / 'wireless').exists()
                or 'LOWER_UP' not in row.get('flags', [])
                or any(a.get('local') in ssh for a in entries)
                or any(a['family'] == 'inet6' and a['scope'] == 'global' for a in entries)):
            continue
        candidates.append(dev)
    return candidates, addresses


def network_plan(sensor, candidates, addresses, iface, host):
    subnet = IPv4Interface(f'{sensor}/24').network
    if (not sensor.is_private or sensor.is_loopback or sensor.is_reserved
            or sensor in (subnet.network_address, subnet.broadcast_address)):
        raise ValueError('C16 设备 IP 无效，请检查驱动配置')
    existing = [dev for dev, ips in addresses.items() if any(ip.network.overlaps(subnet) for ip in ips)]
    eligible = [dev for dev in candidates if not addresses[dev] or dev in existing]
    if not iface and len(existing) == 1 and existing[0] in eligible:
        iface = existing[0]
    if not iface and len(eligible) == 1:
        iface = eligible[0]
    if iface not in eligible:
        raise ValueError(f'无法确定独立雷达网口，候选 {eligible}。检查接线或设置 LIDAR_IFACE')
    if any(dev != iface for dev in existing):
        raise ValueError(f'{subnet} 已被其他接口使用 {existing}，请先解决网段冲突')
    ips = addresses[iface]
    if ips:
        if (len(ips) != 1 or ips[0].network != subnet
                or ips[0].ip in (sensor, subnet.network_address, subnet.broadcast_address)):
            raise ValueError(f'{iface} 地址配置冲突，保留原配置')
        if host and IPv4Address(host) != ips[0].ip:
            raise ValueError(f'{iface} 已有地址 {ips[0]}，不自动改写')
        return iface, ips[0], False
    addr = IPv4Interface(f'{host or subnet.network_address + 102}/24')
    if addr.network != subnet or addr.ip in (sensor, subnet.network_address, subnet.broadcast_address):
        raise ValueError('LIDAR_HOST_IP 必须是雷达同网段内空闲的主机地址')
    return iface, addr, True


def configure_network(iface, addr):
    name = 'real-car-c16-' + iface
    if name in read('nmcli', '-g', 'NAME', 'connection', 'show').splitlines():
        raise ValueError(f'已存在未生效的 {name}，请检查 nmcli connection show')
    profile = str(uuid.uuid4())
    apply('nmcli', 'connection', 'add', 'type', 'ethernet', 'ifname', iface,
          'con-name', name, 'connection.uuid', profile, 'connection.autoconnect', 'no',
          'ipv4.method', 'manual', 'ipv4.addresses', str(addr), 'ipv4.never-default', 'yes',
          'ipv4.dad-timeout', '2000', 'ipv6.method', 'disabled')
    try:
        apply('nmcli', '--wait', '20', 'connection', 'up', 'uuid', profile, 'ifname', iface)
        if addr not in network_state()[1][iface]:
            raise ValueError(f'{iface} 地址未生效')
        apply('nmcli', 'connection', 'modify', 'uuid', profile, 'connection.autoconnect',
              'yes', 'connection.autoconnect-priority', '50')
    except (Exception, KeyboardInterrupt):
        apply('nmcli', 'connection', 'delete', 'uuid', profile)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='只预览配置，不写入系统')
    parser.add_argument('--require-imu', action='store_true', help='部署时要求 IMU 已连接')
    args = parser.parse_args()
    if not args.check and os.geteuid() == 0:
        raise ValueError('请用普通用户运行，脚本按需使用 sudo')
    serials = {'fdilink_ahrs': os.getenv('IMU_SERIAL', '0003'),
               'wheeltec_controller': os.getenv('CHASSIS_SERIAL', '0002')}
    devices = list(usb_devices())
    for tty, pair, serial in devices:
        print(f'{tty} {":".join(pair)} 序列号 {serial or "无"}')
    rules, found = serial_plan(serials, devices, os.getuid())
    if args.require_imu and 'fdilink_ahrs' not in found:
        raise ValueError('未识别到 IMU，请检查接线和 IMU_SERIAL，或用 --build 仅编译')
    if RULES.is_symlink() or (RULES.exists() and not RULES.read_text().startswith(MARKER + '\n')):
        raise ValueError(f'{RULES} 不是本脚本生成的文件，拒绝覆盖')
    for alias in serials:
        path = Path('/dev') / alias
        if path.exists() and path.resolve().name != found.get(alias):
            raise ValueError(f'{path} 已指向其他设备，请检查旧规则和序列号')
    match = re.search(r'^\s*device_ip:\s*([0-9.]+)\s*(?:#.*)?$', CONFIG.read_text(), re.M)
    if not match:
        raise ValueError(f'未找到雷达 device_ip，请检查 {CONFIG}')
    sensor = IPv4Address(match[1])
    iface, addr, create = network_plan(sensor, *network_state(), os.getenv('LIDAR_IFACE'),
                                        os.getenv('LIDAR_HOST_IP'))
    print(f'C16 {sensor} ← {iface} {addr}（{"新增 NetworkManager 连接" if create else "复用已有地址"}）')
    print(f'{RULES}，用户 UID {os.getuid()}，组 dialout，权限 0660')
    if create:
        if not shutil.which('nmcli') or read('nmcli', '-g', 'RUNNING', 'general') != 'running':
            raise ValueError('新网口需要运行中的 NetworkManager，请先检查 nmcli general')
        if read('nmcli', '-g', 'GENERAL.NM-MANAGED', 'device', 'show', iface) != 'yes':
            raise ValueError(f'{iface} 未由 NetworkManager 管理，请先手动配置静态地址')
    if args.check:
        return
    if create:
        configure_network(iface, addr)
    configure_serial(rules, found)
    print('硬件配置完成。未连接的串口将在插入匹配设备后应用规则。')


if __name__ == '__main__':
    try:
        os.environ['LC_ALL'] = 'C'
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f'硬件配置失败：{exc}')
