"""部署、硬件配置和启动共用的车辆参数。"""
import argparse
from ipaddress import IPv4Address, IPv4Interface
import os
from pathlib import Path
import re
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / 'config/vehicles'
STATE = Path(os.getenv('XDG_CONFIG_HOME') or Path.home() / '.config') / 'real_car/vehicle'


def vehicle_name(value):
    if not re.fullmatch(r'(?:car_?)?[1-9][0-9]*', value):
        raise ValueError('车辆编号格式应为 2 或 car_2')
    return 'car_' + value.removeprefix('car').removeprefix('_')


def remember(name):
    name = vehicle_name(name)
    STATE.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=STATE.parent, delete=False) as tmp:
        tmp.write(name + '\n')
    os.replace(tmp.name, STATE)


BAUD = {'imu': 921600, 'chassis': 115200}
USB_MODELS = ('10c4:ea60', '1a86:55d4', '1a86:7523')


def validate_ports(ports, legacy=False):
    if not isinstance(ports, dict) or 'imu' not in ports or set(ports) - BAUD.keys():
        raise ValueError('需要唯一的外置 IMU，可选一台底盘')
    identities = set()
    for role, item in ports.items():
        if not isinstance(item, dict) or item.get('usb_id') not in USB_MODELS:
            raise ValueError(f'{role} 的 USB 型号不支持')
        serial = item.get('serial')
        if not isinstance(serial, str) or not re.fullmatch(r'[a-zA-Z0-9_.-]{1,128}', serial):
            raise ValueError(f'{role} 序列号无效')
        if not legacy and item.get('baudrate') != BAUD[role]:
            raise ValueError(f'{role} 波特率错误')
        identity = (item['usb_id'], serial)
        if identity in identities:
            raise ValueError('两路 USB 型号与序列号组合重复')
        identities.add(identity)


def hardware_path(name):
    return STATE.parent / 'hardware' / (vehicle_name(name) + '.yaml')


def read_hardware(name):
    path = hardware_path(name)
    if not path.exists() and not path.is_symlink():
        return None
    try:
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict) or data.get('vehicle') != name:
            raise ValueError('硬件记录与车号不符')
        validate_ports(data.get('ports'))
        return data['ports']
    except (ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'{path} 无效，请核实后用 --auto-detect 重新识别：{exc}') from exc


def save_hardware(name, ports):
    validate_ports(ports)
    path = hardware_path(name)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False)
    try:
        with tmp:
            yaml.safe_dump(dict(vehicle=name, ports=ports), tmp, sort_keys=False)
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def startup_ports(cfg):
    name = cfg['vehicle']['name']
    local = read_hardware(name)
    if local is not None:
        return local
    # Upgrade path for cars already commissioned with the previous script.
    ports = {role: dict(cfg[role]) for role in BAUD if role in cfg}
    if ports:
        for role, item in ports.items():
            item['serial'] = os.getenv(role.upper() + '_SERIAL', item['serial'])
        validate_ports(ports, legacy=True)
        print('尚无本机串口记录，使用旧版车辆配置并核验协议。建议运行 --auto-detect')
    return ports


def load(choice=None):
    if choice is None:
        choice = STATE.read_text().strip() if STATE.exists() else 'car_1'
    name = vehicle_name(choice)
    path = PROFILES / (name + '.yaml')
    if not path.is_file():
        raise ValueError(f'找不到车辆配置 {path}，请核对 --vehicle')
    try:
        cfg = yaml.safe_load(path.read_text())
        car, lidar = cfg['vehicle'], cfg['lidar']
        if (car['name'] != name or type(car['robot_id']) is not int
                or car['robot_id'] != int(name[4:])):
            raise ValueError('name 和 robot_id 必须与车辆文件名一致')
        domain = car['ros_domain_id']
        if type(domain) is not int or not 0 <= domain <= 232:
            raise ValueError('ros_domain_id 应为 0 到 232 的整数')
        if not re.fullmatch(r'[a-zA-Z0-9_.-]{1,15}', lidar['interface']):
            raise ValueError('interface 应为 auto 或网口名')
        sensor = IPv4Address(lidar['device_ip'])
        host = IPv4Interface(lidar['host_ip'] + '/24')
        if (sensor not in host.network or sensor == host.ip or
                {sensor, host.ip} & {host.network.network_address, host.network.broadcast_address}):
            raise ValueError('device_ip 和 host_ip 必须是同一 /24 网段内不同的主机地址')
        ports = [lidar[k] for k in ('msop_port', 'difop_port')]
        if any(type(p) is not int or not 1 <= p <= 65535 for p in ports) or ports[0] == ports[1]:
            raise ValueError('雷达 UDP 端口必须是 1 到 65535 内不同的整数')
        # Legacy profiles remain usable on already commissioned boards.
        if 'imu' in cfg or 'chassis' in cfg:
            for role, default in [('imu', '1a86:55d4'), ('chassis', '10c4:ea60')]:
                cfg[role].setdefault('usb_id', default)
            validate_ports({role: cfg[role] for role in BAUD}, legacy=True)
        filename = cfg['fastlio']['config']
        if not re.fullmatch(r'[a-zA-Z0-9_.-]+\.yaml', filename):
            raise ValueError('fastlio.config 请填写 YAML 文件名')
        params = ROOT / 'fast_lio2_ws/config' / filename
        if not params.is_file():
            raise ValueError(f'缺少 FAST-LIO2 配置 {params}')
        return cfg
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'{path} 配置错误：{exc}') from exc


def select(choice=None):
    try:
        cfg = load(choice)
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    return cfg


def describe(cfg):
    car, lidar = cfg['vehicle'], cfg['lidar']
    print(f"车辆 {car['name']}，ROS_DOMAIN_ID={car['ros_domain_id']}，"
          f"C16 {lidar['device_ip']} → {lidar['host_ip']} "
          f"UDP {lidar['msop_port']}/{lidar['difop_port']}，FAST-LIO2 {cfg['fastlio']['config']}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vehicle')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--remember', action='store_true')
    action.add_argument('--domain', action='store_true')
    args = parser.parse_args()
    cfg = select(args.vehicle)
    if args.domain:
        print(cfg['vehicle']['ros_domain_id'])
    else:
        describe(cfg)
        if args.remember:
            remember(cfg['vehicle']['name'])
            print(f'本机已记住 {cfg["vehicle"]["name"]}，保存位置 {STATE}')
