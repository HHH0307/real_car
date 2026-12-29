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
        for role, default in [('imu', '1a86:55d4'), ('chassis', '10c4:ea60')]:
            model = cfg[role].setdefault('usb_id', default)
            if model not in ('10c4:ea60', '1a86:55d4', '1a86:7523'):
                raise ValueError(f'{role}.usb_id 必须为支持的 USB VID:PID')
        serials = [cfg[k]['serial'] for k in ('imu', 'chassis')]
        if any(not isinstance(s, str) or not re.fullmatch(r'[a-zA-Z0-9_.-]{1,128}', s)
               for s in serials) or (serials[0] == serials[1] and cfg['imu']['usb_id'] == cfg['chassis']['usb_id']):
            raise ValueError('两路 USB 型号与序列号组合必须不同，数字序列号请加引号')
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
