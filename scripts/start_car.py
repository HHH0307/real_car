"""监督实车工作空间。各子进程分别加载自己的 ROS 环境。"""
import argparse
import fcntl
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
import tempfile
import termios

from .serial_probe import probe

import yaml

from .vehicle import describe, select, startup_ports
from . import preview

ROOT = Path(__file__).resolve().parents[1]


def plan(args):
    lidar = ['lslidar_ws/start_lslidar.sh']
    if not args.rviz or args.plan:
        lidar.append('--headless')
    commands = [('C16', lidar), ('N100', ['IMU_ws/start_imu.sh'])]
    commands.append(('FAST-LIO2', ['fast_lio2_ws/fastlio-25cm']))
    if args.plan_only:
        commands = []
    if args.plan or args.plan_only:
        cmd = ['scripts/start_preview.sh', args.robot]
        if args.rviz:
            cmd.append('--rviz')
        commands.append(('规划预览', cmd))
    return commands


def check(args, commands, cfg):
    launch = 'lslidar_cx_rviz_launch.py' if args.rviz and not args.plan else 'lslidar_cx_launch.py'
    lidar_launch = ROOT / 'lslidar_ws/install/lslidar_driver/share/lslidar_driver/launch' / launch
    files = [
        '/opt/ros/humble/setup.bash',
        'fast_lio2_ws/c16_time_adapter.py',
        'fastlio_deps/livox_ws/install/setup.bash',
        'IMU_ws/install/fdilink_ahrs/share/fdilink_ahrs/launch/ahrs_driver.launch.py',
        lidar_launch,
    ]
    programs = [
        'lslidar_ws/install/lslidar_driver/lib/lslidar_driver/lslidar_driver_node',
        'IMU_ws/install/fdilink_ahrs/lib/fdilink_ahrs/ahrs_driver_node',
        'fast_lio2_ws/install/fast_lio/lib/fast_lio/fastlio_mapping',
    ]
    ports = ['/dev/fdilink_ahrs']
    tools = ['flock'] if args.plan_only else ['flock', 'fuser']
    if args.plan_only:
        files, programs, ports = ['/opt/ros/humble/setup.bash'], [], []
    if args.plan or args.plan_only:
        files.extend([preview.ENV_WS / 'install/local_setup.bash',
                      preview.TARE_WS / 'install/local_setup.bash',
                      'config/preview.yaml', 'scripts/preview.py'])
        files.extend(preview.PATHS / filename for filename in
                     ('startPaths.ply', 'paths.ply', 'pathList.ply', 'correspondences.txt'))
        programs.extend(preview.executable(*pair) for pair in preview.NODES)
        if args.rviz:
            files.append('config/preview.rviz')
    for name, cmd in commands:
        print(f"  {name}  {' '.join(cmd)}")
        programs.append(cmd[0])
        if not cmd[0].startswith('scripts/'):
            files.append(cmd[0].split('/')[0] + '/install/setup.bash')
    errors = []
    for file in files:
        if not os.access(ROOT / file, os.R_OK):
            errors.append(f'缺少或不可读 {file}')
    if not args.plan_only and not errors and 'REAL_CAR_LIDAR_PARAMS' not in lidar_launch.read_text():
        errors.append('已安装的雷达启动文件不支持车辆配置，请运行 ./build.sh lidar')
    for program in programs:
        if not os.access(ROOT / program, os.X_OK):
            errors.append(f'缺少或不可执行 {program}')
    for tool in tools:
        if not shutil.which(tool):
            errors.append(f'找不到命令 {tool}')
    if errors:
        raise SystemExit('\n'.join(errors) + '\n请检查环境并先运行 ./build.sh')
    if ports:
        from setup_hardware import usb_devices
        devices = list(usb_devices())
        try:
            identities = startup_ports(cfg)
        except (OSError, ValueError) as exc:
            raise SystemExit(str(exc)) from exc
    for port in ports:
        role = 'imu'
        if role not in identities:
            message = f'{role} 尚未配置，请运行 ./setup_hardware.py --auto-detect --vehicle ' + cfg['vehicle']['name']
            if not args.check:
                raise SystemExit(message)
            print('警告：' + message)
            continue
        hardware = identities[role]
        model = hardware['usb_id']
        serial = hardware['serial']
        matches = [tty for tty, pair, sn in devices if ':'.join(pair) == model and sn == serial]
        if Path(port).exists() and matches != [Path(port).resolve().name]:
            raise SystemExit(f'{port} 与 {model} / {serial} 不唯一匹配，停止启动。请核对 --list-serial 和本机记录，更换后用 --auto-detect')
        if not Path(port).is_char_device() or not os.access(port, os.R_OK | os.W_OK):
            message = f'{port} 不可用，请检查设备、udev 和 dialout 权限'
            if not args.check:
                raise SystemExit(message)
            print('警告：' + message)
        elif not args.check:
            try:
                if probe(matches[0], expected=role) != role:
                    raise SystemExit(f'{port} 协议校验失败，停止启动。请执行 ./setup_hardware.py --detect-serial')
            except (OSError, ValueError, termios.error, subprocess.SubprocessError) as exc:
                raise SystemExit(f'{port} 读取失败：{exc}') from exc
    if args.rviz and not os.environ.get('DISPLAY'):
        print('警告：未设置 DISPLAY，请确认有可用的图形会话。')


def stop(children):
    for sig, timeout in [(signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 1)]:
        for proc in reversed(children):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for proc in children:
                proc.poll()
                try:
                    os.killpg(proc.pid, 0)
                except ProcessLookupError:
                    continue
                break
            else:
                return
            time.sleep(0.1)
    print('仍有进程组未退出，请检查设备状态。', file=sys.stderr)


FOXGLOVE_PORT = 8765


def supervise(commands, bridge=None):
    children = []
    bridge_proc = None
    retry_at = 0.0
    waiting_for_port = False
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    try:
        for name, cmd in commands:
            if stopping:
                return 0
            print(f'启动 {name}')
            children.append(subprocess.Popen([ROOT / cmd[0], *cmd[1:]], cwd=ROOT,
                                             start_new_session=True))
        print('按 Ctrl+C 停止本次启动的所有模块。')
        while not stopping:
            now = time.monotonic()
            if bridge_proc is not None and bridge_proc.poll() is not None:
                print(f'Foxglove Bridge 已退出（状态 {bridge_proc.returncode}），'
                      '5 秒后重试，SLAM 继续运行。', file=sys.stderr)
                bridge_proc = None
                retry_at = now + 5
            if bridge and bridge_proc is None and now >= retry_at:
                # 旧 SSH 脚本可能只监听 127.0.0.1，同样会阻止绑定全部网卡。
                try:
                    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe_socket:
                        probe_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        probe_socket.bind(('0.0.0.0', FOXGLOVE_PORT))
                except OSError as exc:
                    if not waiting_for_port:
                        print(f'Foxglove 无法绑定 {FOXGLOVE_PORT}（{exc}）。请检查旧桥接或手动启动的进程。'
                              'SLAM 继续运行，每 2 秒自动重试。', file=sys.stderr)
                    waiting_for_port = True
                    retry_at = now + 2
                else:
                    waiting_for_port = False
                    print(f'启动 Foxglove Bridge，上位机连接 ws://<板卡IP>:{FOXGLOVE_PORT}（仅限可信网络）')
                    try:
                        bridge_proc = subprocess.Popen(bridge, cwd=ROOT, start_new_session=True)
                    except OSError as exc:
                        print(f'Foxglove 启动失败（{exc}），5 秒后重试。', file=sys.stderr)
                        retry_at = now + 5
            for (name, _), proc in zip(commands, children):
                code = proc.poll()
                if code is not None:
                    print(f'{name} 已退出（状态 {code}），正在停止其他模块。', file=sys.stderr)
                    return 1
            time.sleep(0.2)
        return 0
    finally:
        stop(children + ([bridge_proc] if bridge_proc is not None else []))


def foxglove_command(check_only):
    setup = 'source /opt/ros/humble/setup.bash'
    if subprocess.run(['bash', '-ec', setup + '; ros2 pkg prefix foxglove_bridge'],
                      stdout=subprocess.DEVNULL).returncode:
        msg = '缺少 Foxglove Bridge，请执行 sudo apt install ros-humble-foxglove-bridge'
        if check_only:
            raise SystemExit(msg)
        print(msg + '，本次仅运行 SLAM。', file=sys.stderr)
        return None
    print(f'  Foxglove Bridge  0.0.0.0:{FOXGLOVE_PORT}')
    return ['bash', '-ec', setup + '; exec ros2 launch foxglove_bridge foxglove_bridge_launch.xml '
            f"address:=0.0.0.0 port:={FOXGLOVE_PORT} 'capabilities:=[connectionGraph]'"]


def write_lidar_params(cfg, output):
    source = ROOT / 'lslidar_ws/src/Lslidar_ROS2_driver/lslidar_driver/params/lslidar_cx.yaml'
    data = yaml.safe_load(source.read_text())
    params = data['/cx/lslidar_driver_node']['ros__parameters']
    for key in ('device_ip', 'msop_port', 'difop_port'):
        params[key] = cfg['lidar'][key]
    output.write_text(yaml.safe_dump(data, sort_keys=False))


def main():
    parser = argparse.ArgumentParser(prog='./start.sh', description='启动 C16、N100 和 FAST-LIO2')
    parser.add_argument('--check', action='store_true', help='只检查文件和设备权限，不启动节点')
    parser.add_argument('--rviz', action='store_true', help='打开雷达或规划 RViz 窗口')
    parser.add_argument('--foxglove', action='store_true', help='随 SLAM 开启 Foxglove 只读连接')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--plan', action='store_true', help='实车定位和规划预览，不启动底盘或路径跟踪')
    mode.add_argument('--plan-only', action='store_true', help='只接收已有 FAST-LIO2 数据进行规划预览')
    parser.add_argument('--vehicle', help='临时指定车辆，例如 2 或 car_2，不修改本机记录')
    args = parser.parse_args()
    if args.foxglove and args.plan_only:
        parser.error('独立规划无需启动 Foxglove Bridge')
    cfg = select(args.vehicle)
    describe(cfg)
    os.environ['ROS_DOMAIN_ID'] = str(cfg['vehicle']['ros_domain_id'])
    os.environ['REAL_CAR_FASTLIO_CONFIG'] = cfg['fastlio']['config']
    args.robot = f"robot_{cfg['vehicle']['robot_id']}"
    if args.plan or args.plan_only:
        if not 1 <= cfg["vehicle"]["robot_id"] <= 9:
            parser.error("当前规划器只支持 1 至 9 的车辆编号")
        print(f'仅规划预览 /{args.robot}/preview，禁止接入底盘控制。')
    commands = plan(args)
    bridge = foxglove_command(args.check) if args.foxglove else None
    check(args, commands, cfg)
    if args.check:
        print('启动文件检查通过，未启动节点，未验证传感器数据。')
        return 0
    if args.plan_only:
        return supervise(commands)
    with (ROOT / '.start_car.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('本仓库的一键启动脚本已在运行。')
        with tempfile.TemporaryDirectory(prefix='real-car-') as tmp:
            params = Path(tmp) / 'c16.yaml'
            write_lidar_params(cfg, params)
            os.environ['REAL_CAR_LIDAR_PARAMS'] = str(params)
            return supervise(commands, bridge)


if __name__ == '__main__':
    sys.exit(main())
