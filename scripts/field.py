"""单车规划测试工具，只订阅观测数据，不启动驱动或控制器。"""
import argparse
from collections import Counter, deque
from datetime import datetime
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import yaml

from .performance import Monitor
from .topology import snapshot, describe_graph, audit, describe_audit, CAUSES, EVENTS, reversals
from .vehicle import ROOT, describe, select

LIDAR = '/cx/lslidar_point_cloud'
ODOM = '/Odometry'
CLOUD = '/cloud_registered'
RESERVE = 2 * 1024**3


def topics(robot):
    prefix = '/' + robot + '/'
    return {
        LIDAR: 'PointCloud2', '/imu': 'Imu', '/fastlio/points': 'PointCloud2',
        ODOM: 'Odometry', CLOUD: 'PointCloud2',
        prefix + 'state_estimation': 'Odometry', prefix + 'registered_scan': 'PointCloud2',
        prefix + 'state_estimation_at_scan': 'Odometry', prefix + 'sensor_scan': 'PointCloud2',
        prefix + 'terrain_map': 'PointCloud2', prefix + 'terrain_map_ext': 'PointCloud2',
        prefix + 'preview/collision_cloud': 'PointCloud2',
        prefix + 'preview/graph_audit': 'MarkerArray',
        prefix + 'preview/topology': 'MarkerArray',
        prefix + 'preview/way_point': 'PointStamped', prefix + 'preview/global_path': 'Path',
        prefix + 'preview/local_path': 'Path', prefix + 'preview/path_map': 'Path',
        prefix + 'preview/path': 'Path', prefix + 'preview/waypoint_valid': 'Bool',
    }


class Sample:
    def __init__(self):
        self.count = 0
        self.first = self.last = 0
        self.stamps = deque(maxlen=30000)
        self.frame = self.child = ''
        self.size = None
        self.backwards = False
        self.valid = None
        self.invalid_since = None
        self.audit = None
        self.operations = Counter()
        self.isolated_frames = 0
        self.graph = None
        self.graph_error = None

    def receive(self, msg):
        self.last = time.monotonic()
        if not self.count:
            self.first = self.last
        self.count += 1
        if hasattr(msg, 'markers'):
            try:
                if any(m.ns == 'audit_anchor' for m in msg.markers):
                    self.audit = audit(msg)
                    for key, count in reversals(self.audit).items():
                        if count:
                            graph = '关键' if key.startswith('key_') else '融合'
                            order = '先删后补' if key.endswith('readded') else '先加后删'
                            self.operations[graph + order] += count
                    self.isolated_frames += self.audit['degree'] == 0
                    for layer, label in zip(EVENTS, ('关键+', '关键-', '融合+', '融合-')):
                        for _, a, b, reason, *_ in self.audit[layer]:
                            self.operations[label + CAUSES[reason]] += 1
                else:
                    self.graph = snapshot(msg)
            except ValueError as exc:
                self.graph_error = str(exc)
                return
            msg = msg.markers[0]
        if not hasattr(msg, 'header'):
            if msg.data:
                self.invalid_since = None
            elif self.invalid_since is None:
                self.invalid_since = self.last
            self.valid = msg.data
            return
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if self.stamps and ns < self.stamps[-1]:
            self.backwards = True
        self.stamps.append(ns)
        self.frame = msg.header.frame_id
        self.child = getattr(msg, 'child_frame_id', '')
        if hasattr(msg, 'poses'):
            self.size = len(msg.poses)
        elif hasattr(msg, 'width'):
            self.size = msg.width * msg.height

    def summary(self, now):
        if not self.count:
            return '未收到消息'
        span = self.last - self.first
        rate = f'{(self.count - 1) / span:.1f} Hz' if span else '仅 1 帧'
        if self.audit is not None:
            ops = '、'.join(f'{k} {v}' for k, v in self.operations.items()) or '无增删'
            return (f'{rate}，距末帧 {now - self.last:.2f}s，' + describe_audit(self.audit)
                    + f'，采样期孤立 {self.isolated_frames}/{self.count} 帧，{ops}')
        if self.graph is not None:
            return f'{rate}，距末帧 {now - self.last:.2f}s，' + describe_graph(self.graph)
        if self.valid is not None:
            return f'{rate}，距末帧 {now - self.last:.2f}s，' + ('航点有效' if self.valid else '无有效航点')
        size = '' if self.size is None else f'，末帧 {self.size} 点'
        return f'{rate}，距末帧 {now - self.last:.2f}s{size}，{self.frame}'


def validate_guard(values):
    if len(values) != 2:
        return ['局部规划器航点保护参数响应不完整']
    wait, timeout = values
    print(f'局部规划器 waitForGoal={wait.bool_value}，goalTimeout={timeout.double_value:g}s')
    if not wait.bool_value or not 0 < timeout.double_value <= 60:
        return ['航点保护参数缺失或无效，请执行 ./build.sh tare']
    return []


def sample_with_guard(client, query, seconds, spin):
    """Keep processing topic callbacks while discovering the planner and reading its guard."""
    end = time.monotonic() + seconds
    next_poll = 0
    pending = None
    error = '采样期间未发现局部规划器参数服务'
    while time.monotonic() < end:
        spin()
        now = time.monotonic()
        if pending is not None:
            if pending.done():
                if pending.exception() is None:
                    values = pending.result().values
                    while time.monotonic() < end:
                        spin()
                    return validate_guard(values)
                error = f'局部规划器参数服务请求失败：{pending.exception()}'
            elif now - sent >= 3 and now + 1 < end:
                client.remove_pending_request(pending)
                error = '局部规划器参数服务响应超时'
            else:
                continue
            pending = None
        if now >= next_poll:
            next_poll = now + 0.25
            if client.service_is_ready():
                pending = client.call_async(query)
                sent = now
    return ['局部规划器参数服务响应超时' if pending is not None else error]


def check(robot, seconds):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import Imu, PointCloud2

    from rcl_interfaces.srv import GetParameters
    from std_msgs.msg import Bool
    from visualization_msgs.msg import MarkerArray
    types = {t.__name__: t for t in (PointStamped, Odometry, Path, Imu, PointCloud2, Bool, MarkerArray)}
    rclpy.init(args=[])
    node = rclpy.create_node('real_car_check')
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        samples = {}
        for name, kind in topics(robot).items():
            samples[name] = Sample()
            node.create_subscription(types[kind], name, samples[name].receive, qos_profile_sensor_data)
        client = node.create_client(GetParameters, f'/{robot}/localPlanner/get_parameters')
        query = GetParameters.Request(names=['waitForGoal', 'goalTimeout'])
        print(f'正在同时采样 {seconds:g} 秒，请保持定位和规划运行。')
        problems = sample_with_guard(client, query, seconds, lambda: rclpy.spin_once(node, timeout_sec=0.1))
        subs = node.get_subscriptions_info_by_topic(f'/{robot}/preview/waypoint_valid')
        if not any(x.node_name == 'localPlanner' and x.node_namespace == '/' + robot for x in subs):
            problems.append('局部规划器未订阅撤销状态，请检查版本及话题映射')
        return report(robot, samples, node, lambda a, b: buffer.can_transform(a, b, Time()), problems)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def report(robot, samples, node, connected, problems=()):
    errors, warnings = list(problems), []
    now = time.monotonic()
    world = robot + '/map'
    state = samples[f'/{robot}/preview/waypoint_valid']
    for name, sample in samples.items():
        pubs = node.get_publishers_info_by_topic(name)
        names = ', '.join(p.node_name for p in pubs) or '无发布节点'
        print(f'{name} [{names}] {sample.summary(now)}')
        planning = '/preview/' in name
        if len(pubs) != 1:
            errors.append(f'{name} 发布端数量为 {len(pubs)}，应为 1')
        if name == '/imu' and ([(p.node_namespace, p.node_name) for p in pubs] != [('/', 'ahrs_driver')]
                               or sample.frame != 'gyro_link'):
            errors.append('/imu 应仅由外置 /ahrs_driver 发布，坐标系应为 gyro_link')
        if (name.endswith(('/path', '/path_map')) and state.invalid_since is not None
                and sample.size and sample.last > state.invalid_since + .5 and now - sample.last < .5):
            errors.append(f'{name} 航点撤销后仍发布非空路径')
        if name.endswith('/graph_audit'):
            if sample.graph_error or not sample.count or now - sample.last > 2.5:
                errors.append(sample.graph_error or '骨架诊断停更')
                continue
            d = sample.audit
            if d and (d['mapped'] != d['anchor'] or d['mapped'] < 0):
                warnings.append('当前关键位姿未映射或与融合锚点不一致')
            if d and d['degree'] == 0:
                warnings.append('两图锚点均孤立' if d['local_degree'] == 0 else '融合锚点孤立，核对映射与删边记录')
            if d and (d['key_only'] or d['fusion_only'] or d['missing'] or d['collapsed']):
                warnings.append('双图有差异，查看 graph_audit 对应边及同步、碰撞事件')
        if name.endswith('/topology'):
            if sample.graph_error or not sample.count or now - sample.last > 2.5:
                errors.append(sample.graph_error or '拓扑快照停更')
                continue
            graph = sample.graph
            if graph is not None:
                if not graph['fresh']:
                    warnings.append('拓扑保留上一帧，等待新关键帧')
                elif not graph['candidates']:
                    warnings.append('无候选视点，检查近场碰撞和连通性')
                if 'components' not in graph:
                    warnings.append('旧版拓扑缺少视点诊断，请运行 ./build.sh tare')
                elif graph['degree'] == 0 and len(graph['skeleton_nodes']) > 1:
                    warnings.append('骨架锚点无边，检查关键位姿与辅助节点的连接')
                if graph.get('origin_state') == 'blocked' and not graph['seed']:
                    warnings.append('车辆视点碰撞，未找到可见空闲邻居作为搜索起点')
                if not graph['anchor']:
                    warnings.append('当前位姿未映射到融合骨架')
                if len(graph['connected']) < len(graph['skeleton_nodes']):
                    warnings.append('存在与当前连通分量分离的骨架节点')
        if name.endswith('/waypoint_valid'):
            if not sample.count or now - sample.last > 2.5:
                errors.append('航点有效性状态停更，请检查 TARE 和输入数据')
            elif state.valid is False:
                warnings.append('当前没有有效航点，局部避障路径应为空或停止更新')
            continue
        if not sample.count or now - sample.last > 2.5:
            if state.valid is False and name.endswith(('/way_point', '/path', '/path_map')):
                continue
            (warnings if planning and not name.endswith('/collision_cloud') else errors).append(f'{name} 无近期数据')
        if not sample.count:
            continue
        expected = None
        if name in (ODOM, CLOUD):
            expected = 'camera_init'
        elif name.startswith('/' + robot + '/'):
            expected = world
            if name.endswith('/sensor_scan'):
                expected = robot + '/sensor_at_scan'
            elif name.endswith('/path'):
                expected = robot + '/vehicle'
        if expected and sample.frame != expected:
            errors.append(f'{name} 坐标系应为 {expected}')
        if name == ODOM and sample.child != 'body':
            errors.append('/Odometry 子坐标系应为 body')
        if sample.backwards or sample.stamps[-1] <= 0:
            warnings.append(f'{name} 时间戳回退或无效')
        if name.endswith('/collision_cloud'):
            if sample.size == 0:
                warnings.append('本轮碰撞点云为空')
            continue
        if planning and sample.size is not None and sample.size < 2:
            warnings.append(f'{name} 末帧未形成多点路径')
        if not planning and sample.size == 0:
            warnings.append(f'{name} 末帧为空')
    odom, cloud = (set(samples[t].stamps) - {0} for t in (ODOM, CLOUD))
    matched = len(odom & cloud)
    print(f'FAST-LIO2 同时间戳配对 {matched} 组，里程计 {len(odom)}，点云 {len(cloud)}')
    if not matched:
        errors.append('没有可配对的 FAST-LIO2 数据，请检查扫描结束时间戳')
    elif matched < 0.9 * max(len(odom), len(cloud)):
        warnings.append('FAST-LIO2 时间戳配对不足 90%，请检查丢帧和负载')
    if samples[LIDAR].count and samples['/imu'].count:
        delta = abs(samples[LIDAR].stamps[-1] - samples['/imu'].stamps[-1]) / 1e6
        print(f'雷达与 IMU 末帧时间差 {delta:.1f} ms（含采样周期和传输延迟）')
        if delta > 200:
            warnings.append('雷达与 IMU 末帧相差超过 200 ms，请检查时钟和断流')
    for parent, child in [('camera_init', 'body'), ('camera_init', world),
                          (world, robot + '/sensor'), (world, robot + '/sensor_at_scan'),
                          (robot + '/sensor', robot + '/vehicle')]:
        ok = connected(parent, child)
        print(f'TF {parent} → {child}  {"连通" if ok else "缺失"}')
        if not ok:
            errors.append(f'TF 不通 {parent} → {child}')
    for topic, _ in node.get_topic_names_and_types():
        if topic.endswith('/cmd_vel') and node.count_publishers(topic):
            warnings.append(f'发现速度发布端 {topic}，请核对其他控制程序')
    for item in warnings:
        print('提示：' + item)
    for item in errors:
        print('异常：' + item)
    print(f'诊断完成，{len(errors)} 项异常，{len(warnings)} 项提示。')
    return int(bool(errors))


def record(cfg, robot, args):
    folder = args.output.expanduser().resolve()
    folder.mkdir(parents=True, exist_ok=True)
    car = cfg['vehicle']['name']
    dest = folder / (car + datetime.now().strftime('_%Y%m%d_%H%M%S_%f'))
    if dest.exists():
        raise SystemExit(f'录包目录已存在：{dest}')
    selected = [*topics(robot), '/tf', '/tf_static']
    free = shutil.disk_usage(folder).free
    print(f'录包目录 {dest}，剩余 {free / 1024**3:.1f} GiB')
    if free <= RESERVE:
        raise SystemExit('可用空间不足，请保留 2 GiB 以上空间或用 --output 指定其他磁盘')
    print('等待话题，按 Ctrl+C 停止并保存。')
    cmd = ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(dest), *selected]
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    proc = subprocess.Popen(cmd, start_new_session=True, stdin=subprocess.DEVNULL)
    start = time.monotonic()
    low_space = False
    monitor = None
    try:
        while proc.poll() is None and not stopping:
            if not args.no_monitor and monitor is None and dest.is_dir():
                monitor = Monitor(dest, args.monitor_interval)
                monitor.start()
            if args.duration and time.monotonic() - start >= args.duration:
                break
            if shutil.disk_usage(folder).free <= RESERVE:
                print('可用空间已降至 2 GiB 或以下，提前停止录制。')
                low_space = True
                break
            time.sleep(0.25)
    finally:
        try:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            code = proc.wait()
        finally:
            if monitor:
                monitor.close()
    metadata = dest / 'metadata.yaml'
    if not metadata.is_file():
        raise SystemExit(f'录包未正常保存，ros2 bag 退出码 {code}，请检查上方日志')
    info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    if monitor:
        monitor.summary(info)
    counts = {item['topic_metadata']['name']: item['message_count']
              for item in info['topics_with_message_count']}
    print(f'已保存 {info["message_count"]} 条消息至 {dest}')
    missing = [t for t in selected if not counts.get(t)]
    if missing:
        print('未录到：' + '、'.join(missing))
    if not info['message_count']:
        raise SystemExit('空包，请核对车辆和 ROS 域，确认已启动 ./start.sh --plan')
    return int(low_space or code not in (0, -signal.SIGINT) or ODOM in missing or CLOUD in missing)


def seconds(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('时间必须为正数')
    return number


def monitor_interval(value):
    number = seconds(value)
    if not 0.2 <= number <= 60:
        raise argparse.ArgumentTypeError('监控采样间隔须在 0.2 到 60 秒之间')
    return number


def main():
    mode = sys.argv[1]
    parser = argparse.ArgumentParser(prog='./' + mode + '.sh', description=__doc__)
    parser.add_argument('--vehicle', help='临时指定车号，如 2 或 car_2，默认沿用本机选择')
    if mode == 'check':
        parser.add_argument('--duration', type=seconds, default=10, help='采样秒数，默认 10')
    else:
        parser.add_argument('--duration', type=seconds, help='定时停止秒数，默认等 Ctrl+C')
        parser.add_argument('--no-monitor', action='store_true', help='关闭板卡性能监控')
        parser.add_argument('--monitor-interval', type=monitor_interval, default=1.0,
                            help='系统和 tegrastats 采样间隔，默认 1 秒，范围 0.2～60')
        parser.add_argument('--output', type=Path, default=ROOT / 'bags', help='录包父目录，默认仓库下 bags')
    args = parser.parse_args(sys.argv[2:])
    cfg = select(args.vehicle)
    describe(cfg)
    os.environ['ROS_DOMAIN_ID'] = str(cfg['vehicle']['ros_domain_id'])
    robot = f"robot_{cfg['vehicle']['robot_id']}"
    if mode == 'check':
        return check(robot, args.duration)
    return record(cfg, robot, args)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ImportError) as exc:
        sys.exit(str(exc))
    except KeyboardInterrupt:
        sys.exit(130)
