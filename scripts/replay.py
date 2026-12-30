"""Read local rosbag2 SQLite files without launching ROS nodes or publishing messages."""
import argparse
import base64
import gzip
import json
import math
from pathlib import Path
import re
import sqlite3
from contextlib import closing

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .telemetry import diagnostics, header_time
from .topology import REASONS, snapshot, audit, CAUSES, reversals

OUTPUTS = ('global_path', 'local_path', 'path_map', 'way_point', 'waypoint_valid', 'topology', 'graph_audit', 'collision_cloud')


def xy(p):
    return [round(p.x, 4), round(p.y, 4)]


def decode(key, msg):
    if key == 'Odometry':
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        return xy(p.position) + [round(yaw, 5)]
    if key in ('cloud_registered', 'collision_cloud'):
        if not msg.width or not msg.height:
            return []
        fields = {f.name: f for f in msg.fields}
        if any(fields[k].datatype != 7 for k in 'xyz'):
            raise ValueError('需要 float32 XYZ 点云')
        x, y, z = [np.ndarray((msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
                              buffer=msg.data, offset=fields[k].offset,
                              strides=(msg.row_step, msg.point_step)) for k in 'xyz']
        keep = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if key == 'cloud_registered':
            keep &= (z >= -.06) & (z <= 1.65)
        return np.rint(np.stack((x[keep], y[keep]), axis=1)*40).astype(np.int32).ravel().tolist()
    if key == 'way_point':
        return xy(msg.point)
    if key == 'waypoint_valid':
        return msg.data
    if key == 'graph_audit':
        return audit(msg)
    if key == 'topology':
        return snapshot(msg)
    return [xy(p.pose.position) for p in msg.poses]


def read(folder, robot):
    files = sorted(folder.glob('*.db3')) if folder.is_dir() else [folder]
    names = set()
    start = None
    last = 0
    for file in files:
        with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro', uri=True)) as db:
            for name, in db.execute('SELECT name FROM topics'):
                match = re.fullmatch(r'/(robot_[0-9]+)/preview/.*', name)
                if match:
                    names.add(match[1])
            first = db.execute('SELECT MIN(timestamp) FROM messages').fetchone()[0]
            if first is not None:
                last = max(last, db.execute('SELECT MAX(timestamp) FROM messages').fetchone()[0])
                start = first if start is None else min(start, first)
    if start is None:
        raise SystemExit('没有可读的 SQLite 消息')
    if not robot and len(names) != 1:
        raise SystemExit('无法唯一识别车辆，请指定 --robot robot_1')
    robot = robot or names.pop()
    wanted = ['/Odometry', '/cloud_registered'] + [f'/{robot}/preview/{k}' for k in OUTPUTS]
    labels = {'/Odometry': '定位', '/cloud_registered': '配准', '/imu': 'IMU',
              '/cx/lslidar_point_cloud': '原始雷达', '/fastlio/points': '适配雷达',
              f'/{robot}/state_estimation': '桥接', f'/{robot}/preview/local_path': '局部规划'}
    streams = {label: [] for label in labels.values()}
    data = {name.split('/')[-1]: [] for name in wanted}
    for file in files:
        with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro', uri=True)) as db:
            topics = dict((i, (n, kind)) for i, n, kind in db.execute('SELECT id,name,type FROM topics'))
            types = {i: get_message(kind) for i, (n, kind) in topics.items() if n in wanted}
            # Avoid copying whole raw scans into Python just to read their headers.
            headers = [i for i, (n, _) in topics.items() if n in labels and i not in types]
            for ids, column in [(list(types), 'data'), (headers, 'substr(data,1,12)')]:
                if not ids:
                    continue
                marks = ','.join('?' for _ in ids)
                query = f'SELECT timestamp,topic_id,{column} FROM messages WHERE topic_id IN ({marks})'
                for stamp, i, blob in db.execute(query, ids):
                    name = topics[i][0]
                    t = round((stamp-start)*1e-9, 6)
                    if name in labels:
                        header = header_time(blob, start)
                        if header is not None:
                            streams[labels[name]].append((t, header))
                    if i in types:
                        key = name.split('/')[-1]
                        data[key].append([t, decode(key, deserialize_message(blob, types[i]))])
    for values in data.values():
        values.sort(key=lambda x: x[0])
    if not data['Odometry'] or not data['cloud_registered']:
        raise SystemExit('缺少 /Odometry 或 /cloud_registered')
    end = (last-start) / 1e9
    data['health'] = diagnostics(folder, start, end, streams)
    return data, robot, end


def pack(data):
    raw = json.dumps(data, allow_nan=False, separators=(',', ':')).encode()
    return base64.b64encode(gzip.compress(raw, 4)).decode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--robot', type=str)
    parser.add_argument('-o', '--output', type=Path, default=Path('replay.html'))
    parser.add_argument('--recomputed', type=Path, help='同一时间基准的重算 JSONL')
    args = parser.parse_args()
    if args.robot and not re.fullmatch(r'robot_[0-9]+', args.robot):
        parser.error('车辆名应为 robot_编号')
    if args.output.suffix.lower() != '.html':
        parser.error('输出文件需要 .html 后缀')
    data, robot, end = read(args.bag, args.robot)
    second = {k: [] for k in OUTPUTS}
    if args.recomputed:
        with args.recomputed.open() as stream:
            for line in stream:
                t, k, value = json.loads(line)
                if k in second and 0 <= t <= end:
                    second[k].append([t, value])
        if not second['topology']:
            parser.error('重算数据缺少拓扑快照')
    elif not data['topology']:
        print('旧包未记录拓扑，回放仅显示实际录到的图层')
    for source in (data, second):
        for _, frame in source['graph_audit']:
            frame.update(reversals(frame))
    meta = dict(robot=robot, end=end, compare=bool(args.recomputed), reasons=REASONS, causes=CAUSES)
    page = Path(__file__).with_name('replay.html').read_text()
    page = page.replace('__META__', json.dumps(meta)).replace('__RAW__', pack(data)).replace('__NEW__', pack(second))
    args.output.write_text(page)
    print(robot, f'{end:.2f}s', args.output.resolve())


if __name__ == '__main__':
    main()
