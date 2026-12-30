"""Replay only FAST-LIO2 outputs at real time in a local, isolated ROS domain."""
import argparse
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import time

os.environ.update(ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import rclpy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, Path as Route
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import MarkerArray
from scripts.replay import decode

TYPES = dict(topology=MarkerArray, graph_audit=MarkerArray, collision_cloud=PointCloud2, global_path=Route,
             local_path=Route, path_map=Route, way_point=PointStamped, waypoint_valid=Bool)


def run(node, args, stream):
    time.sleep(1)
    if len(node.get_node_names()) != 1:
        raise RuntimeError('本机 ROS 域 187 已有其他节点')
    sources = {'/Odometry': Odometry, '/cloud_registered': PointCloud2}
    pubs = {k: node.create_publisher(v, k, 20) for k, v in sources.items()}
    prefix = '/' + args.robot + '/preview/'
    start = None
    counts = dict.fromkeys(TYPES, 0)

    def receive(key, msg):
        if start is not None:
            elapsed = round(time.monotonic() - start, 5)
            counts[key] += 1
            print(json.dumps([elapsed, key, decode(key, msg)], allow_nan=False,
                             separators=(',', ':')), file=stream)

    for key, ty in TYPES.items():
        node.create_subscription(ty, prefix + key, lambda m, k=key: receive(k, m), 20)
    proc = subprocess.Popen(['scripts/start_preview.sh', args.robot], cwd=ROOT, start_new_session=True)

    def spin(until):
        while time.monotonic() < until:
            if proc.poll() is not None:
                raise RuntimeError('预览提前退出')
            rclpy.spin_once(node, timeout_sec=max(0., min(.05, until - time.monotonic())))

    try:
        for _ in range(300):
            spin(time.monotonic() + .1)
            if all(p.get_subscription_count() for p in pubs.values()) and all(
                    node.count_publishers(prefix + k) for k in TYPES):
                break
        else:
            raise RuntimeError('预览话题未全部就绪')
        spin(time.monotonic() + 1.)
        db = sqlite3.connect(args.db.resolve().as_uri() + '?mode=ro', uri=True)
        first, last = db.execute('SELECT MIN(timestamp), MAX(timestamp) FROM messages').fetchone()
        rows = db.execute("""SELECT timestamp,name,data FROM messages JOIN topics ON topic_id=topics.id
                          WHERE name IN ('/Odometry','/cloud_registered') ORDER BY timestamp""").fetchall()
        db.close()
        if {name for _, name, _ in rows} != set(sources):
            raise ValueError('缺少定位或点云输入')
        # Rebase both streams by the same constant, preserving original latency,
        # order, exact stamp pairing and outages for the live freshness guards.
        offset = node.get_clock().now().nanoseconds - first
        start = time.monotonic()
        for stamp, name, data in rows:
            spin(start + (stamp - first)*1e-9)
            msg = deserialize_message(data, sources[name])
            h = msg.header.stamp
            h.sec, h.nanosec = divmod(h.sec * 10**9 + h.nanosec + offset, 10**9)
            pubs[name].publish(msg)
        spin(start + (last - first)*1e-9 + .1)
        assert not any(t.endswith('/cmd_vel') for t, _ in node.get_topic_names_and_types())
        print('输入', len(rows), '输出', counts)
        assert counts['graph_audit'] and counts['topology'] and counts['collision_cloud'] and counts['waypoint_valid']
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=20)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--robot', choices=['robot_' + str(i) for i in range(1, 10)], default='robot_1')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('offline_recompute')
    try:
        with args.output.open('x') as stream:
            run(node, args, stream)
    finally:
        node.destroy_node()
        rclpy.shutdown()
