"""Replay the first live sensor pairs of a C16 SQLite bag and inject outages."""
import argparse
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='192', ROS_LOCALHOST_ONLY='1')
import rclpy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu

ROOT = Path(__file__).resolve().parents[1] / 'fast_lio2_ws'
LIDAR = '/cx/lslidar_point_cloud'
TYPES = {LIDAR: PointCloud2, '/imu': Imu}


def read(path):
    db = sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)
    try:
        first, = db.execute("SELECT min(timestamp) FROM messages JOIN topics ON topics.id=topic_id "
                            "WHERE name=?", (LIDAR,)).fetchone()
        if first is None:
            raise ValueError('missing raw C16 input')
        rows = db.execute("SELECT timestamp,name,data FROM messages JOIN topics ON topics.id=topic_id "
                          "WHERE timestamp BETWEEN ? AND ? AND name IN (?, '/imu') ORDER BY timestamp",
                          (first, first + 8_000_000_000, LIDAR)).fetchall()
        assert {r[1] for r in rows} == set(TYPES)
        return first, rows
    finally:
        db.close()


def inject(node, first, rows, missing):
    received = []
    pubs = {k: node.create_publisher(v, k, 100) for k, v in TYPES.items()}
    sub = node.create_subscription(Odometry, '/Odometry', lambda m: received.append(
        m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), 100)
    processes = []

    def spin(deadline):
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in processes), 'sensor processing exited'
            rclpy.spin_once(node, timeout_sec=max(0., min(.01, deadline - time.monotonic())))

    try:
        processes.append(subprocess.Popen(['/usr/bin/python3', ROOT / 'c16_time_adapter.py']))
        processes.append(subprocess.Popen([ROOT / 'install/fast_lio/lib/fast_lio/fastlio_mapping',
                                           '--ros-args', '--params-file', ROOT / 'config/c16_n100_25cm.yaml']))
        for _ in range(100):
            spin(time.monotonic() + .1)
            if (all(p.get_subscription_count() for p in pubs.values()) and
                    node.count_publishers('/Odometry') and node.count_subscribers('/fastlio/points')):
                break
        else:
            raise RuntimeError('C16 or mapping node not ready')
        spin(time.monotonic() + .5)
        zero = node.get_clock().now().nanoseconds
        start = time.monotonic()
        for ts, key, data in rows:
            elapsed = (ts - first) / 1e9
            if key == missing and 3 <= elapsed < 4:
                continue
            msg = deserialize_message(data, TYPES[key])
            h = msg.header.stamp
            h.sec, h.nanosec = divmod(h.sec * 10**9 + h.nanosec + zero - first, 10**9)
            spin(start + elapsed)
            pubs[key].publish(msg)
        spin(start + 8.5)
        assert len(received) >= 25, 'too few odometry samples before fault'
        last = (max(received) - zero) / 1e9
        assert 2.5 < last < 3.2, f'unexpected last odometry stamp {last}'
        print(missing, '断流及恢复后拒绝跨缺口积分，末帧', round(last, 3))
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc in processes:
            proc.wait(timeout=10)
        node.destroy_subscription(sub)
        for pub in pubs.values():
            node.destroy_publisher(pub)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db', type=Path)
    args = parser.parse_args()
    first, rows = read(args.db)
    rclpy.init(args=[])
    node = rclpy.create_node('c16_guard_test')
    try:
        time.sleep(1)
        if len(node.get_node_names()) != 1:
            raise RuntimeError('本机 ROS 域 192 已被占用')
        for topic in TYPES:
            inject(node, first, rows, topic)
    finally:
        node.destroy_node()
        rclpy.shutdown()
