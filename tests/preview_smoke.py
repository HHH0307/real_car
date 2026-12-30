"""在独立的本机 ROS 域注入平地和墙面，仅运行规划节点。"""
from collections import Counter
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='179', ROS_LOCALHOST_ONLY='1')

import rclpy
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
from visualization_msgs.msg import MarkerArray
from nav_msgs.msg import Odometry, Path as Route
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

ROOT = Path(__file__).resolve().parents[1]
TOPICS = {
    'state_estimation': Odometry, 'registered_scan': PointCloud2,
    'state_estimation_at_scan': Odometry, 'terrain_map': PointCloud2,
    'terrain_map_ext': PointCloud2, 'preview/way_point': PointStamped,
    'preview/topology': MarkerArray, 'preview/graph_audit': MarkerArray,
    'preview/collision_cloud': PointCloud2,
    'preview/waypoint_valid': Bool, 'preview/global_path': Route, 'preview/local_path': Route, 'preview/path_map': Route,
}


def scene():
    points = [(x * .12, y * .12, -.65, 2.) for x in range(-40, 51) for y in range(-40, 41)]
    points.extend((x * .1, 3., z * .1, 3.) for x in range(-33, 60) for z in range(-6, 12))
    cloud = PointCloud2(height=1, width=len(points), is_dense=True, point_step=16,
                        row_step=16 * len(points))
    cloud.header.frame_id = 'camera_init'
    cloud.fields = [PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                    for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
    cloud.data = b''.join(struct.pack('<ffff', *p) for p in points)
    return cloud


def run(node):
    time.sleep(2)
    if any(name != node.get_name() for name in node.get_node_names()):
        raise RuntimeError('本机 ROS 域 179 已被占用，停止测试')
    odom_pub = node.create_publisher(Odometry, '/Odometry', 10)
    scan_pub = node.create_publisher(PointCloud2, '/cloud_registered', 10)
    # Bypass the bridge only in this isolated test to exercise TARE's own guard.
    direct = node.create_publisher(Odometry, '/robot_2/state_estimation_at_scan', 5)
    direct_scan = node.create_publisher(PointCloud2, '/robot_2/registered_scan', 5)
    odom = Odometry()
    odom.header.frame_id = 'camera_init'
    odom.child_frame_id = 'body'
    odom.pose.pose.orientation.w = 1.
    cloud = scene()
    seen, paths = Counter(), Counter()

    def receive(topic, msg):
        seen[topic] += 1
        if topic == 'preview/topology':
            layers = {m.ns: m for m in msg.markers}
            if layers['candidates'].text == 'fresh':
                assert sum(len(layers[k].points) for k in ('blocked', 'separated', 'hidden', 'candidates')) == 2500
                assert layers['origin_hits'].text
            assert all(m.header.frame_id == 'robot_2/map' for m in msg.markers)
            assert len(layers['skeleton_edges'].points) % 2 == 0
            if layers['anchor'].points and layers['connected'].points:
                seen['anchored'] += 1
        if topic == 'preview/waypoint_valid' and msg.data:
            seen['valid_goals'] += 1
        if topic == 'registered_scan':
            assert msg.header.frame_id == 'robot_2/map' and msg.data == cloud.data
        if topic == 'state_estimation':
            assert msg.child_frame_id == 'robot_2/sensor'
        if isinstance(msg, Route) and len(msg.poses) > 1:
            paths[topic] += 1

    for topic, kind in TOPICS.items():
        node.create_subscription(kind, '/robot_2/' + topic,
                                 lambda msg, t=topic: receive(t, msg), qos_profile_sensor_data)
    proc = subprocess.Popen(['scripts/start_preview.sh', 'robot_2'], cwd=ROOT,
                            start_new_session=True)
    try:
        start = time.monotonic()
        due = start + 4
        while time.monotonic() - start < 24:
            assert proc.poll() is None, '预览提前退出'
            rclpy.spin_once(node, timeout_sec=.01)
            if time.monotonic() >= due:
                if due == start + 4:
                    assert not seen['preview/way_point'] and not seen['preview/path_map']
                odom.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.x = .07 * (time.monotonic() - start)
                odom_pub.publish(odom)
                scan_pub.publish(cloud)
                due += .1
        print('收到消息', seen, '多点路径', paths)
        assert not any('cmd_vel' in t for t, _ in node.get_topic_names_and_types())
        # A fully observed plane can legitimately have no remaining gain.
        assert all(seen[t] for t in TOPICS if t not in ('preview/way_point', 'preview/path_map'))
        assert min(seen['preview/' + k] for k in ('waypoint_valid', 'global_path', 'local_path', 'topology', 'graph_audit')) >= 12
        assert seen['anchored']
        if seen['valid_goals']:
            assert seen['preview/way_point'] and paths['preview/path_map']
            assert paths['preview/local_path'] or paths['preview/global_path']
        else:
            assert not seen['preview/way_point'] and not paths['preview/path_map']
            assert paths['preview/global_path'] or paths['preview/local_path']
        assert abs(seen['valid_goals'] - seen['preview/way_point']) <= 1

        def spin(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)
                assert proc.poll() is None, '异常输入导致预览退出'

        def pair(x, delay=0):
            stamp = node.get_clock().now().nanoseconds - delay
            odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(stamp, 10**9)
            cloud.header.stamp = odom.header.stamp
            odom.pose.pose.position.x = x
            odom_pub.publish(odom)
            scan_pub.publish(cloud)
            spin(.1)

        spin(.1)
        accepted = seen['state_estimation']
        pair(1.7, 700_000_000)  # delayed
        pair(43.)              # fresh, inside grid but impossible displacement
        pair(1.7)              # no implicit recovery into an old map
        spin(1.5)
        assert seen['state_estimation'] == accepted
        assert direct.get_subscription_count() and direct_scan.get_subscription_count()
        # Simulate the recorded out-of-grid pose even though the bridge locked.
        odom.header.frame_id = cloud.header.frame_id = 'robot_2/map'
        goals, beats = seen['valid_goals'], seen['preview/waypoint_valid']
        for x, z in [(532.66, -443.56), (0., 61.5), (float('nan'), 0.)]:
            for _ in range(12):
                odom.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.x = x
                odom.pose.pose.position.z = z
                direct.publish(odom)
                direct_scan.publish(cloud)
                spin(.1)
        assert seen['preview/waypoint_valid'] >= beats + 2 and seen['valid_goals'] == goals
        print('延迟、定位跳变锁定、越界及非有限位置保护通过')
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=10)
            raise


if __name__ == '__main__':
    rclpy.init()
    tester = rclpy.create_node('preview_tester')
    try:
        run(tester)
    finally:
        tester.destroy_node()
        rclpy.shutdown()
