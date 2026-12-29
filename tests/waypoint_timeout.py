"""Run after ./build.sh perception with ROS Humble sourced. No hardware nodes."""
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='178', ROS_LOCALHOST_ONLY='1')

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path as Route
from std_msgs.msg import Bool
from rcl_interfaces.srv import GetParameters

WS = Path(__file__).resolve().parents[1] / 'Multi_TARE/autoExpEnv_ws/install/local_planner'
PREFIX = '/robot_1/preview/'


def run(node):
    time.sleep(1)
    if len(node.get_node_names()) != 1:
        raise RuntimeError('本机 ROS 域 178 已被占用')
    goal = node.create_publisher(PointStamped, PREFIX + 'way_point', 1)
    valid = node.create_publisher(Bool, PREFIX + 'waypoint_valid', 1)
    clears = []
    for name in ('path', 'path_map'):
        node.create_subscription(Route, PREFIX + name, lambda m: clears.append(
            (m.header.frame_id, len(m.poses), time.monotonic())), 10)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.01)
            assert proc.poll() is None

    cmd = [WS / 'lib/local_planner/multi_localPlanner', '--ros-args',
           '-r', '__ns:=/robot_1/preview', '-p', 'robot_name:=robot_1',
           '-p', 'waitForGoal:=true', '-p', 'goalTimeout:=0.6',
           '-p', f'pathFolder:={WS}/share/local_planner/paths']
    for name in ('way_point', 'path', 'path_map'):
        cmd += ['-r', '/robot_1/' + name + ':=' + PREFIX + name]
    proc = subprocess.Popen(cmd, start_new_session=True)
    try:
        for _ in range(100):
            spin(.1)
            if goal.get_subscription_count() and valid.get_subscription_count() and all(
                    node.count_publishers(PREFIX + name) for name in ('path', 'path_map')):
                break
        else:
            raise RuntimeError('规划话题未就绪，请重新执行 ./build.sh tare')
        # Publishers exist before path loading completes. Only the running
        # executor can answer this parameter request.
        client = node.create_client(GetParameters, PREFIX + 'localPlanner/get_parameters')
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('局部规划器参数服务未发现')
        future = client.call_async(GetParameters.Request(names=['waitForGoal', 'goalTimeout']))
        deadline = time.monotonic() + 30
        while not future.done() and time.monotonic() < deadline:
            spin(.02)
        if not future.done():
            raise RuntimeError('等待路径加载和参数服务响应超时')
        wait, timeout = future.result().values
        assert wait.bool_value and timeout.double_value == .6, '航点保护参数未生效'
        msg = PointStamped()
        msg.header.frame_id = 'robot_1/map'
        msg.point.x = 1.
        msg.header.stamp = node.get_clock().now().to_msg()
        start = time.monotonic()
        goal.publish(msg)
        spin(.85)
        assert sorted((f, n) for f, n, t in clears) == [('robot_1/map', 0), ('robot_1/vehicle', 0)]
        assert all(.5 < t - start < .85 for _, _, t in clears)
        goal.publish(msg)  # Late delivery must not re-arm the planner.
        spin(.75)
        assert len(clears) == 2
        msg.header.stamp = node.get_clock().now().to_msg()
        goal.publish(msg)
        spin(.12)
        valid.publish(Bool(data=False))
        spin(.2)
        assert len(clears) == 4
        assert not any(t.endswith('/cmd_vel') for t, _ in node.get_topic_names_and_types())
        print('超时清空、拒绝过期航点、主动撤销通过')
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('test_goal_timeout')
    try:
        run(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
