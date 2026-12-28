"""Wheeltec bench guard. Requires a working downstream driver and serial link."""
import math
import os
import secrets
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

INPUT = '/chassis_test/cmd_vel'
CMD_TIMEOUT, ODOM_TIMEOUT, ARM_WINDOW = 0.30, 0.35, 15.0
MAX_V, MAX_W, MAX_CURVATURE = 0.20, 0.10, 0.5
clock = time.monotonic


class Guard(Node):
    def __init__(self):
        super().__init__('wheeltec_guard')
        self.output = '/wheeltec_guard/drive_' + secrets.token_hex(6)
        self.pub = self.create_publisher(Twist, self.output, 1)
        self.create_subscription(Odometry, '/odom', self.feedback, 1)
        self.create_subscription(Twist, INPUT, self.receive, 1)
        self.create_service(Trigger, '/chassis/arm', self.arm)
        self.create_service(Trigger, '/chassis/stop', self.stop)
        self.last_odom = self.last_input = -math.inf
        self.armed = False
        self.lock('启动锁定')
        self.create_timer(0.05, self.tick)

    def lock(self, reason):
        self.armed = False
        self.cmd = Twist()
        self.deadline = -math.inf
        self.pub.publish(self.cmd)
        self.get_logger().warning(reason + '，已锁定并请求零速')

    def feedback(self, msg):
        now = clock()
        if self.armed and now - self.last_odom >= ODOM_TIMEOUT:
            self.lock('里程计超时')
        self.last_odom = now

    def fault(self, now):
        if now - self.last_odom >= ODOM_TIMEOUT or self.count_publishers('/odom') != 1:
            return '里程计超时或来源异常'
        if self.pub.get_subscription_count() != 1 or self.count_publishers(self.output) != 1:
            return '底盘指令通道异常'
        if self.count_publishers(INPUT) > 1:
            return '多个控制源'
        return ''

    def arm(self, req, res):
        now = clock()
        error = self.fault(now)
        if self.armed:
            error = '已经解锁，请勿重复操作'
        elif self.count_publishers(INPUT) or now - self.last_input < 0.5:
            error = '请先关闭所有速度发布程序并等待 0.5 秒'
        if not error:
            self.armed = True
            self.deadline = now + ARM_WINDOW
            self.cmd = Twist()
        res.success = not error
        res.message = error or '已解锁，请在 15 秒内启动唯一控制源'
        self.get_logger().info(res.message)
        return res

    def stop(self, req, res):
        self.lock('手动停车')
        res.success, res.message = True, '已请求零速，请确认车轮停止'
        return res

    def receive(self, msg):
        now = self.last_input = clock()
        if not self.armed:
            return
        if now >= self.deadline:
            return self.lock('指令超时')
        error = self.fault(now)
        if error or self.count_publishers(INPUT) != 1:
            return self.lock(error or '控制源异常')
        v, w = msg.linear.x, msg.angular.z
        if (not math.isfinite(v) or not math.isfinite(w)
                or any((msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y))
                or abs(v) > MAX_V or abs(w) > MAX_W or abs(w) > MAX_CURVATURE * abs(v)):
            return self.lock('非法或越限指令')
        self.cmd = msg
        self.deadline = now + CMD_TIMEOUT

    def tick(self):
        if self.armed:
            now = clock()
            error = self.fault(now)
            if error or now >= self.deadline:
                return self.lock(error or '指令超时')
        self.pub.publish(self.cmd)


def run(driver, port):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    g = Guard()
    done = False

    def finish(*_):
        nonlocal done
        done = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, finish)
    proc = None
    try:
        params = dict(usart_port_name=port, serial_baud_rate=115200,
                      car_mode='senior_akm', robot_frame_id='base_footprint',
                      odom_frame_id='odom_combined', gyro_frame_id='chassis_imu_link')
        args = [str(driver), '--ros-args', '-r', '/cmd_vel:=' + g.output]
        for key, value in params.items():
            args.extend(['-p', f'{key}:={value}'])
        proc = subprocess.Popen(args, start_new_session=True)
        start = clock()
        ready = False
        while not done:
            if proc.poll() is not None:
                raise RuntimeError('驱动已退出，请立即确认硬件停车')
            rclpy.spin_once(g, timeout_sec=0.05)
            if not ready and not g.fault(clock()):
                ready = True
                g.get_logger().info('底盘在线，当前锁定。使用 chassis arm 解锁')
            if not ready and clock() - start > 10:
                raise RuntimeError('未建立唯一底盘连接，请检查串口、供电和重复节点')
    finally:
        try:
            g.lock('退出')
            for _ in range(20):
                g.pub.publish(Twist())
                time.sleep(0.05)
        finally:
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    print('驱动未退出，请立即硬件停车并检查串口', flush=True)
                    proc.kill()
                    proc.wait()
            g.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    run(Path(os.environ['WT_DRIVER']), '/dev/wheeltec_controller')
