"""ROS 2 Humble. LSLidar C16 at 20 Hz, end-stamped XYZIRT, time in seconds."""
import struct
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

class Adapter(Node):
    def __init__(self):
        super().__init__('c16_time_adapter')
        self.end = None
        self.sent = self.dropped = 0
        self.last_callback = None
        # FAST-LIO2 subscribes with SensorDataQoS. Avoid waiting for reliable
        # acknowledgements from a slow auxiliary subscriber such as rosbag.
        self.pub = self.create_publisher(PointCloud2, '/fastlio/points', qos_profile_sensor_data)
        self.sub = self.create_subscription(PointCloud2, '/cx/lslidar_point_cloud',
                                            self.receive, qos_profile_sensor_data)
        self.get_logger().info('Waiting for C16 20 Hz. First frame establishes the boundary.')

    def reject(self, reason):
        self.dropped += 1
        if self.dropped <= 5 or self.dropped % 20 == 0:
            self.get_logger().warning(f'skipped={self.dropped} {reason}')

    def receive(self, msg):
        stamp = msg.header.stamp
        end = stamp.sec * 1000000000 + stamp.nanosec
        arrival = time.monotonic()
        start = self.end
        if start is not None and self.last_callback is not None:
            gap = arrival - self.last_callback
            if gap > 0.2 or end - start > 200_000_000:
                self.get_logger().warning(
                    f'C16 callback gap={gap:.3f}s stamp gap={(end-start)/1e9:.3f}s '
                    f'sent={self.sent} skipped={self.dropped}')
        self.last_callback = arrival
        if end <= 0 or (start is not None and end <= start):
            self.end = None
            self.reject('invalid or non-increasing time, resetting boundary')
            return
        self.end = end
        if start is None:
            return
        dt = (end - start) / 1e9
        if not 0.04 <= dt <= 0.06:
            self.reject(f'boundary interval {dt*1000:.3f} ms')
            return
        fields = {f.name: f for f in msg.fields}
        required = dict.fromkeys(('x','y','z','intensity','time'), PointField.FLOAT32)
        required['ring'] = PointField.UINT16
        if (msg.height != 1 or msg.width < 2 or msg.is_bigendian or
                msg.row_step < msg.width * msg.point_step or len(msg.data) < msg.row_step or
                any(k not in fields or fields[k].datatype != t or fields[k].count != 1
                    or fields[k].offset + (2 if k == 'ring' else 4) > msg.point_step
                    for k,t in required.items())):
            self.reject('unexpected XYZIRT layout')
            return
        offset = fields['time'].offset
        first = struct.unpack_from('<f', msg.data, offset)[0]
        last = struct.unpack_from('<f', msg.data, offset + (msg.width-1)*msg.point_step)[0]
        # C16 stamps the sweep boundary, but range/angle filtering can
        # remove its trailing returns. Allow up to 20% missing at the end
        # (10 ms at 20 Hz), retaining the original 5 ms overrun limit.
        # Require broad coverage for newly admitted short-tail scans.
        valid_tail = abs(last - dt) <= 0.005 or (
            0.8 * dt <= last < dt and last - first >= 0.75 * dt)
        if not (0 <= first < last and valid_tail):
            self.reject(f'point times {first:.6f}..{last:.6f} s, interval {dt:.6f} s')
            return
        stamp.sec, stamp.nanosec = divmod(start, 1000000000)
        before = time.monotonic()
        self.pub.publish(msg)
        elapsed = time.monotonic() - before
        if elapsed > 0.1:
            self.get_logger().warning(f'/fastlio/points publish took {elapsed:.3f}s')
        self.sent += 1
        if self.sent == 1 or self.sent % 100 == 0:
            self.get_logger().info(f'sent={self.sent} skipped={self.dropped} '
                                   f'shift={dt*1000:.3f} ms last={last*1000:.3f} ms')

if __name__ == '__main__':
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
