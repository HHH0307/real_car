"""Exercise the ROS callback without starting discovery or hardware."""
import struct
import unittest
from unittest.mock import Mock

try:
    import rclpy
except ModuleNotFoundError:
    raise unittest.SkipTest('source ROS 2 Humble to test the C16 adapter')

from sensor_msgs.msg import PointCloud2, PointField
from fast_lio2_ws.c16_time_adapter import Adapter


class C16TimingTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock(end=None, last_callback=None, sent=0, dropped=0)
        self.ns = 1_000_000_000
        self.send()
        self.node.pub.publish.assert_not_called()

    def send(self, first=0.001, last=0.049, step=50_000_000):
        self.ns += step
        msg = PointCloud2(height=1, width=2, point_step=24, row_step=48)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.ns, 10**9)
        for i, name in enumerate(('x', 'y', 'z', 'intensity', 'time', 'ring')):
            kind = PointField.UINT16 if name == 'ring' else PointField.FLOAT32
            msg.fields.append(PointField(name=name, offset=i * 4, datatype=kind, count=1))
        msg.data = struct.pack('<16xf4x16xf4x', first, last)
        original = bytes(msg.data)
        Adapter.receive(self.node, msg)
        self.assertEqual(bytes(msg.data), original)
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def test_car2_filtered_returns_keep_sweep_boundaries(self):
        for _ in range(17):
            stamp = self.send(first=0.00066, last=0.04279)
            self.assertEqual(stamp, self.ns - 50_000_000)
        self.assertEqual(self.node.sent, 17)
        self.node.reject.assert_not_called()

    def test_invalid_times_and_short_coverage(self):
        for first, last in [(0., .039), (.012, .043), (.001, .056),
                            (-.001, .049), (.044, .043), (0., float('nan'))]:
            self.send(first, last)
        self.node.pub.publish.assert_not_called()
        self.assertEqual(self.node.reject.call_count, 6)

    def test_real_outage_is_not_filled(self):
        before = self.send()
        self.send(step=1_000_000_000)
        self.node.reject.assert_called_once()
        after = self.send()
        self.assertEqual(after - before, 1_050_000_000)
        self.assertEqual(self.node.sent, 2)
