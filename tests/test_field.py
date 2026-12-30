from contextlib import redirect_stdout
from io import StringIO
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock, patch

from scripts import field


class FieldTests(unittest.TestCase):
    def setUp(self):
        self.samples = {}
        for topic in field.topics('robot_3'):
            sample = field.Sample()
            sample.count = 2
            sample.stamps.extend([10, 20])
            sample.last = time.monotonic()
            sample.first = sample.last - 0.1
            sample.frame = 'gyro_link' if topic == '/imu' else 'camera_init'
            sample.child = 'body'
            if topic.startswith('/robot_3/'):
                sample.frame = 'robot_3/map'
            if topic.endswith('/sensor_scan'):
                sample.frame = 'robot_3/sensor_at_scan'
            if topic.endswith('/path'):
                sample.frame = 'robot_3/vehicle'
            self.samples[topic] = sample
        self.node = Mock()
        self.node.get_publishers_info_by_topic.return_value = [SimpleNamespace(node_namespace='/', node_name='ahrs_driver')]
        self.node.get_topic_names_and_types.return_value = []
        self.out = StringIO()

    def report(self, tf=True):
        with redirect_stdout(self.out):
            return field.report('robot_3', self.samples, self.node, lambda a, b: tf)

    def test_onboard_imu_rejected(self):
        self.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_name='wheeltec', node_namespace='/')]
        self.assertEqual(self.report(), 1)
        self.assertIn('外置 /ahrs_driver', self.out.getvalue())

    def test_vehicle_topics(self):
        self.assertIn('/robot_3/preview/path_map', self.samples)
        self.assertFalse(any('cmd_vel' in topic or 'robot_1' in topic for topic in self.samples))
        self.assertEqual(self.report(), 0)

    def test_waiting_for_target(self):
        self.samples['/robot_3/preview/waypoint_valid'].valid = False
        self.samples['/robot_3/preview/way_point'].count = 0
        self.assertEqual(self.report(), 0)
        self.assertIn('当前没有有效航点', self.out.getvalue())

    def test_audit_dropout(self):
        self.samples['/robot_3/preview/graph_audit'].count = 0
        self.assertEqual(self.report(), 1)
        self.assertIn('骨架诊断停更', self.out.getvalue())

    def test_topology_dropout(self):
        self.samples["/robot_3/preview/topology"].count = 0
        self.assertEqual(self.report(), 1)
        self.assertIn("拓扑快照停更", self.out.getvalue())

    def test_nonempty_path_after_withdrawal(self):
        self.assertIn('/robot_3/preview/collision_cloud', self.samples)
        state = self.samples['/robot_3/preview/waypoint_valid']
        state.valid = False
        state.invalid_since = time.monotonic() - 2
        path = self.samples['/robot_3/preview/path_map']
        path.size = 101
        self.assertEqual(self.report(), 1)
        self.assertIn('航点撤销后仍发布非空路径', self.out.getvalue())
        path.size = 0
        self.assertEqual(self.report(), 0)

    def test_validity_dropout(self):
        self.samples['/robot_3/preview/waypoint_valid'].count = 0
        self.assertEqual(self.report(), 1)

    def test_no_path_is_advisory(self):
        self.samples['/robot_3/preview/path_map'].size = 0
        self.assertEqual(self.report(), 0)
        self.assertIn('未形成多点路径', self.out.getvalue())

    def test_mismatch(self):
        self.samples[field.ODOM].stamps = [11, 21]
        self.assertEqual(self.report(), 1)
        self.assertIn('没有可配对', self.out.getvalue())

    def test_missing_tf(self):
        self.assertEqual(self.report(False), 1)

    def test_no_publishers(self):
        self.node.get_publishers_info_by_topic.return_value = []
        self.assertEqual(self.report(), 1)

    @patch('scripts.field.subprocess.Popen')
    @patch('scripts.field.shutil.disk_usage')
    def test_disk_reserve(self, usage, launch):
        usage.return_value.free = field.RESERVE
        with self.assertRaises(SystemExit), redirect_stdout(self.out):
            field.record({'vehicle': {'name': 'car_3'}}, 'robot_3',
                         SimpleNamespace(output=field.ROOT))
        launch.assert_not_called()
