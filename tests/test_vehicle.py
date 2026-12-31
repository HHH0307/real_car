import os
from pathlib import Path
import tempfile
from unittest import TestCase
from unittest.mock import patch

import yaml

from scripts import start_car, vehicle


class ProfileTests(TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        state = patch.object(vehicle, 'STATE', self.root / 'config/vehicle')
        state.start()
        self.addCleanup(state.stop)

    def test_default_saved_and_temporary(self):
        self.assertEqual(vehicle.load()['vehicle']['name'], 'car_1')
        vehicle.remember('2')
        self.assertEqual(vehicle.load()['vehicle']['name'], 'car_2')
        for arg in ['3', 'car3', 'car_3']:
            self.assertEqual(vehicle.load(arg)['vehicle']['robot_id'], 3)
        self.assertEqual(vehicle.load()['vehicle']['name'], 'car_2')

    def test_unknown_or_invalid_never_falls_back(self):
        for bad in ('../car_1', '0', 'car_0', '', 'car_999999'):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                vehicle.load(bad)
        vehicle.STATE.parent.mkdir()
        vehicle.STATE.write_text('missing')
        with self.assertRaises(ValueError):
            vehicle.load()

    def test_addresses_and_runtime_params(self):
        for n in (1, 2, 3):
            cfg = vehicle.load(str(n))
            self.assertEqual(cfg['lidar']['host_ip'], f'192.168.1.{101+n}')
            cfg['lidar']['msop_port'] = 3000 + n
            target = self.root / 'params.yaml'
            start_car.write_lidar_params(cfg, target)
            params = yaml.safe_load(target.read_text())['/cx/lslidar_driver_node']['ros__parameters']
            self.assertEqual(params['device_ip'], f'192.168.1.{199+n}')
            self.assertEqual(params['msop_port'], 3000 + n)
            self.assertEqual(params['difop_port'], 2369)
            self.assertEqual(params['frame_id'], 'laser_link')

    def test_invalid_fields(self):
        for section, key, value in [('vehicle', 'robot_id', 2), ('vehicle', 'ros_domain_id', -1),
                                    ('lidar', 'host_ip', '192.168.1.200'),
                                    ('lidar', 'msop_port', 2369), ('imu', 'serial', 3),
                                    ('fastlio', 'config', '../bad.yaml')]:
            cfg = vehicle.load('1')
            cfg[section][key] = value
            (self.root / 'car_1.yaml').write_text(yaml.safe_dump(cfg))
            with self.subTest(key=key), patch.object(vehicle, 'PROFILES', self.root), self.assertRaises(ValueError):
                vehicle.load('1')

    def test_start_inherits_saved_profile(self):
        vehicle.remember('car_2')

        def inspect(commands):
            self.assertEqual(os.environ['ROS_DOMAIN_ID'], '2')
            self.assertEqual(os.environ['REAL_CAR_FASTLIO_CONFIG'], 'c16_n100_25cm_car_2.yaml')
            self.assertIn('192.168.1.201', Path(os.environ['REAL_CAR_LIDAR_PARAMS']).read_text())
            self.assertNotIn('底盘（锁定）', dict(commands))
            return 0

        with patch.dict(os.environ, ROS_DOMAIN_ID='42'), patch('sys.argv', ['start.sh']), \
                patch.object(start_car, 'ROOT', self.root), patch.object(start_car, 'check'), \
                patch.object(start_car, 'supervise', inspect), \
                patch.object(start_car, 'write_lidar_params', self.write_params):
            self.assertEqual(start_car.main(), 0)

    @staticmethod
    def write_params(cfg, path):
        path.write_text(cfg['lidar']['device_ip'])
