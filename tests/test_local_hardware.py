"""No actual USB, sudo or network operations."""
from contextlib import ExitStack
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import setup_hardware as hw
from scripts import vehicle
from scripts.serial_probe import identify

# tty, VID:PID, serial, measured bytes / valid frames at each baud.
SAMPLES = {
    'car_1': [('ttyACM0', '1a86:55d4', '0003', 110803, 1804, 10809, 0),
              ('ttyUSB0', '10c4:ea60', '0002', 2602, 0, 1440, 60)],
    'car_2': [('ttyUSB1', '10c4:ea60', '0002', 2704, 0, 1440, 60),
              ('ttyUSB0', '10c4:ea60', '0003', 111042, 1809, 13784, 0)],
}


class LocalHardware(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        stack.enter_context(patch.object(vehicle, 'STATE', self.root / 'vehicle'))
        stack.enter_context(patch.object(hw, 'RULES', self.root / 'test.rules'))
        stack.enter_context(patch.object(hw.os, 'geteuid', return_value=1000))
        self.devices = stack.enter_context(patch.object(hw, 'usb_devices'))
        self.probe = stack.enter_context(patch.object(hw, 'probe'))
        self.install = stack.enter_context(patch.object(hw, 'configure_serial'))
        self.apply = stack.enter_context(patch.object(hw, 'apply', side_effect=AssertionError('unexpected sudo')))
        self.network = stack.enter_context(patch.object(hw, 'network_state', return_value=(
            ['eth0'], {'eth0': [hw.IPv4Interface('192.168.1.103/24')]})))
        self.sample('car_2')

    def sample(self, name):
        entries = SAMPLES[name]
        self.devices.return_value = [(tty, tuple(model.split(':')), sn)
                                     for tty, model, sn, *_ in entries]
        roles = {tty: identify([(921600, a, imu, 0), (115200, b, 0, chassis)])
                 for tty, _, _, a, imu, b, chassis in entries}
        self.probe.side_effect = roles.__getitem__

    def run_setup(self, name, *flags):
        with patch('sys.argv', ['setup_hardware.py', '--vehicle', name, *flags]):
            hw.main()

    def test_first_deploy_and_number_swap(self):
        self.run_setup('2', '--require-imu')
        self.assertEqual(self.probe.call_count, 2)
        rules, found, _ = self.install.call_args.args
        self.assertEqual(found, {'fdilink_ahrs': 'ttyUSB0', 'wheeltec_controller': 'ttyUSB1'})
        self.assertEqual(rules.count('SYMLINK+='), 2)
        path = vehicle.hardware_path('car_2')
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        self.assertNotIn('ttyUSB', path.read_text())
        self.assertEqual(vehicle.read_hardware('car_2')['imu']['baudrate'], 921600)
        self.devices.return_value = [('ttyUSB0', ('10c4', 'ea60'), '0002'),
                                     ('ttyUSB1', ('10c4', 'ea60'), '0003')]
        self.probe.side_effect = {'ttyUSB1': 'imu', 'ttyUSB0': 'chassis'}.__getitem__
        self.run_setup('2')
        self.assertEqual(self.install.call_args.args[1]['fdilink_ahrs'], 'ttyUSB1')

    def test_two_boards_and_new_profile(self):
        for name in SAMPLES:
            self.sample(name)
            self.run_setup(name, '--auto-detect')
            cfg = vehicle.load(name)
            actual = vehicle.startup_ports(cfg)
            for role in ('imu', 'chassis'):
                for key in ('usb_id', 'serial'):
                    self.assertEqual(actual[role][key], cfg[role][key])
        self.network.assert_not_called()
        self.assertNotEqual(vehicle.read_hardware('car_1'), vehicle.read_hardware('car_2'))
        self.assertFalse(vehicle.startup_ports(vehicle.load('car_3')))
        self.run_setup('3', '--auto-detect')
        self.assertEqual(vehicle.startup_ports(vehicle.load('3')), vehicle.read_hardware('car_2'))

    def test_replacement_and_preview(self):
        self.run_setup('2', '--auto-detect')
        old = vehicle.read_hardware('car_2')
        self.devices.return_value[1] = ('ttyUSB0', ('1a86', '7523'), 'different')
        with self.assertRaises(ValueError):
            self.run_setup('2')
        self.run_setup('2', '--auto-detect', '--check')
        self.assertEqual(self.install.call_count, 1)
        self.assertEqual(vehicle.read_hardware('car_2'), old)
        self.run_setup('2', '--auto-detect')
        self.assertEqual(vehicle.startup_ports(vehicle.load('2'))['imu']['serial'], 'different')
        self.assertFalse(vehicle.STATE.exists())

    def test_invalid_devices_never_write(self):
        for roles in (['unknown', 'imu'], ['chassis', 'conflict'], ['imu', 'imu']):
            self.probe.side_effect = roles
            with self.assertRaises(ValueError):
                self.run_setup('2', '--auto-detect')
        self.sample('car_2')
        self.devices.return_value[1] = ('ttyUSB0', ('10c4', 'ea60'), '0002')
        with self.assertRaises(ValueError):
            self.run_setup('2', '--auto-detect')
        self.sample('car_2')
        self.devices.return_value.pop()
        with self.assertRaises(ValueError):
            self.run_setup('2', '--auto-detect')
        self.install.assert_not_called()
        self.assertIsNone(vehicle.read_hardware('car_2'))

    def test_imu_only_and_corrupt_state(self):
        self.devices.return_value.pop(0)
        self.run_setup('2', '--auto-detect')
        self.assertEqual(set(vehicle.startup_ports(vehicle.load('2'))), {'imu'})
        path = vehicle.hardware_path('car_2')
        path.write_text('vehicle: car_1\n')
        with self.assertRaises(ValueError):
            vehicle.startup_ports(vehicle.load('2'))
        self.run_setup('2', '--auto-detect')
        self.assertEqual(vehicle.read_hardware('car_2')['imu']['serial'], '0003')

    def test_install_failure_keeps_old_record_and_restores_rules(self):
        self.run_setup('2', '--auto-detect')
        old = vehicle.read_hardware('car_2')
        old_rules = self.install.call_args.args[0]
        hw.RULES.write_text(old_rules)
        self.devices.return_value[1] = ('ttyUSB0', ('10c4', 'ea60'), 'changed')

        def fail(rules, *args):
            hw.RULES.write_text(rules)
            raise ValueError('别名冲突')

        self.install.side_effect = fail
        self.apply.side_effect = None
        with self.assertRaisesRegex(ValueError, '别名冲突'):
            self.run_setup('2', '--auto-detect')
        self.assertEqual(self.apply.call_args_list[0].kwargs['text'], old_rules)
        self.assertEqual(vehicle.read_hardware('car_2'), old)

    def test_startup_ignores_environment_override_after_registration(self):
        self.run_setup('2', '--auto-detect')
        with patch.dict(hw.os.environ, IMU_SERIAL='0002', CHASSIS_SERIAL='9999'):
            self.assertEqual(vehicle.startup_ports(vehicle.load('2'))['imu']['serial'], '0003')
        self.devices.return_value[0] = ('ttyUSB1', ('10c4', 'ea60'), 'unknown')
        with self.assertRaisesRegex(ValueError, '未登记串口'):
            self.run_setup('2')
        self.assertEqual(self.install.call_count, 1)

    def test_atomic_replacement_error_keeps_previous_file(self):
        self.run_setup('2', '--auto-detect')
        old = vehicle.read_hardware('car_2')
        changed = {'imu': dict(old['imu'], serial='replacement')}
        with patch.object(vehicle.os, 'replace', side_effect=OSError('write failed')):
            with self.assertRaises(OSError):
                vehicle.save_hardware('car_2', changed)
        self.assertEqual(vehicle.read_hardware('car_2'), old)
        self.assertEqual(list((self.root / 'hardware').iterdir()), [vehicle.hardware_path('car_2')])
