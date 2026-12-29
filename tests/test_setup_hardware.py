"""在没有实车设备的机器上测试硬件配置，不执行 sudo。"""
from ipaddress import IPv4Address, IPv4Interface
from unittest import TestCase
from unittest.mock import patch
import subprocess

import setup_hardware as hw


class HardwareTests(TestCase):
    sensor = IPv4Address('192.168.1.200')
    ports = {'fdilink_ahrs': '0003', 'wheeltec_controller': '0002'}

    def plan(self, ips, iface=None, host=None):
        return hw.network_plan(self.sensor, list(ips), ips, iface, host)

    def test_default_and_custom_host(self):
        self.assertEqual(self.plan({'eth0': []}),
                         ('eth0', IPv4Interface('192.168.1.102/24'), True))
        self.assertEqual(self.plan({'eth0': [], 'eth1': []}, 'eth1', '192.168.1.23'),
                         ('eth1', IPv4Interface('192.168.1.23/24'), True))

    def test_keep_existing(self):
        ip = IPv4Interface('192.168.1.27/24')
        self.assertEqual(self.plan({'eth0': [ip], 'eth1': []}), ('eth0', ip, False))
        with self.assertRaises(ValueError):
            self.plan({'eth0': [ip]}, host='192.168.1.28')

    def test_unsafe_address_or_interface(self):
        for addr in ('192.168.1.200', '192.168.1.0', '192.168.1.255', '10.0.0.1'):
            with self.subTest(addr=addr), self.assertRaises(ValueError):
                self.plan({'eth0': []}, host=addr)
        with self.assertRaises(ValueError):
            self.plan({'eth0': [], 'eth1': []})
        with self.assertRaises(ValueError):
            hw.network_plan(self.sensor, ['eth0'], {'eth0': [], 'wlan0':
                            [IPv4Interface('192.168.1.5/24')]}, 'eth0', None)
        with self.assertRaises(ValueError):
            hw.network_plan(self.sensor, [], {'eth0': []}, 'eth0', None)

    @patch.dict(hw.os.environ, {'SSH_CONNECTION': '10.0.0.1 50000 10.0.0.2 22'})
    @patch.object(hw, 'ip_rows')
    def test_exclude_default_ssh_and_disconnected(self, ip_rows):
        rows = [dict(ifname=dev, link_type='ether', flags=['LOWER_UP'])
                for dev in ['eth0', 'eth1', 'eth2', 'eth3']]
        rows[-1]['flags'] = []
        ip_rows.side_effect = [[{'dev': 'eth0'}], [{'dev': 'eth1'}], [{'dev': 'eth2'}], rows]
        with patch.object(hw.Path, 'exists', lambda p: p.name == 'device'):
            self.assertEqual(hw.network_state()[0], [])

    def test_usb_matching_and_modes(self):
        devices = [('ttyACM1', ('1a86', '55d4'), '0003'), ('ttyUSB1', ('10c4', 'ea60'), '0002'),
                   ('ttyUSB0', ('1a86', '7523'), '')]
        rules, found = hw.serial_plan(self.ports, devices, 1000)
        self.assertEqual(found, {'fdilink_ahrs': 'ttyACM1', 'wheeltec_controller': 'ttyUSB1'})
        for line in rules.splitlines()[1:]:
            self.assertIn('OWNER:="1000", GROUP:="dialout", MODE:="0660"', line)
            self.assertIn('ATTRS{serial}==', line)
        with self.assertRaises(ValueError):
            hw.serial_plan(self.ports, devices + [devices[0]], 1000)

    def test_reject_ambiguous_and_unsafe_serials(self):
        for sn in ('0002', '', '*', 'x"\nRUN+="bad'):
            with self.assertRaises(ValueError):
                hw.serial_plan(dict(self.ports, fdilink_ahrs=sn), [], 1000)

    @patch.object(hw, 'read', return_value='')
    @patch.object(hw, 'apply')
    def test_activation_failure_removes_only_new_profile(self, apply, read):
        apply.side_effect = [None, subprocess.CalledProcessError(1, 'nmcli'), None]
        with self.assertRaises(subprocess.CalledProcessError):
            hw.configure_network('eth0', IPv4Interface('192.168.1.102/24'))
        first, _, last = apply.call_args_list
        self.assertIn('ipv4.never-default', first.args)
        profile = first.args[first.args.index('connection.uuid') + 1]
        self.assertEqual(last.args, ('nmcli', 'connection', 'delete', 'uuid', profile))

    def test_car2_unverified_adapter_does_not_claim_imu(self):
        rules, found = hw.serial_plan(self.ports, [('ttyUSB0', ('10c4', 'ea60'), '0003')], 1000)
        self.assertEqual(found, {})
        self.assertEqual(rules.count('SYMLINK+='), 2)
        self.assertNotIn('10c4', next(line for line in rules.splitlines() if 'fdilink_ahrs' in line))

    def test_same_serial_distinct_models(self):
        devices = [('ttyACM0', ('1a86', '55d4'), '0003'), ('ttyUSB0', ('10c4', 'ea60'), '0003')]
        models = dict(fdilink_ahrs='1a86:55d4', wheeltec_controller='10c4:ea60')
        _, found = hw.serial_plan(dict.fromkeys(models, '0003'), devices, 1000, models)
        self.assertEqual(found, dict(fdilink_ahrs='ttyACM0', wheeltec_controller='ttyUSB0'))
