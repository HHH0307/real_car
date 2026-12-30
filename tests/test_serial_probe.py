import os
import pty
import select
import subprocess
import termios
import threading
from unittest import TestCase
from unittest.mock import patch

import setup_hardware as hw
from scripts import serial_probe as sp
from scripts.vehicle import load

# car_2 实测的一帧 FDILink AHRS 数据。
AHRS = bytes.fromhex('FC 41 30 45 AD DC 82 E0 64 1C 38 F0 BE 64 3A 80 DA 66 B9 E8 E1 1B BD 3F '
                     '16 2E BD 43 67 1C 40 C8 27 AF 3E 46 90 5C 3C 60 F2 CD BC 6A 71 70 3F '
                     'C3 4A 1A 0B 00 00 00 00 FD')
BOARD = bytes([0x7b, 1]) + bytes(20) + bytes([0x7a, 0x7d])
DEVICES = [('ttyUSB1', ('10c4', 'ea60'), '0002'), ('ttyUSB0', ('10c4', 'ea60'), '0003')]


class Probes(TestCase):
    def test_resync_crc_bcc_and_truncation(self):
        for frame in (AHRS, BOARD):
            for i in range(len(frame)):
                damaged = bytearray(frame)
                damaged[i] ^= 1
                self.assertEqual(sp.count_frames(damaged), (0, 0))
        self.assertEqual(sp.count_frames(AHRS[10:] + AHRS*5 + BOARD*7 + AHRS[:-1]), (5, 7))

    def test_evidence(self):
        self.assertEqual(sp.identify([(921600, 110978, 1808, 0), (115200, 13807, 0, 0)]), 'imu')
        self.assertEqual(sp.identify([(115200, 120, 0, 5)]), 'chassis')
        self.assertEqual(sp.identify([(921600, 400, 6, 0), (115200, 24, 0, 1)]), 'conflict')
        for row in [(921600, 224, 4, 0), (115200, 300, 5, 0), (115200, 0, 0, 0)]:
            self.assertEqual(sp.identify([row]), 'unknown')

    def test_busy_before_open(self):
        with patch.object(subprocess, 'run') as run, patch.object(os, 'open') as op:
            run.return_value.returncode = 0
            with self.assertRaises(ValueError):
                sp.read_port('/dev/ttyUSB0', [115200], 1)
            op.assert_not_called()

    def test_pty_receive_restore_and_no_output(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        before = termios.tcgetattr(slave)
        # Keep a slave handle solely to inspect settings after the probe.
        with patch.object(subprocess, 'run') as run:
            run.return_value.returncode = 1
            timer = threading.Timer(.35, os.write, (master, AHRS*6))
            timer.start()
            try:
                rows = sp.read_port(os.ttyname(slave), [921600], .4)
            finally:
                timer.join()
            self.assertEqual(sp.identify(rows), 'imu')
            self.assertEqual(termios.tcgetattr(slave), before)
            self.assertFalse(select.select([master], [], [], 0)[0])
            with patch.object(sp, 'sample', side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                sp.read_port(os.ttyname(slave), [115200], 1)
            self.assertEqual(termios.tcgetattr(slave), before)

    def test_car2_swapped_tty_numbers_and_fail_closed(self):
        cfg = load('car_2')
        serials = {k: cfg[v]['serial'] for k, v in hw.ROLES.items()}
        models = {k: cfg[v]['usb_id'] for k, v in hw.ROLES.items()}
        devices = [(f'ttyUSB{i}', pair, sn) for i, (_, pair, sn) in enumerate(DEVICES)]
        rules, found = hw.serial_plan(serials, devices, 1000, models)
        self.assertEqual(found, dict(fdilink_ahrs='ttyUSB1', wheeltec_controller='ttyUSB0'))
        self.assertEqual(rules.count('SYMLINK+='), 2)
        with patch.object(hw, 'usb_devices', return_value=devices), patch.object(hw, 'probe') as probe:
            probe.side_effect = ['imu', 'chassis']
            hw.verify_serial(found, devices)
            for result in ('chassis', 'unknown', 'conflict'):
                probe.side_effect = [result]
                with self.assertRaises(ValueError):
                    hw.verify_serial(found, devices)
            probe.side_effect = ['imu', 'chassis']
            with self.assertRaises(ValueError):
                hw.verify_serial(found, DEVICES)
        rules, _ = hw.serial_plan(serials, DEVICES[1:], 1000, models)
        self.assertNotIn('wheeltec_controller', rules)

    def test_detection_never_applies_rules(self):
        with patch.object(hw, 'usb_devices', return_value=DEVICES), patch.object(hw, 'apply') as apply, \
                patch.object(hw, 'probe', side_effect=['chassis', 'imu']), \
                patch('sys.argv', ['setup_hardware.py', '--detect-serial']):
            hw.main()
            apply.assert_not_called()

    def test_wrong_protocol_before_system_changes(self):
        with patch.object(hw, 'usb_devices', return_value=DEVICES), patch.object(hw, 'apply') as apply, \
                patch.object(hw.os, 'geteuid', return_value=1000), \
                patch.object(hw, 'probe', return_value='chassis'), \
                patch('sys.argv', ['setup_hardware.py', '--vehicle', 'car_2', '--require-imu']):
            with self.assertRaisesRegex(ValueError, '拒绝绑定'):
                hw.main()
            apply.assert_not_called()
