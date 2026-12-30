import argparse
import csv
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from scripts.field import monitor_interval
from scripts.performance import Monitor, disk_for, rates


class PerformanceTests(unittest.TestCase):
    def test_delta_units_and_reset(self):
        before = {'cpu': (100, 60, 10), 'cpu0': (50, 25, 5)}
        after = {'cpu': (300, 140, 30), 'cpu0': (150, 85, 15)}
        disk = [0, 0, 4096, 0, 0, 0, 8192, 0, 0, 500]
        data = rates((before, [0]*10), (after, disk), 2)
        self.assertEqual(data, dict(cpu_pct=50, cpu0_pct=30, iowait_pct=10,
                                    read_MiB_s=1, write_MiB_s=2, busy_pct=25))
        self.assertEqual(rates((after, disk), (before, [0]*10), 1), {})
        self.assertEqual(rates((before, []), (after, []), 1)['cpu_pct'], 50)

    def test_interval(self):
        for bad in ('nan', 'inf', '-1', '0.1', '61'):
            with self.assertRaises(argparse.ArgumentTypeError):
                monitor_interval(bad)
        self.assertEqual(monitor_interval('0.25'), .25)

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.bag = Path(tmp.name)

    def test_disk_partition(self):
        device = self.bag / 'nvme0n1' / 'nvme0n1p7'
        device.mkdir(parents=True)
        (device / 'partition').touch()
        with patch('scripts.performance.Path.resolve', return_value=device), \
             patch('scripts.performance.Path.exists', return_value=True):
            self.assertEqual(disk_for(self.bag), device.parent)

    @patch('scripts.performance.shutil.which', return_value=None)
    @patch('scripts.performance.disk_for', return_value=None)
    def test_missing_tools_and_alignment(self, *_):
        monitor = Monitor(self.bag, .2)
        monitor.start()
        try:
            self.wait_for(lambda: monitor.status['samples'] >= 2)
        finally:
            monitor.close()
        stamp = 1798613132249552382
        monitor.summary({'starting_time': {'nanoseconds_since_epoch': stamp}, 'message_count': 51})
        info = json.loads((monitor.folder / 'summary.json').read_text())
        self.assertEqual(info['bag_start_ns'], stamp)
        self.assertIn('tegrastats_error', info)
        with (monitor.folder / 'system.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), info['samples'])
        self.assertGreater(int(rows[1]['unix_ns']), int(rows[0]['unix_ns']))
        self.assertEqual(rows[0]['cpu_pct'], '')
        self.assertEqual(rows[1]['read_MiB_s'], '')
        self.assertFalse(any(w.is_alive() for w in monitor.workers))

    def wait_for(self, condition):
        deadline = time.monotonic() + 4
        while not condition():
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.02)

    def fake_tegra(self, body):
        tool = self.bag / 'tegrastats'
        tool.write_text('#!/usr/bin/python3\nimport sys, time\n' + body)
        tool.chmod(0o755)
        monitor = Monitor(self.bag, .25)
        with patch('scripts.performance.shutil.which',
                   side_effect=lambda cmd: str(tool) if cmd == 'tegrastats' else None):
            monitor.start()
        return monitor

    def test_tegra_shutdown(self):
        m = self.fake_tegra("print(*sys.argv[1:], flush=True)\ntime.sleep(30)")
        try:
            self.wait_for(lambda: m.status['tegrastats_lines'])
        finally:
            m.close()
        self.assertIsNotNone(m.tegra.poll())
        self.assertFalse(any(w.is_alive() for w in m.workers))
        ns, args = (m.folder / 'tegrastats.log').read_text().strip().split(' ', 1)
        self.assertGreater(int(ns), 0)
        self.assertEqual(args, '--interval 250')

    def test_tegra_early_exit(self):
        m = self.fake_tegra("print('permission denied', file=sys.stderr)\nsys.exit(2)")
        try:
            self.wait_for(lambda: 'tegrastats_error' in m.status and m.status['samples'] >= 2)
        finally:
            m.close()
        self.assertIn('permission denied', (m.folder / 'tegrastats.log').read_text())
        self.assertEqual(m.tegra.returncode, 2)
