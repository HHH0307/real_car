from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from scripts.performance import read
from scripts.telemetry import diagnostics, header_time


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.logs = self.root / 'performance'
        self.start = 1798614361771880581

    def test_legacy_and_tail(self):
        data = diagnostics(self.root, self.start, 5, {'定位': [(2, 1.5), (0, -.1)]})
        self.assertEqual(data['curves']['定位 延迟 ms'][1], [[0, 100], [2, 500]])
        self.assertEqual(data['curves']['定位 头间隔 ms'][1], [[2, 1600]])
        self.assertEqual([t for t, _ in data['events']], [0, 2])

    def test_partial_logs_and_db_path(self):
        self.logs.mkdir()
        csv = self.logs / 'system.csv'
        csv.write_text('unix_ns,cpu_pct,write_MiB_s\n')
        (self.logs / 'tegrastats.log').write_text(
            'bad\n' + ''.join(f'{self.start+t} CPU [off,70%@729,90%@1344] RAM 3456/7620MB tj@46C VDD_IN 7000mW/6000mW\n'
                              for t in (-1, 123456000, 600000000, 1100000000, 4000000000, 6000000000)))
        data = diagnostics(self.root / 'part.db3', self.start, 5, {})
        curves = data['curves']
        self.assertEqual(curves['CPU 均值 %'][1][0], [.123456, 80])
        self.assertEqual(len(curves['RAM MB'][1]), 4)
        self.assertLess(curves['RAM MB'][0], 2.9)
        self.assertNotIn('cpu_pct', curves)
        with csv.open('a') as stream:
            stream.write(f'{self.start},nan,32.1\nwrong,1,2\n')
        curves = diagnostics(self.root, self.start, 5, {})['curves']
        self.assertEqual(curves['write_MiB_s'][1], [[0, 32.1]])
        self.assertNotIn('cpu_pct', curves)

    def test_header(self):
        for order, tag in [('<', 1), ('>', 0)]:
            blob = bytes([0, tag, 0, 0]) + struct.pack(order+'iI', 2, 100)
            self.assertAlmostEqual(header_time(blob, 2_000_000_000), 1e-7)
        self.assertIsNone(header_time(b'', 0))

    def test_unavailable_sensor(self):
        with patch.object(Path, 'read_bytes', return_value=None):
            self.assertEqual(read(self.root), '')
