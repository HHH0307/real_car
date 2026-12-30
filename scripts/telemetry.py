"""Optional board logs and header timing for offline SQLite replay."""
from collections import defaultdict
import csv
import math
import re
import statistics
import struct


def tegra(line):
    values = {}
    for name, pattern in [
        ('RAM MB', r'RAM (\d+)/'), ('Swap MB', r'SWAP (\d+)/'),
        ('GPU %', r'GR3D_FREQ (\d+)%'), ('CPU °C', r'cpu@([\d.]+)C'),
        ('TJ °C', r'tj@([\d.]+)C'), ('输入功率 mW', r'VDD_IN (\d+)mW')]:
        match = re.search(pattern, line)
        if match:
            values[name] = float(match[1])
    cpu = re.search(r'CPU \[([^\]]+)\]', line)
    if cpu:
        loads, clocks = [], []
        for i, item in enumerate(cpu[1].split(',')):
            match = re.search(r'(\d+)%@(\d+)', item)
            if match:
                load, freq = map(int, match.groups())
                values[f'核{i} %'] = load
                loads.append(load)
                clocks.append(freq)
        if loads:
            values.update({'CPU 均值 %': round(statistics.mean(loads), 2),
                           '最忙核 %': max(loads), '最高频率 MHz': max(clocks)})
    return values


def board(folder, start, end):
    root = (folder if folder.is_dir() else folder.parent) / 'performance'
    series = defaultdict(list)
    notes = []
    for name in ('system.csv', 'tegrastats.log'):
        path = root / name
        count = 0
        try:
            with path.open(errors='replace', newline='') as stream:
                rows = csv.DictReader(stream) if name.endswith('.csv') else stream
                for row in rows:
                    try:
                        if isinstance(row, str):
                            stamp, _, line = row.partition(' ')
                            fields = tegra(line)
                        else:
                            stamp = row.pop('unix_ns', None)
                            fields = row
                        t = (int(stamp) - start) / 1e9
                    except (ValueError, TypeError, OverflowError):
                        continue
                    if not 0 <= t <= end:
                        continue
                    valid = False
                    for key, raw in fields.items():
                        if key in (None, 'elapsed_s', 'disk'):
                            continue
                        try:
                            value = float(raw)
                        except (ValueError, TypeError):
                            continue
                        if math.isfinite(value):
                            series[key].append([round(t, 6), value])
                            valid = True
                    count += valid
        except (OSError, csv.Error):
            pass
        notes.append(f'{name} {count} 条')
    if not series.get('iowait_pct'):
        notes.append('无 I/O 等待数据')
    if not series.get('write_MiB_s'):
        notes.append('无写盘速率')
    curves = {}
    for key, rows in series.items():
        rows.sort(key=lambda row: row[0])
        intervals = [b[0]-a[0] for a, b in zip(rows, rows[1:])]
        curves[key] = [3 * statistics.median(intervals) if intervals else 1, rows]
    return curves, notes


def header_time(blob, start):
    # Standard ROS 2 CDR Header is the first field of these message types.
    if len(blob) >= 12 and blob[:2] in (b'\0\0', b'\0\1'):
        sec, ns = struct.unpack_from('<iI' if blob[1] else '>iI', blob, 4)
        return (sec * 10**9 + ns - start) / 1e9


def diagnostics(folder, start, end, streams):
    curves, notes = board(folder, start, end)
    events = []
    for label, rows in streams.items():
        rows.sort()
        ages, gaps, stamps = {}, {}, {}
        previous = None
        for t, stamp in rows:
            # Keep the peak in each quarter second, at its actual receipt time.
            def peak(dest, seconds):
                bucket = int(t * 4)
                value = round(seconds * 1000, 2)
                if bucket not in dest or value > dest[bucket][1]:
                    dest[bucket] = [t, value]
            peak(ages, t - stamp)
            if previous:
                delta = t - previous[0]
                peak(gaps, delta)
                peak(stamps, stamp - previous[1])
                if delta > 1 and label != '局部规划':
                    events.append([previous[0], f'{label} 间断 {delta:.2f}s'])
            previous = t, stamp
        if previous and end - previous[0] > 1 and label != '局部规划':
            events.append([previous[0], f'{label} 停更至包尾 {end-previous[0]:.2f}s'])
        for name, bins in [('延迟', ages), ('接收间隔', gaps), ('头间隔', stamps)]:
            if bins:
                curves[f'{label} {name} ms'] = [1.6 if label == '局部规划' else .65, list(bins.values())]
    return dict(curves=curves, notes=notes, events=sorted(events))
