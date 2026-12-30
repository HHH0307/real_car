"""Low-rate board telemetry for rosbag2, using Linux counters and optional tegrastats."""
import csv
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time


def read(path):
    try:
        # A nonblocking sysfs sensor may return None (EAGAIN). Avoid the
        # text decoder concatenating that result with buffered bytes.
        return (path.read_bytes() or b'').decode(errors='replace').strip()
    except OSError:
        return ''


def disk_for(folder):
    # Account for activity on the entire recording disk, including other partitions.
    dev = folder.stat().st_dev
    path = Path('/sys/dev/block') / f'{os.major(dev)}:{os.minor(dev)}'
    if not path.exists():
        return None
    path = path.resolve()
    return path.parent if (path / 'partition').exists() else path


def counters():
    cpus = {}
    for line in read(Path('/proc/stat')).splitlines():
        if not line.startswith('cpu'):
            break
        name, *values = line.split()
        if len(values) >= 5:
            # guest and guest_nice are already included in user and nice.
            ticks = list(map(int, values[:8]))
            cpus[name] = (sum(ticks), ticks[3], ticks[4])
    return cpus


def memory():
    values = {}
    for line in read(Path('/proc/meminfo')).splitlines():
        key, _, value = line.partition(':')
        if value.endswith('kB'):
            values[key] = int(value.split()[0])
    if 'MemTotal' in values and 'MemAvailable' in values:
        values['MemUsed'] = values['MemTotal'] - values['MemAvailable']
    if 'SwapTotal' in values and 'SwapFree' in values:
        values['SwapUsed'] = values['SwapTotal'] - values['SwapFree']
    return {key + '_MiB': round(values[key] / 1024, 2) for key in
            ('MemTotal', 'MemAvailable', 'MemUsed', 'SwapUsed', 'Dirty', 'Writeback')
            if key in values}


def rates(previous, current, seconds):
    row = {}
    before, disk_before = previous
    after, disk_after = current
    for name in before.keys() & after.keys():
        total, idle, wait = (b - a for a, b in zip(before[name], after[name]))
        if total > 0 and 0 <= idle <= total:
            wait = max(0, wait)
            row[name + '_pct'] = round(100 * max(0, total - idle - wait) / total, 2)
            if name == 'cpu':
                row['iowait_pct'] = round(100 * wait / total, 2)
    if seconds > 0 and min(len(disk_before), len(disk_after)) >= 10:
        # Linux block counters always use 512-byte sectors, even on 4K drives.
        for field, index in [('read_MiB_s', 2), ('write_MiB_s', 6), ('busy_pct', 9)]:
            delta = disk_after[index] - disk_before[index]
            if delta >= 0:
                divisor = 10 if index == 9 else 2048
                row[field] = round(delta / seconds / divisor, 3)
    return row


class Monitor:
    def __init__(self, bag, interval):
        self.folder = bag / 'performance'
        self.interval = interval
        self.stop = threading.Event()
        self.workers = []
        self.tegra = None
        self.status = {'interval_s': interval, 'samples': 0, 'tegrastats_lines': 0}

    def warn(self, source, error):
        self.status[source + '_error'] = str(error)
        print(f'性能监控提示：{source} {error}，不影响录包。')

    def start(self):
        # rosbag2 requires a nonexistent output path when launched.
        try:
            self.folder.mkdir()
        except OSError as exc:
            self.warn('performance', exc)
            return
        print(f'性能监控 {self.folder}，间隔 {self.interval:g} 秒')
        self.launch(self.sample)
        self.run(self.start_tegra)

    def launch(self, action):
        worker = threading.Thread(target=self.run, args=(action,), daemon=True)
        try:
            worker.start()
            self.workers.append(worker)
        except RuntimeError as exc:
            self.warn(action.__name__, exc)

    def run(self, action):
        try:
            action()
        except Exception as exc:
            # Sensor files and vendor tools vary by board. Never abort rosbag.
            self.warn(action.__name__, exc)

    def sample(self):
        disk = disk_for(self.folder)
        self.status['disk'] = disk.name if disk else None
        if not disk:
            self.warn('disk', '无法解析录包目录对应的块设备，读写速率将留空')
        zones = {p.name + '_' + (read(p / 'type') or 'unknown') + '_C': p / 'temp'
                 for p in sorted(Path('/sys/class/thermal').glob('thermal_zone*'))}
        fields = ['unix_ns', 'elapsed_s', 'interval_s', 'cpu_pct', 'iowait_pct',
                  'MemTotal_MiB', 'MemAvailable_MiB', 'MemUsed_MiB', 'SwapUsed_MiB',
                  'Dirty_MiB', 'Writeback_MiB', 'disk', 'read_MiB_s', 'write_MiB_s',
                  'busy_pct', 'free_GiB', 'max_temp_C', *zones]
        fields.extend(cpu + '_pct' for cpu in counters() if cpu != 'cpu')
        with (self.folder / 'system.csv').open('x', buffering=1) as stream:
            writer = csv.DictWriter(stream, fields, extrasaction='ignore')
            writer.writeheader()
            start = time.monotonic()
            previous = None
            while not self.stop.is_set():
                now = time.monotonic()
                row = dict(unix_ns=time.time_ns(), elapsed_s=round(now - start, 6),
                           disk=self.status['disk'], **memory())
                current = counters(), list(map(int, read(disk / 'stat').split())) if disk else []
                if previous is not None:
                    row['interval_s'] = round(now - last, 6)
                    row.update(rates(previous, current, now - last))
                previous, last = current, now
                row['free_GiB'] = round(shutil.disk_usage(self.folder).free / 2**30, 3)
                for name, path in zones.items():
                    try:
                        row[name] = int(read(path)) / 1000
                    except ValueError:
                        continue
                temps = [row[k] for k in zones if k in row]
                if temps:
                    row['max_temp_C'] = max(temps)
                writer.writerow(row)
                self.status['samples'] += 1
                self.stop.wait(max(0, now + self.interval - time.monotonic()))

    def start_tegra(self):
        # Spawn synchronously so shutdown always knows which process it owns.
        tool = shutil.which('tegrastats')
        path = self.folder / 'tegrastats.log'
        try:
            if not tool:
                raise FileNotFoundError('未安装或不在 PATH 中')
            cmd = [tool, '--interval', str(round(self.interval * 1000))]
            if shutil.which('stdbuf'):
                cmd = ['stdbuf', '-oL', '-eL', *cmd]
            self.tegra = subprocess.Popen(cmd, stdin=subprocess.DEVNULL,
                                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                          text=True, errors='replace', start_new_session=True)
        except OSError as exc:
            self.warn('tegrastats', exc)
            path.write_text(f'{time.time_ns()} tegrastats unavailable: {exc}\n')
            return
        self.launch(self.capture)

    def capture(self):
        with self.tegra.stdout as lines, (self.folder / 'tegrastats.log').open('x', buffering=1) as stream:
            for line in lines:
                print(time.time_ns(), line.rstrip(), file=stream)
                self.status['tegrastats_lines'] += 1
            code = self.tegra.wait()
            if not self.stop.is_set():
                print(time.time_ns(), f'tegrastats exited {code}', file=stream)
                self.warn('tegrastats', f'提前退出（{code}），请查看 tegrastats.log')

    def close(self):
        self.stop.set()
        if self.tegra and self.tegra.poll() is None:
            self.tegra.terminate()
            try:
                self.tegra.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.tegra.kill()
                self.tegra.wait()
        for worker in self.workers:
            worker.join(timeout=2)
        if self.tegra and not self.status['tegrastats_lines'] and 'tegrastats_error' not in self.status:
            self.warn('tegrastats', '未收到输出，请检查录制时长或运行权限')

    def summary(self, info):
        if not self.workers:
            return
        self.status['bag_start_ns'] = (info.get('starting_time') or {}).get('nanoseconds_since_epoch')
        self.status['bag_messages'] = info.get('message_count')
        try:
            with (self.folder / 'summary.json').open('x') as stream:
                json.dump(self.status, stream, ensure_ascii=False, indent=2)
        except OSError as exc:
            self.warn('summary', exc)
