#!/usr/bin/python3
"""只读识别 FDILink 与 WheelTec 数据流，不启动驱动、不写串口。"""
import argparse
import binascii
import fcntl
from functools import reduce
import json
from operator import xor
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import termios
import time
import tty

RATES = {'imu': 921600, 'chassis': 115200}
LABELS = {'imu': 'FDILink IMU', 'chassis': 'WheelTec 底盘',
          'unknown': '数据不足或未知协议', 'conflict': '协议冲突'}
LENGTHS = {0x40: 56, 0x41: 48, 0x42: 72}
MIN_FRAMES = 5


def crc8(data):
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8c if value & 1 else 0)
    return value


def count_frames(data):
    imu = chassis = i = 0
    while i + 8 <= len(data):
        if data[i] == 0xfc:
            size = data[i+2]
            end = i + size + 8
            if (LENGTHS.get(data[i+1]) == size and end <= len(data)
                    and data[end-1] == 0xfd and crc8(data[i:i+4]) == data[i+4]
                    and binascii.crc_hqx(data[i+7:end-1], 0) == int.from_bytes(data[i+5:i+7], 'big')):
                imu += 1
                i = end
                continue
        elif data[i] == 0x7b and i+24 <= len(data) and data[i+23] == 0x7d:
            if reduce(xor, data[i:i+22], 0) == data[i+22]:
                chassis += 1
                i += 24
                continue
        i += 1
    return imu, chassis


def identify(rows):
    if any(r[2] for r in rows) and any(r[3] for r in rows):
        return 'conflict'
    for baud, _, imu, chassis in rows:
        if baud == RATES['imu'] and imu >= MIN_FRAMES:
            return 'imu'
        if baud == RATES['chassis'] and chassis >= MIN_FRAMES:
            return 'chassis'
    return 'unknown'


def sample(fd, baud, seconds):
    attrs = termios.tcgetattr(fd)
    attrs[4] = attrs[5] = getattr(termios, 'B' + str(baud))
    attrs[2] = (attrs[2] & ~(termios.CRTSCTS | termios.CSTOPB)) | termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    time.sleep(.25)
    termios.tcflush(fd, termios.TCIFLUSH)
    data = bytearray()
    deadline = time.monotonic() + seconds
    while (remaining := deadline - time.monotonic()) > 0:
        if not select.select([fd], [], [], remaining)[0]:
            break
        block = os.read(fd, 8192)
        if not block:
            raise ValueError('串口断开')
        data.extend(block)
    return baud, len(data), *count_frames(data)


def read_port(path, rates, seconds):
    if subprocess.run(['fuser', '-s', path], timeout=5).returncode != 1:
        raise ValueError(f'{path} 被占用或无法检查，请先停止驱动')
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        try:
            old = termios.tcgetattr(fd)
            try:
                tty.setraw(fd, termios.TCSANOW)
                return [sample(fd, rate, seconds) for rate in rates]
            finally:
                termios.tcsetattr(fd, termios.TCSANOW, old)
        finally:
            fcntl.ioctl(fd, termios.TIOCNXCL)
    finally:
        os.close(fd)


def probe(name, expected=None, machine=False):
    if not re.fullmatch(r'tty(?:USB|ACM|CH343USB)[0-9]+', name):
        raise ValueError('请指定实际 USB 串口设备名')
    path = '/dev/' + name
    if expected:
        rows = read_port(path, [RATES[expected]], 1.5)
    elif os.geteuid() == 0:
        rows = read_port(path, RATES.values(), 3)
    else:
        # New adapters may not yet be readable by the login user.
        cmd = ['sudo', '/usr/bin/python3', '-I', str(Path(__file__).resolve()), path, '--json']
        rows = json.loads(subprocess.check_output(cmd, text=True))
    role = identify(rows)
    if machine:
        print(json.dumps(rows))
        return role
    for baud, size, imu, chassis in rows:
        print(f'{path} {baud} 波特，{size} 字节，IMU 有效帧 {imu}，底盘有效帧 {chassis}')
    print(f'{path} 识别结果：{LABELS[role]}')
    return role


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='例如 /dev/ttyUSB0')
    parser.add_argument('--json', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        result = probe(args.port.removeprefix('/dev/'), machine=args.json)
        sys.exit(0 if args.json or result in RATES else 1)
    except (OSError, ValueError, termios.error, subprocess.SubprocessError) as exc:
        sys.exit(f'串口检测失败：{exc}')
