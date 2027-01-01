"""Run the real bridge against a stand-in USB chip that can come up at the wrong speed."""
import errno
import json
import os
import pty
import subprocess
import sys
import threading
import time
import tty

import pytest

pytest.importorskip('serial')
rclpy = pytest.importorskip('rclpy')

from daro_ndjson_bridge.ndjson_bridge_node import (  # noqa: E402
    _cobs_decode, _cobs_encode, _crc16)
from std_msgs.msg import String  # noqa: E402

WRONG_SPEED = 300000  # measured on the car: 289000-316000 instead of 115200


def frame(obj):
    """Encode a message the way the ESP32 does."""
    text = json.dumps(obj, separators=(',', ':')).encode()
    return _cobs_encode(text + b'\t%04x' % _crc16(text))


def misread(data, sent=115200, read=WRONG_SPEED):
    """Return the bytes a receiver sees when it samples the line at the wrong speed."""
    line = [b for c in data for b in [0] + [c >> i & 1 for i in range(8)] + [1]]
    step, out, t, last = sent / read, [], 0.0, 1
    while True:
        k = int(t + 1e-9)
        if last == 0:  # bad stop bit: the chip waits for the line to go idle
            while k < len(line) and line[k] == 0:
                k += 1
            t = float(k)
        while k < len(line) and line[k] == 1:
            k += 1
            t = float(k)
        if k >= len(line) or t + 10 * step >= len(line):
            return bytes(out)
        out.append(sum(line[int(t + (1.5 + i) * step)] << i for i in range(8)))
        last = line[int(t + 9.5 * step)]
        t += 9.5 * step


class Chip:
    """A pseudo serial port that takes the next speed from a list each time it is opened."""

    def __init__(self, speeds, silent=False):
        """Prepare the port; 'speeds' holds True for a good opening and False for a bad one."""
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.path = os.ttyname(slave)
        os.close(slave)
        os.set_blocking(self.master, False)
        self.speeds, self.silent = list(speeds), silent
        self.opens, self.received, self.running = 0, [], True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        """Send telemetry 19 times a second and decode what the bridge writes."""
        is_open, good, buf, seq, due = False, True, b'', 0, 0.0
        while self.running:
            time.sleep(0.005)
            try:
                buf += os.read(self.master, 4096)
            except OSError as e:
                if e.errno == errno.EIO:
                    is_open = False
                    continue
            if not is_open:
                is_open, buf = True, b''
                good = self.speeds[min(self.opens, len(self.speeds) - 1)]
                self.opens += 1
            while b'\0' in buf:
                raw, buf = buf.split(b'\0', 1)
                if good and raw:
                    text = _cobs_decode(raw).rsplit(b'\t', 1)[0]
                    self.received.append((time.time(), json.loads(text)))
            if time.time() >= due and not self.silent:
                due, seq = time.time() + 1 / 19, seq + 1
                data = frame({'type': 'enc', 'seq': seq, 'pad': 'x' * 110})
                try:
                    os.write(self.master, data if good else misread(data))
                except OSError:
                    pass


def drive(chip, seconds, domain):
    """Run the bridge for a while with drive commands at 50 Hz; return messages and its log."""
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    bridge = subprocess.Popen(
        [sys.executable, '-m', 'daro_ndjson_bridge.ndjson_bridge_node', '--ros-args',
         '-p', f'port:={chip.path}', '-p', 'baud:=115200'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('chip_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    got = []
    node.create_subscription(
        String, '/esp32/rx_json/all', lambda m: got.append((time.time(), json.loads(m.data))), 50)
    commands = node.create_publisher(String, '/esp32/tx_json', 50)
    node.create_timer(0.02, lambda: commands.publish(
        String(data=json.dumps({'type': 'drv2', 'left': 0.0, 'right': 0.0, 'sent': time.time()}))))
    end = time.time() + seconds
    while time.time() < end:
        executor.spin_once(timeout_sec=0.1)
    bridge.terminate()
    log = bridge.communicate(timeout=10)[0]
    node.destroy_node()
    rclpy.shutdown(context=context)
    chip.running = False
    chip.thread.join(2)
    return got, log


def test_recovers_from_a_wrong_speed():
    chip = Chip([False, False, True])
    got, log = drive(chip, 14, 71)
    assert chip.opens == 3, log
    assert len(got) > 50, log
    assert 'readable again after 2' in log
    # Nothing queued during the outage may reach the motors late.
    assert chip.received
    assert max(t - c['sent'] for t, c in chip.received) < 0.5


def test_healthy_link_is_never_reopened():
    chip = Chip([True])
    got, log = drive(chip, 8, 72)
    assert chip.opens == 1, log
    assert len(got) > 80, log


def test_silent_esp32_is_not_reopened():
    chip = Chip([True], silent=True)
    got, log = drive(chip, 8, 73)
    assert chip.opens == 1, log
    assert got == []
