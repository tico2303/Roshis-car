#!/usr/bin/env python3
"""
Connect a Bluetooth game controller to DARO. Run on the Pi, no sudo needed:

    python3 ~/Code/Roshis-car/pi/tools/pair_controller.py

Works for a new controller or one that was paired before, and only reports
success once Linux has created a joystick. Keep the car on its stand: the left
stick drives as soon as the controller connects.
"""
import re
import subprocess
import sys
import threading
import time

TIME_LIMIT_S = 300
GAMEPAD_NAME = re.compile(r"xbox|gamepad|controller|8bitdo", re.I)
CONTROL_CODES = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|[\x01\x02\r]")


def say(text):
    print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)


class Bluetooth:
    """One bluetoothctl session; the pairing agent and scan live as long as it does."""

    def __init__(self):
        self.lines = []
        self.proc = subprocess.Popen(
            ["bluetoothctl", "--agent", "NoInputNoOutput"], text=True, bufsize=1,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        threading.Thread(target=self._read, daemon=True).start()
        time.sleep(1)
        for command in ("default-agent", "pairable on", "scan on"):
            self.send(command)

    def _read(self):
        for line in self.proc.stdout:
            self.lines.append(CONTROL_CODES.sub("", line).strip())

    def send(self, command):
        self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()

    def ask(self, command, answer, timeout_s):
        start = len(self.lines)
        self.send(command)
        end = time.time() + timeout_s
        while time.time() < end:
            for line in self.lines[start:]:
                if re.search(answer, line):
                    return line
            time.sleep(0.05)
        return "no answer"

    def close(self):
        for command in ("scan off", "pairable off", "quit"):
            self.send(command)
        try:
            self.proc.wait(3)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def query(*args):
    try:
        return subprocess.run(["bluetoothctl", *args], capture_output=True,
                              text=True, timeout=5).stdout
    except subprocess.TimeoutExpired:
        return ""


def gamepads():
    """{address: info text} for every game controller Bluetooth knows or sees."""
    found = {}
    for address, name in re.findall(r"^Device (\S+) (.*)$", query("devices"), re.M):
        if GAMEPAD_NAME.search(name):
            found[address] = query("info", address)
    return found


def has_joystick(address):
    with open("/proc/bus/input/devices") as devices:
        return f"uniq={address}".lower() in devices.read().lower()


def wait_for_joystick(address, timeout_s=6):
    end = time.time() + timeout_s
    while time.time() < end:
        if has_joystick(address):
            return True
        time.sleep(0.2)
    return False


def pair(bluetooth, address):
    say(f"Pairing {address} ...")
    result = bluetooth.ask(
        f"pair {address}", "Pairing successful|Failed to pair|not available", 25)
    if "successful" not in result:
        say(f"  {result}")
        return
    bluetooth.ask(f"trust {address}", "trust succeeded|not available", 5)
    bluetooth.ask(f"connect {address}",
                  "Connection successful|Failed to connect|not available", 12)


def forget(bluetooth, address):
    bluetooth.ask(f"remove {address}", "removed|not available", 5)


def run(bluetooth):
    unusable = {}          # address -> times it connected without a joystick
    unreachable = {}       # address -> failed connects while it was visible
    end = time.time() + TIME_LIMIT_S
    while time.time() < end:
        for address, info in gamepads().items():
            paired = "Paired: yes" in info
            if "Connected: yes" in info and paired:
                if wait_for_joystick(address):
                    return address
                # Connected, but the driver refused it: usually bad saved data.
                unusable[address] = unusable.get(address, 0) + 1
                bluetooth.ask(f"disconnect {address}", "disconnected|Failed", 8)
                if unusable[address] == 1:
                    say("Connected, but no joystick appeared. PRESS THE XBOX BUTTON again.")
                else:
                    forget(bluetooth, address)
                    say("Still no joystick, so I cleared the pairing. "
                        "HOLD THE PAIR BUTTON until the light blinks fast.")
            elif "RSSI" in info and not paired:
                pair(bluetooth, address)
            elif "RSSI" in info:
                # Visible but not connecting: it no longer accepts the old pairing.
                bluetooth.ask(f"connect {address}",
                              "Connection successful|Failed to connect|not available", 10)
                if "Connected: yes" not in query("info", address):
                    unreachable[address] = unreachable.get(address, 0) + 1
                    if unreachable[address] >= 2:
                        say("The old pairing no longer works, so I'm replacing it.")
                        forget(bluetooth, address)
                        unreachable[address] = 0
        time.sleep(1)
    return None


def main():
    say("Used it with DARO before? Press the Xbox button.")
    say("New, or the light keeps blinking? Hold the small pair button until it blinks fast.")
    bluetooth = Bluetooth()
    try:
        address = run(bluetooth)
    except KeyboardInterrupt:
        address = None
    finally:
        bluetooth.close()
    if address is None:
        say("No working controller. Check its batteries, unplug any nearby Xbox, and try again.")
        return 1
    say(f"READY: {address} is connected and working. The left stick drives.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
