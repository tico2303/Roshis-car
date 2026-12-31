#!/usr/bin/env python3
"""
Stand-in for the ESP32 and motors in Gazebo.

Takes the same drv2 commands as the firmware on /esp32/tx_json, turns them into
wheel torque in Gazebo, and reports encoder counts on /esp32/rx_json/enc in the
firmware's format. Motor and encoder wiring directions are copied from the real
robot, so a wrong sign in the settings shows up here too.
"""
from __future__ import annotations

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

TICKS_PER_RAD = 660 / (2 * math.pi)
COMMAND_TIMEOUT_S = 0.25          # firmware DriveBase::update
MOTOR_PERIOD_S = 0.02             # firmware drive loop
ENCODER_PERIOD_S = 0.1            # firmware telemetry

# As measured on the car: (left, right)
MOTOR_SIGN = (-1, -1)             # positive duty rolls the wheel backward
ENCODER_SIGN = (-1, 1)            # raw count direction when rolling forward

# Motor model. With the joint damping and friction in daro.sdf this gives about
# 9 rad/s after 2 s at 30% power with the wheels off the ground.
TORQUE_AT_FULL_DUTY = 0.25        # N·m, estimate
BREAKAWAY_DUTY = 0.28             # a stopped wheel needs this much to start
STOPPED_RAD_S = 0.1


class SimEsp32Node(Node):

    def __init__(self) -> None:
        super().__init__("sim_esp32")
        self._duty = (0.0, 0.0)
        self._duty_time = float("-inf")
        self._angle = [0.0, 0.0]
        self._speed = [0.0, 0.0]
        self._last_ticks = [0, 0]
        self._have_wheels = False
        self._seq = 0

        self.create_subscription(String, "/esp32/tx_json", self._on_command, 10)
        self.create_subscription(JointState, "/sim/joint_states",
                                 self._on_joints, qos_profile_sensor_data)
        self._torque_pubs = [
            self.create_publisher(Float64, f"/sim/{side}_motor_torque", 10)
            for side in ("left", "right")]
        self._enc_pub = self.create_publisher(String, "/esp32/rx_json/enc", 10)
        self.create_timer(MOTOR_PERIOD_S, self._drive_motors)
        self.create_timer(ENCODER_PERIOD_S, self._send_encoders)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_command(self, msg: String) -> None:
        command = json.loads(msg.data)
        if command.get("type") == "drv2":
            self._duty = tuple(
                max(-1.0, min(1.0, float(command.get(side, 0.0))))
                for side in ("left", "right"))
            self._duty_time = self._now()

    def _on_joints(self, msg: JointState) -> None:
        for i, name in enumerate(("left_wheel_joint", "right_wheel_joint")):
            if name in msg.name:
                index = msg.name.index(name)
                self._angle[i] = msg.position[index]
                self._speed[i] = msg.velocity[index]
                self._have_wheels = True

    def _drive_motors(self) -> None:
        live = self._now() - self._duty_time <= COMMAND_TIMEOUT_S
        for i, pub in enumerate(self._torque_pubs):
            duty = self._duty[i] * MOTOR_SIGN[i] if live else 0.0
            if abs(self._speed[i]) < STOPPED_RAD_S and abs(duty) < BREAKAWAY_DUTY:
                duty = 0.0
            pub.publish(Float64(data=duty * TORQUE_AT_FULL_DUTY))

    def _send_encoders(self) -> None:
        if not self._have_wheels:
            return
        message = {"type": "enc", "seq": self._seq,
                   "t_ms": int(self._now() * 1000)}
        for i, side in enumerate(("left", "right")):
            total = ENCODER_SIGN[i] * math.floor(self._angle[i] * TICKS_PER_RAD)
            message[side] = {
                "dt": total - self._last_ticks[i], "tot": total,
                "rad_s": round(ENCODER_SIGN[i] * self._speed[i], 2)}
            self._last_ticks[i] = total
        self._seq += 1
        self._enc_pub.publish(String(data=json.dumps(message)))


def main() -> None:
    rclpy.init()
    node = SimEsp32Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
