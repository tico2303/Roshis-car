#!/usr/bin/env python3
"""
Let either the controller or Nav2 drive, never both.

Subscribes to /joy, /cmd_vel_joy (sticks) and /cmd_vel_nav (Nav2). Publishes the
chosen one on /cmd_vel, and "manual" or "auto" on /drive_mode. This must be the
only node publishing /cmd_vel. The rules live in drive_mode.py.
"""
from __future__ import annotations

from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from daro_actuation.drive_mode import DriveMode, DriveModeConfig


class DriveModeNode(Node):

    def __init__(self) -> None:
        super().__init__("drive_mode")
        cfg = DriveModeConfig(
            **{f.name: self.declare_parameter(f.name, f.default).value
               for f in fields(DriveModeConfig)})
        self._mode = DriveMode(cfg)
        self._shown = None

        # Same choice as twist_to_drv: a steady clock on the robot, because the
        # Pi's date jumps when it syncs after boot, and simulated time in Gazebo.
        if self.get_parameter("use_sim_time").value:
            self._clock = self.get_clock()
        else:
            self._clock = Clock(clock_type=ClockType.STEADY_TIME)

        self._pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._mode_pub = self.create_publisher(
            String, "/drive_mode",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            Joy, "/joy", lambda m: self._mode.on_joy(m.buttons, self._now()), 10)
        self.create_subscription(
            Twist, "/cmd_vel_joy",
            lambda m: self._mode.on_manual(m.linear.x, m.angular.z, self._now()), 10)
        self.create_subscription(
            Twist, "/cmd_vel_nav",
            lambda m: self._mode.on_nav(m.linear.x, m.angular.z, self._now()), 10)
        self.create_timer(0.02, self._tick, clock=self._clock)

    def _now(self) -> float:
        return self._clock.now().nanoseconds * 1e-9

    def _tick(self) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = self._mode.step(self._now())
        self._pub.publish(msg)

        state = (self._mode.auto, self._mode.reason)
        if state != self._shown:
            self._shown = state
            name = "auto" if self._mode.auto else "manual"
            self.get_logger().info(f"Drive mode: {name} ({self._mode.reason})")
            self._mode_pub.publish(String(data=name))


def main() -> None:
    rclpy.init()
    node = DriveModeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
