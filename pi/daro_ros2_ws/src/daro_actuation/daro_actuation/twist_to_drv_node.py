#!/usr/bin/env python3
"""
Drive the wheels at the speeds requested on /cmd_vel.

Subscribes to /cmd_vel (geometry_msgs/Twist, real units: m/s and rad/s) and
/wheel/joint_states (encoder feedback), and publishes motor power as NDJSON on
/esp32/tx_json:
  {"type":"drv2","left":<float -1..1>,"right":<float -1..1>}

The control maths lives in wheel_speed_control.py. The motors are stopped when
commands stop arriving, encoder data stops arriving, or a wheel faults.
"""
from __future__ import annotations

import json
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from daro_actuation.wheel_speed_control import (
    ControlConfig,
    DiffDriveController,
    SpeedEstimator,
)


class TwistToDrvNode(Node):

    def __init__(self) -> None:
        super().__init__("twist_to_drv")

        cmd_vel_topic = self._param("cmd_vel_topic", "/cmd_vel")
        joint_topic = self._param("joint_states_topic", "/wheel/joint_states")
        tx_topic = self._param("tx_topic", "/esp32/tx_json")
        self._left_joint = self._param("left_joint", "left_wheel_joint")
        self._right_joint = self._param("right_joint", "right_wheel_joint")

        # +1 or -1: which way each motor turns for positive power
        self._left_motor_sign = self._sign_param("left_motor_sign")
        self._right_motor_sign = self._sign_param("right_motor_sign")

        self._cmd_timeout_s = self._param("cmd_timeout_s", 0.3)
        period_s = 1.0 / max(1.0, self._param("publish_hz", 50.0))

        # A steady clock on the robot: the Pi's date jumps when it syncs after
        # boot, which must not make old commands look fresh. Simulated time in
        # Gazebo, which does not run at a constant rate.
        if self.get_parameter("use_sim_time").value:
            self._clock = self.get_clock()
        else:
            self._clock = Clock(clock_type=ClockType.STEADY_TIME)

        # Every ControlConfig field is a ROS parameter of the same name.
        cfg = ControlConfig(
            **{f.name: self._param(f.name, f.default)
               for f in fields(ControlConfig)})
        self._control = DiffDriveController(cfg)
        self._left_speed = SpeedEstimator(cfg.feedback_timeout_s)
        self._right_speed = SpeedEstimator(cfg.feedback_timeout_s)

        self._cmd = (0.0, 0.0)
        self._cmd_time = float("-inf")
        self._last_tick = self._now()
        self._period_s = period_s

        cmd_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, cmd_qos)
        self.create_subscription(JointState, joint_topic, self._on_joints, 10)
        self._pub = self.create_publisher(String, tx_topic, 10)
        self.create_timer(period_s, self._tick, clock=self._clock)

        self.get_logger().info(
            f"Speed control: {cmd_vel_topic} + {joint_topic} -> {tx_topic} "
            f"(max duty {cfg.max_duty}, max wheel speed {cfg.max_wheel_rad_s} rad/s)")

    def _now(self) -> float:
        return self._clock.now().nanoseconds * 1e-9

    def _param(self, name: str, default):
        return self.declare_parameter(name, default).value

    def _sign_param(self, name: str) -> int:
        value = self._param(name, 1)
        if value not in (1, -1):
            raise ValueError(f"{name} must be 1 or -1, got {value}")
        return value

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._cmd = (msg.linear.x, msg.angular.z)
        self._cmd_time = self._now()

    def _on_joints(self, msg: JointState) -> None:
        now = self._now()
        positions = dict(zip(msg.name, msg.position))
        if self._left_joint in positions and self._right_joint in positions:
            self._left_speed.update(positions[self._left_joint], now)
            self._right_speed.update(positions[self._right_joint], now)

    def _tick(self) -> None:
        now = self._now()
        # Cap dt so a scheduling hiccup cannot cause a large control step.
        dt = min(now - self._last_tick, 3.0 * self._period_s)
        self._last_tick = now

        fresh = now - self._cmd_time <= self._cmd_timeout_s
        v, w = self._cmd if fresh else (0.0, 0.0)

        left, right = self._control.step(
            v, w, self._left_speed.get(now), self._right_speed.get(now), dt)
        self._report_problems(moving_requested=bool(v or w))
        self._publish(left * self._left_motor_sign,
                      right * self._right_motor_sign)

    def _report_problems(self, moving_requested: bool) -> None:
        if self._control.fault:
            self.get_logger().error(
                f"Motors stopped: {self._control.fault}. "
                "Send a stop command to try again.",
                throttle_duration_sec=2.0)
        elif self._control.waiting_for_encoders and moving_requested:
            self.get_logger().warning(
                "Not driving: no fresh encoder data on the joint states topic.",
                throttle_duration_sec=2.0)

    def _publish(self, left: float, right: float) -> None:
        # "+ 0.0" turns -0.0 into 0.0
        self._pub.publish(String(data=json.dumps(
            {"type": "drv2",
             "left": round(left, 4) + 0.0,
             "right": round(right, 4) + 0.0},
            separators=(",", ":"))))


def main() -> None:
    rclpy.init()
    node = TwistToDrvNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
