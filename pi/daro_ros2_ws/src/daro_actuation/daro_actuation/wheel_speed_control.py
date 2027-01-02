"""
Closed-loop wheel speed control for a differential-drive robot (no ROS imports).

Everything here uses the ROS convention: +x forward, +yaw left, and a positive
wheel speed rolls the robot forward. Motor wiring polarity is the caller's job.

Units: metres, radians, seconds. "Duty" is motor power, 0.0 to 1.0.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


@dataclass
class ControlConfig:
    # Geometry (must match wheel_odom.yaml)
    wheel_radius_m: float = 0.045
    wheel_separation_m: float = 0.2413

    # Limits
    max_wheel_rad_s: float = 10.0    # 0.45 m/s; both wheels scale together
    min_wheel_rad_s: float = 0.3     # slower requests are treated as stop
    accel_rad_s2: float = 10.0
    decel_rad_s2: float = 40.0
    max_duty: float = 0.5
    max_brake_duty: float = 0.15     # reverse power to slow or reverse a wheel
    duty_slew_per_s: float = 3.0     # limits current spikes on the way up

    # Feedforward: duty = ff_static + ff_per_rad_s * speed
    ff_static: float = 0.05
    ff_per_rad_s: float = 0.029

    # Feedback on top of the feedforward
    kp: float = 0.03
    ki: float = 0.05
    integral_limit: float = 0.4

    # Getting a stopped wheel moving
    start_duty: float = 0.34
    start_step: float = 0.14         # each new push is this much stronger
    start_pulse_s: float = 0.10      # length of a push
    start_wait_s: float = 0.16       # then wait for the encoders to report

    # Safety
    feedback_timeout_s: float = 0.35  # encoders report about every 0.1 s
    stall_timeout_s: float = 1.0      # at max duty without turning
    opposed_timeout_s: float = 1.0    # turning against the command, not slowing


def twist_to_wheel_speeds(
    v: float, w: float, cfg: ControlConfig
) -> tuple[float, float]:
    """Body velocity (m/s, rad/s) to (left, right) wheel rad/s."""
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0.0
    half = w * cfg.wheel_separation_m / 2.0
    left = (v - half) / cfg.wheel_radius_m
    right = (v + half) / cfg.wheel_radius_m

    # Slow both wheels by the same factor so the path keeps its curvature.
    peak = max(abs(left), abs(right))
    if peak > cfg.max_wheel_rad_s:
        left *= cfg.max_wheel_rad_s / peak
        right *= cfg.max_wheel_rad_s / peak
    return left, right


class SpeedEstimator:
    """Wheel speed from cumulative encoder position."""

    MIN_DT_S = 0.03           # messages bunched closer than this are merged
    MAX_PLAUSIBLE = 60.0      # rad/s; larger means the counter was reset
    SMOOTHING = 0.7           # weight of the newest sample

    def __init__(self, timeout_s: float) -> None:
        self._timeout_s = timeout_s
        self._pos: Optional[float] = None
        self._t = 0.0
        self.speed: Optional[float] = None

    def update(self, position: float, now: float) -> None:
        if not math.isfinite(position):
            return
        if self._pos is None or now - self._t > self._timeout_s:
            self._pos, self._t, self.speed = position, now, None
            return
        dt = now - self._t
        if dt < self.MIN_DT_S:
            return
        raw = (position - self._pos) / dt
        self._pos, self._t = position, now
        if abs(raw) > self.MAX_PLAUSIBLE:
            self.speed = None
        elif self.speed is None:
            self.speed = raw
        else:
            self.speed += self.SMOOTHING * (raw - self.speed)

    def get(self, now: float) -> Optional[float]:
        """Latest speed, or None if there is no fresh measurement."""
        if self._pos is None or now - self._t > self._timeout_s:
            return None
        return self.speed


class WheelController:
    """
    Speed controller for one wheel.

    A wheel turning faster than requested, such as the inner wheel being dragged
    through a tight curve, is slowed with a little reverse power. So is a wheel
    that has to reverse: left to coast, it can be dragged along by the other
    wheel and never stop. Stopping still coasts.

    Carpet needs more power than a hard floor, both to start and to keep rolling.
    The controller learns that extra power and remembers it for the next start.
    """

    MOVING = 0.5     # rad/s in the commanded direction counts as started
    STOPPED = 0.2    # rad/s below this counts as not turning
    CREEPING = 0.1   # rad/s: already moving, so do not push again
    LEARN_S = 0.5    # how quickly the floor's extra power is learned
    OPPOSED = 1.0    # rad/s against the command: brake before driving
    SLOWING = 0.5    # rad/s lost while braking that counts as progress

    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.target = 0.0        # ramped setpoint
        self.duty = 0.0
        self._integral = 0.0
        self._phase_s = 0.0
        self._starting = True
        self._extra = 0.0        # power this floor needs beyond the feedforward
        self._stalled_s = 0.0
        self._opposed_s = 0.0
        self._opposed_best = math.inf

    def step(self, goal: float, measured: float, dt: float) -> Optional[str]:
        """Advance one tick and set self.duty. Returns a fault, or None."""
        c = self.cfg
        if abs(goal) < c.min_wheel_rad_s:
            goal = 0.0
        self._ramp_target(goal, dt)

        if abs(self.target) < c.min_wheel_rad_s:
            self._rest()
            return None

        direction = math.copysign(1.0, self.target)
        speed = abs(self.target)
        along = measured * direction      # measured speed in commanded direction

        if along < -self.OPPOSED:
            # Only time without slowing down counts as a fault. The slowest speed
            # so far is kept, so a reversed encoder cannot keep earning more time.
            if -along < self._opposed_best - self.SLOWING:
                self._opposed_best = -along
                self._opposed_s = 0.0
            self._opposed_s += dt
            braking = max(0.0, self.duty * direction) + c.duty_slew_per_s * dt
            self.duty = direction * min(c.max_brake_duty, braking)
            self._begin_start()
            if self._opposed_s > c.opposed_timeout_s:
                return "turning the wrong way (check motor and encoder signs)"
            return None

        if self._starting and along >= self.MOVING:
            # Keep the extra power it took to break free. Dropping straight to the
            # feedforward makes the wheel stall again on carpet.
            self._starting = False
            self._stalled_s = self._opposed_s = 0.0
            self._opposed_best = math.inf
            # The target ramped up while the wheel was stuck. Restart the ramp
            # from the real speed, or the wheel lurches past the request.
            speed = min(speed, along)
            self.target = direction * speed
            self._integral = min(self._extra, c.integral_limit)
        elif not self._starting and along < self.STOPPED:
            self._extra = max(self._extra, self._integral)
            self._begin_start()

        if self._starting:
            # Push briefly, then wait to see whether the wheel moved: a steady
            # push would keep accelerating it until the next encoder report.
            # If it did not move, push a little harder.
            waited = self._phase_s >= c.start_pulse_s + c.start_wait_s
            if waited and along < self.CREEPING:
                self._phase_s = 0.0
                self._extra = min(self._extra + c.start_step,
                                  c.max_duty - c.start_duty)
            push = c.start_duty + self._extra
            pushing = self._phase_s < c.start_pulse_s
            self._phase_s += dt
            wanted = push if pushing else min(
                push, self._feedforward(speed) + self._extra)
            if push >= c.max_duty - 1e-6:
                self._stalled_s += dt
                if self._stalled_s > c.stall_timeout_s:
                    return "not turning at maximum power (stuck, or no encoder)"
        else:
            error = speed - along
            # Brake only toward a speed in the same direction; otherwise coast.
            brake = c.max_brake_duty if goal * direction > 0 else 0.0
            base = self._feedforward(speed) + c.kp * error
            unclamped = base + self._integral
            pushing_out = (unclamped >= c.max_duty and error > 0) or (
                unclamped <= -brake and error < 0)
            # While still speeding up, being behind is normal. Storing it up would
            # only make the wheel overshoot.
            if not pushing_out and (error < 0 or self.target == goal):
                self._integral = clamp(self._integral + c.ki * error * dt,
                                       -c.integral_limit, c.integral_limit)
            wanted = clamp(
                base + self._integral, -brake, c.max_duty)
            if self.target == goal and abs(error) < 0.15 * speed:
                self._extra += (max(0.0, self._integral) - self._extra) * (
                    dt / self.LEARN_S)

        if not self._starting:
            wanted = min(wanted, self.duty * direction + c.duty_slew_per_s * dt)
        self.duty = direction * wanted
        return None

    def _feedforward(self, speed: float) -> float:
        return self.cfg.ff_static + self.cfg.ff_per_rad_s * speed

    def _begin_start(self) -> None:
        if not self._starting:
            self._starting = True
            self._phase_s = 0.0
            self._integral = 0.0

    def _rest(self) -> None:
        self.duty = self._integral = 0.0
        self._stalled_s = self._opposed_s = 0.0
        self._opposed_best = math.inf
        self._phase_s = 0.0
        self._starting = True

    def _ramp_target(self, goal: float, dt: float) -> None:
        c = self.cfg
        # A reversal ramps to zero first, then up the other way.
        if self.target * goal < 0:
            goal = 0.0
        speeding_up = abs(goal) > abs(self.target)
        step = (c.accel_rad_s2 if speeding_up else c.decel_rad_s2) * dt
        self.target += clamp(goal - self.target, -step, step)


class DiffDriveController:
    """Two wheel controllers sharing one set of safety rules."""

    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.left = WheelController(cfg)
        self.right = WheelController(cfg)
        self.fault: Optional[str] = None
        self.waiting_for_encoders = False

    def step(self, v: float, w: float, left_speed: Optional[float],
             right_speed: Optional[float], dt: float) -> tuple[float, float]:
        """Return (left, right) duty in the ROS convention, -1.0 to 1.0."""
        goal_l, goal_r = twist_to_wheel_speeds(v, w, self.cfg)
        stop_requested = goal_l == 0.0 and goal_r == 0.0

        # A fault holds the motors off until the driver lets go or Nav2 stops.
        if stop_requested:
            self.fault = None

        self.waiting_for_encoders = left_speed is None or right_speed is None
        if self.fault or self.waiting_for_encoders:
            return self._halt()

        fault_l = self.left.step(goal_l, left_speed, dt)
        fault_r = self.right.step(goal_r, right_speed, dt)
        if fault_l or fault_r:
            self.fault = (f"left wheel {fault_l}" if fault_l
                          else f"right wheel {fault_r}")
            return self._halt()
        return self.left.duty, self.right.duty

    def _halt(self) -> tuple[float, float]:
        self.left.reset()
        self.right.reset()
        return 0.0, 0.0
