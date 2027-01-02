"""Speed control tests against a simulated motor (no ROS or hardware needed)."""
import math
from dataclasses import fields
from pathlib import Path
from random import Random

import pytest
import yaml

from daro_actuation.wheel_speed_control import (
    ControlConfig, DiffDriveController, SpeedEstimator, twist_to_wheel_speeds)

BRINGUP = Path(__file__).resolve().parents[2] / "daro_bringup" / "config"
RAD_PER_TICK = 2 * math.pi / 660


def robot_config():
    params = yaml.safe_load(
        (BRINGUP / "twist_to_drv.yaml").read_text())["twist_to_drv"]["ros__parameters"]
    return ControlConfig(
        **{f.name: params[f.name] for f in fields(ControlConfig)})


class Motor:
    """
    Motor with static and sliding friction.

    The default is fitted to the wheels-up test: no motion at 25% power, about
    9 rad/s after 2 s at 30%, and a stop from full test speed in about 0.5 s.
    """

    def __init__(self, gain=41.7, tau=0.6, drag=5.0, breakaway=0.28):
        self.gain, self.tau, self.drag = gain, tau, drag
        self.breakaway = breakaway
        self.speed = self.angle = 0.0
        self.jammed = False
        self.pull = 0.0       # rad/s^2 from the rest of the car dragging the wheel

    def step(self, duty, dt):
        if self.jammed or (self.speed == 0.0 and abs(duty) < self.breakaway):
            self.speed = 0.0
            return
        moving = math.copysign(1.0, self.speed or duty)
        accel = (self.gain * duty - self.speed) / self.tau - self.drag * moving + self.pull
        new = self.speed + accel * dt
        crossed_zero = self.speed != 0.0 and new * self.speed < 0
        self.speed = 0.0 if crossed_zero else new
        self.angle += self.speed * dt


class StandMotor(Motor):
    """
    Fitted to the closed-loop stand test: little apparent friction while
    powered (24% holds 6.9 rad/s), but a steady slow-down when unpowered.
    """

    def __init__(self, gain=30.0, tau=0.35, drag=0.5, breakaway=0.28, coast=10.0):
        super().__init__(gain, tau, drag, breakaway)
        self.coast = coast

    def step(self, duty, dt):
        moving = math.copysign(1.0, self.speed)
        if self.speed == 0.0 or duty * moving >= 0.01:
            super().step(duty, dt)
            return
        braking = (self.gain * duty * moving - abs(self.speed)) / self.tau
        accel = min(-self.coast, braking if duty else 0.0)
        self.speed = moving * max(0.0, abs(self.speed) + accel * dt)
        self.angle += self.speed * dt


GRABBY = {"tau": 0.3, "breakaway": 0.32, "coast": 20.0}
UNLOADED = {}
ON_FLOOR = {"gain": 32.0, "drag": 9.0, "breakaway": 0.40}
VERY_STIFF = {"gain": 32.0, "drag": 14.0, "breakaway": 0.42}
# Would not start at 50% power, like the car on carpet on 2026-12-31.
CARPET = {"gain": 32.0, "drag": 18.0, "breakaway": 0.55}


class Rig:
    """Two motors, 10 Hz encoder messages with jitter, and the 50 Hz controller."""

    def __init__(self, left=UNLOADED, right=UNLOADED):
        self.cfg = robot_config()
        self.motors = [Motor(**left), Motor(**right)]
        self.control = DiffDriveController(self.cfg)
        self.est = [SpeedEstimator(self.cfg.feedback_timeout_s) for _ in range(2)]
        self.encoder_sign = [1, 1]
        self.encoders_on = True
        self.t, self.next_msg = 0.0, 0.0
        self.random = Random(1)
        self.report_delay, self.in_flight = 0.0, []
        self.duty, self.log = (0.0, 0.0), []

    def run(self, seconds, v=0.0, w=0.0):
        """Run and return the log for this stretch: (time, speeds, duties)."""
        begin = len(self.log)
        for _ in range(round(seconds / 0.02)):
            if self.encoders_on and self.t >= self.next_msg:
                self.in_flight.append((self.t + self.report_delay, [
                    sign * math.floor(motor.angle / RAD_PER_TICK) * RAD_PER_TICK
                    for motor, sign in zip(self.motors, self.encoder_sign)]))
                self.next_msg = self.t + 0.105 + self.random.uniform(-0.01, 0.01)
            while self.in_flight and self.in_flight[0][0] <= self.t:
                for est, position in zip(self.est, self.in_flight.pop(0)[1]):
                    est.update(position, self.t)
            applied = self.duty          # one tick of transport delay
            self.duty = self.control.step(
                v, w, self.est[0].get(self.t), self.est[1].get(self.t), 0.02)
            for motor, duty in zip(self.motors, applied):
                for _ in range(10):
                    motor.step(duty, 0.002)
            self.t += 0.02
            self.log.append(
                (self.t, [m.speed for m in self.motors], self.duty))
        return self.log[begin:]


def drag_left_wheel(rig):
    """On a tight curve the faster wheel pulls the slower one along."""
    rig.run(2.0, 0.2, 0.8)
    rig.motors[0].pull = 14.8      # 3.5 rad/s with no power, 2.3 requested


def average_speeds(log, last_s=2.0):
    tail = log[-round(last_s / 0.02):]
    return [sum(row[1][i] for row in tail) / len(tail) for i in (0, 1)]


def test_simulated_motor_matches_the_bench():
    motor = Motor()
    for _ in range(1000):
        motor.step(0.25, 0.002)
    assert motor.speed == 0.0
    for _ in range(1000):
        motor.step(0.30, 0.002)
    assert 8.0 < motor.speed < 10.0


@pytest.mark.parametrize("load", [{}, GRABBY], ids=["stand", "grabby"])
@pytest.mark.parametrize("v,w", [(0.1, 0.0), (0.0, 1.0), (0.3, 0.0)])
@pytest.mark.parametrize("seed", range(4))
def test_smooth_start_with_late_encoder_reports(load, v, w, seed):
    """On the car, one long push made slow moves jump to 2.5x and then stall."""
    rig = Rig()
    rig.motors = [StandMotor(**load), StandMotor(**load)]
    rig.random, rig.report_delay = Random(seed), 0.05
    rig.next_msg = rig.random.uniform(0.0, 0.1)
    log = rig.run(5.0, v, w)
    goal = twist_to_wheel_speeds(v, w, rig.cfg)
    for i in (0, 1):
        speeds = [abs(row[1][i]) for row in log]
        assert max(speeds) < 1.5 * abs(goal[i])
        moving = next(k for k, s in enumerate(speeds) if s > 0.0)
        assert min(speeds[moving:]) > 0.0                    # no stall
    assert average_speeds(log) == pytest.approx(goal, rel=0.05)


def test_dragged_wheel_is_held_back():
    rig = Rig(ON_FLOOR, ON_FLOOR)
    drag_left_wheel(rig)
    log = rig.run(6.0, 0.2, 0.8)
    goal = twist_to_wheel_speeds(0.2, 0.8, rig.cfg)
    assert average_speeds(log) == pytest.approx(goal, rel=0.08)
    assert min(row[2][0] for row in log) >= -rig.cfg.max_brake_duty
    assert min(row[1][0] for row in log) > 0.0     # never pushed backward


def test_braking_stops_when_the_drag_does():
    rig = Rig(ON_FLOOR, ON_FLOOR)
    drag_left_wheel(rig)
    rig.run(3.0, 0.2, 0.8)
    rig.motors[0].pull = 0.0
    log = rig.run(6.0, 0.2, 0.8)
    assert rig.control.fault is None
    assert average_speeds(log)[0] == pytest.approx(
        twist_to_wheel_speeds(0.2, 0.8, rig.cfg)[0], rel=0.12)


# ---------- maths ----------

def test_wheel_speeds_from_twist():
    cfg = ControlConfig()
    assert twist_to_wheel_speeds(0.3, 0.0, cfg) == pytest.approx((6.667, 6.667), abs=1e-3)
    left, right = twist_to_wheel_speeds(0.0, 1.0, cfg)      # turn left
    assert left == pytest.approx(-2.681, abs=1e-3) and right == -left


def test_speed_limit_keeps_the_curve():
    cfg = ControlConfig()
    left, right = twist_to_wheel_speeds(1.0, 3.0, cfg)
    assert max(abs(left), abs(right)) == pytest.approx(cfg.max_wheel_rad_s)
    v = (left + right) / 2 * cfg.wheel_radius_m
    w = (right - left) * cfg.wheel_radius_m / cfg.wheel_separation_m
    assert w / v == pytest.approx(3.0)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_invalid_command_is_a_stop(bad):
    assert twist_to_wheel_speeds(bad, 0.0, ControlConfig()) == (0.0, 0.0)
    assert twist_to_wheel_speeds(0.0, bad, ControlConfig()) == (0.0, 0.0)


def test_estimator_ignores_encoder_reset_and_goes_stale():
    est = SpeedEstimator(0.35)
    est.update(100.0, 0.0)
    est.update(100.5, 0.1)
    assert est.get(0.1) == pytest.approx(5.0)
    est.update(0.0, 0.2)                 # ESP32 rebooted, count back to zero
    assert est.get(0.2) is None
    est.update(0.5, 0.3)
    assert est.get(0.3) == pytest.approx(5.0)
    assert est.get(0.7) is None


# ---------- driving ----------

@pytest.mark.parametrize("load", [UNLOADED, ON_FLOOR], ids=["stand", "floor"])
@pytest.mark.parametrize("v,w", [
    (0.3, 0.0), (-0.3, 0.0), (0.15, 0.0), (0.0, 1.0), (0.0, -1.0),
    (0.0, 0.5), (0.2, 0.5)])
def test_reaches_the_requested_speed(load, v, w):
    rig = Rig(load, load)
    speeds = average_speeds(rig.run(6.0, v, w))
    goals = twist_to_wheel_speeds(v, w, rig.cfg)
    assert rig.control.fault is None
    for speed, goal in zip(speeds, goals):
        assert speed == pytest.approx(goal, rel=0.12, abs=0.15)


@pytest.mark.parametrize("load", [UNLOADED, ON_FLOOR], ids=["stand", "floor"])
@pytest.mark.parametrize("v", [0.1, 0.2, 0.3])
def test_no_large_overshoot(load, v):
    rig = Rig(load, load)
    log = rig.run(5.0, v)
    assert max(row[1][0] for row in log) < 1.35 * v / 0.045


@pytest.mark.parametrize("v", [0.1, 0.3])
def test_very_stiff_wheel_still_settles(v):
    rig = Rig(VERY_STIFF, VERY_STIFF)
    speeds = average_speeds(rig.run(10.0, v))
    assert rig.control.fault is None
    assert speeds[0] == pytest.approx(v / 0.045, rel=0.12)


@pytest.mark.parametrize("v", [0.3, -0.3])
def test_gets_moving_on_carpet(v):
    rig = Rig(CARPET, CARPET)
    speeds = average_speeds(rig.run(5.0, v))
    assert speeds == pytest.approx(
        twist_to_wheel_speeds(v, 0.0, rig.cfg), rel=0.1)


FLOORS = {"stand": UNLOADED, "floor": ON_FLOOR, "stiff": VERY_STIFF, "carpet": CARPET}


def start(rig, v, seconds=4.0):
    """Drive off and return (speeds from the first movement on, seconds to move)."""
    speeds = [abs(row[1][0]) for row in rig.run(seconds, v)]
    first = next(k for k, s in enumerate(speeds) if s > 0.0)
    return speeds[first:], first * 0.02


@pytest.mark.parametrize("seed", range(4))
@pytest.mark.parametrize("v", [0.1, 0.3, -0.3])
@pytest.mark.parametrize("floor", FLOORS)
def test_does_not_stall_again_after_breaking_free(floor, v, seed):
    """On carpet, power fell to the wheels-up level and the car lurched twice."""
    rig = Rig(FLOORS[floor], FLOORS[floor])
    rig.random = Random(seed)
    speeds, _ = start(rig, v)
    assert min(speeds) > 0.0
    assert max(speeds) < 1.6 * abs(v) / 0.045


@pytest.mark.parametrize("floor", FLOORS)
def test_second_start_uses_what_the_first_one_learned(floor):
    rig = Rig(FLOORS[floor], FLOORS[floor])
    start(rig, 0.3)
    rig.run(1.0)
    speeds, delay = start(rig, 0.3)
    assert delay < 0.35
    assert min(speeds) > 0.0


def test_moving_from_carpet_to_a_smooth_floor():
    """Too much remembered power must not launch the car."""
    rig = Rig(CARPET, CARPET)
    start(rig, 0.3)
    rig.run(1.0)
    rig.motors = [Motor(), Motor()]
    speeds, _ = start(rig, 0.3, 6.0)
    assert max(speeds) < 1.6 * 0.3 / 0.045
    assert speeds[-1] == pytest.approx(0.3 / 0.045, rel=0.12)


def test_drives_straight_with_unequal_wheels():
    rig = Rig(UNLOADED, ON_FLOOR)
    left, right = average_speeds(rig.run(6.0, 0.3))
    assert left == pytest.approx(right, rel=0.08)


def test_stops_and_never_exceeds_power_cap():
    rig = Rig(ON_FLOOR, ON_FLOOR)
    log = rig.run(3.0, 0.45, 2.0)
    assert max(abs(d) for row in log for d in row[2]) <= rig.cfg.max_duty
    log = rig.run(1.5)
    assert log[15][2] == (0.0, 0.0)          # power is off within 0.3 s
    assert log[-1][1] == [0.0, 0.0]


@pytest.mark.parametrize("load", [UNLOADED, ON_FLOOR], ids=["stand", "floor"])
@pytest.mark.parametrize("v", [0.3, 0.6, -0.6])
def test_reversal_brakes_gently_and_is_not_a_fault(load, v):
    rig = Rig(load, load)
    rig.run(3.0, v)
    log = rig.run(5.0, -v)
    for _, speeds, duties in log:
        for speed, duty in zip(speeds, duties):
            if abs(speed) > 2.0 and speed * duty < 0.0:
                assert abs(duty) <= rig.cfg.max_brake_duty + 1e-9
    assert rig.control.fault is None
    assert average_speeds(log, 1.0)[0] == pytest.approx(-v / 0.045, rel=0.15)


def test_wheel_dragged_by_the_other_one_still_reverses():
    """Nav2 asks for a spin while rolling: the left wheel keeps the car moving,
    which drags the unpowered right wheel along at 1.7 rad/s forever."""
    rig = Rig()
    rig.run(2.0, 0.2)
    rig.motors[1].pull = 7.8
    log = rig.run(4.0, 0.0, -1.0)
    assert rig.control.fault is None
    assert average_speeds(log, 1.0)[1] == pytest.approx(-2.68, rel=0.2)


# ---------- safety ----------

def test_no_power_before_encoders_report():
    rig = Rig()
    rig.encoders_on = False
    assert all(row[2] == (0.0, 0.0) for row in rig.run(1.0, 0.3))
    assert rig.control.waiting_for_encoders


def test_encoder_loss_while_driving_cuts_power():
    rig = Rig()
    rig.run(2.0, 0.3)
    rig.encoders_on = False
    log = rig.run(1.0, 0.3)
    off = next(row[0] for row in log if row[2] == (0.0, 0.0)) - log[0][0]
    assert off < 0.4
    assert log[-1][2] == (0.0, 0.0)


@pytest.mark.parametrize("wheel", [0, 1])
def test_jammed_wheel_stops_both_until_released(wheel):
    rig = Rig()
    rig.motors[wheel].jammed = True
    log = rig.run(3.0, 0.3)
    assert "stuck" in rig.control.fault
    assert log[-1][2] == (0.0, 0.0)
    assert all(row[2] == (0.0, 0.0) for row in rig.run(2.0, 0.3))   # latched
    rig.motors[wheel].jammed = False
    rig.run(0.5)                                                    # let go
    rig.run(3.0, 0.3)
    assert rig.control.fault is None and rig.motors[wheel].speed > 5.0


def test_wheel_that_cannot_be_slowed_still_cuts_power():
    rig = Rig()
    rig.run(2.0, 0.2)
    rig.motors[1].pull = 40.0        # far more than the brake can hold
    rig.run(3.0, 0.0, -1.0)
    assert "wrong way" in rig.control.fault


@pytest.mark.parametrize("motor", [Motor, StandMotor])
@pytest.mark.parametrize("v", [0.3, -0.3, 0.6])
def test_reversed_encoder_cannot_run_away(motor, v):
    rig = Rig()
    rig.motors = [motor(), motor()]
    rig.encoder_sign[0] = -1
    log = rig.run(5.0, v)
    assert "wrong way" in rig.control.fault
    assert log[-1][2] == (0.0, 0.0)
    assert max(abs(row[1][0]) for row in log) < 10.0


# ---------- settings ----------

def test_geometry_matches_odometry_settings():
    odom = yaml.safe_load(
        (BRINGUP / "wheel_odom.yaml").read_text())["wheel_odom_node"]["ros__parameters"]
    cfg = robot_config()
    assert cfg.wheel_radius_m == odom["wheel_radius_m"]
    assert cfg.wheel_separation_m == odom["wheel_separation_m"]
