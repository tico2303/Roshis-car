"""
Decide who drives: the person with the controller, or Nav2.

No ROS in here, so every rule can be tested on its own. Times are in seconds.

Rules:
- Start in manual. Only the auto button hands over to Nav2.
- Moving a stick or pressing the stop button goes back to manual, and it stays
  manual until the auto button is pressed again.
- Without a working controller nobody could take over, so losing it ends auto.
- A command that is not renewed in time counts as "stop".
"""
from __future__ import annotations

import math
from dataclasses import dataclass

STOP = (0.0, 0.0)
NEVER = float("-inf")


@dataclass
class DriveModeConfig:
    """Settings; each one is a ROS parameter of the same name."""

    auto_button: int = 7            # Menu
    stop_button: int = 1            # B
    takeover_linear: float = 0.03   # m/s of stick that counts as "moved"
    takeover_angular: float = 0.08  # rad/s of stick that counts as "moved"
    cmd_timeout_s: float = 0.3      # a drive command older than this means stop
    controller_timeout_s: float = 0.5


class DriveMode:
    """Choose which speed command reaches the motors."""

    def __init__(self, cfg: DriveModeConfig) -> None:
        """Start in manual with nothing received."""
        self.cfg = cfg
        self.auto = False
        self.reason = "started"
        self._joy_time = NEVER
        self._buttons: tuple[bool, bool] | None = None
        self._manual, self._manual_time = STOP, NEVER
        self._nav, self._nav_time = STOP, NEVER

    def on_joy(self, buttons, now: float) -> None:
        """Use the controller's buttons."""
        if now - self._joy_time > self.cfg.controller_timeout_s:
            self._buttons = None  # (re)connected: a button already held is not a press
        self._joy_time = now
        auto, stop = (i < len(buttons) and bool(buttons[i])
                      for i in (self.cfg.auto_button, self.cfg.stop_button))
        before, self._buttons = self._buttons, (auto, stop)
        if stop:
            self._to_manual("stop button pressed")
        elif auto and before is not None and not before[0] and not self.auto:
            self._try_auto(now)

    def on_manual(self, v: float, w: float, now: float) -> None:
        """Use a speed command from the controller's sticks."""
        self._manual, self._manual_time = self._clean(v, w), now
        if self._stick_moved():
            self._to_manual("stick moved")

    def on_nav(self, v: float, w: float, now: float) -> None:
        """Use a speed command from Nav2."""
        self._nav, self._nav_time = self._clean(v, w), now

    def step(self, now: float) -> tuple[float, float]:
        """Return the speed (m/s, rad/s) to send to the motors now."""
        if self.auto and not self._controller_ok(now):
            self._to_manual("controller lost")
        cmd, at = ((self._nav, self._nav_time) if self.auto
                   else (self._manual, self._manual_time))
        return cmd if now - at <= self.cfg.cmd_timeout_s else STOP

    def _try_auto(self, now: float) -> None:
        if not self._controller_ok(now):
            self.reason = "auto refused: no stick data"
        elif self._stick_moved():
            self.reason = "auto refused: let go of the stick first"
        else:
            self.auto, self.reason = True, "auto button pressed"

    def _to_manual(self, reason: str) -> None:
        if self.auto:
            self.auto, self.reason = False, reason

    def _controller_ok(self, now: float) -> bool:
        """Buttons and sticks must both be arriving, or a takeover could be missed."""
        oldest = min(self._joy_time, self._manual_time)
        return now - oldest <= self.cfg.controller_timeout_s

    def _stick_moved(self) -> bool:
        v, w = self._manual
        return abs(v) > self.cfg.takeover_linear or abs(w) > self.cfg.takeover_angular

    @staticmethod
    def _clean(v: float, w: float) -> tuple[float, float]:
        return (v, w) if math.isfinite(v) and math.isfinite(w) else STOP
