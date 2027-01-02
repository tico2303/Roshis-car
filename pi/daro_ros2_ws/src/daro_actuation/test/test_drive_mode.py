"""Tests for who gets to drive: the controller or Nav2."""
from daro_actuation.drive_mode import DriveMode, DriveModeConfig
import pytest

STOP = (0.0, 0.0)
NAV = (0.2, 0.5)
CFG = DriveModeConfig()


class Car:
    """Feed a DriveMode like the real nodes do: 20 messages a second from each source."""

    def __init__(self):
        self.mode, self.t = DriveMode(CFG), 0.0
        self.stick, self.nav, self.pressed = STOP, NAV, ()
        self.controller = True

    def run(self, seconds=0.2):
        """Advance time and return every command sent to the motors."""
        sent = []
        for _ in range(round(seconds / 0.05)):
            self.t += 0.05
            if self.nav is not None:
                self.mode.on_nav(*self.nav, self.t)
            if self.controller:
                self.mode.on_joy([int(i in self.pressed) for i in range(11)], self.t)
                self.mode.on_manual(*self.stick, self.t)
            sent.append(self.mode.step(self.t))
        return sent

    def press(self, button):
        self.pressed = (button,)
        sent = self.run(0.1)
        self.pressed = ()
        return sent


@pytest.fixture
def car():
    c = Car()
    c.run()
    return c


@pytest.fixture
def auto(car):
    car.press(CFG.auto_button)
    assert car.run()[-1] == NAV
    return car


def test_nav_is_ignored_until_handed_over(car):
    assert set(car.run(5.0)) == {STOP}


def test_manual_passes_the_stick_through(car):
    car.stick = (-0.4, 1.1)
    assert car.run()[-1] == (-0.4, 1.1)


@pytest.mark.parametrize("stick", [(0.1, 0.0), (-0.1, 0.0), (0.0, 0.2), (0.0, -0.2)])
def test_moving_a_stick_takes_over_at_once_and_for_good(auto, stick):
    auto.stick = stick
    assert set(auto.run()) == {stick}
    auto.stick = STOP
    assert set(auto.run(5.0)) == {STOP}


def test_tiny_stick_drift_does_not_take_over(auto):
    auto.stick = (0.01, 0.02)
    assert set(auto.run(1.0)) == {NAV}


def test_stop_button_stops_and_stays_stopped(auto):
    assert set(auto.press(CFG.stop_button)) == {STOP}
    assert set(auto.run(5.0)) == {STOP}


def test_stop_button_beats_auto_button(auto):
    auto.pressed = (CFG.auto_button, CFG.stop_button)
    assert set(auto.run()) == {STOP}


def test_losing_the_controller_stops_and_does_not_resume(auto):
    auto.controller = False
    sent = auto.run(2.0)
    assert set(sent[round(CFG.controller_timeout_s / 0.05) + 1:]) == {STOP}
    auto.controller = True
    assert set(auto.run(2.0)) == {STOP}


def test_losing_only_the_stick_messages_also_ends_auto(auto):
    for _ in range(20):
        auto.t += 0.05
        auto.mode.on_nav(*NAV, auto.t)
        auto.mode.on_joy([0] * 11, auto.t)
        last = auto.mode.step(auto.t)
    assert last == STOP and not auto.mode.auto


def test_losing_the_controller_in_manual_stops(car):
    car.stick = (0.3, 0.0)
    car.run()
    car.controller = False
    assert car.run(1.0)[-1] == STOP


def test_reconnecting_with_the_auto_button_held_is_not_a_press(car):
    car.controller = False
    car.run(1.0)
    car.controller, car.pressed = True, (CFG.auto_button,)
    assert set(car.run(1.0)) == {STOP}


def test_holding_the_auto_button_does_not_undo_a_takeover(auto):
    auto.pressed = (CFG.auto_button,)
    auto.run()
    auto.stick = (0.1, 0.0)
    auto.run()
    auto.stick = STOP
    assert set(auto.run(1.0)) == {STOP}


def test_auto_is_refused_while_a_stick_is_moved(car):
    car.stick = (0.2, 0.0)
    car.run()
    assert set(car.press(CFG.auto_button)) == {(0.2, 0.0)}
    assert "refused" in car.mode.reason


def test_nav_going_quiet_stops_and_a_new_goal_may_continue(auto):
    auto.nav = None
    assert auto.run(1.0)[-1] == STOP
    auto.nav = NAV
    assert auto.run()[-1] == NAV


def test_broken_numbers_mean_stop(auto):
    auto.nav = (float("nan"), 0.0)
    assert set(auto.run()) == {STOP}


def test_controller_with_too_few_buttons_never_starts_auto(car):
    car.mode.on_joy([1, 1], car.t)
    assert not car.mode.auto
