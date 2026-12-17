"""Desktop tests for motor_logic.py (run with: python3 test_logic.py)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import motor_logic as ml
from motor_logic import Controller, Config

DT = 0.005  # simulated loop period, 5 ms
CENTER_V = 1.65
UP_V = 3.3
DOWN_V = 0.0


class Rig:
    """Drives a Controller with a fake clock, one update per DT."""

    def __init__(self, cfg=None, mode_v=CENTER_V, speed_v=CENTER_V):
        self.c = Controller(cfg)
        self.t = 0.0
        self.speed = speed_v
        self.mode = mode_v
        self.pressed = False
        self.step(0.020)  # power-up: switch released, inputs at rest

    def step(self, duration, speed=None, mode=None, pressed=None):
        if speed is not None:
            self.speed = speed
        if mode is not None:
            self.mode = mode
        if pressed is not None:
            self.pressed = pressed
        end = self.t + duration
        while True:
            self.c.update(self.t, self.speed, self.mode, self.pressed)
            if self.t + DT > end + 1e-12:
                break
            self.t += DT
        self.t = end + DT if end > self.t else self.t + DT

    def tap(self, hold=0.100, speed=None):
        """Press and release the switch."""
        self.step(hold, speed=speed, pressed=True)
        self.step(0.050, pressed=False)

    def enable(self):
        self.tap(speed=CENTER_V)
        assert self.c.enabled, "rig could not enable"

    @property
    def pulse(self):
        return self.c.pulse_us

    def screen(self):
        return self.c.display_state(self.t)


class TestStartup(unittest.TestCase):
    def test_power_up_defaults(self):
        r = Rig()
        self.assertFalse(r.c.enabled)
        self.assertIsNone(r.pulse)              # no pulses
        self.assertFalse(r.c.log_mode)          # Linear
        self.assertTrue(r.c.half_power)         # Half
        ds = r.screen()
        self.assertEqual(ds.screen, ml.SCREEN_DISABLED)
        self.assertEqual(ds.mode_text, "Linear / Half")

    def test_switch_held_at_power_up_does_not_enable(self):
        c = Controller()
        for i in range(200):
            c.update(i * DT, CENTER_V, CENTER_V, True)
        self.assertFalse(c.enabled)
        c.update(1.1, CENTER_V, CENTER_V, False)
        c.update(1.2, CENTER_V, CENTER_V, True)
        c.update(1.3, CENTER_V, CENTER_V, True)
        self.assertTrue(c.enabled)


class TestEnableDisable(unittest.TestCase):
    def test_enable_only_in_deadband(self):
        r = Rig()
        r.tap(speed=2.5)                        # forward of deadband
        self.assertFalse(r.c.enabled)
        r.step(0.05, speed=0.8)                 # reverse of deadband
        r.tap()
        self.assertFalse(r.c.enabled)
        r.step(0.05, speed=1.76)                # just outside upper edge (1.75)
        r.tap()
        self.assertFalse(r.c.enabled)
        r.step(0.05, speed=1.75)                # edge is inside
        r.tap()
        self.assertTrue(r.c.enabled)

    def test_enable_requires_debounce(self):
        r = Rig()
        r.step(0.010, pressed=True)             # 10 ms press < 30 ms
        r.step(0.050, pressed=False)
        self.assertFalse(r.c.enabled)
        r.step(0.020, pressed=True)
        self.assertFalse(r.c.enabled)
        r.step(0.020, pressed=True)             # 40 ms total
        self.assertTrue(r.c.enabled)

    def test_enable_checks_deadband_when_debounce_completes(self):
        r = Rig()
        r.step(0.010, speed=CENTER_V, pressed=True)
        r.step(0.040, speed=2.6, pressed=True)  # left deadband during debounce
        self.assertFalse(r.c.enabled)
        r.step(0.050, speed=CENTER_V, pressed=True)  # back in deadband, same press
        self.assertFalse(r.c.enabled)           # press already consumed
        r.step(0.050, pressed=False)
        r.tap()
        self.assertTrue(r.c.enabled)

    def test_disable_is_immediate(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=2.2)
        self.assertIsNotNone(r.pulse)
        # very first update with the switch low disables
        r.c.update(r.t, 2.2, CENTER_V, True)
        self.assertFalse(r.c.enabled)
        self.assertIsNone(r.c.pulse_us)

    def test_disable_now_fast_path(self):
        r = Rig()
        r.enable()
        r.c.disable_now(r.t, CENTER_V)
        self.assertFalse(r.c.enabled)
        # still holding the switch must not re-enable
        r.step(0.300, speed=CENTER_V, pressed=True)
        self.assertFalse(r.c.enabled)
        r.step(0.050, pressed=False)
        r.tap()
        self.assertTrue(r.c.enabled)

    def test_normal_disable_in_deadband(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=CENTER_V)
        r.c.update(r.t, CENTER_V, CENTER_V, True)
        self.assertFalse(r.c.enabled)
        self.assertFalse(r.c.in_lockout(r.t))
        self.assertEqual(r.screen().screen, ml.SCREEN_DISABLED)
        r.step(0.050, pressed=False)
        r.tap()                                  # re-enable after debounce
        self.assertTrue(r.c.enabled)

    def test_held_switch_does_not_toggle_repeatedly(self):
        r = Rig()
        r.step(1.0, pressed=True)
        self.assertTrue(r.c.enabled)


class TestEstop(unittest.TestCase):
    def test_estop_lockout_and_countdown(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=3.0)
        t_kill = r.t
        r.c.update(r.t, 3.0, CENTER_V, True)
        self.assertFalse(r.c.enabled)
        self.assertTrue(r.c.in_lockout(r.t))
        r.step(0.050, pressed=False)
        seen = []
        # sample countdown
        t = t_kill
        for offset, expect in [(0.0, 5), (0.5, 5), (1.2, 4), (2.2, 3), (3.2, 2), (4.2, 1), (4.95, 1)]:
            ds = r.c.display_state(t_kill + offset)
            seen.append((offset, ds.screen, ds.countdown))
            self.assertEqual(ds.screen, ml.SCREEN_ESTOP)
            self.assertEqual(ds.countdown, expect, "at +%.2f" % offset)
        ds = r.c.display_state(t_kill + 5.01)
        self.assertEqual(ds.screen, ml.SCREEN_DISABLED)  # lockout over
        r.t = t_kill + 5.01
        r.step(0.01)
        self.assertFalse(r.c.in_lockout(r.t))
        self.assertEqual(r.screen().screen, ml.SCREEN_DISABLED)

    def test_enable_blocked_during_lockout(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=0.1)
        r.tap(speed=0.1)                         # e-stop in reverse
        self.assertTrue(r.c.in_lockout(r.t))
        r.step(0.05, speed=CENTER_V)
        r.tap()                                  # in deadband but locked out
        self.assertFalse(r.c.enabled)
        r.step(5.0)
        r.tap()
        self.assertTrue(r.c.enabled)

    def test_press_held_through_lockout_end_does_not_enable(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=3.0)
        r.tap(speed=3.0)
        r.step(0.05, speed=CENTER_V)
        r.step(6.0, pressed=True)                # held across the lockout end
        self.assertFalse(r.c.enabled)

    def test_gpio1_ignored_during_lockout(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=3.0)
        r.tap(speed=3.0)
        r.step(0.05, speed=CENTER_V, mode=CENTER_V)
        r.step(0.05, mode=UP_V)                  # during lockout
        r.step(0.05, mode=CENTER_V)
        r.step(0.05, mode=DOWN_V)
        self.assertFalse(r.c.log_mode)
        self.assertTrue(r.c.half_power)


class TestModeInput(unittest.TestCase):
    def test_power_up_requires_center(self):
        r = Rig(mode_v=UP_V)                     # starts at up: not an entry
        self.assertFalse(r.c.log_mode)
        r.step(0.05, mode=DOWN_V)                # end-to-end before arming
        self.assertTrue(r.c.half_power)
        r.step(0.05, mode=UP_V)
        self.assertFalse(r.c.log_mode)
        r.step(0.05, mode=CENTER_V)              # arm
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)
        r.step(0.05, mode=CENTER_V)
        r.step(0.05, mode=DOWN_V)
        self.assertFalse(r.c.half_power)

    def test_power_up_at_center_is_armed(self):
        r = Rig(mode_v=CENTER_V)
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)

    def test_in_between_holds_last_position(self):
        r = Rig()
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)
        r.step(0.05, mode=2.5)                   # between center and up
        r.step(0.05, mode=UP_V)                  # not a new entry
        self.assertTrue(r.c.log_mode)
        r.step(0.05, mode=CENTER_V)
        r.step(0.05, mode=1.0)                   # between down and center
        self.assertTrue(r.c.log_mode)

    def test_end_to_end_toggles_once_armed(self):
        r = Rig()
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)
        r.step(0.05, mode=DOWN_V)                # direct up -> down
        self.assertFalse(r.c.half_power)
        self.assertTrue(r.c.log_mode)
        r.step(0.05, mode=UP_V)                  # direct down -> up
        self.assertFalse(r.c.log_mode)

    def test_gpio1_ignored_while_enabled(self):
        r = Rig()
        r.enable()
        for v in (UP_V, CENTER_V, DOWN_V, UP_V, CENTER_V):
            r.step(0.05, mode=v)
        self.assertFalse(r.c.log_mode)
        self.assertTrue(r.c.half_power)

    def test_after_disable_must_return_to_center(self):
        r = Rig()
        r.enable()
        r.step(0.05, mode=UP_V)                  # moved while enabled
        r.tap(speed=CENTER_V)                    # normal disable, GPIO1 still up
        self.assertFalse(r.c.enabled)
        self.assertFalse(r.c.log_mode)
        r.step(0.05, mode=DOWN_V)                # up -> down, not armed
        self.assertTrue(r.c.half_power)
        r.step(0.05, mode=UP_V)
        self.assertFalse(r.c.log_mode)
        r.step(0.05, mode=CENTER_V)              # arm
        r.step(0.05, mode=DOWN_V)
        self.assertFalse(r.c.half_power)

    def test_after_disable_at_center_is_armed(self):
        r = Rig()
        r.enable()
        r.tap(speed=CENTER_V)
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)

    def test_after_lockout_must_return_to_center(self):
        r = Rig()
        r.enable()
        r.step(0.05, speed=3.0)
        r.tap(speed=3.0)                         # e-stop
        r.step(0.05, speed=CENTER_V, mode=UP_V)  # moved during lockout
        r.step(5.1)
        self.assertFalse(r.c.in_lockout(r.t))
        self.assertFalse(r.c.log_mode)           # up at lockout end is baseline
        r.step(0.05, mode=DOWN_V)
        self.assertTrue(r.c.half_power)
        r.step(0.05, mode=CENTER_V)
        r.step(0.05, mode=UP_V)
        self.assertTrue(r.c.log_mode)


class TestMapping(unittest.TestCase):
    def setUp(self):
        self.cfg = Config()

    def out(self, v, log=False, half=False):
        return ml.output_fraction(v, log, half, self.cfg)

    def test_linear_full(self):
        self.assertAlmostEqual(self.out(1.65), 0.0)
        self.assertAlmostEqual(self.out(1.55), 0.0)
        self.assertAlmostEqual(self.out(1.75), 0.0)
        self.assertAlmostEqual(self.out(0.3), -1.0)
        self.assertAlmostEqual(self.out(0.0), -1.0)
        self.assertAlmostEqual(self.out(3.0), 1.0)
        self.assertAlmostEqual(self.out(3.3), 1.0)
        # halfway between deadband edge (1.75) and 3.0 = 2.375 -> 50%
        self.assertAlmostEqual(self.out(2.375), 0.5)
        # halfway between 0.3 and 1.55 = 0.925 -> -50%
        self.assertAlmostEqual(self.out(0.925), -0.5)

    def test_log_curve(self):
        k = self.cfg.log_steepness
        x = 0.5
        expect = (math.exp(k * x) - 1) / (math.exp(k) - 1)
        self.assertAlmostEqual(self.out(2.375, log=True), expect)
        self.assertAlmostEqual(self.out(0.925, log=True), -expect)
        self.assertLess(expect, 0.5)             # fine near stop
        self.assertAlmostEqual(self.out(3.3, log=True), 1.0)
        self.assertAlmostEqual(self.out(-0.0 + 0.2, log=True), -1.0)
        self.assertAlmostEqual(expect, 0.1824, places=3)

    def test_half_power(self):
        self.assertAlmostEqual(self.out(3.3, half=True), 0.5)
        self.assertAlmostEqual(self.out(0.0, half=True), -0.5)
        self.assertAlmostEqual(self.out(2.375, half=True), 0.25)
        self.assertAlmostEqual(ml.fraction_to_pulse_us(0.5, self.cfg), 1750)
        self.assertAlmostEqual(ml.fraction_to_pulse_us(-0.5, self.cfg), 1250)

    def test_pulse_endpoints(self):
        self.assertAlmostEqual(ml.fraction_to_pulse_us(1.0, self.cfg), 2000)
        self.assertAlmostEqual(ml.fraction_to_pulse_us(0.0, self.cfg), 1500)
        self.assertAlmostEqual(ml.fraction_to_pulse_us(-1.0, self.cfg), 1000)

    def test_percent_rounding(self):
        self.assertEqual(ml.round_percent(0.374), 37)
        self.assertEqual(ml.round_percent(0.375), 38)
        self.assertEqual(ml.round_percent(-0.375), 38)
        self.assertEqual(ml.round_percent(0.005), 1)
        self.assertEqual(ml.round_percent(0.0049), 0)
        self.assertEqual(ml.round_percent(1.0), 100)
        self.assertEqual(ml.round_percent(-1.0), 100)
        self.assertEqual(ml.round_percent(0.5), 50)


class TestDisplayState(unittest.TestCase):
    def test_screens(self):
        r = Rig()
        r.enable()
        self.assertEqual(r.screen().screen, ml.SCREEN_ENABLED_STOPPED)
        r.step(0.05, speed=3.3)
        ds = r.screen()
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_FORWARD, "50%", 160))
        r.step(0.05, speed=0.0)
        ds = r.screen()
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_REVERSE, "50%", 160))


class FakePWM:
    def __init__(self):
        self.duty = 0
        self.history = []

    def apply(self, pulse_us):
        duty = 0 if pulse_us is None else int(round(pulse_us / 20000.0 * 65535))
        self.duty = duty
        self.history.append(duty)

    def kill(self):
        self.duty = 0
        self.history.append(0)


def duty_to_us(duty):
    return None if duty == 0 else duty / 65535.0 * 20000.0


class TestSimulatedRun(unittest.TestCase):
    """Scripted voltages/switch through the same loop order as code.py main()."""

    def loop(self, rig, pwm, speed, mode, pressed):
        # mirrors code.py: switch checked first for fastest kill
        if rig.c.check_disable(rig.t, speed, pressed):
            pwm.kill()
        rig.c.update(rig.t, speed, mode, pressed)
        pwm.apply(rig.c.pulse_us)
        rig.t += DT
        return rig.c.display_state(rig.t - DT)

    def run_for(self, rig, pwm, duration, speed, mode, pressed, log):
        n = int(round(duration / DT))
        ds = None
        for _ in range(n):
            ds = self.loop(rig, pwm, speed, mode, pressed)
        log.append(ds)
        return ds

    def test_full_scenario(self):
        rig = Rig()
        pwm = FakePWM()
        log = []
        R = lambda d, s, m, p: self.run_for(rig, pwm, d, s, m, p, log)

        def pulse():
            return duty_to_us(pwm.duty)

        # 0 power-up
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertIsNone(pulse())
        self.assertEqual((ds.screen, ds.mode_text), (ml.SCREEN_DISABLED, "Linear / Half"))

        # 1 GPIO1 up -> Log
        R(0.05, CENTER_V, UP_V, False)
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertEqual(ds.mode_text, "Log / Half")

        # 2 GPIO1 down -> Full
        R(0.05, CENTER_V, DOWN_V, False)
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertEqual(ds.mode_text, "Log / Full")

        # 3 press while speed out of deadband: ignored
        R(0.10, 2.5, CENTER_V, True)
        ds = R(0.05, 2.5, CENTER_V, False)
        self.assertFalse(rig.c.enabled)
        self.assertIsNone(pulse())

        # 4 press in deadband: enabled, yellow STOPPED
        R(0.10, CENTER_V, CENTER_V, True)
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertTrue(rig.c.enabled)
        self.assertAlmostEqual(pulse(), 1500, delta=1)
        self.assertEqual(ds.screen, ml.SCREEN_ENABLED_STOPPED)

        # 5 full forward, Log full: 100%, full-width green bar
        ds = R(0.05, 3.3, CENTER_V, False)
        self.assertAlmostEqual(pulse(), 2000, delta=1)
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_FORWARD, "100%", 320))

        # 6 GPIO1 toggles ignored while enabled
        R(0.05, 3.3, UP_V, False)
        R(0.05, 3.3, DOWN_V, False)
        ds = R(0.05, 3.3, CENTER_V, False)
        self.assertEqual(ds.big_text, "100%")
        self.assertTrue(rig.c.log_mode)
        self.assertFalse(rig.c.half_power)

        # 7 mid forward: x = (2.375-1.75)/1.25 = 0.5 -> log 0.1824 -> 1591 us, 18%
        ds = R(0.05, 2.375, CENTER_V, False)
        self.assertAlmostEqual(pulse(), 1500 + 500 * 0.1824255, delta=1.5)
        self.assertEqual((ds.screen, ds.big_text), (ml.SCREEN_FORWARD, "18%"))

        # 8 e-stop while driving: killed on the first loop with the switch low
        before = len(pwm.history)
        ds = self.loop(rig, pwm, 2.375, CENTER_V, True)
        self.assertEqual(pwm.duty, 0)
        self.assertEqual(len(pwm.history) - before, 2)  # kill + apply, both 0
        self.assertFalse(rig.c.enabled)
        ds = R(0.05, 2.375, CENTER_V, False)
        self.assertEqual((ds.screen, ds.countdown), (ml.SCREEN_ESTOP, 5))

        # 9 enable attempt during lockout fails; GPIO1 ignored
        R(0.10, CENTER_V, UP_V, True)
        ds = R(0.05, CENTER_V, DOWN_V, False)
        self.assertFalse(rig.c.enabled)
        self.assertEqual(ds.screen, ml.SCREEN_ESTOP)

        # 10 lockout expires -> STOPPED, modes unchanged (Log / Full)
        ds = R(4.9, CENTER_V, DOWN_V, False)
        self.assertEqual((ds.screen, ds.mode_text), (ml.SCREEN_DISABLED, "Log / Full"))

        # 11 GPIO1 still down after lockout: must go to center first
        ds = R(0.05, CENTER_V, UP_V, False)
        self.assertEqual(ds.mode_text, "Log / Full")
        R(0.05, CENTER_V, CENTER_V, False)
        ds = R(0.05, CENTER_V, DOWN_V, False)     # armed now: Full -> Half
        self.assertEqual(ds.mode_text, "Log / Half")
        ds = R(0.05, CENTER_V, UP_V, False)       # direct down -> up: Log -> Linear
        self.assertEqual(ds.mode_text, "Linear / Half")
        R(0.05, CENTER_V, CENTER_V, False)

        # 12 enable, full forward in Linear / Half -> 50%, half-width bar, 1750 us
        R(0.10, CENTER_V, CENTER_V, True)
        R(0.05, CENTER_V, CENTER_V, False)
        self.assertTrue(rig.c.enabled)
        ds = R(0.05, 3.3, CENTER_V, False)
        self.assertAlmostEqual(pulse(), 1750, delta=1)
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_FORWARD, "50%", 160))

        # 13 full reverse -> 1250 us, red bar, positive percent
        ds = R(0.05, 0.0, CENTER_V, False)
        self.assertAlmostEqual(pulse(), 1250, delta=1)
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_REVERSE, "50%", 160))

        # 14 linear half, mid reverse: x=-0.5 -> -25% -> 1375 us
        ds = R(0.05, 0.925, CENTER_V, False)
        self.assertAlmostEqual(pulse(), 1375, delta=1)
        self.assertEqual((ds.screen, ds.big_text, ds.bar_width), (ml.SCREEN_REVERSE, "25%", 80))

        # 15 normal disable in deadband -> STOPPED with mode line, no lockout
        R(0.05, CENTER_V, CENTER_V, False)
        ds = self.loop(rig, pwm, CENTER_V, CENTER_V, True)
        self.assertEqual(pwm.duty, 0)
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertEqual((ds.screen, ds.mode_text), (ml.SCREEN_DISABLED, "Linear / Half"))
        self.assertFalse(rig.c.in_lockout(rig.t))

        # 16 re-enable right away works
        R(0.10, CENTER_V, CENTER_V, True)
        ds = R(0.05, CENTER_V, CENTER_V, False)
        self.assertTrue(rig.c.enabled)
        self.assertEqual(ds.screen, ml.SCREEN_ENABLED_STOPPED)


if __name__ == "__main__":
    unittest.main(verbosity=2)
