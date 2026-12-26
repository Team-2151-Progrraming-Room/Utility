# SPDX-FileCopyrightText: 2026 FRC Team 2151
#
# SPDX-License-Identifier: MIT
"""
Pure control logic for the T-Display-S3 motor controller.

No hardware imports: runs unchanged on CircuitPython 10.3.2 and desktop CPython.
Time is passed in by the caller (seconds, e.g. time.monotonic()), so tests can
use a fake clock.
"""

import math

# Mode-input positions
DOWN = "down"
CENTER = "center"
UP = "up"
UNKNOWN = "unknown"   # never yet seen in a defined position

# Display screens
SCREEN_DISABLED = "disabled"
SCREEN_ESTOP = "estop"
SCREEN_ENABLED_STOPPED = "enabled_stopped"
SCREEN_FORWARD = "forward"
SCREEN_REVERSE = "reverse"


class Config:
    def __init__(self,
                 pwm_full_reverse_us=1000,
                 pwm_neutral_us=1500,
                 pwm_full_forward_us=2000,
                 speed_full_reverse_v=0.3,
                 speed_full_forward_v=3.0,
                 speed_deadband_center_v=1.65,
                 speed_deadband_half_width_v=0.1,
                 mode_down_v=0.3,
                 mode_up_v=3.0,
                 mode_center_v=1.65,
                 mode_center_half_width_v=0.1,
                 enable_debounce_s=0.030,
                 estop_lockout_s=5.0,
                 log_steepness=3.0,
                 half_power_scale=0.5,
                 default_log_mode=False,
                 default_half_power=True,
                 screen_width=320):
        self.pwm_full_reverse_us = pwm_full_reverse_us
        self.pwm_neutral_us = pwm_neutral_us
        self.pwm_full_forward_us = pwm_full_forward_us
        self.speed_full_reverse_v = speed_full_reverse_v
        self.speed_full_forward_v = speed_full_forward_v
        self.speed_deadband_center_v = speed_deadband_center_v
        self.speed_deadband_half_width_v = speed_deadband_half_width_v
        self.mode_down_v = mode_down_v
        self.mode_up_v = mode_up_v
        self.mode_center_v = mode_center_v
        self.mode_center_half_width_v = mode_center_half_width_v
        self.enable_debounce_s = enable_debounce_s
        self.estop_lockout_s = estop_lockout_s
        self.log_steepness = log_steepness
        self.half_power_scale = half_power_scale
        self.default_log_mode = default_log_mode
        self.default_half_power = default_half_power
        self.screen_width = screen_width

    @property
    def speed_db_low(self):
        return self.speed_deadband_center_v - self.speed_deadband_half_width_v

    @property
    def speed_db_high(self):
        return self.speed_deadband_center_v + self.speed_deadband_half_width_v


# ---------------------------------------------------------------------
# Pure helper functions
# ---------------------------------------------------------------------

def speed_in_deadband(v, cfg):
    return cfg.speed_db_low <= v <= cfg.speed_db_high


def speed_command(v, cfg):
    """Map speed voltage to -1.0 .. +1.0 (linear in voltage)."""
    lo = cfg.speed_db_low
    hi = cfg.speed_db_high
    if lo <= v <= hi:
        return 0.0
    if v < lo:
        if v <= cfg.speed_full_reverse_v:
            return -1.0
        return -(lo - v) / (lo - cfg.speed_full_reverse_v)
    if v >= cfg.speed_full_forward_v:
        return 1.0
    return (v - hi) / (cfg.speed_full_forward_v - hi)


def apply_curve(x, log_mode, k):
    """x in -1..1 -> curved -1..1. Log = symmetric audio taper."""
    if not log_mode or k <= 0.0001:
        return x
    y = (math.exp(k * abs(x)) - 1.0) / (math.exp(k) - 1.0)
    return -y if x < 0 else y


def output_fraction(v, log_mode, half_power, cfg):
    """Actual output, -1..1, after curve and half-power scaling."""
    y = apply_curve(speed_command(v, cfg), log_mode, cfg.log_steepness)
    if half_power:
        y *= cfg.half_power_scale
    return y


def fraction_to_pulse_us(y, cfg):
    if y >= 0:
        return cfg.pwm_neutral_us + y * (cfg.pwm_full_forward_us - cfg.pwm_neutral_us)
    return cfg.pwm_neutral_us + y * (cfg.pwm_neutral_us - cfg.pwm_full_reverse_us)


def round_percent(y):
    """Whole-number percent of the absolute output, halves rounded up."""
    return int(math.floor(abs(y) * 100.0 + 0.5))


def classify_mode(v, last, cfg):
    """Three-position decode with hysteresis: in-between values hold last."""
    if v < cfg.mode_down_v:
        return DOWN
    if v > cfg.mode_up_v:
        return UP
    if abs(v - cfg.mode_center_v) <= cfg.mode_center_half_width_v:
        return CENTER
    return last


# ---------------------------------------------------------------------
# Display state
# ---------------------------------------------------------------------

class DisplayState:
    def __init__(self, screen, big_text="", mode_text="", countdown=None,
                 bar_width=0, percent=0):
        self.screen = screen
        self.big_text = big_text
        self.mode_text = mode_text
        self.countdown = countdown
        self.bar_width = bar_width
        self.percent = percent

    def key(self):
        return (self.screen, self.big_text, self.mode_text, self.countdown,
                self.bar_width)

    def __eq__(self, other):
        return isinstance(other, DisplayState) and self.key() == other.key()

    def __repr__(self):
        return ("DisplayState(%s, big=%r, mode=%r, countdown=%r, bar=%d)" %
                (self.screen, self.big_text, self.mode_text, self.countdown,
                 self.bar_width))


# ---------------------------------------------------------------------
# Controller state machine
# ---------------------------------------------------------------------

class Controller:
    def __init__(self, cfg=None):
        self.cfg = cfg if cfg is not None else Config()
        self.enabled = False
        self.log_mode = self.cfg.default_log_mode
        self.half_power = self.cfg.default_half_power
        self.output = 0.0                # last computed actual output (-1..1)
        self.lockout_until = None        # time when e-stop lockout ends

        # switch handling
        self._armed_press = False        # False until the switch has been seen released
        self._press_start = None         # time the current press began (None = released)
        self._press_consumed = False     # this press already acted (or is ignored)
        self._ignore_until_release = False

        # GPIO1 handling
        self.mode_pos = UNKNOWN
        self.mode_armed = False
        self._mode_resync = True         # next processed sample is a baseline only

    # ---- queries -----------------------------------------------------

    def in_lockout(self, now):
        return self.lockout_until is not None and now < self.lockout_until

    @property
    def pulse_us(self):
        """Pulse width in us, or None when disabled (no pulses, line low)."""
        if not self.enabled:
            return None
        return fraction_to_pulse_us(self.output, self.cfg)

    def mode_text(self):
        return "%s / %s" % ("Log" if self.log_mode else "Linear",
                            "Half" if self.half_power else "Full")

    # ---- disable -----------------------------------------------------

    def disable_now(self, now, speed_v):
        """Immediate disable (no debounce). E-stop if speed is outside deadband."""
        if not self.enabled:
            return
        self.enabled = False
        self.output = 0.0
        self.mode_armed = False
        self._mode_resync = True
        if not speed_in_deadband(speed_v, self.cfg):
            self.lockout_until = now + self.cfg.estop_lockout_s
        # The press that disabled must be released before a new press counts.
        self._press_consumed = True
        self._ignore_until_release = True

    def check_disable(self, now, speed_v, switch_pressed):
        """Fast kill check, called first in every loop iteration.

        Disables immediately on a new low edge while enabled. The press that
        enabled the output is still held afterwards; it must not disable, so
        only a press that was not already seen (switch was released before it)
        counts.
        """
        if switch_pressed and self.enabled and self._press_start is None:
            self.disable_now(now, speed_v)
            return True
        return False

    # ---- main update -------------------------------------------------

    def update(self, now, speed_v, mode_v, switch_pressed):
        # End of lockout: GPIO1 must be re-armed from center afterwards.
        if self.lockout_until is not None and now >= self.lockout_until:
            self.lockout_until = None
            self.mode_armed = False
            self._mode_resync = True

        # 1) Switch, first.
        self._handle_switch(now, speed_v, switch_pressed)

        # 2) GPIO1 mode input.
        self._handle_mode(now, mode_v)

        # 3) Output.
        if self.enabled:
            self.output = output_fraction(speed_v, self.log_mode, self.half_power,
                                          self.cfg)
        else:
            self.output = 0.0

    def _handle_switch(self, now, speed_v, pressed):
        if not pressed:
            self._armed_press = True
            self._ignore_until_release = False
            self._press_start = None
            self._press_consumed = False
            return

        # pressed
        if self._press_start is None:
            self._press_start = now
            new_press = True
            if not self.enabled:
                self._press_consumed = False
        else:
            new_press = False

        if self._ignore_until_release:
            self._press_consumed = True
            return

        if not self._armed_press:
            # Held low since power-up: ignore until released once.
            self._press_consumed = True
            return

        if self.enabled:
            if new_press and not self._press_consumed:
                self.disable_now(now, speed_v)   # immediate, no debounce
            return

        # disabled: enabling needs a debounced press
        if self._press_consumed:
            return
        if now - self._press_start >= self.cfg.enable_debounce_s:
            self._press_consumed = True
            if not self.in_lockout(now) and speed_in_deadband(speed_v, self.cfg):
                self.enabled = True
                self.mode_armed = False

    def _handle_mode(self, now, mode_v):
        if self.enabled:
            return                      # ignored completely while enabled
        if self.in_lockout(now):
            return                      # not processed during lockout
        pos = classify_mode(mode_v, self.mode_pos, self.cfg)
        if self._mode_resync:
            # First sample after power-up / disable / lockout end is the baseline.
            self._mode_resync = False
            self.mode_pos = pos
            self.mode_armed = (pos == CENTER)
            return
        if pos == CENTER:
            self.mode_armed = True
        elif pos != self.mode_pos and self.mode_armed:
            if pos == UP:
                self.log_mode = not self.log_mode
            elif pos == DOWN:
                self.half_power = not self.half_power
        self.mode_pos = pos

    # ---- display -----------------------------------------------------

    def display_state(self, now):
        cfg = self.cfg
        if not self.enabled:
            if self.in_lockout(now):
                remaining = self.lockout_until - now
                secs = int(math.ceil(remaining - 1e-9))
                return DisplayState(SCREEN_ESTOP, "E-STOPPED", countdown=max(secs, 1))
            return DisplayState(SCREEN_DISABLED, "** DISABLED **", mode_text=self.mode_text())
        pct = round_percent(self.output)
        if pct == 0:
            return DisplayState(SCREEN_ENABLED_STOPPED, "STOPPED")
        bar = int(math.floor(abs(self.output) * cfg.screen_width + 0.5))
        bar = min(bar, cfg.screen_width)
        text = "%d%%" % pct
        if self.output > 0:
            return DisplayState(SCREEN_FORWARD, text, bar_width=bar, percent=pct)
        return DisplayState(SCREEN_REVERSE, text, bar_width=bar, percent=pct)


# ---------------------------------------------------------------------
# Display redraw throttling
# ---------------------------------------------------------------------

class DisplayThrottle:
    """Decides when the display should be redrawn.

    - The first state is always drawn.
    - Changes of screen type, mode line or countdown are drawn on the next
      call (at most one redraw per loop).
    - Percent / bar changes on the same running screen are drawn only when at
      least min_interval_s has passed since the last redraw AND the shown
      percent differs by at least percent_step.
    - If the state stops changing (stick held still) while the shown state is
      stale, it is drawn once min_interval_s has passed, so the final value is
      never left a step behind.
    """

    def __init__(self, min_interval_s=0.1, percent_step=2):
        self.min_interval_s = min_interval_s
        self.percent_step = max(1, int(percent_step))
        self.shown = None
        self.last_draw = None
        self._prev_key = None

    def should_draw(self, now, ds):
        key = ds.key()
        steady = (key == self._prev_key)
        self._prev_key = key

        if self.shown is None:
            self._mark(now, ds)
            return True
        if key == self.shown.key():
            return False

        shown = self.shown
        urgent = (ds.screen != shown.screen
                  or ds.mode_text != shown.mode_text
                  or ds.countdown != shown.countdown)
        if urgent:
            self._mark(now, ds)
            return True

        if now - self.last_draw < self.min_interval_s:
            return False
        if abs(ds.percent - shown.percent) >= self.percent_step or steady:
            self._mark(now, ds)
            return True
        return False

    def _mark(self, now, ds):
        self.shown = ds
        self.last_draw = now
