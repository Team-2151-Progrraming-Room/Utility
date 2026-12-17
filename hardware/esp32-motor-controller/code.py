# SPDX-FileCopyrightText: 2026 FRC Team 2151
#
# SPDX-License-Identifier: MIT
"""
T-Display-S3 PWM motor controller for FRC SPARK MAX / Talon SRX.

CircuitPython 10.3.2 (11.0.0 boot-looped on this board).

This file holds only the hardware I/O, the display drawing and the main loop.
All control logic (state machine, mapping, debouncing, e-stop lockout,
GPIO1 arming, display-state decisions) lives in motor_logic.py, which has no
hardware imports and is tested on desktop CPython by test_logic.py.
"""

import time

import board
import digitalio
import analogio
import pwmio
import displayio
import terminalio
from adafruit_display_text.bitmap_label import Label

import motor_logic
from motor_logic import Controller, Config

# =====================================================================
# CONFIG  (everything marked "cfg" in the requirements lives here)
# =====================================================================

# --- Pins (board names verified against CircuitPython 10.3.2 pins.c) ---
PWM_PIN = board.IO12          # GPIO12 PWM output (hardware pull-down at boot)
SPEED_PIN = board.IO2         # GPIO2 analog speed input
MODE_PIN = board.IO1          # GPIO1 analog 3-position mode input
SWITCH_PIN = board.IO3        # GPIO3 active-low enable/disable switch

# --- PWM output ---
PWM_FREQUENCY_HZ = 50         # servo-style frame rate
PWM_FULL_REVERSE_US = 1000    # cfg
PWM_NEUTRAL_US = 1500         # cfg
PWM_FULL_FORWARD_US = 2000    # cfg

# --- Speed input (GPIO2) ---
SPEED_FULL_REVERSE_V = 0.3    # cfg  below this = full reverse
SPEED_FULL_FORWARD_V = 3.0    # cfg  above this = full forward
SPEED_DEADBAND_CENTER_V = 1.65   # cfg
SPEED_DEADBAND_HALF_WIDTH_V = 0.1  # cfg  stop zone = 1.65 +/- 0.1 V
SPEED_SAMPLES = 8             # cfg  readings averaged per loop

# --- Mode input (GPIO1), separate constants from the speed deadband ---
MODE_DOWN_V = 0.3             # cfg  below this = down
MODE_UP_V = 3.0               # cfg  above this = up
MODE_CENTER_V = 1.65          # cfg
MODE_CENTER_HALF_WIDTH_V = 0.1  # cfg
MODE_SAMPLES = 8              # cfg

# --- Switch (GPIO3) ---
ENABLE_DEBOUNCE_MS = 30       # cfg  debounce for enabling only (20-50 ms)

# --- E-stop ---
ESTOP_LOCKOUT_S = 5.0         # cfg  enable lockout after an e-stop

# --- Mapping ---
LOG_STEEPNESS = 3.0           # cfg  k in (exp(k*x)-1)/(exp(k)-1); ~0 = linear
HALF_POWER_SCALE = 0.5        # cfg  half-power output multiplier
DEFAULT_LOG_MODE = False      # power-up default: Linear
DEFAULT_HALF_POWER = True     # power-up default: Half

# --- Display ---
DISPLAY_ROTATION = 180        # cfg  board default is 0 (landscape); 180 = rotated 180
SCREEN_WIDTH = 320
SCREEN_HEIGHT = 170
COLOR_DISABLED_BG = 0xB40000  # cfg  medium red, about RGB(180, 0, 0)
COLOR_RUNNING_BG = 0x000000   # black
COLOR_WHITE = 0xFFFFFF
COLOR_YELLOW = 0xFFFF00       # cfg
COLOR_FORWARD_BAR = 0x00C000  # cfg  green
COLOR_REVERSE_BAR = 0xE00000  # cfg  red
FONT_PATH = "/fonts/LeagueGothic-Condensed-72.pcf"  # cfg  sans-serif bitmap font
TEXT_MARGIN_PX = 4            # cfg  minimum gap between text and screen edges
TEXT_GAP_PX = 4               # cfg  vertical gap between STOPPED and the mode line / countdown
STOPPED_TEXT_HEIGHT_FRAC = 0.75   # cfg  target text height (fraction of screen height)
STOPPED_MAX_SCALE = 2         # cfg  integer scale limit for STOPPED / E-STOPPED
PERCENT_TEXT_HEIGHT_FRAC = 0.75   # cfg
PERCENT_MAX_SCALE = 2         # cfg
MODE_LINE_SCALE = 1           # cfg  mode line ("Linear / Half", ...)
COUNTDOWN_SCALE = 1           # cfg  e-stop seconds countdown
FALLBACK_STOPPED_SCALE = 6    # cfg  used only if the font file is missing (terminalio)
FALLBACK_PERCENT_SCALE = 6    # cfg
FALLBACK_MODE_LINE_SCALE = 2  # cfg
FALLBACK_COUNTDOWN_SCALE = 3  # cfg

# =====================================================================
# END CONFIG
# =====================================================================


def build_config():
    return Config(
        pwm_full_reverse_us=PWM_FULL_REVERSE_US,
        pwm_neutral_us=PWM_NEUTRAL_US,
        pwm_full_forward_us=PWM_FULL_FORWARD_US,
        speed_full_reverse_v=SPEED_FULL_REVERSE_V,
        speed_full_forward_v=SPEED_FULL_FORWARD_V,
        speed_deadband_center_v=SPEED_DEADBAND_CENTER_V,
        speed_deadband_half_width_v=SPEED_DEADBAND_HALF_WIDTH_V,
        mode_down_v=MODE_DOWN_V,
        mode_up_v=MODE_UP_V,
        mode_center_v=MODE_CENTER_V,
        mode_center_half_width_v=MODE_CENTER_HALF_WIDTH_V,
        enable_debounce_s=ENABLE_DEBOUNCE_MS / 1000.0,
        estop_lockout_s=ESTOP_LOCKOUT_S,
        log_steepness=LOG_STEEPNESS,
        half_power_scale=HALF_POWER_SCALE,
        default_log_mode=DEFAULT_LOG_MODE,
        default_half_power=DEFAULT_HALF_POWER,
        screen_width=SCREEN_WIDTH,
    )


def read_volts(adc, samples):
    """Average several ADC readings and convert to volts (0..3.3 V)."""
    total = 0
    for _ in range(samples):
        total += adc.value
    return (total / samples) * adc.reference_voltage / 65535


class PWMOutput:
    """Servo-style PWM. Disabled = duty_cycle 0 = no pulses, line held low."""

    def __init__(self, pin):
        self._pwm = pwmio.PWMOut(pin, frequency=PWM_FREQUENCY_HZ, duty_cycle=0)
        self._period_us = 1000000.0 / PWM_FREQUENCY_HZ
        self._last = 0

    def apply(self, pulse_us):
        if pulse_us is None:
            duty = 0
        else:
            duty = int(round(pulse_us / self._period_us * 65535))
        if duty != self._last:
            self._pwm.duty_cycle = duty
            self._last = duty

    def kill(self):
        """Fastest path: pull the line low immediately."""
        self._pwm.duty_cycle = 0
        self._last = 0


def load_fonts():
    """Return (font, is_bitmap_font). Falls back to terminalio if missing."""
    try:
        from adafruit_bitmap_font import bitmap_font
        return bitmap_font.load_font(FONT_PATH), True
    except (OSError, ImportError):
        return terminalio.FONT, False


def fit_scale(font, text, max_w, target_h, max_scale):
    """Largest integer scale (<= max_scale) whose text fits max_w wide and,
    if possible, is no taller than target_h. Never returns less than 1."""
    w = 0
    top = None
    bottom = None
    for ch in text:
        g = font.get_glyph(ord(ch))
        if g is None:
            continue
        w += g.shift_x
        if g.height:
            t = g.dy + g.height
            top = t if top is None else max(top, t)
            bottom = g.dy if bottom is None else min(bottom, g.dy)
    if w <= 0:
        return 1
    h = (top - bottom) if top is not None else font.get_bounding_box()[1]
    h = max(h, 1)
    scale = min(max_scale, max_w // w)
    while scale > 1 and h * scale > target_h:
        scale -= 1
    return max(1, int(scale))


class Display:
    """Draws the controller's display state; touches the screen only on change."""

    def __init__(self):
        self._display = board.DISPLAY
        self._display.rotation = DISPLAY_ROTATION
        self.w = self._display.width
        self.h = self._display.height

        font, bitmap_font_ok = load_fonts()
        self.font = font
        max_w = self.w - 2 * TEXT_MARGIN_PX
        if bitmap_font_ok:
            stopped_max, pct_max = STOPPED_MAX_SCALE, PERCENT_MAX_SCALE
            mode_scale, cd_scale = MODE_LINE_SCALE, COUNTDOWN_SCALE
        else:
            stopped_max, pct_max = FALLBACK_STOPPED_SCALE, FALLBACK_PERCENT_SCALE
            mode_scale, cd_scale = FALLBACK_MODE_LINE_SCALE, FALLBACK_COUNTDOWN_SCALE
        self.stopped_scale = fit_scale(font, "STOPPED", max_w,
                                       int(self.h * STOPPED_TEXT_HEIGHT_FRAC), stopped_max)
        self.estop_scale = fit_scale(font, "E-STOPPED", max_w,
                                     int(self.h * STOPPED_TEXT_HEIGHT_FRAC), stopped_max)
        self.percent_scale = fit_scale(font, "100%", max_w,
                                       int(self.h * PERCENT_TEXT_HEIGHT_FRAC), pct_max)
        self.mode_scale = mode_scale
        self.countdown_scale = cd_scale

        self.root = displayio.Group()
        self.bg_bmp = displayio.Bitmap(1, 1, 1)
        self.bg_pal = displayio.Palette(1)
        self.bg_pal[0] = COLOR_DISABLED_BG
        self.root.append(displayio.TileGrid(self.bg_bmp, pixel_shader=self.bg_pal,
                                            width=self.w, height=self.h))

        self.bar_pal = displayio.Palette(1)
        self.bar_pal[0] = COLOR_FORWARD_BAR
        self.bar = vectorio_rectangle(self.bar_pal, self.h)
        self.bar.hidden = True
        self.root.append(self.bar)

        self.big = self._label(COLOR_WHITE, self.stopped_scale)
        self.mode = self._label(COLOR_WHITE, self.mode_scale)
        self.countdown = self._label(COLOR_WHITE, self.countdown_scale)
        self.countdown.anchor_point = (0.5, 0.0)
        self.root.append(self.big)
        self.root.append(self.mode)
        self.root.append(self.countdown)

        self._display.root_group = self.root
        self._last_key = None

    def _label(self, color, scale):
        lbl = Label(self.font, text="", color=color, scale=scale)
        lbl.anchor_point = (0.5, 0.5)
        lbl.hidden = True
        return lbl

    def _ink_center_offset(self, lbl):
        """Distance from the label origin (baseline) up to the middle of the
        visible ink, in pixels. Label bounding boxes include the font's full
        ascent/descent, so centering on them shifts caps-only text."""
        top = None
        bottom = None
        for ch in lbl.text:
            g = self.font.get_glyph(ord(ch))
            if g is None or not g.height:
                continue
            t = g.dy + g.height
            top = t if top is None else max(top, t)
            bottom = g.dy if bottom is None else min(bottom, g.dy)
        if top is None:
            return 0.0
        return (top + bottom) / 2.0 * lbl.scale

    def _place_center(self, lbl, cx, cy):
        # Center the visible ink (not the font box) on (cx, cy).
        # With anchor_point (0.5, 0.5) the library puts the center of the
        # label's bounding box at anchored_position.
        bb = lbl.bounding_box  # (x, y, w, h) relative to label origin
        # Horizontal: center the label bounding box on cx.
        lbl.anchor_point = (0.5, 0.5)
        lbl.anchored_position = (int(round(cx)), int(round(cy)))
        # Vertical: the label origin is the baseline; put the ink middle on cy.
        lbl.y = int(round(cy + self._ink_center_offset(lbl)))

    def _ink_height(self, lbl):
        return lbl.bounding_box[3] * lbl.scale

    def update(self, ds):
        key = ds.key()
        if key == self._last_key:
            return
        self._last_key = key

        self.big.hidden = True
        self.mode.hidden = True
        self.countdown.hidden = True
        self.bar.hidden = True

        if ds.screen == motor_logic.SCREEN_DISABLED:
            self.bg_pal[0] = COLOR_DISABLED_BG
            self._show_stopped(ds, COLOR_WHITE, with_mode=True)
        elif ds.screen == motor_logic.SCREEN_ESTOP:
            self.bg_pal[0] = COLOR_DISABLED_BG
            self.big.text = "E-STOPPED"
            self.big.scale = self.estop_scale
            self.big.color = COLOR_WHITE
            self.countdown.text = str(ds.countdown)
            # Stack E-STOPPED and the countdown, centered as a block.
            self._place_center(self.big, self.w / 2, self.h * 0.40)
            self._place_center(self.countdown, self.w / 2, 0)
            cd_h = self._ink_height(self.countdown)
            gap = TEXT_GAP_PX
            big_h = self._ink_height(self.big)
            top = (self.h - (big_h + gap + cd_h)) / 2.0
            self._place_center(self.big, self.w / 2, top + big_h / 2.0)
            self._place_center(self.countdown, self.w / 2,
                               top + big_h + gap + cd_h / 2.0)
            self.big.hidden = False
            self.countdown.hidden = False
        elif ds.screen == motor_logic.SCREEN_ENABLED_STOPPED:
            self.bg_pal[0] = COLOR_RUNNING_BG
            self._show_stopped(ds, COLOR_YELLOW, with_mode=False)
        else:  # forward / reverse
            self.bg_pal[0] = COLOR_RUNNING_BG
            if ds.bar_width > 0:
                self.bar_pal[0] = (COLOR_FORWARD_BAR if ds.screen == motor_logic.SCREEN_FORWARD
                                   else COLOR_REVERSE_BAR)
                self.bar.width = ds.bar_width
                self.bar.hidden = False
            self.big.text = ds.big_text
            self.big.scale = self.percent_scale
            self.big.color = COLOR_WHITE
            self._place_center(self.big, self.w / 2, self.h / 2)
            self.big.hidden = False

    def _show_stopped(self, ds, color, with_mode):
        self.big.text = "STOPPED"
        self.big.scale = self.stopped_scale
        self.big.color = color
        if not with_mode:
            self._place_center(self.big, self.w / 2, self.h / 2)
            self.big.hidden = False
            return
        self.mode.text = ds.mode_text
        # Lay out STOPPED above the mode line, the pair centered vertically.
        self._place_center(self.big, self.w / 2, 0)
        self._place_center(self.mode, self.w / 2, 0)
        big_h = self._ink_height(self.big)
        mode_h = self._ink_height(self.mode)
        gap = TEXT_GAP_PX
        top = (self.h - (big_h + gap + mode_h)) / 2.0
        self._place_center(self.big, self.w / 2, top + big_h / 2.0)
        self._place_center(self.mode, self.w / 2, top + big_h + gap + mode_h / 2.0)
        self.big.hidden = False
        self.mode.hidden = False


def vectorio_rectangle(palette, height):
    import vectorio
    return vectorio.Rectangle(pixel_shader=palette, width=1, height=height, x=0, y=0)


def main():
    # PWM first, disabled (no pulses, line low).
    pwm = PWMOutput(PWM_PIN)

    switch = digitalio.DigitalInOut(SWITCH_PIN)
    switch.switch_to_input(pull=digitalio.Pull.UP)

    speed_adc = analogio.AnalogIn(SPEED_PIN)
    mode_adc = analogio.AnalogIn(MODE_PIN)

    controller = Controller(build_config())
    display = Display()

    while True:
        now = time.monotonic()

        # 1) Switch first, every iteration, for the fastest kill.
        pressed = not switch.value
        if pressed and controller.enabled:
            # Only a new press while enabled kills; the speed reading decides
            # e-stop vs normal disable.
            if controller.check_disable(now, read_volts(speed_adc, SPEED_SAMPLES), pressed):
                pwm.kill()

        # 2) Normal update.
        speed_v = read_volts(speed_adc, SPEED_SAMPLES)
        mode_v = read_volts(mode_adc, MODE_SAMPLES)
        pressed = not switch.value
        controller.update(now, speed_v, mode_v, pressed)

        # 3) Output and display (display only redraws on change).
        pwm.apply(controller.pulse_us)
        display.update(controller.display_state(now))


if __name__ == "__main__":
    main()
