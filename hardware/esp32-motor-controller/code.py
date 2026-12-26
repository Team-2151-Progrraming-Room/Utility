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
SPEED_SAMPLES = 4             # cfg  readings averaged per loop (was 8)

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
DISPLAY_ROTATION = 0          # cfg  0 = flipped orientation on this board; 180 = the other way up
SCREEN_WIDTH = 320
SCREEN_HEIGHT = 170
COLOR_DISABLED_BG = 0x6A0DAD  # cfg  purple, RGB(106, 13, 173), disabled screen
COLOR_ESTOP_BG = 0xB40000     # cfg  medium red, about RGB(180, 0, 0), E-STOPPED screen
COLOR_RUNNING_BG = 0x000000   # black
COLOR_WHITE = 0xFFFFFF
COLOR_STOPPED_TEXT = 0xB040FF  # cfg  purple, RGB(176, 64, 255), enabled "STOPPED" text on black
COLOR_FORWARD_BAR = 0x00C000  # cfg  green
COLOR_REVERSE_BAR = 0xE00000  # cfg  red
FONT_PATH = "/fonts/LeagueGothic-Condensed-72.pcf"  # cfg  sans-serif bitmap font
TEXT_MARGIN_PX = 4            # cfg  minimum gap between text and screen edges
TEXT_GAP_PX = 18             # cfg  vertical gap between STOPPED and the mode line / countdown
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

# --- Display redraw throttling (keeps the control loop responsive) ---
DISPLAY_MIN_INTERVAL_S = 0.1  # cfg  minimum time between percent/bar redraws (~10 Hz)
PERCENT_DISPLAY_STEP = 2      # cfg  redraw running screen when percent changes by >= this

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
        self._display.auto_refresh = False   # refresh only after an actual redraw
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
        # Red disabled screen says "** DISABLED **"; sized to fit the width on its own.
        self.disabled_scale = fit_scale(font, "** DISABLED **", max_w,
                                        int(self.h * STOPPED_TEXT_HEIGHT_FRAC), stopped_max)
        # Yellow "STOPPED" (enabled, speed in deadband) keeps its own size.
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

        # Screens that stack a second line (disabled: mode line; e-stop:
        # countdown) must fit the big text PLUS the tallest second line, with
        # TEXT_MARGIN_PX left above and below. The "g" in "Log / Half" and
        # "Log / Full" has a descender, so those mode lines are taller.
        self.mode_block_h = self._tallest_ink(
            self.mode, self.mode_scale,
            ("Linear / Half", "Linear / Full", "Log / Half", "Log / Full"))
        self.countdown_block_h = self._tallest_ink(
            self.countdown, self.countdown_scale, ("5", "4", "3", "2", "1"))
        self.disabled_scale = self._fit_stacked_scale(
            self.big, "** DISABLED **", self.disabled_scale, self.mode_block_h)
        self.estop_scale = self._fit_stacked_scale(
            self.big, "E-STOPPED", self.estop_scale, self.countdown_block_h)

        self._last_key = None
        self._shown = {}          # label -> (text, scale, color, cx, cy)
        self.redraw_count = 0

    def _label(self, color, scale):
        lbl = Label(self.font, text="", color=color, scale=scale)
        lbl.anchor_point = (0.5, 0.5)
        lbl.hidden = True
        return lbl

    @staticmethod
    def _ink_extents(lbl):
        """Visible-ink box of a label, in unscaled pixels relative to the
        label's own origin: (left, top, right, bottom).

        label.bounding_box is NOT the ink: in adafruit_display_text 5.x the
        bitmap_label bitmap is a "loose" box (font ascent + descent) whose top
        sits at about -ascent/2, while the glyphs are drawn relative to the
        baseline. For League Gothic 72 that puts the capitals ~32 px below the
        bounding-box top, so centering on bounding_box pushes text down.
        The ink is measured from the label's own bitmap instead, which works
        for any font (PCF/BDF or terminalio).
        """
        tg = None
        for i in range(len(lbl)):
            g = lbl[i]
            for j in range(len(g)):
                if hasattr(g[j], "bitmap"):
                    tg = g[j]
        if tg is None or not lbl.text:
            bb = lbl.bounding_box
            return bb[0], bb[1], bb[0] + bb[2], bb[1] + bb[3]
        bmp = tg.bitmap
        w, h = bmp.width, bmp.height
        rows = [y for y in range(h) if any(bmp[x, y] for x in range(w))]
        cols = [x for x in range(w) if any(bmp[x, y] for y in range(h))]
        if not rows:
            bb = lbl.bounding_box
            return bb[0], bb[1], bb[0] + bb[2], bb[1] + bb[3]
        return (tg.x + cols[0], tg.y + rows[0],
                tg.x + cols[-1] + 1, tg.y + rows[-1] + 1)

    def _ink_height(self, lbl):
        left, top, right, bottom = self._ink_extents(lbl)
        return (bottom - top) * lbl.scale

    def _ink_top_offset(self, lbl):
        """Distance in screen px from the label's y to the top of its ink."""
        return self._ink_extents(lbl)[1] * lbl.scale

    def _tallest_ink(self, lbl, scale, texts):
        """Tallest ink height (screen px) of lbl across texts, at scale."""
        old_text, old_scale = lbl.text, lbl.scale
        tallest = 0
        for t in texts:
            lbl.text = t
            lbl.scale = scale
            tallest = max(tallest, self._ink_height(lbl))
        lbl.text = old_text
        lbl.scale = old_scale
        return tallest

    def _fit_stacked_scale(self, lbl, text, scale, second_h):
        """Largest scale (<= scale, >= 1) at which text stacked above a second
        line of height second_h fits between the top and bottom margins."""
        avail = self.h - 2 * TEXT_MARGIN_PX - TEXT_GAP_PX - second_h
        old_text, old_scale = lbl.text, lbl.scale
        lbl.text = text
        while scale > 1:
            lbl.scale = scale
            if self._ink_height(lbl) <= avail:
                break
            scale -= 1
        lbl.text = old_text
        lbl.scale = old_scale
        return scale

    def _stack_top(self, big_h, second_block_h):
        """Top row of the big text when it is stacked above a second-line
        area of height second_block_h, the whole block centered vertically
        and kept inside the top/bottom margins."""
        block_h = big_h + TEXT_GAP_PX + second_block_h
        top = (self.h - block_h) / 2.0
        top = max(top, float(TEXT_MARGIN_PX))
        top = min(top, self.h - TEXT_MARGIN_PX - block_h)
        return top

    def _place_ink_top(self, lbl, cx, ink_top):
        """Center lbl horizontally on cx with the top of its ink at ink_top."""
        lbl.anchor_point = (0.5, 0.5)
        bb = lbl.bounding_box
        left, top, right, bottom = self._ink_extents(lbl)
        s = lbl.scale
        box_cx = (bb[0] + bb[2] / 2.0) * s
        ink_cx = (left + right) / 2.0 * s
        x = int(round(cx + box_cx - ink_cx))
        box_cy = (bb[1] + bb[3] / 2.0) * s
        y = int(round(ink_top + box_cy - top * s))
        if lbl.anchored_position != (x, y):
            lbl.anchored_position = (x, y)

    def _set_label_top(self, name, lbl, text, scale, color, cx, ink_top):
        """Like _set_label, but positions by the top of the ink."""
        prev = self._shown.get(name)
        content_changed = prev is None or prev[0] != text or prev[1] != scale
        if lbl.text != text:
            lbl.text = text
        if lbl.scale != scale:
            lbl.scale = scale
        if lbl.color != color:
            lbl.color = color
        if content_changed or prev[3] != cx or prev[4] != ink_top or lbl.anchor_point != (0.5, 0.5):
            self._place_ink_top(lbl, cx, ink_top)
        self._shown[name] = (text, scale, color, cx, ink_top)

    def _place_center(self, lbl, cx, cy):
        """Center the visible ink of lbl on (cx, cy).

        Call only after lbl.text and lbl.scale are final. Uses
        anchor_point=(0.5, 0.5); anchored_position is computed from the
        label's bounding_box (the library centers that box on
        anchored_position) and shifted so the ink, not the box, is centered.
        """
        lbl.anchor_point = (0.5, 0.5)
        bb = lbl.bounding_box  # (x, y, w, h), unscaled, relative to origin
        left, top, right, bottom = self._ink_extents(lbl)
        s = lbl.scale
        box_cx = (bb[0] + bb[2] / 2.0) * s
        box_cy = (bb[1] + bb[3] / 2.0) * s
        ink_cx = (left + right) / 2.0 * s
        ink_cy = (top + bottom) / 2.0 * s
        lbl.anchored_position = (int(round(cx + box_cx - ink_cx)),
                                 int(round(cy + box_cy - ink_cy)))

    def refresh(self):
        """Push the drawn frame to the panel (auto_refresh is off)."""
        self._display.refresh()

    @staticmethod
    def _set_hidden(obj, hidden):
        if obj.hidden != hidden:
            obj.hidden = hidden

    def _set_label(self, name, lbl, text, scale, color, cx, cy):
        """Set text/scale/color only if changed; re-center only if needed."""
        prev = self._shown.get(name)
        content_changed = prev is None or prev[0] != text or prev[1] != scale
        if lbl.text != text:
            lbl.text = text
        if lbl.scale != scale:
            lbl.scale = scale
        if lbl.color != color:
            lbl.color = color
        if content_changed or prev[3] != cx or prev[4] != cy:
            self._place_center(lbl, cx, cy)
        self._shown[name] = (text, scale, color, cx, cy)

    def update(self, ds):
        """Draw ds if it differs from what is shown. Returns True if redrawn."""
        key = ds.key()
        if key == self._last_key:
            return False
        self._last_key = key
        self.redraw_count += 1

        if ds.screen == motor_logic.SCREEN_DISABLED:
            if self.bg_pal[0] != COLOR_DISABLED_BG:
                self.bg_pal[0] = COLOR_DISABLED_BG
            self._set_hidden(self.bar, True)
            self._set_hidden(self.countdown, True)
            self._show_stopped(ds, COLOR_WHITE, with_mode=True)
        elif ds.screen == motor_logic.SCREEN_ESTOP:
            if self.bg_pal[0] != COLOR_ESTOP_BG:
                self.bg_pal[0] = COLOR_ESTOP_BG
            self._set_hidden(self.bar, True)
            self._set_hidden(self.mode, True)
            # Stack E-STOPPED and the countdown, centered as a block.
            big, cd = self.big, self.countdown
            if big.text != "E-STOPPED":
                big.text = "E-STOPPED"
            if big.scale != self.estop_scale:
                big.scale = self.estop_scale
            cd_text = str(ds.countdown)
            if cd.text != cd_text:
                cd.text = cd_text
            if cd.scale != self.countdown_scale:
                cd.scale = self.countdown_scale
            # Fixed block based on the tallest countdown digit, so E-STOPPED
            # and the top of the countdown stay put as the count changes.
            big_h = self._ink_height(big)
            top = self._stack_top(big_h, self.countdown_block_h)
            self._set_label_top("big", big, "E-STOPPED", self.estop_scale, COLOR_WHITE,
                                self.w / 2, top)
            self._set_label_top("cd", cd, cd_text, self.countdown_scale, COLOR_WHITE,
                                self.w / 2, top + big_h + TEXT_GAP_PX)
            self._set_hidden(big, False)
            self._set_hidden(cd, False)
        elif ds.screen == motor_logic.SCREEN_ENABLED_STOPPED:
            if self.bg_pal[0] != COLOR_RUNNING_BG:
                self.bg_pal[0] = COLOR_RUNNING_BG
            self._set_hidden(self.bar, True)
            self._set_hidden(self.countdown, True)
            self._show_stopped(ds, COLOR_STOPPED_TEXT, with_mode=False)
        else:  # forward / reverse
            if self.bg_pal[0] != COLOR_RUNNING_BG:
                self.bg_pal[0] = COLOR_RUNNING_BG
            self._set_hidden(self.mode, True)
            self._set_hidden(self.countdown, True)
            if ds.bar_width > 0:
                bar_color = (COLOR_FORWARD_BAR if ds.screen == motor_logic.SCREEN_FORWARD
                             else COLOR_REVERSE_BAR)
                if self.bar_pal[0] != bar_color:
                    self.bar_pal[0] = bar_color
                if self.bar.width != ds.bar_width:
                    self.bar.width = ds.bar_width
                self._set_hidden(self.bar, False)
            else:
                self._set_hidden(self.bar, True)
            self._set_label("big", self.big, ds.big_text, self.percent_scale,
                            COLOR_WHITE, self.w / 2, self.h / 2)
            self._set_hidden(self.big, False)
        return True

    def _show_stopped(self, ds, color, with_mode):
        if not with_mode:
            # Enabled, speed in deadband: purple "STOPPED".
            self._set_hidden(self.mode, True)
            self._set_label("big", self.big, "STOPPED", self.stopped_scale, color,
                            self.w / 2, self.h / 2)
            self._set_hidden(self.big, False)
            return
        # Disabled: "DISABLED" above the mode line. The block is sized from the
        # tallest of the four mode lines and both lines are placed by the top
        # of their ink, so "DISABLED" and the mode line stay in the same place
        # (and inside the margins) whether the mode line has a descender or not.
        big, mode = self.big, self.mode
        text = ds.big_text or "** DISABLED **"
        scale = self.disabled_scale
        if big.text != text:
            big.text = text
        if big.scale != scale:
            big.scale = scale
        if mode.text != ds.mode_text:
            mode.text = ds.mode_text
        if mode.scale != self.mode_scale:
            mode.scale = self.mode_scale
        big_h = self._ink_height(big)
        top = self._stack_top(big_h, self.mode_block_h)
        self._set_label_top("big", big, text, scale, color, self.w / 2, top)
        self._set_label_top("mode", mode, ds.mode_text, self.mode_scale, COLOR_WHITE,
                            self.w / 2, top + big_h + TEXT_GAP_PX)
        self._set_hidden(big, False)
        self._set_hidden(mode, False)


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
    throttle = motor_logic.DisplayThrottle(DISPLAY_MIN_INTERVAL_S, PERCENT_DISPLAY_STEP)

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

        # 3) Output every pass.
        pwm.apply(controller.pulse_us)

        # 4) Display: throttled, and refreshed only after an actual redraw.
        ds = controller.display_state(now)
        if throttle.should_draw(now, ds):
            if display.update(ds):
                display.refresh()


if __name__ == "__main__":
    main()
