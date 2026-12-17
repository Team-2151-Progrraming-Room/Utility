# Bench test checklist

Equipment: T-Display-S3 with the firmware installed, two potentiometers (e.g. 10 kOhm)
wired as voltage dividers from 3V3 to GND for GPIO2 and GPIO1 (keep wipers within
0-3.3 V), a normally-open pushbutton from GPIO3 to GND, and an oscilloscope
(preferred) or a servo tester / logic analyzer on GPIO12. A multimeter on DC volts
can check the input voltages. Leave the motor controller disconnected, or the
motor unpowered, until the PWM checks pass.

Record measured values next to each step.

## 1. Power-up
- [ ] Power on. GPIO12 shows **no pulses** and sits low (scope), including during boot.
- [ ] Screen is landscape, rotated 180 degrees from the board's default. If upside down, set `DISPLAY_ROTATION = 0`.
- [ ] Screen: medium red background, large white "STOPPED", "Linear / Half" below it. Nothing clipped.
- [ ] Large text uses the bitmap font, not blocky terminalio (if blocky, check `/fonts/LeagueGothic-Condensed-72.pcf`).

## 2. Mode input (GPIO1), disabled
- [ ] If GPIO1 starts away from center, moving it to up or down does nothing until it has been at center (about 1.55-1.75 V).
- [ ] Center -> up: mode line changes to "Log / Half". Up -> center: no change.
- [ ] Center -> down: "Log / Full".
- [ ] Up -> down directly: Full/Half toggles. Down -> up directly: Linear/Log toggles.
- [ ] GPIO1 between positions (e.g. 2.4 V) does not change anything.

## 3. Enable
- [ ] Set GPIO1 back to Linear / Half for the next checks.
- [ ] Speed pot at 2.5 V, press the button: stays disabled.
- [ ] Speed pot at 0.8 V, press: stays disabled.
- [ ] Speed pot at 1.65 V, press: enabled. Screen black with yellow "STOPPED". PWM now outputs about 1500 us pulses at 50 Hz (20 ms period).
- [ ] A very quick tap (under ~30 ms) does not enable.
- [ ] Holding the button after enabling does not disable it again.

## 4. Speed and mapping (Linear / Half)
- [ ] Forward slowly: green bar grows from the left, white percent rises. Full forward (3.3 V): "50%", bar half width, pulse about 1750 us.
- [ ] Reverse: red bar, positive percent. Full reverse (0 V): "50%", pulse about 1250 us.
- [ ] Speed back in 1.55-1.75 V: yellow STOPPED, about 1500 us.

## 5. Full and Log
- [ ] Normal disable (speed in deadband, press). GPIO1 to center, then down: "Linear / Full".
- [ ] Enable, full forward: "100%", bar full width, about 2000 us. Full reverse: about 1000 us.
- [ ] Disable, GPIO1 center then up: "Log / Full". Enable, move speed to half way between 1.75 V and 3.0 V (about 2.37 V): percent about 18% (less than 50%, fine control near stop), pulse about 1590 us.
- [ ] Move GPIO1 while enabled: mode does not change.

## 6. Disable and e-stop
- [ ] Enabled, speed in deadband, press: normal disable, red STOPPED with mode line, no pulses. Press again: re-enables.
- [ ] Enabled, speed at full forward, press: output stops immediately (scope shows the line low, no pulses). Screen red "E-STOPPED" with countdown 5, 4, 3, 2, 1, then STOPPED with the mode line.
- [ ] During the countdown, move speed to center and press: does not enable.
- [ ] During the countdown, move GPIO1 up/down: mode line unchanged afterwards.
- [ ] After the countdown, GPIO1 must return to center before it changes modes.
- [ ] After the countdown, press with speed in deadband: enables.

## 7. Display
- [ ] No flicker or tearing while moving the speed pot; screen only changes when the value changes.
- [ ] Percent is a whole number and shows the actual output (max 50% in Half).

## 8. Motor controller
- [ ] Connect SPARK MAX / Talon SRX signal and ground. Confirm neutral, forward and reverse directions and that disabled means the controller sees no signal (does not drive).
