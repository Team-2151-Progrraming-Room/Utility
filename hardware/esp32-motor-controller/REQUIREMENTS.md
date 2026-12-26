# T-Display-S3 Motor Controller — Requirements

FRC Team 2151 · LilyGO T-Display-S3 (non-AMOLED) · CircuitPython 10.3.2
Values marked *(cfg)* are settings in the CONFIG section of `code.py`.

## Hardware / Pins
| Function | Pin | Notes |
|---|---|---|
| PWM output | GPIO12 (`board.IO12`) | 3.3 V logic; boot pull-down done in hardware |
| Speed input | GPIO2 (`board.IO2`) | Analog, 0–3.3 V direct (no divider) |
| Mode input | GPIO1 (`board.IO1`) | Analog, 3-position |
| Enable/disable switch | GPIO3 (`board.IO3`) | Active-low, internal pull-up |

- Onboard buttons are ignored. No logging. Loose-wire detection is out of scope.

## PWM Output
- Servo-style, 50 Hz.
- 1000 µs full reverse / 1500 µs neutral / 2000 µs full forward *(cfg)*.
- Disabled = duty 0 (no pulses, line held low).
- Powers up **disabled**.

## Speed Input (GPIO2)
- Below 0.3 V = full reverse; above 3.0 V = full forward *(cfg)*.
- Deadband (stop) = 1.65 V ± 0.1 V *(cfg)*.
- Readings averaged (4 samples per loop *(cfg)*); linear scaling between the deadband edges and the full-scale points.

## Enable / Disable Switch (GPIO3)
- Each press toggles enabled/disabled.
- **Enable** only allowed with the speed input in the deadband, after a 30 ms debounce *(cfg)*.
- **Disable** is immediate on the first low edge (no debounce).

## E-Stop
- Disabling while the speed input is **outside** the deadband is an e-stop.
- E-stop locks out enabling for **5 s** *(cfg)*; GPIO1 is not processed during the lockout.
- Disabling inside the deadband is a normal disable (no lockout).

## Mode Input (GPIO1)
- Positions: down < 0.3 V, center 1.65 V ± 0.1 V, up > 3.0 V *(cfg)*. In-between voltages hold the last state.
- **Up** toggles Linear ↔ Log. **Down** toggles Full ↔ Half.
- Toggles only while disabled and not locked out; ignored while enabled.
- Arming: GPIO1 must be seen at center after power-up, after a disable, and after a lockout before a toggle counts. Once armed, end-to-end moves count.
- Power-up defaults: **Linear** and **Half**.

## Output Mapping
- **Linear:** straight-line mapping.
- **Log:** audio taper, out = (e^(kx) − 1) / (e^k − 1), k = 3.0 *(cfg)*.
- **Half:** output scaled by 50% *(cfg)* across the full joystick travel → about 1250–1750 µs.

## Display (320 × 170, rotation 0 *(cfg)*)
- Font: League Gothic Condensed 72 px, auto-fit to the screen (1× on stacked screens so descenders like "g" in "Log" never clip; 2× on single-line screens).
- Stacked-line separation: 18 px (`TEXT_GAP_PX` *(cfg)*), with 4 px minimum edge margin (`TEXT_MARGIN_PX` *(cfg)*).
- **Disabled:** purple background `0x6A0DAD` (106, 13, 173) *(cfg)*, white `** DISABLED **`, mode line (e.g. "Linear / Half") below it. Top line stays in a fixed vertical position across all four mode strings.
- **E-stop lockout:** red background `0xB40000` (180, 0, 0) *(cfg)*, white **"E-STOPPED"** with a seconds countdown (5 → 1) below.
- **Enabled, in deadband:** black background, yellow **"STOPPED"**.
- **Enabled, forward:** black background, green bar plus percent.
- **Enabled, reverse:** black background, red bar plus absolute percent.
- Text centered by drawn pixels; stacked lines don't overlap.

## Timing / Responsiveness
- Switch check and PWM update run on every loop pass; the kill path is never delayed.
- Display redraws only on change, at most about every 0.1 s *(cfg)*, and only when the percent changes by ≥ 2 *(cfg)*. Screen, mode, and countdown changes redraw promptly; the final value is always shown once the stick stops.
- Display auto-refresh off; refresh only after a redraw.
