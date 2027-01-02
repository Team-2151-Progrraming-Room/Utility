# T-Display-S3 PWM Motor Controller (FRC Team 2151)

CircuitPython firmware that turns a LilyGO T-Display-S3 into a servo-style PWM
controller for a SPARK MAX or Talon-series controller (including TalonFX and TalonFXS), with a speed input, configuration via joystick input, an enable/disable switch, and a status display.

It provides bi-directional motor control at varying speeds to enable the testing of mechanisms without requiring software.

> **CircuitPython version:** tested on **CircuitPython 10.3.2**.
> **CircuitPython 11.0.0 boot-looped on this board** (the USB serial port kept
> appearing and disappearing), so stay on 10.3.2.

## Operational modes

On startup, the motor output is disabled by driving the PWM signal low (no PWM).

Pressing the joystick enables motor control - moving the joystick right or left provides forward and reverse motor control in relation to the joystick posiution.  Pressing the joystick when the joystick is at the center "neutral" position disables the motor.  Pressing the joystick at any other position acts like an emergency stop (e-stop) stopping the motor immediately and locking out any controller functions for 5 seconds.

When the motor is disabled, moving the joystick in an up and down direction configures the controller.

* Moving the joystick to the up position toggles linear or logarithmic control. Log control provides more control on the lower end of the motor speed and is suitable for running motors at a slow speed for initial testing of mechanisms.  

* Moving the joystick to the down position toggles full or half speed mode.  Half speed limits the maximum motor speed to 1/2 speed and maintains half the speed  at any point along the controller speed curve as compared to full speed.

Any combination of these options can be set to provide a wide range of control options.

## Files

| File | Purpose |
| --- | --- |
| `code.py` | Hardware I/O, display drawing, main loop, and the CONFIG section |
| `motor_logic.py` | Pure control logic (state machine, mapping, debounce, e-stop lockout, GPIO1 arming, display-state decisions). No hardware imports |
| `test_logic.py` | Desktop tests: `python3 test_logic.py` |
| `fonts/LeagueGothic-Condensed-72.pcf` | Sans-serif bitmap font for the large text |
| `BENCH_TEST.md` | Checklist for testing on the real board |

## External Electrical connections

### Power

The Anderson Power Pole connections provide power to the controller as well as pass power through to the motor.  Either pair can be connected to a 12V power source or the motor being controlled.

The connections are flipped to allow each connection to be made independent of the other and not require a compound connection.

### PWM

The PWM signal is provided at the Molex SL connector at the top of the controller.  The PWM signal is provided at the contact corresponding to the locating arrow on the Molex SL connector housing.  The ground signal is provided at the opposing contact.  The center contact position is N/C.

## Wiring Details

All grounds must be common: T-Display-S3 GND, the input circuit grounds, the
motor controller GND (PWM cable ground), and 12VDC inputs.

| Board pin | CircuitPython name | Function |
| --- | --- | --- |
| GPIO12 | `board.IO12` | PWM output to SPARK MAX / Talon SRX signal. Needs the hardware pull-down so the line stays low during boot (10k resistor to ground should be fine)|
| GPIO2 | `board.IO2` | Analog speed input, 0-3.3 V, read directly (no divider). 1.65 V = stop - this is the Y joystick axis as mounted in the controller |
| GPIO1 | `board.IO1` | Analog 3-position mode input, 0-3.3 V, read directly. down < 0.3 V, center about 1.65 V, up > 3.0 V  - this is the X joystick access |
| GPIO3 | `board.IO3` | Joystick button - Enable/disable pushbutton to GND, active low. Internal pull-up is enabled in software |

Power the board at 12V via either of the red/black pairs of the APP connectors at the end of the handle (all regulation is handled internally). The other conenctor can be used to pass power to the motor and uses a large gauge internal connection to supply full power to the associated motor.  The PWM output is 3.3 V logic, which SPARK MAX and
Talon-series normally accept.

The onboard buttons (GPIO0, GPIO14) are not used.

## Install

Be sure to install CircuitPython on your board before performing the following steps!

See `Installing CircuitPython on the LilyGO T-Display-S3` later in this document for details.


Copy to the `CIRCUITPY` drive:

```
CIRCUITPY/
  code.py
  motor_logic.py
  lib/
    adafruit_display_text/      (bitmap_label, label, ...)
    adafruit_bitmap_font/       (bdf, pcf, bitmap_font, ...)
    adafruit_ticks.mpy
  fonts/
    LeagueGothic-Condensed-72.pcf
```
Once the files have been coied to the board, it will reboot.  After booting, it should display the purple background "** DISABLED **" screen.


### Font Details

`LeagueGothic-Condensed-72.pcf` is the file `lib/font_league_gothic_condensed_72_latin1/font.pcf`
from the Adafruit CircuitPython Fonts bundle, release 20250418.0.0:
<https://github.com/adafruit/circuitpython-fonts/releases/tag/20250418.0.0>

If the font file (or `adafruit_bitmap_font`) is missing, the firmware falls back
to the built-in `terminalio.FONT`, scaled up.

## Code CONFIG section

All settings are named constants at the top of `code.py`, between the
`CONFIG` and `END CONFIG` banners. Items marked "cfg" in the requirements:

| Constant | Default | Meaning |
| --- | --- | --- |
| `PWM_FULL_REVERSE_US`, `PWM_NEUTRAL_US`, `PWM_FULL_FORWARD_US` | 1000, 1500, 2000 | Pulse widths at 50 Hz |
| `SPEED_FULL_REVERSE_V` / `SPEED_FULL_FORWARD_V` | 0.3 / 3.0 | Speed input full-scale thresholds |
| `SPEED_DEADBAND_CENTER_V`, `SPEED_DEADBAND_HALF_WIDTH_V` | 1.65, 0.1 | Speed stop zone 1.55-1.75 V |
| `SPEED_SAMPLES` | 8 | ADC readings averaged for speed |
| `MODE_DOWN_V`, `MODE_UP_V` | 0.3, 3.0 | GPIO1 down / up thresholds |
| `MODE_CENTER_V`, `MODE_CENTER_HALF_WIDTH_V` | 1.65, 0.1 | GPIO1 center zone (separate from speed deadband) |
| `MODE_SAMPLES` | 8 | ADC readings averaged for GPIO1 |
| `ENABLE_DEBOUNCE_MS` | 30 | Debounce before enabling (disable is immediate) |
| `ESTOP_LOCKOUT_S` | 5.0 | Enable lockout after an e-stop |
| `LOG_STEEPNESS` | 3.0 | k in (e^(k*x) - 1) / (e^k - 1); near 0 = linear |
| `HALF_POWER_SCALE` | 0.5 | Half-power multiplier |
| `DISPLAY_ROTATION` | 180 | Board default is 0 (landscape); 180 rotates it 180 degrees |
| `COLOR_DISABLED_BG` | 0xB40000 | Medium red, RGB(180, 0, 0) |
| `COLOR_YELLOW`, `COLOR_FORWARD_BAR`, `COLOR_REVERSE_BAR` | yellow, green, red | Running screens |
| `FONT_PATH` | `/fonts/LeagueGothic-Condensed-72.pcf` | Bitmap font file |
| `STOPPED_TEXT_HEIGHT_FRAC`, `STOPPED_MAX_SCALE` | 0.75, 2 | STOPPED / E-STOPPED target height and max integer scale |
| `PERCENT_TEXT_HEIGHT_FRAC`, `PERCENT_MAX_SCALE` | 0.75, 2 | Percent text |
| `MODE_LINE_SCALE`, `COUNTDOWN_SCALE` | 1, 1 | Mode line and countdown |
| `FALLBACK_*_SCALE` | 6, 6, 2, 3 | Scales used with terminalio fallback |
| `TEXT_MARGIN_PX`, `TEXT_GAP_PX` | 4, 4 | Side margin and vertical gap |

Text scale is an integer (bitmap fonts can only be scaled by whole numbers).
The scale used is the largest one up to the max that fits the width.

## Behaviour summary

- Power-up: output disabled (no pulses, line low), set for Linear mode and Half power scaling. Screen: purple, "** DISABLED **", "Linear / Half".
- Pressing the joystick button (GPIO3) while the speed input is in the deadband and held for the debounce time will enable the PWM output
- Pressing the joystick button while enabled will immediately disable the output on the first low reading.
  - If speed either in forward or reverse (outside the joystick deadband - GPIO2): E-stop. Screen shows E-STOPPED and a 5 second countdown will be displayed with and all joystick inputs locked-out during this time.
  - If the motor is stopped (inside the joystick deadband): normal disable, back to "** "DISABLED **"" screen, re-enable allowed after debounce.
- Moving the joystick up/down (GPIO1) while disabled and not locked out: moving up toggles Linear/Log speed curves (modifying the response curve of the joystick for either linear control or logarithmic curved for more low speed control), moving down toggles Full/Half power scaling (either full speed at full travel or cutting the motor speed by 50% for any joystick speed position for even more low speed motor control or power limiting for testing). Joystick must be seen at center after power-up, after any disable, or after a lockout ends to change configuration settings. After that, center-to-down or center-to-up moves are active.
- A joystick press that enables motor control is ignored while still held so holding the button does not immediately disable again. It must be released to enable the disable or E-stop functionality.
- The joystick switch pressed at power-up is ignored until it has been released.

## Desktop tests

```bash
python3 test_logic.py
python3 -m py_compile code.py motor_logic.py
```

## Bill of Materials

The following commercial parts are needed:

* Lilygo T-Display-S3 (https://www.amazon.com/dp/B09J112YR7)
* Joystick module (https://www.amazon.com/dp/B0F6SXBGMK - adequate but it reaches full values after about 60% of the travel in each direction so alternative joysticks might be worth investigating with corresponding updates to the CAD to mount them)
* 5V regulator (this is a very common LM 2596 variant) https://www.ebay.com/itm/227416244917)
* 3-pin Molex SL panel mount housing (https://www.mouser.com/en/ProductDetail/Molex/70107-0037)
* (2) Anderson Power Pole bonded connector housings  with 30A contacts (https://powerwerx.com/anderson-powerpole-connectors-45amp-bonded)
* (6) #4 1" screws (suitable for plastic) (https://www.mcmaster.com/90380A275)
* (4) M3 x 6-10mm long or #4 X 3/8" self tapping screws (https://www.mcmaster.com/99461A941 or https://www.mcmaster.com/90380A108)

A case is available at (https://cad.onshape.com/documents/25abab2971200e9470c59915/w/66fcd828d256bd8adb7e479f/e/0d69af528c6cedef50dcd7e9?page=2&email=chris.herzog%40gmail.com&renderMode=0&uiState=6b2315b8f9739446dc227eb2) or as a STEP file in this repository.





# Installing CircuitPython on the LilyGO T-Display-S3

## 1. Download the firmware
Download the 10.3.2 `.bin` from the
[CircuitPython LilyGO T-Display-S3 page](https://circuitpython.org/board/lilygo_tdisplay_s3/) - you may need to go into archived versions to find this release as thge 11.x version hads some issues (see above)

## 2. Enter bootloader mode
Hold the **BOOT** button (GPIO0), then tap **RST**, or plug in USB while holding BOOT, and release the **BOOT** button

The board appears as a USB serial port

The small hole in the top part of the case allows the use of a paperclip to reach the **BOOT** button without disassembly of the controller

Note:  The display will be dark during this entire operation.

## 3. Flash the firmware

### Option A: Browser (easiest)
1. Open the [Adafruit WebSerial ESPTool](https://adafruit.github.io/Adafruit_WebSerial_ESPTool/) in Chrome, Brave, or Edge
2. Set the speed at 115200 baud and click **Connect** and select the port
3. Click **Erase**
4. Program the `.bin` file at offset `0x0`

Note:  11.0.0 of CircuitPython seems to have trouble with this board (continuous rebooting) - use 10.3.2.

### Option B: Command line
```bash
pip install esptool
esptool.py --chip esp32s3 --port COM5 erase_flash
esptool.py --chip esp32s3 --port COM5 write_flash -z 0x0 firmware.bin
```
Replace `COM5` and `firmware.bin` with your port and file name

## 4. Reboot
1. Unplug and re-plug the USB cable
2. You'll see some activity on the screen and a `CIRCUITPY` drive appears

## 5. Install Motor Controller Software
1. Copy code.py and motor_logic.py as well as the contents of the lib/ and fonts/ to the root drive on the 'CIRCUITPY' drive
2. The board should automatically reboot and a purple screen showing "** DISABLED **" and "Linear / Half" should display after a brief boot sequence
3. The board is ready to go!

