# ESP32-motor-controller

This controller variation uses a Lilygo T-Display-S3 module to provide both a graphical display and a user interface for controlling common FRC motors via PWM.

It provides bi-directional motor control at varying speeds to emasble the testing of mechanisms without require softwware.

## Operational modes

On startup, the motor output is disabled by driving the PWM signal low (no PWM).

Pressing the joystick enables motor control - moving the joystick right or left provides forward and reverse motor control in relation to the joystick posiution.  Pressing the joystick when the joystick is at the center "neutral" position disables the motor.  Pressing the joystick at any other position acts like an emergency stop (e-stop) stopping the motor immediately and locking out any controller functions for 5 seconds.

When the motor is disabled, moving the joystick in an up and down direction configures the controller.

* Moving the joystick to the up position toggles linear or logarithmic control. Log control provides more control on the lower end of the motor speed and is suitable for running motors at a slow speed for initial testing of mechanisms.  

* Moving the joystick to the down position toggles full or half speed mode.  Half speed limits the maximum motor speed to 1/2 speed and maintains half the speed  at any point along the controller speed curve as compared to full speed.

Any combination of these options can be set to provide a wide range of control options.

## Electrical connections

### Power

The Anderson Power Pole connections provide power to the controller as well as pass power through to the motor.  Either pair can be connected to a 12V power source or the motor being controlled.

The connections are flipped to allow each connection to be made independent of the other and not require a compound connection.

### PWM

The PWM signal is provided at the Molex SL connector at the top of the controller.  The PWM signal is provided at the contact corresponding to the locating arrow on the Molex SL connector housing.  The ground signal is provided at the opposing contact.  The center contact position is N/C.


## Bill of Materials

The following commercial parts are needed:

* Lilygo T-Display-S3 (https://www.amazon.com/dp/B09J112YR7)
* Joystick module (https://www.amazon.com/dp/B0F6SXBGMK)
* 5V regulator (this is a very common LM 2596 variant) https://www.ebay.com/itm/227416244917)
* 3-pin Molex SL panel mount housing (https://www.mouser.com/en/ProductDetail/Molex/70107-0037)
* (2) Anderson Power Pole bonded connector housings  with 45A contacts (https://powerwerx.com/anderson-powerpole-connectors-45amp-bonded)
* (6) #4 1" screws (suitable for plastic) (https://www.mcmaster.com/90380A275)
* (4) 1.2mm x 4mm long self tapping screws (old laptops are loaded with these sized screws)

A case is available at (https://cad.onshape.com/documents/25abab2971200e9470c59915/w/66fcd828d256bd8adb7e479f/e/0d69af528c6cedef50dcd7e9?page=2&email=chris.herzog%40gmail.com&renderMode=0&uiState=6b2315b8f9739446dc227eb2) or as a STEP file in this repository.





# Installing CircuitPython on the LilyGO T-Display-S3

## 1. Download the firmware
Download the 10.3.2 `.bin` from the
[CircuitPython LilyGO T-Display-S3 page](https://circuitpython.org/board/lilygo_tdisplay_s3/) - yoiu may need to go into archived versions to find this release

## 2. Enter bootloader mode
Hold the **BOOT** button (GPIO0), then tap **RST**, or plug in USB while holding BOOT, and release
The board appears as a serial port

The small hole in the top part of the case allows the use of a paperclip to reach the **BOOT** button without disassembly of the controller

Note:  The display will be dark during this entire operation.

## 3. Flash the firmware

### Option A: Browser (easiest)
1. Open the [Adafruit WebSerial ESPTool](https://adafruit.github.io/Adafruit_WebSerial_ESPTool/) in Chrome, Brave, or Edge
2. Click **Connect** and select the port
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

## 4. Finish
1. Press **RST** (or unplug and re-plug the USB cable to avoid opening the case).
2. A `CIRCUITPY` drive appears
3. Use a serial console (Mu, Thonny, or PuTTY) to reach the REPL (CircuitPython's interactive Python prompt - Read-Eval-Print Loop)

# Installing the motor controller software


1. Copy `code.py` and `motor_logic.py` to the root of `CIRCUITPY`
2. Copy `fonts/LeagueGothic-Condensed-72.pcf` to `/fonts/` on the board
3. Run `circup install adafruit_display_text adafruit_bitmap_font adafruit_ticks` via a serial connection to the REPL
4. Work through `BENCH_TEST.md` with a pot and a scope or meter (if available) before connecting a motor controller

