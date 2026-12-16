ESP32-motor-controller

This controller variation uses a Lilygo T-Display-S3 module to provide both a graphical display and a user interface for controlling common FRC motors via PWM.

The following commercial parts are needed:

* Lilygo T-Display-S3 (https://www.amazon.com/dp/B09J112YR7)
* Joystick module (https://www.amazon.com/dp/B0F6SXBGMK)
* 5V regulator (this is a very common LM 2596 variant) https://www.ebay.com/itm/227416244917)
* 3-pin Molex SL panel mount housing (https://www.mouser.com/en/ProductDetail/Molex/70107-0037)
* (2) Anderson Power Pole bonded connector housings  with 45A contacts (https://powerwerx.com/anderson-powerpole-connectors-45amp-bonded)
* (6) #4 1" screws (suitable for plastic) (https://www.mcmaster.com/90380A275)
* (4) 1.2mm x 4mm long self tapping screws (old laptops are loaded with these sized screws)





# Installing CircuitPython on the LilyGO T-Display-S3

## 1. Download the firmware
Download the latest stable `.bin` from the
[CircuitPython LilyGO T-Display-S3 page](https://circuitpython.org/board/lilygo_tdisplay_s3/).

## 2. Enter bootloader mode
Hold the **BOOT** button (GPIO0), then tap **RST**, or plug in USB while holding BOOT, and release.
The board appears as a serial port.

The small hole in the top part of the case allows the use of a paperclip to reach the **BOOT** button without disassembly of the controller.

## 3. Flash the firmware

### Option A: Browser (easiest)
1. Open the [Adafruit WebSerial ESPTool](https://adafruit.github.io/Adafruit_WebSerial_ESPTool/) in Chrome or Edge.
2. Click **Connect** and select the port.
3. Click **Erase**.
4. Program the `.bin` file at offset `0x0`.

### Option B: Command line
```bash
pip install esptool
esptool.py --chip esp32s3 --port COM5 erase_flash
esptool.py --chip esp32s3 --port COM5 write_flash -z 0x0 firmware.bin
```
Replace `COM5` and `firmware.bin` with your port and file name.

## 4. Finish
1. Press **RST**.
2. A `CIRCUITPY` drive appears.
3. Put your program in `code.py`.
4. Use a serial console (Mu, Thonny, or PuTTY) to reach the REPL.

> The built-in display is available as `board.DISPLAY`.

