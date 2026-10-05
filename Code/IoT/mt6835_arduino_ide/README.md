# MT6835 Arduino IDE Angle Test

Standalone Arduino IDE sketch for checking an MT6835 magnetic encoder with an
ESP32. It reads the encoder over SPI and prints the raw angle, angle in degrees,
CRC result, and encoder status flags to Serial Monitor. It is a test tool; it
does not drive the stepper motor or replace the open-loop PlatformIO project.

## Wiring

Defaults are for a classic ESP32 DevKit using VSPI:

| MT6835 breakout label | ESP32 DevKit |
| --- | --- |
| VCC | 3V3 (unless the breakout documentation specifies otherwise) |
| GND | GND |
| SCK / CLK | GPIO 18 |
| MISO / SDO | GPIO 19 |
| MOSI / SDI | GPIO 23 |
| CS / NSS | GPIO 32 |

Use the breakout's labels and documentation; pin labels and power circuitry
vary between MT6835 modules. Do not assume a board that accepts 5 V also has
5 V-tolerant SPI signals. Tie encoder and ESP32 grounds together. GPIO 32 is
chosen as chip select to avoid the stepper pins used by the existing firmware.

Mount the specified diametrically magnetized magnet centered above the sensor,
with the module's recommended orientation and air gap. Keep the magnet aligned
while rotating it by hand.

## Arduino IDE

1. Install Arduino IDE 2.x and the `esp32 by Espressif Systems` board package.
2. Open `mt6835_arduino_ide.ino` from this folder.
3. Select the ESP32 board and serial port.
4. Upload the sketch and open Serial Monitor at **115200 baud**.
5. Slowly rotate the magnet; angle should move smoothly through approximately
   0–360 degrees. A CRC error or persistent status warning indicates a wiring,
   signal-integrity, magnet alignment, or module-compatibility issue.

No additional Arduino library is required; the sketch uses the ESP32 Arduino
core's built-in SPI library. To use different pins, edit the pin constants and
`SPI.begin()` call near the top of the sketch.

The SPI transaction format and CRC implementation are based on the MT6835
implementation in [SimpleFOC Arduino-FOC-drivers](https://github.com/simplefoc/Arduino-FOC-drivers),
licensed under MIT; see [`NOTICE.md`](NOTICE.md).
