# ESP32 Open-Loop Motion Dashboard

PlatformIO project for the ESP32 stepper controller. The ESP32 serves the
dashboard from LittleFS and provides the HTTP API consumed by that dashboard.
Position is estimated from emitted motor steps; it is **not encoder feedback**.
The estimate starts at zero on each boot and can diverge if the motor misses
steps. Encoder feedback and PID can be introduced later behind the same API.

## Project layout

- `platformio.ini` — ESP32/Arduino and LittleFS configuration
- `src/main.cpp` — Wi-Fi server, dashboard hosting, and open-loop step control
- `data/index.html` — dashboard page served at the ESP32 root URL

## Configure and upload

1. Open this `openloop` folder in PlatformIO on the laptop that will upload it.
2. Create `.env` in this folder with `WIFI_SSID` and `WIFI_PASSWORD` for the
   Wi-Fi network that the ESP32 and laptop can both join. Use `.env.example` as
   a template. The local `.env` is ignored by Git and loaded during builds.
3. Check the GPIO assignments, TB6600 input polarity, motor steps/revolution,
   and `MICROSTEPS` against your board and driver DIP switches.
4. Connect the ESP32 over USB and select its serial port in PlatformIO.
5. Build and upload the firmware (`PlatformIO: Upload` or `pio run -t upload`).
6. Upload the dashboard filesystem separately (`PlatformIO: Upload Filesystem
   Image` or `pio run -t uploadfs`). Uploading filesystem data erases/replaces
   the device filesystem contents.
7. Open the serial monitor at 115200 baud. Once connected, it prints the
   dashboard URL, for example `http://192.168.1.42/`. Open that URL on the
   laptop while it is on the same Wi-Fi network.

Use a 2.4 GHz Wi-Fi network supported by the ESP32. The firmware currently
waits for Wi-Fi during startup; check the credentials/network if it does not
print an address.

## Wiring and motion configuration

Defaults match the previous controller sketch: STEP GPIO 26, DIR GPIO 27, and
ENABLE GPIO 25 (active-low enable). Confirm the actual TB6600 optocoupler wiring
and enable polarity before connecting motor power; some TB6600 variants use
different input conventions. Configure current limit for the motor and do not
connect/disconnect motor wires while powered.

The default assumes a 200-step/revolution motor and 1/16 microstepping. Change
`MOTOR_FULL_STEPS_PER_REV`, `MICROSTEPS`, the pins, or pulse interval in
`src/main.cpp` to match the hardware. Start unloaded and at a low pulse rate.
There is no homing sensor: **Zero Calibrate** sets the software estimate to
zero only; it does not physically find the shaft's zero position.

## HTTP API

- `GET /api/status` — status JSON (`actual` and `expected` are the same
  step-derived estimate; `error` is the remaining commanded angle, not measured
  tracking error)
- `POST /api/move` — JSON body `{"target": 120}`; absolute angle from 0–360°,
  shortest path selected
- `POST /api/stop`
- `POST /api/toggle-enable`
- `POST /api/reset-zero`
- `POST /api/clear-fault`

The dashboard polls status every 250 ms. A motion timeout reports a fault; it
does not indicate that a physical motor fault or missed steps were detected.
