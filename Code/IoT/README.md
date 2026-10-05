# IoT Code

This directory is reserved for the project's IoT implementation, including
ESP32 networking, device APIs, telemetry, remote control, and cloud integration.

Hardware-only motor tests remain in [`../Hardware`](../Hardware/). The
PlatformIO-based IoT controller project and setup instructions are in
[`openloop`](openloop/README.md).

The controller dashboard is in [`openloop/data/index.html`](openloop/data/index.html).
It is served by the PlatformIO ESP32 project in [`openloop`](openloop/README.md)
and is also used by the local mock below.

For a standalone MT6835 encoder check using Arduino IDE, see
[`mt6835_arduino_ide`](mt6835_arduino_ide/README.md).

## Local ESP32 mock

Use the dependency-free mock to test dashboard communication without hardware:

```bash
python3 mock_esp32.py
```

Open <http://127.0.0.1:8000>. The mock implements the status, move, stop,
reset-zero, enable, and clear-fault endpoints from the ESP32 controller and
simulates movement toward the requested angle.

If port 8000 is already in use, choose another port:

```bash
python3 mock_esp32.py --port 8001
```
