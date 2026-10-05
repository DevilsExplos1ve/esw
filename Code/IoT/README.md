# IoT Code

This directory is reserved for the project's IoT implementation, including
ESP32 networking, device APIs, telemetry, remote control, and cloud integration.

Hardware-only motor tests remain in [`../Hardware`](../Hardware/). Add IoT
source code and its setup instructions here when that part is implemented.

The controller dashboard is in [`index.html`](index.html). It expects the
ESP32 controller API at the same origin, or can be served locally while the
API endpoint is adjusted for the device address.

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
