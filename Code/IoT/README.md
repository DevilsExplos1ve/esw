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

## Relative microstep movement

The dashboard's relative movement control accepts a signed number of configured
driver microsteps: positive values move forward and negative values move backward.
The endpoint is `POST /api/move-steps` with a JSON body such as `{"steps": 16}`.
The driver is configured for **16 microsteps per full motor step**, so one
full-step command is 16 microsteps. Firmware limits a move to 20,000 microsteps
to stay within its motion timeout. This is commanded resolution; it does not
guarantee the motor physically reaches that position, since missed steps and
other mechanical errors are not measured.

To exercise the dashboard without hardware, start the local mock with
`python3 mock_esp32.py`. The same endpoint is available there. For example, from
another terminal send:

```bash
curl -i -X POST http://127.0.0.1:8000/api/move-steps \
  -H 'Content-Type: application/json' \
  -d '{"steps":16}'
curl -i -X POST http://127.0.0.1:8000/api/move-steps \
  -H 'Content-Type: application/json' \
  -d '{"steps":-16}'
```

Confirm each valid request is accepted and the second command moves in the
opposite direction. Also send `{"steps":"16"}` and confirm a non-integer value
is rejected with a client error. Check the dashboard's displayed status after
each request; its reported position is an estimate, not a physical-accuracy
measurement.

If port 8000 is already in use, choose another port:

```bash
python3 mock_esp32.py --port 8001
```
