# Closed-Loop Controller

This example is the initial ESP32 closed-loop controller baseline. It uses a
mock encoder until the final absolute encoder is selected.

Set the Wi-Fi credentials, verify TB6600 wiring and DIP-switch microstepping,
then upload `closed_loop_controller.ino`. Replace `readEncoder()` with the
selected encoder implementation before connecting a motor under load.

The API provides `GET /api/status`, `POST /api/move` with
`{"target": 120}`, and stop, enable, reset-zero, and clear-fault endpoints.
