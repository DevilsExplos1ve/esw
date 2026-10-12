"""Local ESP32 API simulator for testing the Motion Console dashboard."""

from __future__ import annotations

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HOST = "127.0.0.1"
PORT = 8000
ANGLE_SPEED = 15.0
MICROSTEPS_PER_FULL_STEP = 16
FULL_STEPS_PER_REVOLUTION = 200
STEP_ANGLE = 360.0 / (MICROSTEPS_PER_FULL_STEP * FULL_STEPS_PER_REVOLUTION)
# Keep the arrival tolerance below one configured microstep so short moves are
# not treated as already complete.
TOLERANCE = STEP_ANGLE / 1000.0
MAX_MOVE_STEPS = 20_000


def normalize(angle: float) -> float:
    return angle % 360.0


def shortest_error(target: float, actual: float) -> float:
    return (target - actual + 180.0) % 360.0 - 180.0


class MockController:
    def __init__(self) -> None:
        self.target = 0.0
        self.actual = 0.0
        self.enabled = True
        self.moving = False
        self.fault = False
        self.step_direction = 0
        self.step_remaining = 0.0
        self.updated_at = time.monotonic()
        self.lock = threading.Lock()

    def update(self) -> None:
        now = time.monotonic()
        elapsed = now - self.updated_at
        self.updated_at = now
        if not self.moving or not self.enabled or self.fault:
            return
        distance = ANGLE_SPEED * elapsed
        if self.step_direction:
            moved = min(distance, self.step_remaining)
            self.actual = normalize(self.actual + self.step_direction * moved)
            self.step_remaining -= moved
            if self.step_remaining <= TOLERANCE:
                self.actual = self.target
                self.step_remaining = 0.0
                self.step_direction = 0
                self.moving = False
            return
        error = shortest_error(self.target, self.actual)
        if abs(error) <= TOLERANCE or abs(error) <= distance:
            self.actual = self.target
            self.moving = False
        else:
            self.actual = normalize(self.actual + (distance if error > 0 else -distance))

    def status_unlocked(self) -> dict[str, object]:
        return {
            "target": round(self.target, 4),
            "expected": round(self.actual, 4),
            "actual": round(self.actual, 4),
            "error": round(shortest_error(self.target, self.actual), 4),
            "enabled": self.enabled,
            "moving": self.moving,
            "fault": self.fault,
        }

    def status(self) -> dict[str, object]:
        with self.lock:
            self.update()
            return self.status_unlocked()

    def move(self, target: float) -> dict[str, object]:
        with self.lock:
            self.update()
            self.target = normalize(target)
            self.step_direction = 0
            self.step_remaining = 0.0
            self.fault = False
            self.moving = self.enabled and abs(shortest_error(self.target, self.actual)) > TOLERANCE
            return self.status_unlocked()

    def move_steps(self, steps: int) -> dict[str, object]:
        with self.lock:
            self.update()
            if self.fault:
                raise ValueError("Clear the motion timeout fault before moving.")
            if not self.enabled:
                raise ValueError("Enable the motor before moving.")
            if steps == 0:
                raise ValueError("Step count must not be zero.")
            if abs(steps) > MAX_MOVE_STEPS:
                raise ValueError("Step count exceeds the safe move limit.")
            delta = round(steps * STEP_ANGLE, 10)
            self.target = normalize(self.actual + delta)
            self.step_direction = 1 if steps > 0 else -1
            self.step_remaining = abs(delta)
            self.moving = True
            return self.status_unlocked()

    def stop(self) -> dict[str, object]:
        with self.lock:
            self.update()
            self.moving = False
            self.step_direction = 0
            self.step_remaining = 0.0
            return self.status_unlocked()

    def reset(self) -> dict[str, object]:
        with self.lock:
            self.updated_at = time.monotonic()
            self.target = self.actual = 0.0
            self.fault = False
            self.moving = False
            self.step_direction = 0
            self.step_remaining = 0.0
            return self.status_unlocked()

    def toggle_enable(self) -> dict[str, object]:
        with self.lock:
            self.update()
            self.enabled = not self.enabled
            if not self.enabled:
                self.moving = False
                self.step_direction = 0
                self.step_remaining = 0.0
            return self.status_unlocked()

    def clear_fault(self) -> dict[str, object]:
        with self.lock:
            self.fault = False
            return self.status_unlocked()


controller = MockController()
WEB_ROOT = Path(__file__).parent / "openloop" / "data"


class RequestHandler(BaseHTTPRequestHandler):
    def send_json(self, payload: dict[str, object], status: int = 200) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def read_json(self) -> dict[str, object] | None:
        try:
            length = int(self.headers.get("Content-Length", "0"))
            value = json.loads(self.rfile.read(length))
            return value if isinstance(value, dict) else None
        except (ValueError, json.JSONDecodeError):
            return None

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/status":
            self.send_json(controller.status())
            return
        if path in ("/", "/index.html"):
            body = (WEB_ROOT / "index.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/move-steps":
            body = self.read_json()
            steps = body.get("steps") if body is not None else None
            if isinstance(steps, bool) or not isinstance(steps, int):
                self.send_json({"error": "steps must be a signed integer"}, 400)
                return
            try:
                self.send_json(controller.move_steps(steps))
            except ValueError as error:
                status = 409 if "Enable" in str(error) or "fault" in str(error) else 400
                self.send_json({"error": str(error)}, status)
            return
        if path == "/api/move":
            body = self.read_json()
            if body is None or not isinstance(body.get("target"), (int, float)):
                self.send_json({"error": "target is required"}, 400)
                return
            self.send_json(controller.move(float(body["target"])))
            return
        actions = {
            "/api/stop": controller.stop,
            "/api/reset-zero": controller.reset,
            "/api/toggle-enable": controller.toggle_enable,
            "/api/clear-fault": controller.clear_fault,
        }
        if path in actions:
            self.send_json(actions[path]())
            return
        self.send_error(404)

    def log_message(self, format: str, *args: object) -> None:
        print(f"{self.address_string()} - {format % args}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--port", type=int, default=PORT)
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), RequestHandler)
    print(f"Mock ESP32 running at http://{args.host}:{args.port}")
    print("Press Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping mock ESP32.")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
