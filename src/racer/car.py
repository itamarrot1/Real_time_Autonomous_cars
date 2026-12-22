"""Link to the real WiFi RC car: sends Wheel/Speed commands over UDP (FR-OUT-2, OI-3).

Protocol (from github.com/naomital/my-car-control, same family of WiFi FPV cars):
  - The computer joins the car's WiFi network. The car is at 172.16.11.1.
  - Every command is a 16-byte UDP packet to port 23458:
        byte 9  = steering, 128 (0x80) = straight, range 64..192
        byte 10 = throttle, 128 (0x80) = stopped, above = one direction, below = the other
        byte 14 = checksum = byte 9 XOR byte 10 XOR byte 11
        all other bytes are a fixed header.
  - "Heartbeat": the current command is re-sent 20 times per second. Packets can be lost
    (UDP), and the car probably stops by itself when packets stop coming.

Mapping from our commands (racer.types.Command) to the bytes:
  - Wheel 0..100 (50 = straight)  ->  steer_center -/+ steer_span (measured on our car).
  - Speed 0 -> throttle 128 (stop). Speed 1..100 -> throttle from `throttle_start`
    (the smallest value that makes the car move) up to `throttle_max`.
  Directions and limits are NOT known for our car yet: check them with tools/car_static.py
  (car lifted, wheels in the air) and write the results into CarParams.

Safety (FR-SAF-3): a watchdog thread sends STOP when the driving loop has not sent a new
command for `command_timeout_s` (the loop froze or crashed), and close() always sends STOP
several times.
"""
from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass
from typing import Optional

from racer.types import Command

BASE_PACKET = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")
STEERING_BYTE, THROTTLE_BYTE, CHECKSUM_BYTE = 9, 10, 14
CHECKSUM_INPUTS = (9, 10, 11)
CENTER = 0x80  # 128: straight steering / stopped motor


@dataclass
class CarParams:
    ip: str = "172.16.11.1"
    port: int = 23458
    # --- steering (to calibrate with tools/car_static.py) ---
    # Measured on the track, 2026-12-22 (turn seen in the video vs. the command 0.5 s earlier):
    # the car goes straight at byte 108, not 128, so the range is centered there.
    steer_center: int = 108  # byte for Wheel 50
    steer_span: int = 84  # Wheel 0 / 100 = center -/+ this: 24 / 192
    invert_steering: bool = False  # True if Wheel < 50 turns the car RIGHT
    # --- throttle (to calibrate) ---
    throttle_start: int = 0x84  # smallest value above 128 that makes the car move forward (guess)
    throttle_max: int = 0x8A  # value at Speed 100; 0x8A = "gentle forward" in the reference code
    invert_throttle: bool = False  # True if values above 128 drive BACKWARD
    # --- timing ---
    send_hz: float = 20.0  # heartbeat rate
    command_timeout_s: float = 0.5  # no new command for this long -> watchdog sends STOP


def build_packet(steering: int, throttle: int) -> bytes:
    p = bytearray(BASE_PACKET)
    p[STEERING_BYTE] = max(0, min(255, int(steering)))
    p[THROTTLE_BYTE] = max(0, min(255, int(throttle)))
    c = 0
    for i in CHECKSUM_INPUTS:
        c ^= p[i]
    p[CHECKSUM_BYTE] = c
    return bytes(p)


class CarLink:
    """Use as: with CarLink() as car: car.send(Command(wheel, speed)) ... (stops on exit)."""

    def __init__(self, params: Optional[CarParams] = None):
        self.p = params or CarParams()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._lock = threading.Lock()
        self._bytes = (CENTER, CENTER)  # (steering, throttle) being sent now
        self._last_cmd = time.perf_counter()
        self.watchdog_stops = 0  # how many times the watchdog had to stop the car
        self.packets_sent = 0
        self._running = True
        self._thread = threading.Thread(target=self._heartbeat, daemon=True)
        self._thread.start()

    # ---- mapping ----
    def steering_byte(self, wheel: float) -> int:
        p = self.p
        w = max(0.0, min(100.0, wheel))
        if p.invert_steering:
            w = 100.0 - w
        return int(round(p.steer_center + (w - 50.0) / 50.0 * p.steer_span))

    def throttle_byte(self, speed: float) -> int:
        p = self.p
        s = max(0.0, min(100.0, speed))
        if s <= 0.0:
            return CENTER
        delta = (p.throttle_start - CENTER) + (p.throttle_max - p.throttle_start) * s / 100.0
        return int(round(CENTER - delta if p.invert_throttle else CENTER + delta))

    # ---- sending ----
    def send(self, cmd: Command) -> None:
        """Set the command; the heartbeat thread keeps sending it."""
        self.send_raw(self.steering_byte(cmd.wheel), self.throttle_byte(cmd.speed))

    def send_raw(self, steering: int, throttle: int) -> None:
        """Set raw byte values (for calibration). Also re-sent by the heartbeat."""
        with self._lock:
            self._bytes = (int(steering), int(throttle))
            self._last_cmd = time.perf_counter()
        self._send_now()

    @property
    def current(self) -> tuple[int, int]:
        with self._lock:
            return self._bytes

    def _send_now(self) -> None:
        with self._lock:
            s, t = self._bytes
        try:
            self._sock.sendto(build_packet(s, t), (self.p.ip, self.p.port))
            self.packets_sent += 1
        except OSError:
            pass  # not connected to the car's WiFi; the tools report the video state

    def _heartbeat(self) -> None:
        period = 1.0 / self.p.send_hz
        while self._running:
            with self._lock:
                stale = time.perf_counter() - self._last_cmd > self.p.command_timeout_s
                if stale and self._bytes[1] != CENTER:
                    self._bytes = (CENTER, CENTER)  # watchdog: the loop went silent -> stop
                    self.watchdog_stops += 1
            self._send_now()
            time.sleep(period)

    def stop(self) -> None:
        """Stop the motor and center the steering, sent several times (UDP can lose packets)."""
        for _ in range(10):
            self.send_raw(CENTER, CENTER)
            time.sleep(0.03)

    def close(self) -> None:
        if not self._running:
            return
        self.stop()
        self._running = False
        self._thread.join(timeout=1.0)
        self._sock.close()

    def __enter__(self) -> "CarLink":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
