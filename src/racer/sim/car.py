"""Motion of the simulated car (FR-SIM-3, FR-SIM-4).

Kinematic bicycle model: the car moves along its heading and turns with radius
wheelbase / tan(steering angle). Speed follows the command with limited acceleration,
and the steering servo turns at a limited rate. Every command reaches the car only
after a latency (video + radio delay of the real setup).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from racer.types import Command


@dataclass
class CarParams:
    wheelbase: float = 0.10  # m (mini RC car)
    width: float = 0.08  # m, used for "one wheel out of the lane"
    max_steer_deg: float = 15.0  # wheel 0 / 100 = full left / right; to calibrate on the real car (P2)
    steer_rate_deg: float = 300.0  # servo speed, deg/s
    max_speed: float = 1.2  # m/s at speed 100
    accel: float = 2.0  # m/s^2, both speeding up and slowing down
    latency: float = 0.10  # s from command to effect


@dataclass
class CarState:
    x: float
    y: float
    yaw: float  # rad; world x right, y down, so a right turn increases yaw
    v: float = 0.0  # m/s
    steer: float = 0.0  # rad, > 0 = right


class Car:
    def __init__(self, x: float, y: float, yaw: float, params: CarParams | None = None):
        self.p = params or CarParams()
        self.state = CarState(x, y, yaw)
        self.t = 0.0
        self._queue: deque[tuple[float, Command]] = deque()
        self._active = Command(wheel=50.0, speed=0.0)

    def command(self, cmd: Command) -> None:
        """Send a command now; it takes effect after the latency."""
        self._queue.append((self.t + self.p.latency, cmd))

    def step(self, dt: float) -> None:
        p, st = self.p, self.state
        while self._queue and self._queue[0][0] <= self.t + 1e-9:
            self._active = self._queue.popleft()[1]
        target_steer = np.radians((self._active.wheel - 50.0) / 50.0 * p.max_steer_deg)
        max_ds = np.radians(p.steer_rate_deg) * dt
        st.steer += float(np.clip(target_steer - st.steer, -max_ds, max_ds))
        target_v = max(0.0, self._active.speed) / 100.0 * p.max_speed  # no reverse
        st.v += float(np.clip(target_v - st.v, -p.accel * dt, p.accel * dt))
        st.x += st.v * np.cos(st.yaw) * dt
        st.y += st.v * np.sin(st.yaw) * dt
        st.yaw += st.v / p.wheelbase * np.tan(st.steer) * dt
        self.t += dt
