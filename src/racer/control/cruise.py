"""Cruise control: holds a wanted driving speed, using the speed measured from the video.

A fixed throttle does not give a fixed speed (full steering slows the car a lot, and the battery
matters too). So (v3.12):
  1. Compute the throttle this speed needs, from how our car was measured to respond
     (4 runs, 2026-12-22). Throttle byte -> speed, driving straight: 143 -> 0.9, 145 -> 1.7,
     147 -> 2.6, 152 -> 3.1. At full steering: 145 -> 0.9, 149 -> 1.2, 152 -> 1.6.
  2. Correct it slowly with the measured speed, for what the formula does not know (battery, mat).
The measured speed is about 0.7 s old, so it is compared with the speed we wanted THEN. v3.9-v3.11
compared it with the speed wanted now, and swung between 0.6 and 4 units/s: hard braking, even on
straights.
Speed unit: camera heights per second (perception/motion.py). Output: Speed in %.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Optional


@dataclass
class CruiseParams:
    # Speed % -> throttle byte is 138 + 0.22 * % (tools/car_drive.py), so in %:
    zero: float = 13.6  # Speed % at which the car would just stand still
    per_unit: float = 10.8  # % for every unit/s of speed
    per_steering: float = 23.0  # extra % at full steering
    from_rest: float = 45.0  # at least this % while the car stands: it needs a push to start moving
    rest_speed: float = 0.2
    ki: float = 5.0  # % per second, per unit/s of error: the slow correction
    max_correction: float = 25.0  # %
    push: float = 8.0  # extra % per unit/s when too slow with straight wheels (v3.13): the same throttle
    # sometimes gives 0.8 and sometimes 3 units/s, and the slow correction alone took seconds to help
    age: float = 0.7  # s: how old the measured speed is (delay + smoothing)
    low: float = 1.0  # limits of the output, %
    high: float = 100.0


class CruiseControl:
    def __init__(self, params: Optional[CruiseParams] = None):
        self.p = params or CruiseParams()
        self._correction = 0.0
        self._push = 0.0
        self._time = 0.0
        self._wanted: deque = deque()  # (time, wanted speed)

    def step(self, target: float, measured: Optional[float], dt: float, steering: float = 0.0) -> float:
        """steering: 0 = straight .. 1 = full. measured=None: the speed is not known now."""
        p = self.p
        self._time += dt
        self._wanted.append((self._time, target))
        while len(self._wanted) > 1 and self._wanted[1][0] <= self._time - p.age:
            self._wanted.popleft()
        if measured is not None and self._time > p.age:
            error = max(-1.5, min(1.5, self._wanted[0][1] - measured))
            c = self._correction + p.ki * error * dt
            self._correction = max(-p.max_correction, min(p.max_correction, c))
            self._push = p.push * max(0.0, error - 0.3)
        need = p.zero + p.per_unit * target + p.per_steering * abs(steering)
        need += self._correction + self._push * max(0.0, 1 - 2 * abs(steering))
        if measured is not None and measured < p.rest_speed:
            need = max(need, p.from_rest)
        return max(p.low, min(p.high, need))
