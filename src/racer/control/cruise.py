"""Cruise control (v3.9): holds a wanted driving speed, using the speed measured from the video.

A fixed throttle does not give a fixed speed: on 2026-12-22 throttle byte 148 drove our car
at anything from 0.7 to 3.2 units per second (slow at full steering, fast when straight).
So: too slow -> a bit more throttle, too fast -> a bit less (a PI controller).
Speed unit: camera heights per second (perception/motion.py). Output: Speed in %.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass
class CruiseParams:
    start: float = 45.0  # Speed % when starting to drive (moves the car from standstill)
    kp: float = 18.0  # % per unit/s of speed error: immediate reaction
    ki: float = 14.0  # % per second, per unit/s of error: finds the throttle this moment needs
    base_low: float = 18.0  # the slow part never goes below this, so the car does not stall after braking
    low: float = 1.0  # limits of the output, %
    high: float = 100.0


class CruiseControl:
    def __init__(self, params: Optional[CruiseParams] = None):
        self.p = params or CruiseParams()
        self._base = self.p.start

    def step(self, target: float, measured: Optional[float], dt: float) -> float:
        """measured=None: the speed is not known now; then never more than the starting throttle."""
        p = self.p
        if measured is None:
            return min(self._base, p.start)
        error = max(-2.0, min(1.0, target - measured))
        self._base = max(p.base_low, min(p.high, self._base + p.ki * error * dt))
        return max(p.low, min(p.high, self._base + p.kp * error))
