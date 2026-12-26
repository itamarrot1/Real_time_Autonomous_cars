"""The car's camera: from a picture point to a place on the floor (calibrated 2026-12-25).

Found by laying the lines seen by the car on a map of the track. The simple formula used before
(v3.8-v3.13: a flat picture without lens distortion) showed the road about 1.3 times closer than it
is, and slightly turned to the right. So the car turned too early and cut the U-turns.
Unit: the camera's height above the floor.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Lens:
    focal: float = 0.487  # fraction of the picture width
    distortion: float = 0.391  # 0 = full fisheye, 1 = no distortion
    tilt_down: float = -0.0235  # rad
    roll: float = -0.0086  # rad
    center: float = 0.0255  # "straight ahead" is this far right of the picture's middle (fraction of width)
    ahead_of_middle: float = 0.45  # the camera is this far in front of the middle of the car

    def rays(self, x, y, width: int, height: int):
        """Picture points -> (forward, right) on the floor from the camera (forward <= 0: not on
        the floor), and the direction: (angle to the right, angle up)."""
        u, v = np.asarray(x, float) / width - 0.5 - self.center, (np.asarray(y, float) - height / 2) / width
        c, s = np.cos(self.roll), np.sin(self.roll)
        u, v = u * c + v * s, -u * s + v * c
        r = np.hypot(u, v) + 1e-9
        a = np.arctan(r / self.focal * self.distortion) / self.distortion  # angle from the middle
        right, down, ahead = np.sin(a) * u / r, np.sin(a) * v / r, np.cos(a)
        c, s = np.cos(self.tilt_down), np.sin(self.tilt_down)
        down, ahead = down * c + ahead * s, -down * s + ahead * c
        d = np.maximum(down, 1e-6)
        fwd = np.where(down > 1e-3, ahead / d, -1.0)
        return fwd, right / d, np.arctan2(right, ahead), np.arctan2(-down, np.hypot(ahead, right))

    def floor(self, x, y, width: int, height: int) -> np.ndarray:
        """(N,2) floor points (right, forward), measured from the camera."""
        fwd, right, _, _ = self.rays(x, y, width, height)
        return np.stack([right, fwd], 1)

    def picture(self, right, fwd, width: int, height: int):
        """The other way round: floor points (from the camera) -> picture points x, y."""
        right, fwd = np.asarray(right, float), np.asarray(fwd, float)
        c, s = np.cos(self.tilt_down), np.sin(self.tilt_down)
        down, ahead = c - fwd * s, s + fwd * c
        side = np.hypot(right, down)
        r = np.tan(np.arctan2(side, ahead) * self.distortion) / self.distortion * self.focal
        u, v = right / side * r, down / side * r
        c, s = np.cos(self.roll), np.sin(self.roll)
        u, v = u * c - v * s, u * s + v * c
        return (u + 0.5 + self.center) * width, v * width + height / 2
