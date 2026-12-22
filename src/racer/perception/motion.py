"""How fast the car really drives and turns, measured from the video (v3.9).

The same throttle byte gives very different speeds (battery, mat, start from standstill), so
the speed cannot be read from the command. Between two frames we track small image details:
  - in the upper half (walls, furniture): their sideways shift is the car's turning;
  - on the floor (dashes, lines): after removing the turning, how much closer they came is
    the distance driven.
Unit: camera heights, as in DashParams.
"""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np


class MotionEstimator:
    WIDTH = 480  # work resolution

    def __init__(self, horizon: float = 0.5, focal: float = 0.45, smooth_s: float = 0.25):
        self.horizon, self.focal, self.smooth_s = horizon, focal, smooth_s
        self._prev: Optional[np.ndarray] = None
        self._t = 0.0
        self.speed: Optional[float] = None  # camera heights per second, smoothed; None = not known yet
        self.turn_rate = 0.0  # rad/s, > 0 = right, smoothed
        self.measured_t = -1e9  # time of the last good speed measurement

    def _track(self, gray: np.ndarray, top: float, bottom: float, n: int, quality: float):
        h = gray.shape[0]
        a, b = int(top * h), int(bottom * h)
        pts = cv2.goodFeaturesToTrack(self._prev[a:b], n, quality, 5)
        if pts is None:
            return np.empty((0, 2)), np.empty((0, 2))
        pts = pts + np.float32([0, a])
        new, ok, _ = cv2.calcOpticalFlowPyrLK(self._prev, gray, pts, None, winSize=(17, 17), maxLevel=3)
        ok = ok.ravel() == 1
        return pts[ok, 0], new[ok, 0]

    def _floor(self, p: np.ndarray, h: int, w: int) -> np.ndarray:
        below = np.maximum(p[:, 1] - self.horizon * h, 1.0)
        return np.stack([(p[:, 0] - w / 2) / below, self.focal * w / below], 1)

    def update(self, image: np.ndarray, t: float) -> Optional[float]:
        """Call for every frame; t = its time in seconds. Returns the smoothed speed."""
        w = self.WIDTH
        h = int(round(image.shape[0] * w / image.shape[1]))
        gray = cv2.cvtColor(cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        dt = t - self._t
        if self._prev is not None and 0.005 < dt < 0.4:
            a, b = self._track(gray, 0.05, 0.45, 80, 0.01)
            if len(a) >= 8:
                f = self.focal * w
                turn = float(np.median(np.arctan((a[:, 0] - w / 2) / f) - np.arctan((b[:, 0] - w / 2) / f)))
                k = min(1.0, dt / self.smooth_s)
                self.turn_rate += k * (turn / dt - self.turn_rate)
                a, b = self._track(gray, 0.60, 0.98, 60, 0.02)
                if len(a) >= 5:
                    p, q = self._floor(a, h, w), self._floor(b, h, w)
                    forward = p[:, 0] * np.sin(turn) + p[:, 1] * np.cos(turn) - q[:, 1]
                    v = float(np.median(forward)) / dt
                    if -0.5 < v < 12:
                        self.speed = v if self.speed is None else self.speed + k * (v - self.speed)
                        self.measured_t = t
        self._prev, self._t = gray, t
        return self.speed
