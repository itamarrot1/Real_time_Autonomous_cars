"""v0 controller: Wheel from a look-ahead point, Speed from how much the lane bends.

Wheel convention (FR-CTL-1): 0..100, 50 = straight, <50 = left, >50 = right.
v0 works in image pixels; the metric Pure Pursuit version comes with calibration (v1).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from racer.types import Command, LaneEstimate


@dataclass
class SimpleControllerParams:
    lookahead: float = 0.72  # look-ahead row, as a fraction of image height
    camera_x: float = 0.5  # where the car's center is in the image (fraction of width)
    k_offset: float = 0.9  # steering gain for the sideways offset of the look-ahead point
    k_heading: float = 0.5  # steering gain for the direction of the lane
    wheel_smoothing: float = 0.4  # 0 = none, close to 1 = very smooth (FR-CTL-3)
    max_wheel_step: float = 8.0  # max change of Wheel per frame, in % (FR-CTL-3)
    speed_max: float = 80.0
    speed_min: float = 35.0
    bend_gain: float = 3.0  # how strongly bends reduce speed
    min_confidence: float = 0.3  # below this, drive at speed_min
    max_speed_step: float = 5.0  # max change of Speed per frame, in %
    horizon: float = 0.5  # with a center path (v3.7): image row of the horizon and focal length,
    focal: float = 0.45  # used to measure the look-ahead distance on the floor (as in DashParams)


class SimpleController:
    def __init__(self, params: Optional[SimpleControllerParams] = None):
        self.p = params or SimpleControllerParams()
        self._wheel = 50.0
        self._speed = 0.0

    def lookahead_y(self, height: int) -> float:
        return self.p.lookahead * height

    def _path_offset(self, path: np.ndarray, width: int, height: int) -> float:
        """Sideways offset of the path point at the look-ahead DISTANCE (not the look-ahead row).
        In a turn the line runs almost sideways in the image, so a row would hit it at a random place.
        Straight ahead both are the same point."""
        p = self.p
        below = np.maximum(path[:, 1] - p.horizon * height, 1.0)
        pts = np.stack([(path[:, 0] - p.camera_x * width) / below, p.focal * width / below], 1)  # floor
        want = p.focal * width / ((p.lookahead - p.horizon) * height)
        dense = np.concatenate([np.linspace(a, b, 20) for a, b in zip(pts[:-1], pts[1:])])
        dist = np.linalg.norm(dense, axis=1)
        far = np.flatnonzero(dist >= want)
        x, _ = dense[far[0]] if len(far) else dense[-1]
        d = dist[far[0]] if len(far) else dist[-1]
        return float(2 * p.focal * x / d)

    def step(self, lane: LaneEstimate, width: int, height: int) -> Command:
        p = self.p
        target_wheel, target_speed = 50.0, 0.0
        if lane.center_fit is not None:
            y_la = self.lookahead_y(height)
            y_top, y_bot = lane.fit_y_range
            y_la = float(np.clip(y_la, y_top, y_bot))
            x_la = np.polyval(lane.center_fit, y_la)
            offset = (x_la - p.camera_x * width) / (width / 2)  # -1 (left) .. +1 (right)
            if lane.path is not None:
                offset = self._path_offset(lane.path, width, height)
            # Lane direction: how much x changes when going up the image.
            slope = -np.polyval(np.polyder(lane.center_fit), y_la)  # >0 = lane bends right
            steer = p.k_offset * offset + p.k_heading * slope
            target_wheel = float(np.clip(50 + 50 * steer, 0, 100))

            bend = abs(np.polyval(lane.center_fit, y_top) - np.polyval(lane.center_fit, y_bot)) / width
            frac = float(np.clip(bend * p.bend_gain, 0, 1))
            target_speed = p.speed_max - (p.speed_max - p.speed_min) * frac
            if lane.confidence < p.min_confidence:
                target_speed = p.speed_min

        w = p.wheel_smoothing * self._wheel + (1 - p.wheel_smoothing) * target_wheel
        self._wheel = float(np.clip(w, self._wheel - p.max_wheel_step, self._wheel + p.max_wheel_step))
        self._speed = float(
            np.clip(target_speed, self._speed - p.max_speed_step, self._speed + p.max_speed_step)
        )
        return Command(wheel=self._wheel, speed=self._speed)
