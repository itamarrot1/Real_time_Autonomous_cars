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


class SimpleController:
    def __init__(self, params: Optional[SimpleControllerParams] = None):
        self.p = params or SimpleControllerParams()
        self._wheel = 50.0
        self._speed = 0.0

    def lookahead_y(self, height: int) -> float:
        return self.p.lookahead * height

    def step(self, lane: LaneEstimate, width: int, height: int) -> Command:
        p = self.p
        target_wheel, target_speed = 50.0, 0.0
        if lane.center_fit is not None:
            y_la = self.lookahead_y(height)
            y_top, y_bot = lane.fit_y_range
            y_la = float(np.clip(y_la, y_top, y_bot))
            x_la = np.polyval(lane.center_fit, y_la)
            offset = (x_la - p.camera_x * width) / (width / 2)  # -1 (left) .. +1 (right)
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
