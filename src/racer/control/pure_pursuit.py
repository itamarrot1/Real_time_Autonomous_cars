"""v1 controller: Pure Pursuit in the top view (FR-CTL-2, FR-CTL-3).

Pick a point on the center line a fixed distance ahead (the look-ahead point), and steer
along the circular arc that passes through it:
    curvature = 2 * sideways_offset / distance^2
Wheel % = 50 + 50 * curvature / max_curvature   (max_curvature = the car's sharpest turn)

Speed drops with the curvature needed and with low confidence (FR-PLN-6).
All distances are in lane widths (LW), see geometry/birdseye.py.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from racer.types import BevLane, Command


@dataclass
class PurePursuitParams:
    lookahead_lw: float = 1.0  # distance to the look-ahead point, in lane widths
    max_curvature_lw: float = 1.5  # from the car profile: sharpest turn the car can make
    wheel_smoothing: float = 0.3
    max_wheel_step: float = 10.0  # max change of Wheel per frame, %
    speed_max: float = 80.0
    speed_min: float = 35.0
    slow_at_curvature: float = 0.8  # fraction of max curvature at which speed reaches speed_min
    min_confidence: float = 0.35
    max_speed_step: float = 5.0


class PurePursuitController:
    def __init__(self, params: Optional[PurePursuitParams] = None):
        self.p = params or PurePursuitParams()
        self._wheel = 50.0
        self._speed = 0.0
        self.target_bev: Optional[np.ndarray] = None  # last look-ahead point (for the overlay)

    def _target(self, lane: BevLane) -> Optional[np.ndarray]:
        pts = lane.center_bev
        if len(pts) == 0:
            return None
        d = np.hypot(pts[:, 0] - lane.car_bev[0], pts[:, 1] - lane.car_bev[1]) / lane.px_per_lw
        ahead = np.flatnonzero(d >= self.p.lookahead_lw)
        return pts[ahead[0]] if len(ahead) else pts[np.argmax(d)]

    def step(self, lane: BevLane) -> Command:
        p = self.p
        target = self._target(lane)
        self.target_bev = target
        target_wheel, target_speed = 50.0, 0.0
        if target is not None:
            side = (target[0] - lane.car_bev[0]) / lane.px_per_lw  # + = right
            fwd = (lane.car_bev[1] - target[1]) / lane.px_per_lw  # + = ahead
            dist2 = max(side**2 + fwd**2, 1e-6)
            curvature = 2 * side / dist2
            target_wheel = float(np.clip(50 + 50 * curvature / p.max_curvature_lw, 0, 100))
            frac = float(np.clip(abs(curvature) / (p.slow_at_curvature * p.max_curvature_lw), 0, 1))
            target_speed = p.speed_max - (p.speed_max - p.speed_min) * frac
            if lane.confidence < p.min_confidence:
                target_speed = p.speed_min

        w = p.wheel_smoothing * self._wheel + (1 - p.wheel_smoothing) * target_wheel
        self._wheel = float(np.clip(w, self._wheel - p.max_wheel_step, self._wheel + p.max_wheel_step))
        self._speed = float(np.clip(target_speed, self._speed - p.max_speed_step, self._speed + p.max_speed_step))
        return Command(wheel=self._wheel, speed=self._speed)
