"""Path controller for the real car (v3.8): steers on the FLOOR, and knows the car's limits.

The real car differs from the simple picture "steer toward the line" in two ways:
  - Delay: a command shows up in the video about 0.5 s later. So we first compute where the car
    WILL be when this command starts to work (from the commands already sent), and steer from there.
  - It turns wide: its smallest turning circle is bigger than the sharpest bends of the track.
    So Wheel is computed from the turning circle that is needed, not from a hand-tuned gain.

Steps, every frame:
  1. Yellow line, image -> floor points (right, forward). Floor unit = the camera's height.
  2. Move the line to the car's predicted position after the delay.
  3. Pure Pursuit: the circle from the car to a point on the line `lookahead` away. Its
     curvature (1 / radius), relative to the car's sharpest one, is Wheel.
  4. Speed: slow in tight bends (the car turns tighter when slow), fast only while the line ahead is long, straight and in front of the car.
     The cruise control (control/cruise.py) finds the throttle that gives this speed.

When the dashes disappear for a moment (typical inside a sharp turn), the last line is kept
and moved with the car, instead of trusting the weaker fallback line.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Optional

import numpy as np

from racer.control.cruise import CruiseControl
from racer.types import Command, LaneEstimate


@dataclass
class PathControllerParams:
    # --- camera, as in DashParams ---
    horizon: float = 0.5  # image row of the horizon (fraction of height)
    focal: float = 0.45  # focal length (fraction of image width)
    # --- the car, measured on the track 2026-12-22 (unit: camera heights) ---
    delay: float = 0.5  # s from sending a command until the video shows it
    min_radius: float = 4.0  # turning radius at full steering
    # --- steering ---
    lookahead: float = 3.0  # distance to the aim point, from the predicted position
    gain: float = 1.4  # 1 = exactly the computed circle; higher = steer more
    max_jump: float = 1.5  # new dashes farther than this from the remembered line are something else
    max_wheel_rate: float = 250.0  # max change of Wheel, % per second (FR-CTL-3)
    memory_s: float = 1.5  # keep using the last dashes for this long after losing them
    # --- speed ---
    turn_speed: float = 1.2  # units per second, in turns or when unsure
    straight_speed: float = 2.2  # on straights
    # Slower = tighter: at full steering our car's turning radius was about 2.6 units at speed 0.6
    # and 4-5 units at speed 1.2 (4 runs, 2026-12-22). The U-turns of the track need 2.5-2.9.
    tight_speed: float = 0.65  # when the line ahead bends sharply, or the steering is at its limit
    tight_bend: float = 60.0  # degrees
    straight_length: float = 4.75  # the line must be straight for at least this far to drive fast
    straight_tolerance: float = 0.45  # how far from straight ahead the line may be, up to there
    speed_up_rate: float = 1.5  # units per second, per second; slowing down is immediate
    min_confidence: float = 0.3


def move_points(pts: np.ndarray, dist: float, curvature: float) -> np.ndarray:
    """Floor points as seen after the car drove `dist` along a circle (curvature > 0 = right)."""
    a = dist * curvature  # how much the car turned right
    if abs(a) < 1e-6:
        pos = np.array([0.0, dist])
    else:
        pos = np.array([1 - np.cos(a), np.sin(a)]) / curvature
    x, y = (pts - pos).T
    return np.stack([x * np.cos(a) - y * np.sin(a), x * np.sin(a) + y * np.cos(a)], 1)


def _resample(path: np.ndarray, step: float, length: float) -> np.ndarray:
    """Points every `step` along the line, up to `length`."""
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    at = np.arange(0, min(s[-1], length) + 1e-6, step)
    return np.stack([np.interp(at, s, path[:, 0]), np.interp(at, s, path[:, 1])], 1)


class PathController:
    def __init__(self, params: Optional[PathControllerParams] = None):
        self.p = params or PathControllerParams()
        self._sent: deque = deque()  # (time, curvature) of the commands of the last second
        self._cruise = CruiseControl()
        self._v = self.p.turn_speed  # driving speed used for the prediction
        self._path: Optional[np.ndarray] = None  # last line, on the floor, at time _t
        self._dashes_t = -1e9
        self._t: Optional[float] = None
        self._wheel, self.target = 50.0, self.p.turn_speed  # target: the wanted speed now
        self._clear = 0.0  # the line is known to be straight up to this distance ahead

    # ---- step 1 ----
    def _to_floor(self, lane: LaneEstimate, width: int, height: int) -> Optional[np.ndarray]:
        p = self.p
        if lane.path is not None:
            pts = lane.path
        elif lane.center_fit is not None:
            ys = np.linspace(lane.fit_y_range[1], lane.fit_y_range[0], 10)
            pts = np.stack([np.polyval(lane.center_fit, ys), ys], 1)
        else:
            return None
        pts = pts[pts[:, 1] > (p.horizon + 0.04) * height]
        if len(pts) < 2:
            return None
        below = pts[:, 1] - p.horizon * height
        return np.stack([(pts[:, 0] - width / 2) / below, p.focal * width / below], 1)

    # ---- step 2 ----
    def _motion(self, t0: float, t1: float) -> list[tuple[float, float]]:
        """(distance, curvature) pieces the car drives between the video times t0 and t1,
        from the commands sent `delay` earlier."""
        out, cmds = [], list(self._sent)
        for i, (t, k) in enumerate(cmds):
            a = t + self.p.delay
            b = cmds[i + 1][0] + self.p.delay if i + 1 < len(cmds) else np.inf
            dt = min(b, t1) - max(a, t0)
            if dt > 0:
                out.append((self._v * dt, k))
        return out

    # ---- step 3 ----
    def _bend_ahead(self, path: np.ndarray) -> float:
        """How many degrees the visible line turns, from its near end to its far end."""
        pts = _resample(path, 0.3, 7.0)
        if len(pts) < 8:
            return 0.0
        d = np.diff(pts, axis=0)
        angle = np.unwrap(np.arctan2(d[:, 0], d[:, 1]))
        return abs(float(np.degrees(angle[-3:].mean() - angle[:3].mean())))

    def _is_new_line(self, seen: np.ndarray) -> bool:
        """The remembered line and these dashes are far apart: probably not our line (a shoe, the
        opposite lane). Believed only when the memory is old."""
        old, new = _resample(self._path, 0.3, 9.0), _resample(seen, 0.3, 4.0)
        return np.linalg.norm(new[:, None] - old[None], axis=-1).min() > self.p.max_jump

    def _aim(self, path: np.ndarray) -> np.ndarray:
        """The point of the line `lookahead` away: the farthest crossing of that circle."""
        L = self.p.lookahead
        dense = np.concatenate([np.linspace(a, b, 20) for a, b in zip(path[:-1], path[1:])])
        dist = np.linalg.norm(dense, axis=1)
        inside = np.flatnonzero(dist <= L)
        if len(inside):
            return dense[min(inside[-1] + 1, len(dense) - 1)]
        return dense[np.argmin(dist)]

    # ---- step 4 ----
    def _update_clear(self, path: np.ndarray, moved: float) -> None:
        """How far ahead the line is known to be straight and in front of the car. Far dashes
        flicker, so a stretch already seen stays known, minus the distance driven since."""
        dense = np.concatenate([np.linspace(a, b, 20) for a, b in zip(path[:-1], path[1:])])
        off = np.flatnonzero(np.abs(dense[:, 0]) > self.p.straight_tolerance)
        if len(off):  # the line leaves the straight strip here: a bend, or the car is not on the line
            self._clear = float(dense[off[0], 1])
        else:
            self._clear = max(float(dense[:, 1].max()), self._clear - moved)

    def step(self, lane: LaneEstimate, width: int, height: int, t: float, from_dashes: bool = True,
             measured: Optional[float] = None) -> Command:
        """t: time of the video frame, in seconds. measured: driving speed now (None = unknown)."""
        p = self.p
        if measured is not None:
            self._v = max(0.0, measured)
        dt = 0.04 if self._t is None else float(np.clip(t - self._t, 0.0, 0.5))
        seen = self._to_floor(lane, width, height) if lane.confidence >= p.min_confidence else None
        fresh = seen is not None and from_dashes
        if fresh and self._path is not None and 0.2 < t - self._dashes_t <= p.memory_s and self._is_new_line(seen):
            fresh = False
        if fresh:
            self._update_clear(seen, sum(d for d, _ in self._motion(t - dt, t)))
            self._path, self._dashes_t = seen, t
        elif self._path is not None and t - self._dashes_t <= p.memory_s:
            for dist, k in self._motion(self._t, t):
                self._path = move_points(self._path, dist, k)
                self._clear -= dist
        else:
            self._path, self._clear = seen, 0.0
        self._t = t

        wheel, target = self._wheel, p.turn_speed  # no line at all: keep the last steering
        if self._path is not None:
            path = self._path
            for dist, k in self._motion(t, t + p.delay):
                path = move_points(path, dist, k)
            x, y = self._aim(path)
            curvature = 2 * x / max(x * x + y * y, 1e-6)
            wheel = float(np.clip(50 + 50 * p.gain * curvature * p.min_radius, 0, 100))
            if abs(wheel - 50) > 47 or self._bend_ahead(self._path) > p.tight_bend:
                target = min(p.tight_speed, p.turn_speed)
            elif self._clear >= p.straight_length:
                target = p.straight_speed
        step = p.max_wheel_rate * dt
        self._wheel = float(np.clip(wheel, self._wheel - step, self._wheel + step))
        self.target = min(target, self.target + p.speed_up_rate * dt)
        self._remember(t)
        return Command(wheel=self._wheel, speed=self._cruise.step(self.target, measured, dt))

    def _remember(self, t: float) -> None:
        p = self.p
        self._sent.append((t, (self._wheel - 50) / 50 / p.min_radius))
        while len(self._sent) > 1 and self._sent[1][0] < t - p.delay - 0.6:
            self._sent.popleft()
