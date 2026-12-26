"""Simulator of the REAL hard track and the REAL car (measured 2026-12-25).

Unlike the random tracks (track.py), everything here was measured from our own recordings:
  - Track: data/tracks/hard_track.png, the classroom track seen from above (a phone video, straightened).
  - Camera: lens and position, found by laying the lines of the FPV video on that map.
  - Car: how it answers to Wheel and throttle, from two recorded laps (98% of its turning is explained).
Unit of length: the camera's height above the floor (the lane is about 3.8 units wide).
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from racer.control.lens import Lens
from racer.sim.camera import _PANO_BOTTOM, _PANO_TOP, _room_panorama

MAP_FILE = Path(__file__).resolve().parents[3] / "data" / "tracks" / "hard_track.png"
PX = 38.0  # map pixels per unit
PINK, INK, FLOOR = (170, 125, 205), (45, 25, 50), (120, 122, 122)


@dataclass
class RealCarParams:
    # --- steering ---
    delay: float = 0.20  # s from sending a command until the video shows its first effect
    steer_lag: float = 0.15  # s: then the wheels turn gradually
    wheel_points: tuple = (0, 12, 25, 38, 50, 60, 70, 80, 90, 100)
    curvature: tuple = (-.182, -.169, -.130, -.064, -.005, .027, .086, .160, .237, .314)  # 1 / turning radius
    steer_gain: float = 1.0  # test other cars: 1.1 = turns 10% sharper
    steer_bias: float = 0.0  # Wheel %, a car that pulls to one side
    # --- speed ---
    speed_lag: float = 1.23
    speed_model: tuple = (1.735, 1.544, -4.185, -0.527)  # 1, throttle-146, |steering|, both
    speed_noise: float = 2.0  # the same throttle gives very different speeds
    noise_time: float = 0.15
    battery: float = 0.0  # throttle units (+ = faster car)
    # --- size: the position is the middle of the body ---
    half_width: float = 0.60  # middle to the outside of a wheel
    front_axle: float = 0.75
    rear_axle: float = -0.45  # the car turns around this point


class RealSim:
    def __init__(self, car: RealCarParams | None = None, lens: Lens | None = None, seed: int = 0, reverse: bool = False,
                 size: tuple[int, int] = (1280, 720), noise: float = 3.0, light: float = 1.0):
        self.p, self.lens = car or RealCarParams(), lens or Lens()
        self.rng, self.noise, self.light = np.random.default_rng(seed), noise, light
        self._load_track()
        self._load_camera(size)
        i = int(np.argmin(np.hypot(*(self.line - np.array([1000, 890]) / PX).T)))  # start of the long straight
        if reverse:
            i, self.line = len(self.line) - 1 - i, self.line[::-1].copy()
            i = (i + len(self.line) * 80 // 100) % len(self.line)
        step = self.line[(i + 5) % len(self.line)] - self.line[i - 5]
        self.x, self.y = self.line[i]
        self.yaw = float(np.arctan2(step[1], step[0]))
        self.t = self.v = self.wheel = self._n = 0.0
        self.wheel = 50.0
        self._cmds = [(-1.0, 50.0, 128.0)]
        self._i, self.progress = i, 0.0

    # ---- track ----
    def _load_track(self) -> None:
        ink = cv2.imdecode(np.fromfile(MAP_FILE, np.uint8), cv2.IMREAD_GRAYSCALE)  # imread fails on Hebrew paths
        ink = (ink > 127).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(ink)
        big = np.isin(lab, [i for i in range(1, n) if st[i, 4] > 10000]).astype(np.uint8)  # the two solid lines
        big = cv2.morphologyEx(big, cv2.MORPH_CLOSE, np.ones((9, 9)))
        _, area, st2, _ = cv2.connectedComponentsWithStats(1 - big, connectivity=4)
        road = area == area[890, 755] if not big[890, 755] else None
        if road is None:
            raise RuntimeError("unexpected track map")
        self.lane = road.astype(np.uint8)
        # > 0: distance to the nearest solid line inside the lane; < 0: outside it
        inside = cv2.distanceTransform(self.lane, cv2.DIST_L2, 5)
        outside = cv2.distanceTransform(1 - self.lane, cv2.DIST_L2, 5)
        self.room = (inside - outside) / PX
        # center line: the dashes, joined one after the other
        dashes = [i for i in range(1, n) if 40 < st[i, 4] < 1500 and road[lab == i].mean() > 0.9]
        ends = []
        for i in dashes:
            p = np.argwhere(lab == i)[:, ::-1].astype(float)
            c = p.mean(0)
            d = np.linalg.svd(p - c, full_matrices=False)[2][0]
            s = (p - c) @ d
            ends.append((c + d * s.min(), c + d * s.max()))
        start = int(np.argmin([np.hypot(*((a + b) / 2 - [1000, 890])) for a, b in ends]))
        a, b = ends.pop(start)
        pts = [a, b] if a[0] > b[0] else [b, a]  # first dash: driving to the left
        while ends:
            d = [min(np.hypot(*(e[0] - pts[-1])), np.hypot(*(e[1] - pts[-1]))) for e in ends]
            j = int(np.argmin(d))
            if d[j] > 120:
                break
            a, b = ends.pop(j)
            pts += [a, b] if np.hypot(*(a - pts[-1])) < np.hypot(*(b - pts[-1])) else [b, a]
        pts = np.array(pts + pts[:1])
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
        u = np.linspace(0, s[-1], 1200, endpoint=False)
        self.line = np.stack([np.interp(u, s, pts[:, k]) for k in (0, 1)], 1) / PX
        self.length = s[-1] / PX
        mat = np.zeros_like(ink)
        mat[145:975, 145:1355] = 1
        tex = np.where(mat[..., None] > 0, np.uint8(PINK), np.uint8(FLOOR))
        self._scale = 2
        big_ink = cv2.GaussianBlur(cv2.resize(ink.astype(np.float32), None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC), (0, 0), 1.2)
        tex = cv2.resize(tex.astype(np.float32), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        a = np.clip((big_ink - 0.35) / 0.3, 0, 1)[..., None]
        tex = tex * (1 - a) + np.float32(INK) * a
        self.texture = np.clip(tex + np.random.default_rng(1).normal(0, 3, tex.shape[:2])[..., None], 0, 255).astype(np.uint8)

    # ---- camera ----
    def _load_camera(self, size: tuple[int, int]) -> None:
        w, h = self.w, self.h = size
        u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        fwd, right, az, el = self.lens.rays(u.ravel(), v.ravel(), w, h)
        ok = (fwd > 0) & (fwd < 60)
        self._fwd = np.where(ok, fwd + self.lens.ahead_of_middle, 0).reshape(h, w).astype(np.float32)
        self._right = np.where(ok, right, 0).reshape(h, w).astype(np.float32)
        self._mask = ok.reshape(h, w).astype(np.uint8) * 255
        self._pano = _room_panorama(np.random.default_rng(7))
        ph, pw = self._pano.shape[:2]
        self._az = (az / (2 * np.pi) * pw).reshape(h, w).astype(np.float32)
        self._el = ((_PANO_TOP - el) / (_PANO_TOP - _PANO_BOTTOM) * (ph - 1)).reshape(h, w).astype(np.float32)

    def render(self) -> np.ndarray:
        c, s, k = np.cos(self.yaw), np.sin(self.yaw), PX * self._scale
        mx = ((self.x + self._fwd * c - self._right * s) * k).astype(np.float32)
        my = ((self.y + self._fwd * s + self._right * c) * k).astype(np.float32)
        floor = cv2.remap(self.texture, mx, my, cv2.INTER_LINEAR, borderValue=FLOOR)
        shift = (self.yaw % (2 * np.pi)) / (2 * np.pi) * self._pano.shape[1]
        img = cv2.remap(self._pano, self._az + np.float32(shift), self._el, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        cv2.copyTo(floor, self._mask, img)
        img = cv2.GaussianBlur(img, (0, 0), 1.2)
        if self.noise:
            n = cv2.resize(self.rng.normal(0, self.noise, (self.h // 2, self.w // 2)).astype(np.float32), (self.w, self.h))
            img = np.clip(img * self.light + n[..., None], 0, 255).astype(np.uint8)
        return img

    # ---- car ----
    def command(self, wheel: float, throttle: float) -> None:
        self._cmds.append((self.t, wheel, throttle))

    def step(self, dt: float) -> None:
        p, h, n = self.p, 0.01, max(1, round(dt / 0.01))
        for _ in range(n):
            while len(self._cmds) > 1 and self._cmds[1][0] <= self.t - p.delay:
                self._cmds.pop(0)
            _, wheel, thr = self._cmds[0]
            self.wheel += (np.clip(wheel + p.steer_bias, 0, 100) - self.wheel) * h / p.steer_lag
            a, b, c, d = p.speed_model
            st, th = abs(wheel - 50) / 50, max(thr + p.battery, 128) - 146
            self._n += -self._n * h / p.noise_time + p.speed_noise * np.sqrt(2 * h / p.noise_time) * self.rng.normal()
            want = a + b * th + c * st + d * st * th + (self._n if thr > 135 else 0)
            self.v = max(0.0, self.v + (want - self.v) * h / (p.speed_lag if thr > 135 else 0.3))
            k = p.steer_gain * float(np.interp(self.wheel, p.wheel_points, p.curvature))
            self.yaw += self.v * k * h
            side = -p.rear_axle * k * self.v  # the middle swings out: only the rear axle rolls straight
            self.x += (self.v * np.cos(self.yaw) - side * np.sin(self.yaw)) * h
            self.y += (self.v * np.sin(self.yaw) + side * np.cos(self.yaw)) * h
            self.t += h
        near = np.arange(self._i - 40, self._i + 60) % len(self.line)
        i = int(near[np.argmin(np.hypot(*(self.line[near] - [self.x, self.y]).T))])
        self.progress += ((i - self._i + 600) % 1200 - 600) / 1200  # in laps
        self._i = i

    def wheels(self) -> np.ndarray:
        p, c, s = self.p, np.cos(self.yaw), np.sin(self.yaw)
        f = np.array([p.front_axle, p.front_axle, p.rear_axle, p.rear_axle])
        r = np.array([-1, 1, -1, 1]) * p.half_width
        return np.stack([self.x + f * c - r * s, self.y + f * s + r * c], 1)

    def margin(self) -> float:
        """Room between the worst wheel and the nearest solid line, in units; negative = out of the lane."""
        ij = np.round(self.wheels() * PX).astype(int)
        ij = np.clip(ij, 0, [self.room.shape[1] - 1, self.room.shape[0] - 1])
        return float(self.room[ij[:, 1], ij[:, 0]].min())
