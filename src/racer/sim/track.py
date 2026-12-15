"""Random closed tracks for the simulator (FR-SIM-5, FR-SIM-6).

A track is a closed center line in meters (world frame: x right, y down, like an image seen
from above). It is drawn once into a top-down texture: floor, a mat, two solid boundary
lines and (optionally) a dashed center line. The camera renders the FPV view from it.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class TrackParams:
    seed: int = 0
    radius: float = 1.6  # mean radius of the loop, m
    wobble: float = 0.28  # how much the loop deviates from a circle (relative)
    road_width: float = 0.55  # between the two boundary lines (center to center), m
    line_width: float = 0.02  # solid boundary lines, m
    center_dashes: bool = True
    dash_length: float = 0.07  # m
    dash_gap: float = 0.09  # m
    dash_width: float = 0.02  # m
    mat_margin: float = 0.5  # mat beyond the boundary lines, m
    min_turn_radius: float = 0.35  # sharper loops are rejected (re-drawn with the next seed)
    px_per_m: int = 400  # texture resolution (the camera is low: near marks need detail)
    mat_bgr: tuple[int, int, int] = (228, 230, 230)
    line_bgr: tuple[int, int, int] = (25, 25, 25)
    floor_bgr: tuple[int, int, int] = (95, 110, 125)
    n_points: int = 800


class Track:
    def __init__(self, params: TrackParams | None = None):
        self.p = params or TrackParams()
        self.center = self._make_center_line()  # (N,2) m, closed (last != first)
        seg = np.diff(np.vstack([self.center, self.center[:1]]), axis=0)
        self.seg_len = np.linalg.norm(seg, axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(self.seg_len)[:-1]])  # arc length at each point
        self.length = float(self.seg_len.sum())
        self.tangent = seg / self.seg_len[:, None]
        self.normal = np.stack([-self.tangent[:, 1], self.tangent[:, 0]], 1)  # to the right of travel
        self.texture, self.origin = self._render()

    # ---------- geometry ----------
    def _make_center_line(self) -> np.ndarray:
        p = self.p
        for attempt in range(200):
            rng = np.random.default_rng(p.seed + 1000 * attempt)
            th = np.linspace(0, 2 * np.pi, p.n_points, endpoint=False)
            r = np.ones_like(th)
            for k in (2, 3, 4):
                amp = p.wobble * rng.uniform(0.3, 1.0) / (k - 1)
                r += amp * np.cos(k * th + rng.uniform(0, 2 * np.pi))
            if r.min() < 0.3:
                continue
            stretch = rng.uniform(1.0, 1.6)  # oval rooms are more common than round ones
            pts = np.stack([p.radius * stretch * r * np.cos(th), p.radius * r * np.sin(th)], 1)
            if _min_turn_radius(pts) >= p.min_turn_radius:
                return _resample(pts, p.n_points)
        raise RuntimeError("Could not make a track with the requested minimum turn radius")

    def pose_at(self, s: float) -> tuple[float, float, float]:
        """(x, y, yaw) on the center line at arc length s, facing the driving direction."""
        i = int(np.searchsorted(self.s, s % self.length, side="right") - 1)
        x, y = self.center[i]
        t = self.tangent[i]
        return float(x), float(y), float(np.arctan2(t[1], t[0]))

    def locate(self, x: float, y: float) -> tuple[float, float]:
        """(s, lateral offset) of a point: offset > 0 = right of the center line, in m."""
        d = self.center - np.array([x, y])
        i = int(np.argmin(np.einsum("ij,ij->i", d, d)))
        rel = np.array([x, y]) - self.center[i]
        along = float(rel @ self.tangent[i])
        return float(self.s[i] + along) % self.length, float(rel @ self.normal[i])

    # ---------- texture ----------
    def _render(self) -> tuple[np.ndarray, np.ndarray]:
        p = self.p
        ppm = p.px_per_m
        half = p.road_width / 2
        pad = half + p.mat_margin + 1.0  # mat + some floor around it
        lo = self.center.min(0) - pad
        hi = self.center.max(0) + pad
        size = np.ceil((hi - lo) * ppm).astype(int)
        rng = np.random.default_rng(p.seed)
        tex = _floor(size[1], size[0], p.floor_bgr, rng)

        def px(pts: np.ndarray) -> np.ndarray:
            return np.round((pts - lo) * ppm * 16).astype(np.int32)  # 4 bits sub-pixel

        # Mat: the road plus a margin, as a band along the center line (wide line + round caps).
        mat_w = int(round((p.road_width + 2 * p.mat_margin) * ppm))
        cv2.polylines(tex, [px(self.center)], True, p.mat_bgr, mat_w, cv2.LINE_AA, 4)
        # Fill the inside of the loop too, as on a real mat.
        cv2.fillPoly(tex, [px(self.center)], p.mat_bgr, cv2.LINE_AA, 4)
        lw = max(1, int(round(p.line_width * ppm)))
        for side in (-1, 1):
            edge = self.center + side * half * self.normal
            cv2.polylines(tex, [px(edge)], True, p.line_bgr, lw, cv2.LINE_AA, 4)
        if p.center_dashes:
            dw = max(1, int(round(p.dash_width * ppm)))
            period = p.dash_length + p.dash_gap
            for s0 in np.arange(0, self.length - period, period):
                idx = (self.s >= s0) & (self.s <= s0 + p.dash_length)
                if idx.sum() >= 2:
                    cv2.polylines(tex, [px(self.center[idx])], False, p.line_bgr, dw, cv2.LINE_AA, 4)
        return tex, lo

    def world_to_texture(self) -> tuple[float, np.ndarray]:
        """(px_per_m, origin): texture pixel = (world - origin) * px_per_m."""
        return float(self.p.px_per_m), self.origin


def _floor(h: int, w: int, bgr: tuple[int, int, int], rng: np.random.Generator) -> np.ndarray:
    """Wooden floor: planks of slightly different shades plus fine noise."""
    tex = np.empty((h, w, 3), np.uint8)
    tex[:] = bgr
    plank = 60  # px
    shades = rng.normal(0, 8, (w // plank + 2, 1)).astype(np.float32)
    col_shift = np.repeat(shades, plank, axis=0)[:w].T  # (1, w)
    noise = rng.normal(0, 4, (h, w)).astype(np.float32)
    out = tex.astype(np.float32) + (col_shift + noise)[:, :, None]
    return np.clip(out, 0, 255).astype(np.uint8)


def _resample(pts: np.ndarray, n: int) -> np.ndarray:
    """Equal spacing along a closed polyline."""
    closed = np.vstack([pts, pts[:1]])
    d = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))])
    t = np.linspace(0, d[-1], n, endpoint=False)
    return np.stack([np.interp(t, d, closed[:, 0]), np.interp(t, d, closed[:, 1])], 1)


def _min_turn_radius(pts: np.ndarray) -> float:
    pts = _resample(pts, len(pts))
    d1 = (np.roll(pts, -1, 0) - np.roll(pts, 1, 0)) / 2
    d2 = np.roll(pts, -1, 0) - 2 * pts + np.roll(pts, 1, 0)
    cross = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0])
    speed = np.linalg.norm(d1, axis=1)
    curvature = cross / np.maximum(speed ** 3, 1e-12)
    return float(1.0 / max(curvature.max(), 1e-9))
