"""v1 lane detector: finds the lane lines in the bird's-eye (top) view.

Step by step, for every frame:
  1. Warp the camera image to the top view (geometry/birdseye.py). Lane lines now run
     "up" the image even in sharp turns, and have a constant width.
  2. Line pixels = thin marks that are brighter OR darker than their surroundings.
     No fixed colors (FR-PER-2): works for black-on-white and white-on-blue.
  3. Find where lines start near the car (column histogram of the bottom band), and
     follow each one upward with small sliding windows. Fit a curve x = f(y) to each.
  4. Tell solid from dashed lines by how much of the line is actually painted.
     Dashed lines are a center marking: an extra cue, NEVER a boundary (FR-PER-6).
  5. Pick the left/right boundaries: continue from the previous frame when possible,
     otherwise the solid pair around the car whose distance best matches the lane width.
  6. Center line = half a lane width from each boundary, measured perpendicular to the
     line (so it stays correct in turns). One boundary only -> use it alone (FR-PER-7).
  7. Stabilize over time (FR-PER-9).

Lessons from v0.1 that are built in here:
  - Dashes merged into a "long line" became a wall -> dashes are identified by their
    gaps and are never used as a boundary.
  - A wrongly learned lane width locked the error in -> the lane width must stay in a
    plausible range, or it is reset.
  - The jump filter rejected the correct recovery -> after a few rejected frames in a
    row, the new measurement is accepted (the scene really changed).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from racer.geometry.birdseye import BirdsEye
from racer.types import BevLane, LineTrack


@dataclass
class BevDetectorParams:
    # --- line pixels ---
    line_width_lw: float = 0.08  # widest line expected, in lane widths
    line_contrast: float = 35.0  # brighter/darker than surroundings by this much (Lab L, 0..255)
    # --- following lines ---
    search_range_lw: float = 2.2  # how far ahead lines are followed
    n_windows: int = 16
    window_half_lw: float = 0.12  # half width of each search window
    min_window_pixels: int = 6
    start_band: float = 0.3  # bottom part of the search range used to find line starts
    max_starts: int = 6
    start_min_sep_lw: float = 0.2
    min_hits: int = 3  # windows with line pixels needed to accept a line
    dashed_below: float = 0.65  # painted fraction below this = dashed
    # --- lane width (lesson: keep it plausible) ---
    lane_width_lw: float = 1.0  # starting value: the calibration track's lane width
    lane_width_range: tuple[float, float] = (0.6, 1.6)
    width_rate: float = 0.1
    track_tolerance_lw: float = 0.3  # how far a boundary may move between frames
    # --- stabilization (lesson: allow recovery) ---
    center_step_px: int = 10
    smoothing: float = 0.5
    jump_gate_lw: float = 0.25
    max_rejects: int = 4  # after this many rejected frames in a row, accept the new center
    hold_frames: int = 8  # keep the last center this many frames when nothing is found
    confidence_decay: float = 0.75


class BevLineDetector:
    def __init__(self, birdseye: BirdsEye, params: Optional[BevDetectorParams] = None):
        self.be = birdseye
        self.p = params or BevDetectorParams()
        ppl = birdseye.ppl
        k = max(3, int(self.p.line_width_lw * ppl * 2) | 1)
        # Horizontal-only filter: in the top view lane lines run "up", so they are narrow
        # across x. Wide things (kerb stripes, patches, crossings) are not picked up.
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, 1))
        # Ignore the border of the visible area: the black outside would look like a line.
        self._valid = cv2.erode(birdseye.valid, np.ones((k + 2, k + 2), np.uint8))
        self._ys = np.arange(birdseye.height - 1, birdseye.height - 1 - int(self.p.search_range_lw * ppl),
                             -self.p.center_step_px).astype(float)
        self.lane_width = self.p.lane_width_lw
        self._prev_center: Optional[np.ndarray] = None  # x per self._ys
        self._prev_left_x: Optional[float] = None  # boundary x at the car row
        self._prev_right_x: Optional[float] = None
        self._rejects = 0
        self._missing = 0
        self._confidence = 0.0

    # ---------- 2. line pixels ----------
    def _line_pixels(self, bev: np.ndarray) -> np.ndarray:
        light = cv2.cvtColor(bev, cv2.COLOR_BGR2LAB)[:, :, 0]
        bright = cv2.morphologyEx(light, cv2.MORPH_TOPHAT, self._kernel)
        dark = cv2.morphologyEx(light, cv2.MORPH_BLACKHAT, self._kernel)
        lines = ((bright > self.p.line_contrast) | (dark > self.p.line_contrast)).astype(np.uint8) * 255
        return cv2.bitwise_and(lines, self._valid)

    # ---------- 3. follow lines ----------
    def _starts(self, lines: np.ndarray) -> list[float]:
        p, ppl = self.p, self.be.ppl
        h = lines.shape[0]
        band_h = int(p.search_range_lw * ppl * p.start_band)
        hist = (lines[h - band_h:] > 0).sum(axis=0).astype(float)
        hist = np.convolve(hist, np.ones(5) / 5, mode="same")
        starts: list[float] = []
        for x in (self._prev_left_x, self._prev_right_x):
            if x is not None:
                starts.append(x)
        min_sep = p.start_min_sep_lw * ppl
        for x in np.argsort(-hist):
            if hist[x] < 0.1 * band_h or len(starts) >= p.max_starts + 2:
                break
            if all(abs(x - s) >= min_sep for s in starts):
                starts.append(float(x))
        return starts

    def _follow(self, lines: np.ndarray, x0: float) -> Optional[LineTrack]:
        p, ppl = self.p, self.be.ppl
        h, w = lines.shape
        rng = int(p.search_range_lw * ppl)
        win_h = rng / p.n_windows
        half = int(p.window_half_lw * ppl)
        x, dx, hits = x0, 0.0, 0
        pts_x, pts_y = [], []
        for i in range(p.n_windows):
            y_hi = int(h - i * win_h)
            y_lo = int(h - (i + 1) * win_h)
            xl, xr = int(max(0, x - half)), int(min(w, x + half))
            if xr - xl < half or self._valid[(y_lo + y_hi) // 2, int(np.clip(x, 0, w - 1))] == 0:
                if hits:
                    break
                continue
            ys, xs = np.nonzero(lines[y_lo:y_hi, xl:xr])
            if len(xs) >= p.min_window_pixels:
                new_x = xs.mean() + xl
                dx = float(np.clip(new_x - x, -half, half)) if hits else 0.0
                x = new_x
                pts_x.append(xs + xl)
                pts_y.append(ys + y_lo)
                hits += 1
            else:
                x += dx
            if x < 0 or x >= w:
                break
        if hits < p.min_hits:
            return None
        X = np.concatenate(pts_x).astype(float)
        Y = np.concatenate(pts_y).astype(float)
        span = Y.max() - Y.min()
        deg = 2 if span > 0.6 * ppl else 1
        fit = np.polyfit(Y, X, deg)
        if deg == 1:
            fit = np.concatenate([[0.0], fit])
        # Painted fraction along the line: solid ~1, dashed ~0.5.
        rows = np.arange(int(Y.min()), int(Y.max()) + 1)
        fx = np.polyval(fit, rows).astype(int)
        inside = (fx >= 2) & (fx < w - 2)
        rows, fx = rows[inside], fx[inside]
        painted = np.array([lines[r, f - 2:f + 3].any() for r, f in zip(rows, fx)])
        coverage = float(painted.mean()) if len(painted) else 0.0
        order = np.argsort(-Y)
        return LineTrack(points=np.stack([X[order], Y[order]], axis=1), fit=fit,
                         y_range=(float(Y.min()), float(Y.max())), coverage=coverage,
                         dashed=coverage < p.dashed_below)

    def _dedupe(self, tracks: list[LineTrack]) -> list[LineTrack]:
        """Two starts may follow the same line; keep the better one."""
        kept: list[LineTrack] = []
        for t in sorted(tracks, key=lambda t: -len(t.points)):
            ys = np.linspace(*t.y_range, 10)
            if all(np.mean(np.abs(np.polyval(t.fit, ys) - np.polyval(k.fit, ys))) > 0.1 * self.be.ppl for k in kept):
                kept.append(t)
        return kept

    # ---------- 5. choose boundaries ----------
    def _x_at_car(self, t: LineTrack) -> float:
        return float(np.polyval(t.fit, self.be.car[1]))

    def _choose(self, tracks: list[LineTrack]) -> tuple[Optional[LineTrack], Optional[LineTrack]]:
        ppl, car_x = self.be.ppl, float(self.be.car[0])
        solid = [t for t in tracks if not t.dashed]
        tol = self.p.track_tolerance_lw * ppl

        def closest(prev: Optional[float]) -> Optional[LineTrack]:
            if prev is None:
                return None
            c = [t for t in solid if abs(self._x_at_car(t) - prev) < tol]
            return min(c, key=lambda t: abs(self._x_at_car(t) - prev)) if c else None

        left, right = closest(self._prev_left_x), closest(self._prev_right_x)
        if left is not None and right is not None and left is not right:
            return left, right
        # Fresh choice: the solid pair around the car that best matches the lane width.
        lefts = [t for t in solid if self._x_at_car(t) < car_x]
        rights = [t for t in solid if self._x_at_car(t) >= car_x]
        lo, hi = self.p.lane_width_range
        best, best_err = None, None
        for l in lefts:
            for r in rights:
                sep = (self._x_at_car(r) - self._x_at_car(l)) / ppl
                if lo <= sep <= hi:
                    err = abs(sep - self.lane_width)
                    if best_err is None or err < best_err:
                        best, best_err = (l, r), err
        if best:
            return best
        # No pair: keep whichever side we still track, or the nearest plausible line.
        reach = 0.8 * self.lane_width * ppl
        if left is None and lefts:
            cand = max(lefts, key=self._x_at_car)
            left = cand if car_x - self._x_at_car(cand) < reach else None
        if right is None and rights:
            cand = min(rights, key=self._x_at_car)
            right = cand if self._x_at_car(cand) - car_x < reach else None
        return left, right

    def _update_width(self, left: LineTrack, right: LineTrack) -> None:
        y = float(self.be.car[1])
        slope = (np.polyval(np.polyder(left.fit), y) + np.polyval(np.polyder(right.fit), y)) / 2
        sep = (self._x_at_car(right) - self._x_at_car(left)) / self.be.ppl / np.sqrt(1 + slope**2)
        lo, hi = self.p.lane_width_range
        if lo <= sep <= hi:
            self.lane_width = (1 - self.p.width_rate) * self.lane_width + self.p.width_rate * sep
        if not lo <= self.lane_width <= hi:  # lesson: never let a wrong width lock in
            self.lane_width = self.p.lane_width_lw

    # ---------- 6. center line ----------
    def _offset_line(self, t: LineTrack, side: float) -> np.ndarray:
        """x of the center (on self._ys) from one boundary; side=+1 for left boundary, -1 for right."""
        half = 0.5 * self.lane_width * self.be.ppl
        top = t.y_range[0]
        ys = np.arange(self.be.car[1], top - 1, -2.0)
        xs = np.polyval(t.fit, ys)
        s = np.polyval(np.polyder(t.fit), ys)
        norm = np.sqrt(1 + s**2)
        cx = xs + side * half / norm  # perpendicular offset, to the right of the line for side=+1
        cy = ys - side * half * s / norm
        order = np.argsort(cy)
        out = np.interp(self._ys, cy[order], cx[order], left=np.nan, right=np.nan)
        out[self._ys < cy.min()] = np.nan
        return out

    # ---------- main ----------
    def detect(self, image: np.ndarray) -> BevLane:
        p, ppl = self.p, self.be.ppl
        bev = self.be.warp(image)
        lines = self._line_pixels(bev)
        tracks = [t for t in (self._follow(lines, x) for x in self._starts(lines)) if t is not None]
        tracks = self._dedupe(tracks)
        left, right = self._choose(tracks)
        if left is not None and right is not None:
            self._update_width(left, right)

        center = np.full(len(self._ys), np.nan)
        parts = []
        if left is not None:
            parts.append(self._offset_line(left, +1))
        if right is not None:
            parts.append(self._offset_line(right, -1))
        if parts:
            stack = np.vstack(parts)
            count = (~np.isnan(stack)).sum(axis=0)
            total = np.nansum(stack, axis=0)
            center = np.where(count > 0, total / np.maximum(count, 1), np.nan)
        # Center marking as an extra cue (or the only cue when no boundary is seen).
        dash_used = False
        car_x = float(self.be.car[0])
        for t in tracks:
            if not t.dashed:
                continue
            dx = np.polyval(t.fit, self._ys)
            dx[(self._ys < t.y_range[0])] = np.nan
            ref = center[:3][~np.isnan(center[:3])]
            near = abs(self._x_at_car(t) - (ref.mean() if len(ref) else car_x)) < 0.3 * self.lane_width * ppl
            if near:
                center = np.where(np.isnan(center), dx, np.where(np.isnan(dx), center, (center + dx) / 2))
                dash_used = True
                break

        found = int(np.sum(~np.isnan(center)))
        held = False
        if found >= 3:
            self._missing = 0
            if self._prev_center is not None:
                both = ~np.isnan(center) & ~np.isnan(self._prev_center)
                diff = np.mean(np.abs(center[both] - self._prev_center[both])) / ppl if both.any() else 0.0
                if diff > p.jump_gate_lw and self._rejects < p.max_rejects:
                    self._rejects += 1
                    center, held = self._prev_center.copy(), True
                else:
                    self._rejects = 0
                    center = np.where(both, p.smoothing * self._prev_center + (1 - p.smoothing) * center, center)
            self._prev_center = center
            self._prev_left_x = self._x_at_car(left) if left is not None else None
            self._prev_right_x = self._x_at_car(right) if right is not None else None
            conf = 0.1 + 0.35 * (left is not None) + 0.35 * (right is not None) + 0.1 * dash_used \
                + 0.1 * found / len(self._ys)
            self._confidence = conf * (0.6 if held else 1.0)
        else:
            self._missing += 1
            if self._prev_center is not None and self._missing <= p.hold_frames:
                center = self._prev_center
            else:
                center = np.full(len(self._ys), np.nan)
                self._prev_center = None
                self._prev_left_x = self._prev_right_x = None
            self._confidence *= p.confidence_decay

        ok = ~np.isnan(center)
        center_bev = np.stack([center[ok], self._ys[ok]], axis=1) if ok.any() else np.zeros((0, 2))

        def line_img(t: Optional[LineTrack]) -> np.ndarray:
            if t is None:
                return np.zeros((0, 2))
            ys = np.linspace(t.y_range[1], t.y_range[0], 12)
            return self._inside(self.be.to_image(np.stack([np.polyval(t.fit, ys), ys], axis=1)))

        debug = bev.copy()
        debug[lines > 0] = (0, 0, 255)
        return BevLane(
            center_bev=center_bev, left_bev=left, right_bev=right,
            center_img=self._inside(self.be.to_image(center_bev)),
            left_img=line_img(left), right_img=line_img(right),
            confidence=float(np.clip(self._confidence, 0, 1)), lane_width_lw=float(self.lane_width),
            car_bev=self.be.car.copy(), px_per_lw=ppl, tracks=tracks, debug_bev=debug,
        )

    def _inside(self, pts: np.ndarray) -> np.ndarray:
        W, H = self.be.profile.image_size
        if len(pts) == 0:
            return pts
        keep = (pts[:, 0] >= 0) & (pts[:, 0] < W) & (pts[:, 1] >= 0) & (pts[:, 1] < H)
        return pts[keep]
