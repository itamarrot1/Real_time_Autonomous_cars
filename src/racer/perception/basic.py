"""v0 lane detector: learns what the road looks like, and finds the drivable area.

No fixed colors (FR-PER-2). The idea, step by step:
  1. Learn the road surface appearance from the area right in front of the car
     (assumption A4: the car starts inside the lane). Updated slowly (FR-CAL-10).
  2. Mark every pixel that looks like the surface.
  3. Keep the connected surface region that touches the area in front of the car,
     and fill its holes, so center markings (dashes) become part of the road (FR-PER-6).
  4. On several scan rows, find where that region ends on the left and on the right.
     If one side runs off the image, estimate it from the learned lane width (FR-PER-7).
  5. The center of each row is the middle; fit a smooth curve and smooth it over time (FR-PER-9).

All tunable numbers live in BasicDetectorParams, not inside the code (2.6, constraint 4).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from racer.types import LaneEstimate


@dataclass
class BasicDetectorParams:
    work_width: int = 480  # frames are downscaled to this width for processing
    seed_rows: tuple[float, float] = (0.86, 0.99)  # area in front of the car (fractions of height)
    seed_cols: tuple[float, float] = (0.35, 0.65)  # (fractions of width)
    color_tolerance: float = 3.5  # how different a pixel may be and still count as surface
    min_scale: float = 5.0  # lower bound on the per-channel spread (Lab units)
    adapt_rate: float = 0.03  # how fast the surface model follows lighting changes
    blur: int = 5  # pre-blur kernel, reduces noise and texture
    scan_bottom: float = 0.97  # lowest scan row (fraction of height)
    scan_top: float = 0.45  # highest scan row allowed (fraction of height)
    n_rows: int = 18  # number of scan rows
    min_valid_rows: int = 4  # fewer valid rows than this = detection failed
    border_margin: int = 2  # a boundary this close to the image edge counts as "not seen"
    width_rate: float = 0.1  # how fast the learned lane width per row is updated
    fit_smoothing: float = 0.6  # 0 = no smoothing over time, close to 1 = very smooth
    confidence_decay: float = 0.7  # confidence multiplier on each failed frame


class BasicLaneDetector:
    def __init__(self, params: Optional[BasicDetectorParams] = None):
        self.p = params or BasicDetectorParams()
        self._median: Optional[np.ndarray] = None  # surface appearance (Lab)
        self._scale: Optional[np.ndarray] = None
        self._lane_width: Optional[np.ndarray] = None  # per scan row, work pixels
        self._prev_fit: Optional[np.ndarray] = None  # work-resolution coefficients
        self._prev_center: Optional[np.ndarray] = None
        self._confidence = 0.0

    # ---------- surface model ----------
    def _seed_slice(self, h: int, w: int) -> tuple[slice, slice]:
        r0, r1 = (int(h * f) for f in self.p.seed_rows)
        c0, c1 = (int(w * f) for f in self.p.seed_cols)
        return slice(r0, r1), slice(c0, c1)

    def _init_surface(self, lab: np.ndarray) -> None:
        rs, cs = self._seed_slice(*lab.shape[:2])
        px = lab[rs, cs].reshape(-1, 3).astype(np.float32)
        med = np.median(px, axis=0)
        mad = np.median(np.abs(px - med), axis=0) * 1.4826
        self._median = med
        self._scale = np.maximum(mad, self.p.min_scale)

    def _update_surface(self, lab: np.ndarray, mask: np.ndarray) -> None:
        rs, cs = self._seed_slice(*lab.shape[:2])
        px = lab[rs, cs][mask[rs, cs] > 0].reshape(-1, 3).astype(np.float32)
        if len(px) < 50:
            return
        a = self.p.adapt_rate
        med = np.median(px, axis=0)
        mad = np.maximum(np.median(np.abs(px - med), axis=0) * 1.4826, self.p.min_scale)
        self._median = (1 - a) * self._median + a * med
        self._scale = (1 - a) * self._scale + a * mad

    def _surface_mask(self, lab: np.ndarray) -> np.ndarray:
        d = (lab.astype(np.float32) - self._median) / self._scale
        dist2 = np.einsum("ijk,ijk->ij", d, d)
        mask = (dist2 < self.p.color_tolerance**2 * 3).astype(np.uint8) * 255
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # ---------- drivable region ----------
    def _road_region(self, mask: np.ndarray) -> np.ndarray:
        n, labels = cv2.connectedComponents(mask, connectivity=8)
        if n <= 1:
            return np.zeros_like(mask)
        rs, cs = self._seed_slice(*mask.shape)
        seed = labels[rs, cs].ravel()
        seed = seed[seed > 0]
        if len(seed) == 0:
            return np.zeros_like(mask)
        label = np.bincount(seed).argmax()
        region = (labels == label).astype(np.uint8) * 255
        # Fill holes (center dashes, specks) so they count as road.
        # The road continues below the image, so close the bottom edge first:
        # otherwise a dash that touches the bottom is a "notch", not a hole.
        h, w = region.shape
        padded = np.zeros((h + 1, w), np.uint8)
        padded[:h] = region
        cols = np.flatnonzero(region[h - 1])
        if len(cols):
            padded[h, cols.min():cols.max() + 1] = 255
        contours, _ = cv2.findContours(padded, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        filled = np.zeros_like(padded)
        cv2.drawContours(filled, contours, -1, 255, thickness=cv2.FILLED)
        return filled[:h]

    # ---------- main ----------
    def detect(self, image: np.ndarray) -> LaneEstimate:
        p = self.p
        H, W = image.shape[:2]
        k = p.work_width / W
        small = cv2.resize(image, (p.work_width, int(round(H * k))), interpolation=cv2.INTER_AREA)
        if p.blur > 1:
            small = cv2.GaussianBlur(small, (p.blur, p.blur), 0)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)
        h, w = lab.shape[:2]

        if self._median is None:
            self._init_surface(lab)
        mask = self._surface_mask(lab)
        region = self._road_region(mask)

        rows = np.linspace(p.scan_bottom * h, p.scan_top * h, p.n_rows).astype(int)
        rows = np.clip(rows, 0, h - 1)
        if self._lane_width is None:
            self._lane_width = np.full(p.n_rows, np.nan)

        left = np.full(p.n_rows, np.nan)
        right = np.full(p.n_rows, np.nan)
        left_seen = np.zeros(p.n_rows, bool)
        right_seen = np.zeros(p.n_rows, bool)
        center = np.full(p.n_rows, np.nan)

        x_ref = w / 2
        for i, y in enumerate(rows):
            row = region[y]
            # Track from the previous center when available, so turns do not lose the lane.
            if self._prev_center is not None and not np.isnan(self._prev_center[i]):
                x_ref = self._prev_center[i]
            xr = int(np.clip(x_ref, 0, w - 1))
            if row[xr] == 0:
                on = np.flatnonzero(row)
                if len(on) == 0:
                    continue
                near = on[np.argmin(np.abs(on - xr))]
                if abs(near - xr) > w * 0.25:
                    continue
                xr = int(near)
            off_left = np.flatnonzero(row[:xr] == 0)
            off_right = np.flatnonzero(row[xr:] == 0)
            xl = off_left[-1] + 1 if len(off_left) else 0
            xrr = xr + off_right[0] - 1 if len(off_right) else w - 1
            sl = xl > p.border_margin
            sr = xrr < w - 1 - p.border_margin
            left[i], right[i] = xl, xrr
            left_seen[i], right_seen[i] = sl, sr

            width_i = self._lane_width[i]
            if sl and sr:
                center[i] = (xl + xrr) / 2
                meas = xrr - xl
                self._lane_width[i] = meas if np.isnan(width_i) else (1 - p.width_rate) * width_i + p.width_rate * meas
            elif sl and not np.isnan(width_i):
                center[i] = xl + width_i / 2
                right[i] = xl + width_i
            elif sr and not np.isnan(width_i):
                center[i] = xrr - width_i / 2
                left[i] = xrr - width_i
            x_ref = center[i] if not np.isnan(center[i]) else x_ref

        valid = ~np.isnan(center)
        n_valid = int(valid.sum())
        fit = None
        if n_valid >= p.min_valid_rows:
            deg = 2 if n_valid >= 6 else 1
            ys, xs = rows[valid].astype(float), center[valid]
            weights = np.where(left_seen[valid] & right_seen[valid], 1.0, 0.5)
            fit = np.polyfit(ys, xs, deg, w=weights)
            if deg == 1:
                fit = np.concatenate([[0.0], fit])
            if self._prev_fit is not None:
                fit = p.fit_smoothing * self._prev_fit + (1 - p.fit_smoothing) * fit
            self._prev_fit = fit
            both = (left_seen & right_seen).sum()
            self._confidence = min(1.0, n_valid / p.n_rows * 0.7 + both / p.n_rows * 0.3 + 0.1)
            self._prev_center = np.where(valid, center, np.polyval(fit, rows))
            self._update_surface(lab, mask)
            y_top_work, y_bot_work = float(rows[valid].min()), float(rows[valid].max())
        else:
            fit = self._prev_fit
            self._confidence *= p.confidence_decay
            y_top_work, y_bot_work = float(rows.min()), float(rows.max())

        # Back to original-frame pixels.
        s = 1.0 / k
        full_fit = None
        if fit is not None:
            a, b, c = fit
            full_fit = np.array([a / s, b, c * s])  # x' = s*x(y'/s)
        return LaneEstimate(
            rows=rows * s,
            left=left * s,
            right=right * s,
            left_seen=left_seen,
            right_seen=right_seen,
            center=center * s,
            center_fit=full_fit,
            fit_y_range=(y_top_work * s, y_bot_work * s),
            confidence=float(self._confidence),
            debug_mask=region,
        )
