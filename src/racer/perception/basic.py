"""Basic lane detector: learns what the road looks like, and finds the drivable area.

No fixed colors (FR-PER-2). The idea, step by step:
  1. Learn the road surface appearance from the area right in front of the car
     (assumption A4: the car starts inside the lane). Updated slowly (FR-CAL-10).
  2. Mark every pixel that looks like the surface.
  3. [v0.1] Find thin lines that stand out from their surroundings - bright OR dark,
     any color (FR-PER-3) - and use them as walls, so the road region cannot leak
     past a boundary line into a similar-looking area.
  4. Keep the connected surface region that touches the area in front of the car,
     and fill its holes, so center markings (dashes) become part of the road (FR-PER-6).
  5. On several scan rows, find where that region ends on the left and on the right.
     If one side runs off the image, estimate it from the learned lane width (FR-PER-7).
  6. The center of each row is the middle. [v0.1] Reject points that jump too far from
     the previous frame, smooth the points over time, and use a straight line unless
     the points clearly show a bend (FR-PER-9).

All tunable numbers live in BasicDetectorParams, not inside the code (2.6, constraint 4).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

from racer.perception.fitting import CurveFitParams, fit_center_line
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
    # --- lines as walls (v0.1) ---
    line_walls: bool = True
    line_max_width: float = 0.035  # widest line to detect, as a fraction of image width
    line_contrast: float = 40.0  # how much brighter/darker than its surroundings (Lab L units, 0..255)
    line_min_length: float = 0.15  # shorter marks (center dashes, texture) are not walls; fraction of width
    line_grow: int = 2  # thicken detected lines by this many pixels, to close small gaps
    # --- scanning ---
    scan_bottom: float = 0.97  # lowest scan row (fraction of height)
    scan_top: float = 0.45  # highest scan row allowed (fraction of height)
    n_rows: int = 18  # number of scan rows
    min_valid_rows: int = 4  # fewer valid rows than this = detection failed
    border_margin: int = 2  # a boundary this close to the image edge counts as "not seen"
    width_rate: float = 0.1  # how fast the learned lane width per row is updated
    # --- stabilization (v0.1) ---
    jump_gate: float = 0.08  # reject a center point that moved more than this (fraction of width)
    point_smoothing: float = 0.5  # 0 = no smoothing over time, close to 1 = very smooth
    confidence_decay: float = 0.7  # confidence multiplier on each failed frame
    # --- curve fit (v3.2): straight by default, restrained parabola, see perception/fitting.py ---
    fit: CurveFitParams = field(default_factory=CurveFitParams)
    # --- failed frames (v3.2): keep the last line only where it was supported, and shrink it ---
    fail_shrink: float = 0.25  # each failed frame cuts this fraction of the held range from its top (far end)
    fail_min_span: float = 0.1  # ... down to this fraction of the image height, near the car


class BasicLaneDetector:
    def __init__(self, params: Optional[BasicDetectorParams] = None):
        self.p = params or BasicDetectorParams()
        self._median: Optional[np.ndarray] = None  # surface appearance (Lab)
        self._scale: Optional[np.ndarray] = None
        self._lane_width: Optional[np.ndarray] = None  # per scan row, work pixels
        self._prev_fit: Optional[np.ndarray] = None  # work-resolution coefficients
        self._prev_center: Optional[np.ndarray] = None  # smoothed center per scan row
        self._prev_range: Optional[tuple[float, float]] = None  # (top, bottom) rows, work px, where the fit is supported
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

    # ---------- lines as walls (v0.1) ----------
    def _line_mask(self, lab: np.ndarray) -> np.ndarray:
        """Thin structures that are brighter or darker than their surroundings, any color."""
        p = self.p
        light = lab[:, :, 0]
        size = max(3, int(p.line_max_width * lab.shape[1]) | 1)
        # Rectangular kernel: OpenCV computes it much faster than an ellipse (separable).
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (size, size))
        bright = cv2.morphologyEx(light, cv2.MORPH_TOPHAT, kernel)  # bright thin lines
        dark = cv2.morphologyEx(light, cv2.MORPH_BLACKHAT, kernel)  # dark thin lines
        lines = ((bright > p.line_contrast) | (dark > p.line_contrast)).astype(np.uint8) * 255
        # Keep only long marks: boundaries are long, dashes and texture are short.
        n, labels, stats, _ = cv2.connectedComponentsWithStats(lines, connectivity=8)
        min_len = p.line_min_length * lab.shape[1]
        long_ = np.zeros(n, bool)
        long_[1:] = np.maximum(stats[1:, cv2.CC_STAT_WIDTH], stats[1:, cv2.CC_STAT_HEIGHT]) >= min_len
        lines = long_[labels].astype(np.uint8) * 255
        if p.line_grow > 0:
            g = 2 * p.line_grow + 1
            lines = cv2.dilate(lines, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (g, g)))
        return lines

    # ---------- drivable region ----------
    def _road_region(self, mask: np.ndarray) -> np.ndarray:
        n, labels = cv2.connectedComponents(mask, connectivity=4)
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

    # ---------- curve fit (v3.2: restrained, perception/fitting.py) ----------
    def _fit_center(self, ys: np.ndarray, xs: np.ndarray, weights: np.ndarray,
                    width: int) -> tuple[np.ndarray, np.ndarray]:
        """Straight line by default; a bend-limited curve only when the points clearly bend.
        Returns (fit, kept points)."""
        return fit_center_line(ys, xs, weights, width, self.p.fit)

    def _held_range(self, h: int) -> tuple[float, float]:
        """Range for the old fit on a failed frame: the last supported range, shortened from
        its far end on every failed frame in a row (the old line is trusted less and less)."""
        p = self.p
        if self._prev_range is None:
            bottom = p.scan_bottom * h
            return bottom - p.fail_min_span * h, bottom
        top, bottom = self._prev_range
        top = min(top + p.fail_shrink * (bottom - top), bottom - p.fail_min_span * h)
        return max(top, 0.0), bottom

    # ---------- outside correction (CombinedDetector) ----------
    def sync_center(self, center_fit: np.ndarray, y_range: tuple[float, float],
                    image_shape: tuple[int, ...]) -> None:
        """Adopt a center line found by another detector as this detector's memory.

        center_fit / y_range are in original-frame pixels (as in LaneEstimate). The next
        detect() then starts its row search from this line, and its jump gate and smoothing
        compare against it, so the detector does not stay locked on an old, wrong line.
        Rows outside y_range get NaN: there the search starts from the row below instead.
        Only the center memory, the fallback fit and its supported range change; the surface
        model, the learned lane width and the confidence are left as they are.
        """
        H, W = image_shape[:2]
        p = self.p
        k = p.work_width / W
        h = int(round(H * k))
        rows = np.clip(np.linspace(p.scan_bottom * h, p.scan_top * h, p.n_rows).astype(int), 0, h - 1)
        a, b, c = center_fit
        work_fit = np.array([a / k, b, c * k])  # inverse of the conversion at the end of detect()
        xs = np.polyval(work_fit, rows.astype(float))
        top, bottom = y_range[0] * k, y_range[1] * k
        self._prev_center = np.where((rows >= top) & (rows <= bottom), xs, np.nan)
        self._prev_fit = work_fit
        # The range a failed frame may hold, limited to the scan rows.
        self._prev_range = (max(top, float(rows.min())), min(bottom, float(rows.max())))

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
        road_mask = mask
        if p.line_walls:
            road_mask = cv2.bitwise_and(mask, cv2.bitwise_not(self._line_mask(lab)))
        region = self._road_region(road_mask)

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

        # --- stabilization (v0.1) ---
        raw_center = center.copy()
        if self._prev_center is not None:
            prev = self._prev_center
            jumped = np.abs(center - prev) > p.jump_gate * w
            measured = ~np.isnan(center)
            # Reject jumpers, unless most points jumped: then the scene really changed.
            if jumped.sum() < 0.5 * measured.sum():
                center[jumped] = np.nan
            both = ~np.isnan(center) & ~np.isnan(prev)
            center[both] = p.point_smoothing * prev[both] + (1 - p.point_smoothing) * center[both]

        valid = ~np.isnan(center)
        n_valid = int(valid.sum())
        if n_valid >= p.min_valid_rows:
            ys, xs = rows[valid].astype(float), center[valid]
            weights = np.where(left_seen[valid] & right_seen[valid], 1.0, 0.5)
            fit, kept = self._fit_center(ys, xs, weights, w)
            self._prev_fit = fit
            both_seen = (left_seen & right_seen).sum()
            rejected = int((~np.isnan(raw_center) & np.isnan(center)).sum())
            self._confidence = float(np.clip(
                n_valid / p.n_rows * 0.7 + both_seen / p.n_rows * 0.3 + 0.1 - rejected / p.n_rows * 0.3, 0, 1
            ))
            self._prev_center = np.where(valid, center, np.polyval(fit, rows))
            self._update_surface(lab, mask)
            # Draw the line only where the kept points support it (no extrapolation).
            y_top_work, y_bot_work = float(ys[kept].min()), float(ys[kept].max())
            self._prev_range = (y_top_work, y_bot_work)
        else:
            fit = self._prev_fit
            self._confidence *= p.confidence_decay
            # v3.2: not the full scan range any more - the last supported range, shrinking.
            y_top_work, y_bot_work = self._held_range(h)
            self._prev_range = (y_top_work, y_bot_work)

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
