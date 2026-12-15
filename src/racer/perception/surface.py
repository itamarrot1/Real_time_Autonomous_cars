"""v2.0 lane detector: the drivable surface (as in v0) + a RELIABLE RANGE.

What v0 did, and still does here (no fixed colors, FR-PER-2):
  1. Learn the road surface appearance from the area right in front of the car
     (assumption A4: the car starts inside the lane). Updated slowly (FR-CAL-10).
  2. Mark every pixel that looks like the surface.
  3. Keep the connected surface region that touches the area in front of the car,
     and fill its holes, so center dashes become part of the road (FR-PER-6).
  4. On scan rows from near to far, walk left and right from the center until the
     road ends: those are the boundaries. One side missing -> use the learned width.
  5. Fit a smooth curve through the row centers and smooth it over time (FR-PER-9).

What is new in v2.0 (lessons from the v0 debug images):
  - v0 accepted every row. In turns and when the region leaked through a faint line,
    far rows gave a wrong center, and the curve fit spread that error to the near part.
    Now each row must pass checks (plausible width, continues the row below). The scan
    STOPS at the first row that fails: only the near, trustworthy part is used.
  - The learned width per row is updated only from rows that passed, so a leak cannot
    teach a wrong width. If the width still gets stuck (nothing passes for a while),
    it is forgotten and learned again (lesson from v0.1: never lock in a wrong width).
  - Less blur (thin boundary lines survived poorly) and a stricter color tolerance
    (dark objects like a shadowed wall or a leg counted as road on the blue mat).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from racer.types import LaneEstimate

# Row status codes (LaneEstimate.row_status).
ROW_SKIPPED = 0  # no information in this row (before the first trusted row)
ROW_OK = 1  # trusted: used for the center line
ROW_REJECTED = 2  # failed a check: the reliable range ends here
ROW_BEYOND = 3  # after a rejected row: not examined


@dataclass
class SurfaceDetectorParams:
    work_width: int = 480  # frames are downscaled to this width for processing
    seed_rows: tuple[float, float] = (0.86, 0.99)  # area in front of the car (fractions of height)
    seed_cols: tuple[float, float] = (0.35, 0.65)  # (fractions of width)
    color_tolerance: float = 3.5  # how different a pixel may be and still count as surface
    min_scale: float = 5.0  # lower bound on the per-channel spread (Lab units)
    adapt_rate: float = 0.03  # how fast the surface model follows lighting changes
    blur: int = 5  # pre-blur kernel (odd; 1 = none)
    scan_bottom: float = 0.97  # lowest scan row (fraction of height)
    scan_top: float = 0.45  # highest scan row allowed (fraction of height)
    n_rows: int = 18  # number of scan rows
    min_valid_rows: int = 4  # fewer trusted rows than this = detection failed
    border_margin: int = 2  # a boundary this close to the image edge counts as "not seen"
    width_rate: float = 0.1  # how fast the learned lane width per row is updated
    fit_smoothing: float = 0.6  # 0 = no smoothing over time, close to 1 = very smooth
    confidence_decay: float = 0.7  # confidence multiplier on each failed frame
    # --- reliable range (new in v2.0) ---
    # Measured / learned width allowed in a row. Wide on purpose: in a turn the row crosses the
    # road at an angle and looks wider; a leak into the kerb or beyond the line is far wider.
    width_ratio: tuple[float, float] = (0.5, 2.0)
    width_growth: float = 1.4  # a farther row may not be wider than the nearer row times this
    center_step: float = 0.35  # max center shift between neighbor rows, as a fraction of the road width
    width_reset_frames: int = 15  # frames in a row without enough trusted rows -> forget the learned width


class SurfaceLaneDetector:
    def __init__(self, params: Optional[SurfaceDetectorParams] = None):
        self.p = params or SurfaceDetectorParams()
        self._median: Optional[np.ndarray] = None  # surface appearance (Lab)
        self._scale: Optional[np.ndarray] = None
        self._lane_width: Optional[np.ndarray] = None  # per scan row, work pixels
        self._prev_fit: Optional[np.ndarray] = None  # work-resolution coefficients
        self._prev_center: Optional[np.ndarray] = None
        self._confidence = 0.0
        self._failed_frames = 0
        self._prev_range: Optional[tuple[float, float]] = None  # rows (work px) of the last good fit
        self.last_reject: Optional[tuple[int, str]] = None  # (row, check) where the range ended; for debugging

    # ---------- surface model (unchanged from v0) ----------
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
        # Fill holes (center dashes, specks) so they count as road. The road continues
        # below the image, so close the bottom edge first (a dash touching it is a hole too).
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

    # ---------- one scan row ----------
    @staticmethod
    def _edges(row: np.ndarray, x_ref: float, w: int) -> Optional[tuple[int, int]]:
        """Walk left and right from x_ref until the road ends. None = no road near x_ref."""
        xr = int(np.clip(x_ref, 0, w - 1))
        if row[xr] == 0:
            on = np.flatnonzero(row)
            if len(on) == 0:
                return None
            near = on[np.argmin(np.abs(on - xr))]
            if abs(near - xr) > w * 0.25:
                return None
            xr = int(near)
        off_left = np.flatnonzero(row[:xr] == 0)
        off_right = np.flatnonzero(row[xr:] == 0)
        xl = off_left[-1] + 1 if len(off_left) else 0
        xrr = xr + off_right[0] - 1 if len(off_right) else w - 1
        return xl, xrr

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

        rows = np.clip(np.linspace(p.scan_bottom * h, p.scan_top * h, p.n_rows).astype(int), 0, h - 1)
        if self._lane_width is None:
            self._lane_width = np.full(p.n_rows, np.nan)

        left = np.full(p.n_rows, np.nan)
        right = np.full(p.n_rows, np.nan)
        left_seen = np.zeros(p.n_rows, bool)
        right_seen = np.zeros(p.n_rows, bool)
        center = np.full(p.n_rows, np.nan)
        status = np.full(p.n_rows, ROW_SKIPPED, np.int8)

        x_ref = w / 2
        last_c: Optional[float] = None  # center of the last trusted row
        last_w: Optional[float] = None  # road width of the last trusted row
        width_updates: list[tuple[int, float]] = []
        stopped = False
        self.last_reject = None
        for i, y in enumerate(rows):
            if stopped:
                status[i] = ROW_BEYOND
                continue
            # Start from this row's center in the previous frame, else from the row below.
            if self._prev_center is not None and not np.isnan(self._prev_center[i]) and last_c is None:
                x_ref = self._prev_center[i]
            edges = self._edges(region[y], x_ref, w)
            if edges is None:
                if last_c is not None:
                    status[i], stopped = ROW_REJECTED, True
                continue
            xl, xr = edges
            sl, sr = xl > p.border_margin, xr < w - 1 - p.border_margin
            left[i], right[i], left_seen[i], right_seen[i] = xl, xr, sl, sr

            learned = self._lane_width[i]
            meas = float(xr - xl)
            ok = True
            why = ""
            if sl and sr:
                c, row_w = (xl + xr) / 2, meas
                lo, hi = p.width_ratio
                if learned > 0 and not lo <= meas / learned <= hi:
                    ok, why = False, "ratio"  # far wider/narrower than this row's road: a turn or a leak
                if last_w is not None and meas > last_w * p.width_growth:
                    ok, why = False, "growth"  # farther rows must be narrower (perspective)
            elif (sl or sr) and not np.isnan(learned):
                c = xl + learned / 2 if sl else xr - learned / 2
                row_w = learned
                if sl:
                    right[i] = xl + learned
                else:
                    left[i] = xr - learned
            else:
                if last_c is not None:  # lost both sides after trusted rows: the range ends
                    status[i], stopped = ROW_REJECTED, True
                continue
            if ok and last_c is not None:
                ref_w = last_w if last_w is not None else row_w
                if abs(c - last_c) > p.center_step * ref_w:
                    ok, why = False, "step"  # the center jumped sideways between neighbor rows
            if not ok:
                status[i], stopped = ROW_REJECTED, True
                self.last_reject = (i, why)
                continue
            status[i] = ROW_OK
            center[i] = c
            last_c, last_w = c, row_w
            x_ref = c
            if sl and sr:
                width_updates.append((i, meas))

        valid = status == ROW_OK
        n_valid = int(valid.sum())
        fit = None
        if n_valid >= p.min_valid_rows:
            self._failed_frames = 0
            for i, meas in width_updates:  # learn widths only from trusted rows
                old = self._lane_width[i]
                self._lane_width[i] = meas if np.isnan(old) else (1 - p.width_rate) * old + p.width_rate * meas
            deg = 2 if n_valid >= 6 else 1
            ys, xs = rows[valid].astype(float), center[valid]
            weights = np.where(left_seen[valid] & right_seen[valid], 1.0, 0.5)
            fit = np.polyfit(ys, xs, deg, w=weights)
            if deg == 1:
                fit = np.concatenate([[0.0], fit])
            if self._prev_fit is not None:
                fit = p.fit_smoothing * self._prev_fit + (1 - p.fit_smoothing) * fit
            self._prev_fit = fit
            both = (left_seen & right_seen & valid).sum()
            self._confidence = min(1.0, n_valid / p.n_rows * 0.7 + both / p.n_rows * 0.3 + 0.1)
            self._prev_center = np.where(valid, center, np.polyval(fit, rows))
            self._update_surface(lab, mask)
            y_top_work, y_bot_work = float(rows[valid].min()), float(rows[valid].max())
            self._prev_range = (y_top_work, y_bot_work)
        else:
            self._failed_frames += 1
            if self._failed_frames >= p.width_reset_frames:  # lesson: never lock in a wrong width
                self._lane_width[:] = np.nan
                self._failed_frames = 0
            fit = self._prev_fit
            self._confidence *= p.confidence_decay
            # Keep the last good line where it was trusted (do not stretch it over all rows).
            y_top_work, y_bot_work = self._prev_range or (float(rows.min()), float(rows.max()))

        s = 1.0 / k
        full_fit = None
        if fit is not None:
            a, b, c0 = fit
            full_fit = np.array([a / s, b, c0 * s])  # x' = s*x(y'/s)
        return LaneEstimate(
            rows=rows * s, left=left * s, right=right * s,
            left_seen=left_seen, right_seen=right_seen, center=center * s,
            center_fit=full_fit, fit_y_range=(y_top_work * s, y_bot_work * s),
            confidence=float(self._confidence), debug_mask=region, row_status=status,
        )
