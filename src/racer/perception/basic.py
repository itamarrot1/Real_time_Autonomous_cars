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
    # --- sharp turns (v3.3) ---
    track_row_below: bool = True  # start each row's search from the row below in THIS frame (follows a bend)
    trust_width_ratio: tuple[float, float] = (0.5, 2.0)  # measured / learned width outside this = row not trusted
    learn_width_ratio: tuple[float, float] = (0.7, 1.4)  # ... and outside this = width not learned from the row
    width_reset_frames: int = 10  # a row whose width disagrees this many frames in a row re-learns it (no lock-in)
    # Run-away cut: OFF by default - on the labeled benchmark it lowered the good-frame rate on
    # both videos (combined: dark 41% -> 35%, white 50% -> 45%); kept for experiments.
    run_away_cut: bool = False
    max_center_step: float = 0.35  # center may move sideways between neighbor rows by at most this * lane width
    edge_margin: float = 0.03  # a center this close to the image edge (fraction of width) ends the trusted range
    road_check: bool = True  # end the line's range where it leaves the drivable region
    off_road_conf: float = 0.5  # confidence factor when the line leaves the road already at its near end
    min_span_conf: float = 0.3  # lowest confidence factor for a line shortened by the road check
    # --- road map and row scan (experiments, all OFF = v3.3 behavior) ---
    # Each one, alone or together, LOWERED the labeled benchmark (white labels follow the dashed
    # center line, between two solid boundaries that are often out of view), e.g. walls_stay:
    # combined white 50% -> 35%, dark 41% -> 29%. Kept as switches for experiments.
    walls_stay: bool = False  # hole filling never turns a line wall back into road (a boundary stays a boundary)
    max_hole_area: float = 1.0  # fill only holes up to this fraction of the image (0.02 = dashes, specks; not bays)
    anchor_prev: bool = False  # pick the road component under last frame's center at the car, not just the biggest
    anchor_min_share: float = 0.2  # ... if it has at least this share of the biggest one's seed pixels
    near_search: float = 0.25  # a row whose start point is off-road looks this far (fraction of width) for road
    one_side_weight: float = 0.5  # fit weight of a center rebuilt from one side (both sides seen = 1.0)
    one_side_inside: bool = False  # a rebuilt center must lie inside that row's road run, else the row is dropped
    # --- lane width learning and one-side rebuild (v3.4) ---
    # ON (neutral on the benchmark, safer): step limit, min hits.
    # OFF (each alone LOWERED the benchmark, combined dark 41% -> 29..35%): edge rule, frame gate, height check,
    # rebuild-near-row-below check. Kept as switches for experiments.
    max_width_step: float = 0.05  # one frame may change a learned width by at most this fraction of it
    edge_learn: float = 0.0  # no learning from a row whose side is this close to the image edge (fraction of width);
    # 0.02 was neutral alone but with min_width_hits cost combined dark 41% -> 35%, so it is off
    min_width_hits: int = 3  # a learned width is used for a one-side rebuild only after this many updates
    learn_gate: bool = False  # learn widths only in mostly good frames:
    learn_min_valid: float = 0.5  # ... at least this share of rows valid
    learn_max_rejected: float = 0.3  # ... and at most this share of the measured rows rejected by the jump gate
    height_check: bool = False  # a row may not be wider than the (learned) row below it ...
    height_tol: float = 0.1  # ... by more than this fraction (also required for a lock-in reset)
    rebuild_check: bool = False  # a rebuilt center may differ from the row below ...
    rebuild_max_step: float = 0.35  # ... by at most this * lane width


class BasicLaneDetector:
    def __init__(self, params: Optional[BasicDetectorParams] = None):
        self.p = params or BasicDetectorParams()
        self._median: Optional[np.ndarray] = None  # surface appearance (Lab)
        self._scale: Optional[np.ndarray] = None
        self._lane_width: Optional[np.ndarray] = None  # per scan row, work pixels
        self._width_miss: Optional[np.ndarray] = None  # per scan row: frames in a row the width disagreed
        self._width_hits: Optional[np.ndarray] = None  # per scan row: how many times the width was learned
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
    def _anchor_x(self, h: int) -> Optional[float]:
        """Last frame's center at the lowest scan row (work px), to pick the right road piece."""
        if not self.p.anchor_prev or self._prev_center is None or np.isnan(self._prev_center[0]):
            return None
        return float(self._prev_center[0])

    def _road_region(self, mask: np.ndarray, walls: Optional[np.ndarray] = None,
                     anchor_x: Optional[float] = None) -> np.ndarray:
        p = self.p
        n, labels = cv2.connectedComponents(mask, connectivity=4)
        if n <= 1:
            return np.zeros_like(mask)
        rs, cs = self._seed_slice(*mask.shape)
        seed = labels[rs, cs].ravel()
        seed = seed[seed > 0]
        if len(seed) == 0:
            return np.zeros_like(mask)
        counts = np.bincount(seed)
        label = counts.argmax()
        # v3.4: when a boundary crosses the area in front of the car, the biggest piece there can
        # be the wrong side of it; prefer the piece under last frame's center (if it is sizable).
        if anchor_x is not None:
            r_lo, r_hi = rs.start, rs.stop
            band = labels[r_lo:r_hi, int(np.clip(anchor_x, 0, mask.shape[1] - 1))]
            band = band[band > 0]
            if len(band):
                cand = np.bincount(band).argmax()
                if cand < len(counts) and counts[cand] >= p.anchor_min_share * counts[label]:
                    label = cand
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
        holes = cv2.bitwise_and(filled[:h], cv2.bitwise_not(region))
        # v3.4: only small holes (dashes, specks). A big "hole" is a bay closed by the bottom
        # edge, or the area beyond a boundary line - filling it would add off-lane surface.
        nh, hl, hstats, _ = cv2.connectedComponentsWithStats(holes, connectivity=4)
        small = np.zeros(nh, bool)
        small[1:] = hstats[1:, cv2.CC_STAT_AREA] <= p.max_hole_area * h * w
        holes = small[hl].astype(np.uint8) * 255
        # ... and a line wall stays a wall even when it is enclosed (a boundary that fades out
        # at its far end looks like a hole; filling it erased the lane's edge).
        if p.walls_stay and walls is not None:
            holes = cv2.bitwise_and(holes, cv2.bitwise_not(walls))
        return cv2.bitwise_or(region, holes)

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

    # ---------- sharp turns (v3.3) ----------
    def _trusted_prefix(self, center: np.ndarray, w: int) -> int:
        """Walk the rows from the car upward and stop where the center runs away sideways
        (a step larger than max_center_step lane widths between neighbor rows) or reaches
        the image edge. Rows from there up are set to NaN. Returns how many rows were cut."""
        p = self.p
        last_i: Optional[int] = None
        stop, cut = False, 0
        for i in range(len(center)):
            if np.isnan(center[i]):
                continue
            c = center[i]
            if not stop:
                if c < p.edge_margin * w or c > (1 - p.edge_margin) * w:
                    stop = True
                elif last_i is not None and not np.isnan(self._lane_width[i]):
                    allowed = p.max_center_step * self._lane_width[i] * (i - last_i)
                    stop = abs(c - center[last_i]) > allowed
            if stop:
                center[i] = np.nan
                cut += 1
            else:
                last_i = i
        return cut

    def _width_usable(self, i: int) -> bool:
        """A learned width that is set and was confirmed often enough to rebuild a side from."""
        wi = self._lane_width[i]
        return not np.isnan(wi) and wi > 0 and self._width_hits[i] >= self.p.min_width_hits

    def _rebuild_ok(self, c: float, xl: float, xrr: float, below: Optional[float],
                    width_i: float, w: int) -> bool:
        """A center rebuilt from one side must be in the image, on this row's road run (if
        one_side_inside), and close to the center of the row below (no sideways jump)."""
        p = self.p
        if not 0 <= c < w:
            return False
        if p.one_side_inside and not xl <= c <= xrr:
            return False
        if p.rebuild_check and below is not None and abs(c - below) > p.rebuild_max_step * width_i:
            return False
        return True

    def _height_ok(self, i: int, width: float) -> bool:
        """Perspective: a row higher in the image is never much wider than the row below it."""
        if not self.p.height_check or i == 0:
            return True
        lower = self._lane_width[:i]
        lower = lower[~np.isnan(lower)]
        return len(lower) == 0 or width <= lower[-1] * (1 + self.p.height_tol)

    def _learn_width(self, trusted: np.ndarray, measured_w: np.ndarray, raw_w: np.ndarray,
                     left: np.ndarray, right: np.ndarray, w: int) -> None:
        """Learn the lane width per row only from trusted rows (they survived the jump gate and
        the run-away cut) of a mostly good frame (checked by the caller). A row is used only if
        both its sides are clear of the image edge, its width is plausible next to the learned
        one and not wider than the row below; the change per frame is limited. A row that keeps
        disagreeing for width_reset_frames frames re-learns from scratch (no lock-in)."""
        p = self.p
        lo, hi = p.learn_width_ratio
        edge = p.edge_learn * w
        for i in range(len(self._lane_width)):
            learned = self._lane_width[i]
            clear = left[i] >= edge and right[i] <= w - 1 - edge  # NaN compares False
            if trusted[i] and not np.isnan(measured_w[i]) and clear:
                meas = measured_w[i]
                if not self._height_ok(i, meas):
                    self._width_miss[i] += 1
                elif np.isnan(learned) or learned <= 0:
                    self._lane_width[i] = meas
                    self._width_hits[i] = 1
                elif lo <= meas / learned <= hi:
                    new = (1 - p.width_rate) * learned + p.width_rate * meas
                    step = p.max_width_step * learned
                    self._lane_width[i] = float(np.clip(new, learned - step, learned + step))
                    self._width_hits[i] += 1
                    self._width_miss[i] = 0
                else:
                    self._width_miss[i] += 1
            elif not np.isnan(raw_w[i]) and not np.isnan(learned):
                self._width_miss[i] += 1  # both sides seen, but the row was not trusted
            if (self._width_miss[i] >= p.width_reset_frames and not np.isnan(raw_w[i])
                    and self._height_ok(i, raw_w[i])):
                self._lane_width[i] = raw_w[i]
                self._width_miss[i] = 0
                self._width_hits[i] = 1

    @staticmethod
    def _on_road_top(fit: np.ndarray, region: np.ndarray, rows: np.ndarray,
                     top: float, bottom: float) -> tuple[float, bool]:
        """Follow the fitted line up the scan rows inside [top, bottom]; the range ends below
        the first row where the line leaves the drivable region (e.g. it would cut across a
        bend's boundary). Returns (new top, near end on the road)."""
        h, w = region.shape
        last_on: Optional[float] = None
        for y in sorted((r for r in rows if top <= r <= bottom), reverse=True):  # from the car upward
            x = int(round(float(np.polyval(fit, y))))
            if not (0 <= x < w and region[int(y), x] > 0):
                return (last_on, True) if last_on is not None else (top, False)
            last_on = float(y)
        return top, True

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
        walls = self._line_mask(lab) if p.line_walls else None
        road_mask = mask if walls is None else cv2.bitwise_and(mask, cv2.bitwise_not(walls))
        region = self._road_region(road_mask, walls, self._anchor_x(h))

        rows = np.linspace(p.scan_bottom * h, p.scan_top * h, p.n_rows).astype(int)
        rows = np.clip(rows, 0, h - 1)
        if self._lane_width is None:
            self._lane_width = np.full(p.n_rows, np.nan)
            self._width_miss = np.zeros(p.n_rows, int)
            self._width_hits = np.zeros(p.n_rows, int)

        left = np.full(p.n_rows, np.nan)
        right = np.full(p.n_rows, np.nan)
        left_seen = np.zeros(p.n_rows, bool)
        right_seen = np.zeros(p.n_rows, bool)
        center = np.full(p.n_rows, np.nan)
        measured_w = np.full(p.n_rows, np.nan)  # width of trusted rows with both sides seen (learned later, v3.3)
        raw_w = np.full(p.n_rows, np.nan)  # width of every row with both sides seen (for the lock-in reset)

        x_ref = w / 2
        below: Optional[float] = None  # center of the nearest row below, in this frame
        for i, y in enumerate(rows):
            row = region[y]
            # v3.3: in a bend the lane shifts sideways from row to row, so the row below (same
            # frame) is the best guide; the previous frame's center is used only without it.
            if p.track_row_below and below is not None:
                x_ref = below
            elif self._prev_center is not None and not np.isnan(self._prev_center[i]):
                x_ref = self._prev_center[i]
            xr = int(np.clip(x_ref, 0, w - 1))
            if row[xr] == 0:
                on = np.flatnonzero(row)
                if len(on) == 0:
                    continue
                near = on[np.argmin(np.abs(on - xr))]
                if abs(near - xr) > w * p.near_search:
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
                meas = float(xrr - xl)
                raw_w[i] = meas
                lo, hi = p.trust_width_ratio
                if np.isnan(width_i) or width_i <= 0 or lo <= meas / width_i <= hi:
                    center[i] = (xl + xrr) / 2
                    measured_w[i] = meas
                # else: far wider/narrower than this row's lane - a leak past a boundary or a
                # wrong side; the row is not trusted (and its width is not learned).
            elif (sl or sr) and self._width_usable(i):
                c = xl + width_i / 2 if sl else xrr - width_i / 2
                if self._rebuild_ok(c, xl, xrr, below, width_i, w):
                    center[i] = c
                    if sl:
                        right[i] = xl + width_i
                    else:
                        left[i] = xrr - width_i
            if not np.isnan(center[i]):
                x_ref = below = center[i]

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

        rejected = int((~np.isnan(raw_center) & np.isnan(center)).sum())
        cut = self._trusted_prefix(center, w) if p.run_away_cut else 0  # rows above a sideways run-away
        valid = ~np.isnan(center)
        n_valid = int(valid.sum())
        if n_valid >= p.min_valid_rows:
            ys, xs = rows[valid].astype(float), center[valid]
            weights = np.where(left_seen[valid] & right_seen[valid], 1.0, p.one_side_weight)
            fit, kept = self._fit_center(ys, xs, weights, w)
            self._prev_fit = fit
            both_seen = int((left_seen & right_seen & valid).sum())
            self._confidence = float(np.clip(
                n_valid / p.n_rows * 0.7 + both_seen / p.n_rows * 0.3 + 0.1 - (rejected + cut) / p.n_rows * 0.3, 0, 1
            ))
            self._prev_center = np.where(valid, center, np.polyval(fit, rows))
            self._update_surface(lab, mask)
            measured_rows = int((~np.isnan(raw_center)).sum())
            if not p.learn_gate or (n_valid >= p.learn_min_valid * p.n_rows
                                    and rejected <= p.learn_max_rejected * max(measured_rows, 1)):
                self._learn_width(valid, measured_w, raw_w, left, right, w)
            # Draw the line only where the kept points support it (no extrapolation) ...
            y_top_work, y_bot_work = float(ys[kept].min()), float(ys[kept].max())
            # ... and only as far up as it stays on the road (v3.3: no cutting across a bend).
            full_top = y_top_work
            if p.road_check:
                y_top_work, on_road = self._on_road_top(fit, region, rows, y_top_work, y_bot_work)
                # never shorter than fail_min_span (or the supported range), so a line is always drawn
                y_top_work = max(min(y_top_work, y_bot_work - p.fail_min_span * h), full_top)
            else:
                on_road = True
            if not on_road:
                self._confidence *= p.off_road_conf
            elif y_top_work != full_top:  # a line cut short by the road check is trusted less (not below min_span_conf)
                kept_span = (y_bot_work - y_top_work) / max(float(ys[kept].max() - ys[kept].min()), 1.0)
                self._confidence *= max(float(np.clip(kept_span, 0.0, 1.0)) ** 0.5, p.min_span_conf)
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
