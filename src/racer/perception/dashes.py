"""Dashed center-line detector (experiment, frame 201).

Idea, in plain words:
  1. Find small marks that stand out from the road right around them
     (bright on a dark road, or dark on a bright road). No fixed colors.
  2. Keep only marks shaped like a dash: small and clearly longer than wide.
  3. Dashes of one center line form a chain: each dash points toward the next one.
     Follow such chains from the bottom of the image upward and keep the best one.
  4. The chain's dash centers are the lane center line.

Crosswalk stripes also stand out and are elongated, but they lie ACROSS their row,
while center dashes point ALONG it; step 3 rejects them.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

from racer.perception.fitting import CurveFitParams, fit_center_line


@dataclass
class DashParams:
    work_width: int = 480  # frames are downscaled to this width
    search_top: float = 0.5  # ignore everything above this fraction of the height (sky, walls)
    background_kernel: int = 31  # size of the "road around the mark" window (work pixels, odd)
    contrast_k: float = 5.0  # a mark must differ from its surroundings by this many robust std devs
    min_contrast: float = 18.0  # ... and by at least this many brightness levels (0..255)
    min_area: int = 12  # work pixels
    max_area_frac: float = 0.01  # of the work image area
    min_elongation: float = 1.0  # length / width (v3.6: 1.8 -> 1.0 = off: seen from 11 cm high, a near dash looks round)
    dir_elongation: float = 2.0  # a mark at least this elongated shows its own direction; a rounder one
    #   follows the chain's direction instead (v3.6)
    round_start_angle: float = 40.0  # a round first dash: the next one within this angle of straight up
    max_angle_diff: float = 25.0  # degrees: dash direction vs. direction to the next dash
    max_offset: float = 0.6  # next dash may be off the extended line by this many dash lengths
    max_gap: float = 6.0  # next dash at most this many dash lengths away
    start_band: float = 0.35  # the first dash must start within this fraction of the width from the middle
    road_rows: tuple[float, float] = (0.85, 1.0)  # area in front of the car, used to learn the road brightness
    road_cols: tuple[float, float] = (0.3, 0.7)
    road_tolerance: float = 45.0  # a dash's surroundings may differ from the road by this much (0..255)
    min_gap: float = 0.3  # gap between neighbor dashes, at least this many dash lengths
    full_confidence_dashes: int = 5  # a chain this long (and well aligned) gets full confidence
    fit_tolerance: float = 0.25  # curve-to-dash distance, in dash lengths, that halves the fit quality
    max_tilt: float = 65.0  # degrees from vertical: a center dash ahead of the car never lies flat
    # --- curve fit and range (v3.2) ---
    fit: CurveFitParams = field(default_factory=lambda: CurveFitParams(quad_min_points=4))
    extend_below: float = 0.15  # the line may continue below the nearest dash by at most this fraction of the height
    max_dash_residual: float = 0.5  # every used dash center must lie within this many dash lengths of the curve


@dataclass
class Blob:
    cx: float
    cy: float
    length: float
    width: float
    angle: float  # direction of the long axis, radians, pointing upward in the image (dy < 0)
    area: int
    elong: float = 0.0  # length / width

    @property
    def dir(self) -> np.ndarray:
        return np.array([np.cos(self.angle), np.sin(self.angle)])


@dataclass
class DashResult:
    chain: list  # Blob list, bottom to top
    fit: Optional[np.ndarray]  # x = f(y) in original-frame pixels
    y_range: tuple[float, float]  # (top, bottom) original-frame pixels
    confidence: float
    debug: dict = field(default_factory=dict)  # intermediate images (work resolution)

    def center_x_at_rows(self, ys: np.ndarray) -> np.ndarray:
        """x of the yellow line at the given image rows; NaN where it is not drawn."""
        if self.fit is None:
            return np.full(len(ys), np.nan)
        xs = np.polyval(self.fit, ys)
        top, bottom = self.y_range
        return np.where((ys < top) | (ys > bottom), np.nan, xs)


class DashDetector:
    def __init__(self, params: Optional[DashParams] = None):
        self.p = params or DashParams()

    # ---- step 1: marks that stand out from the road around them ----
    def _contrast_mask(self, gray: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p = self.p
        # The background is smooth, so compute it at half size (about 4x faster) and scale it back.
        half = cv2.resize(gray, (gray.shape[1] // 2, gray.shape[0] // 2), interpolation=cv2.INTER_AREA)
        bg = cv2.medianBlur(half, (p.background_kernel // 2) | 1)
        bg = cv2.resize(bg, (gray.shape[1], gray.shape[0]), interpolation=cv2.INTER_LINEAR)
        self._bg = bg
        diff = gray.astype(np.float32) - bg.astype(np.float32)
        top = int(gray.shape[0] * p.search_top)
        d = diff[top:]
        mad = np.median(np.abs(d - np.median(d))) * 1.4826
        thr = max(p.min_contrast, p.contrast_k * mad)
        mask = np.zeros(gray.shape, np.uint8)
        mask[top:][np.abs(d) > thr] = 255
        return mask, diff

    # ---- step 2: dash-shaped marks ----
    def _blobs(self, mask: np.ndarray) -> list[Blob]:
        p = self.p
        h, w = mask.shape
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        out = []
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < p.min_area or area > p.max_area_frac * h * w:
                continue
            # Look only inside the blob's bounding box (scanning the whole image per blob was slow).
            x0, y0 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
            bw, bh = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            ys, xs = np.nonzero(labels[y0:y0 + bh, x0:x0 + bw] == i)
            ys, xs = ys + y0, xs + x0
            cx, cy = xs.mean(), ys.mean()
            cov = np.cov(np.vstack([xs - cx, ys - cy]))
            evals, evecs = np.linalg.eigh(cov)
            if evals[0] <= 0:
                evals[0] = 1e-3
            elong = float(np.sqrt(evals[1] / evals[0]))
            if elong < p.min_elongation:
                continue
            v = evecs[:, 1]
            if v[1] > 0:  # point upward
                v = -v
            if elong >= p.dir_elongation and np.degrees(np.arccos(min(1.0, -v[1]))) > p.max_tilt:
                continue  # lies too flat (horizon clutter, crosswalk stripes)
            length = 4 * np.sqrt(evals[1])  # ~ full length of a uniform bar
            width = 4 * np.sqrt(evals[0])
            out.append(Blob(cx, cy, length, width, float(np.arctan2(v[1], v[0])), int(area), elong))
        return out

    # ---- step 3: chains of dashes ----
    def _next(self, cur: Blob, cands: list[Blob], chain_dir: Optional[np.ndarray] = None) -> Optional[Blob]:
        """chain_dir: direction from the previous dash to this one (None for the first dash)."""
        p = self.p
        best, best_d = None, None
        # Direction to search in: the dash's own direction when it is clearly elongated;
        # otherwise (a round-looking dash) the direction the chain has been going, or straight up.
        own = cur.elong >= p.dir_elongation
        cdir = cur.dir if own else (chain_dir if chain_dir is not None else np.array([0.0, -1.0]))
        max_angle = p.max_angle_diff if own or chain_dir is not None else p.round_start_angle
        for b in cands:
            if b.cy >= cur.cy:
                continue
            step = np.array([b.cx - cur.cx, b.cy - cur.cy])
            dist = float(np.linalg.norm(step))
            if dist > p.max_gap * cur.length:
                continue
            along = float(step @ cdir)
            across = abs(float(step @ np.array([-cdir[1], cdir[0]])))
            if along <= 0 or across > p.max_offset * cur.length:
                continue
            # A dashed line has real gaps between dashes; a solid line or the mat's edge
            # that broke into pieces has almost none.
            # (Only for clearly elongated marks: round ones look bigger than they are.)
            gap = along - (cur.length + b.length) / 2
            if own and b.elong >= p.dir_elongation and gap < p.min_gap * min(cur.length, b.length):
                continue
            # The next dash must lie in the direction this dash points
            # (crosswalk stripes lie side by side, across their own direction).
            if np.degrees(np.arccos(min(1.0, along / dist))) > max_angle:
                continue
            if own and b.elong >= p.dir_elongation and _angle_diff(cur.angle, b.angle) > np.radians(p.max_angle_diff):
                continue  # two clearly elongated dashes must point the same way
            if best_d is None or dist < best_d:
                best, best_d = b, dist
        return best

    def _chains(self, blobs: list[Blob], w: int) -> list[list[Blob]]:
        p = self.p
        chains = []
        for start in sorted(blobs, key=lambda b: -b.cy):
            if abs(start.cx - w / 2) > p.start_band * w:
                continue
            chain = [start]
            while True:
                cd = None
                if len(chain) >= 2:
                    v = np.array([chain[-1].cx - chain[-2].cx, chain[-1].cy - chain[-2].cy])
                    cd = v / max(np.linalg.norm(v), 1e-6)
                nxt = self._next(chain[-1], blobs, cd)
                if nxt is None or nxt in chain:
                    break
                chain.append(nxt)
            chains.append(chain)
        return chains

    def detect(self, image: np.ndarray) -> DashResult:
        p = self.p
        H, W = image.shape[:2]
        k = p.work_width / W
        small = cv2.resize(image, (p.work_width, int(round(H * k))), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape

        mask, diff = self._contrast_mask(gray)
        blobs = self._blobs(mask)
        # A center dash lies ON the road: its surroundings look like the road in front of
        # the car (not like the floor next to the track, whose plank seams look dashed too).
        r0, r1 = (int(h * f) for f in p.road_rows)
        c0, c1 = (int(w * f) for f in p.road_cols)
        road = float(np.median(self._bg[r0:r1, c0:c1]))
        blobs = [b for b in blobs if abs(_beside(gray, b) - road) <= p.road_tolerance]
        chains = [c for c in self._chains(blobs, w) if len(c) >= 2]
        # Best chain: largest total dash length. Near dashes look bigger, so a chain right
        # in front of the car beats a chain of many tiny marks near the horizon.
        best = max(chains, key=lambda c: sum(b.length for b in c), default=[])

        debug = {"mask": mask, "blobs": blobs, "chains": chains, "small": small}
        if not best:
            return DashResult([], None, (0.0, 0.0), 0.0, debug)

        s = 1.0 / k
        ys = np.array([b.cy for b in best]) * s
        xs = np.array([b.cx for b in best]) * s
        lengths = np.array([b.length for b in best]) * s
        # Restrained fit (perception/fitting.py); bigger (nearer) dashes weigh more.
        fit, kept = fit_center_line(ys, xs, lengths / lengths.max(), W, p.fit)
        ys, xs, lengths = ys[kept], xs[kept], lengths[kept]
        dash_len = float(np.mean(lengths))
        resid = np.abs(np.polyval(fit, ys) - xs)
        if len(ys) < 2 or resid.max() > p.max_dash_residual * dash_len:
            debug["rejected"] = "curve does not pass through the dashes"
            return DashResult([], None, (0.0, 0.0), 0.0, debug)
        # Range: from the farthest dash down to the nearest one, plus a short continuation
        # toward the car - not all the way to the image bottom when the nearest dash is far.
        y_top = float(ys.min())
        y_bottom = float(min(H - 1, ys.max() + p.extend_below * H))
        # Confidence: more dashes = more evidence, and the curve must pass close to the dash centers.
        # 2 dashes -> 0.25 * 0.8 + 0.2 = 0.4 at best; 5+ well-aligned dashes -> 1.0.
        count = min(1.0, (len(ys) - 1) / (p.full_confidence_dashes - 1))
        rms = float(np.sqrt(np.mean(resid ** 2)))
        fit_quality = 1.0 / (1.0 + rms / max(p.fit_tolerance * dash_len, 1e-6))
        conf = 0.2 + 0.8 * count * fit_quality
        chain = [b for b, k_ in zip(best, kept) if k_]  # only the dashes the curve actually uses
        return DashResult(chain, fit, (y_top, y_bottom), conf, debug)


def _beside(gray: np.ndarray, b: Blob) -> float:
    """Brightness of the surface on both sides of a dash (not the dash itself)."""
    h, w = gray.shape
    side = np.array([-b.dir[1], b.dir[0]])  # perpendicular to the dash
    off = b.width / 2 + max(3.0, b.width)
    vals = []
    for s in (-1, 1):
        x, y = (np.array([b.cx, b.cy]) + s * off * side).astype(int)
        if 0 <= x < w and 0 <= y < h:
            vals.append(np.median(gray[max(0, y - 2):y + 3, max(0, x - 2):x + 3]))
    return float(np.mean(vals)) if vals else float(gray[int(b.cy), int(b.cx)])


def _angle_diff(a: float, b: float) -> float:
    d = abs(a - b) % np.pi
    return min(d, np.pi - d)
