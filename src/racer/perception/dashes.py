"""Dashed center-line detector (experiment, frame 201).

Idea, in plain words:
  1. Find small marks that stand out from the road right around them
     (bright on a dark road, or dark on a bright road). No fixed colors.
  2. Keep only marks shaped like a dash: small and clearly longer than wide.
  3. Dashes of one center line form a chain: each dash points toward the next one.
     Follow such chains from the bottom of the image upward and keep the best one.
     (v3.7: checked ON THE FLOOR, not in the image. Perspective makes a gentle bend look like
     a sharp corner, and far dashes look flat; seen from above they are evenly spaced.)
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
from racer.types import path_x_at_rows


@dataclass
class DashParams:
    work_width: int = 480  # frames are downscaled to this width
    search_top: float = 0.5  # ignore everything above this fraction of the height (sky, walls)
    background_kernel: int = 31  # size of the "road around the mark" window (work pixels, odd)
    contrast_k: float = 5.0  # a mark must differ from its surroundings by this many robust std devs
    min_contrast: float = 18.0  # ... and by at least this many brightness levels (0..255)
    min_area: int = 12  # work pixels
    max_area_frac: float = 0.01  # of the work image area
    # --- shape and chain, measured on the floor (v3.7); floor unit = the camera's height ---
    horizon: float = 0.5  # image row of the horizon (fraction of height); level camera ~0.5
    focal: float = 0.45  # camera focal length, as a fraction of the image width (~100-120 degree lens)
    min_below_horizon: float = 0.05  # ignore marks closer than this to the horizon (too inaccurate)
    dir_elongation: float = 2.0  # a mark at least this elongated shows its own direction; a rounder one does not
    max_floor_length: float = 2.0  # longer than this = a piece of a solid boundary line, not a dash
    max_length_ratio: float = 3.0  # neighbor dashes have similar lengths, up to this ratio
    spacing: tuple[float, float] = (1.0, 6.0)  # distance between neighbor centers, in dash lengths
    max_turn: float = 45.0  # degrees between one step of the chain and the next
    max_start_angle: float = 60.0  # degrees: the first dash points roughly forward ...
    sideways_range: float = 4.0  # ... except this near to the car: inside a U-turn the dashes lie sideways
    start_band: float = 0.5  # the first dash must start within this fraction of the width from the middle (0.5 = anywhere)
    road_rows: tuple[float, float] = (0.85, 1.0)  # area in front of the car, used to learn the road brightness
    road_cols: tuple[float, float] = (0.3, 0.7)
    road_tolerance: float = 45.0  # a dash's surroundings may differ from the road by this much (0..255)
    full_confidence_dashes: int = 5  # a chain this long (and well aligned) gets full confidence
    fit_tolerance: float = 0.25  # curve-to-dash distance, in dash lengths, that halves the fit quality
    bend_quality: float = 0.7  # fit quality used when a parabola cannot follow the dashes (a turn)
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
    floor: Optional[np.ndarray] = None  # center on the floor: (right, forward), in camera heights
    floor_dir: Optional[np.ndarray] = None  # direction of the dash on the floor, pointing forward
    floor_length: float = 0.0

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
    path: Optional[np.ndarray] = None  # (N,2) original-frame pixels, near to far: the line through the dashes
    fit_ok: bool = True  # False: the parabola does not follow the dashes (a turn); use path

    def center_x_at_rows(self, ys: np.ndarray) -> np.ndarray:
        """x of the yellow line at the given image rows; NaN where it is not drawn."""
        if self.path is not None:
            return path_x_at_rows(self.path, ys)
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
            v = evecs[:, 1]
            if v[1] > 0:  # point upward
                v = -v
            length = 4 * np.sqrt(evals[1])  # ~ full length of a uniform bar
            width = 4 * np.sqrt(evals[0])
            b = Blob(cx, cy, length, width, float(np.arctan2(v[1], v[0])), int(area), elong)
            if self._to_floor(b, h, w):
                out.append(b)
        return out

    def _floor_point(self, x: float, y: float, h: int, w: int) -> np.ndarray:
        """Image point -> point on the floor (right, forward), in camera heights (flat floor)."""
        d = y - self.p.horizon * h
        return np.array([(x - w / 2) / d, self.p.focal * w / d])

    def _to_floor(self, b: Blob, h: int, w: int) -> bool:
        """Fill in the floor position, direction and length of a mark. False = cannot be a dash."""
        p = self.p
        if b.cy < (p.horizon + p.min_below_horizon) * h:
            return False
        end = b.dir * b.length / 2
        if b.cy - abs(end[1]) <= p.horizon * h + 2:
            return False
        v = (self._floor_point(b.cx + end[0], b.cy + end[1], h, w)
             - self._floor_point(b.cx - end[0], b.cy - end[1], h, w))
        b.floor_length = float(np.linalg.norm(v))
        b.floor_dir = v / max(b.floor_length, 1e-6)
        b.floor = self._floor_point(b.cx, b.cy, h, w)
        return b.floor_length <= p.max_floor_length

    # ---- step 3: chains of dashes ----
    def _next(self, chain: list[Blob], direction: np.ndarray, cands: list[Blob]) -> Optional[Blob]:
        """The nearest mark that continues the chain on the floor."""
        p, cur = self.p, chain[-1]
        cos_max = np.cos(np.radians(p.max_turn))
        best, best_d = None, None
        for b in cands:
            if any(b is c for c in chain):
                continue
            step = b.floor - cur.floor
            dist = float(np.linalg.norm(step))
            mean = (cur.floor_length + b.floor_length) / 2
            if not p.spacing[0] * mean <= dist <= p.spacing[1] * mean:
                continue
            if not 1 / p.max_length_ratio <= b.floor_length / cur.floor_length <= p.max_length_ratio:
                continue
            if step @ direction < cos_max * dist:
                continue  # not in the direction the chain is going
            if b.elong >= p.dir_elongation and abs(b.floor_dir @ step) < cos_max * dist:
                continue  # lies across the chain (for example a crosswalk stripe)
            if best_d is None or dist < best_d:
                best, best_d = b, dist
        return best

    def _chains(self, blobs: list[Blob], w: int) -> list[list[Blob]]:
        p = self.p
        chains = []
        for start in blobs:
            if abs(start.cx - w / 2) > p.start_band * w:
                continue
            first = start.floor_dir if start.elong >= p.dir_elongation else np.array([0.0, 1.0])
            if first[1] >= np.cos(np.radians(p.max_start_angle)):
                starts = [first]
            elif np.linalg.norm(start.floor) <= p.sideways_range:
                starts = [first, -first]  # sideways: the line may go on to either side
            else:
                continue
            for direction in starts:
                chain = [start]
                while (nxt := self._next(chain, direction, blobs)) is not None:
                    direction = nxt.floor - chain[-1].floor
                    direction = direction / np.linalg.norm(direction)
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
        # Best chain: many dashes, and long ones in the image (near the car, not at the horizon).
        best = max(chains, key=lambda c: (len(c) - 1) * sum(b.length for b in c), default=[])

        debug = {"mask": mask, "blobs": blobs, "chains": chains, "small": small}
        if not best:
            return DashResult([], None, (0.0, 0.0), 0.0, debug)

        # A chain can also be found from its far end (in a U-turn): order it from the car outward.
        if np.linalg.norm(best[-1].floor) < np.linalg.norm(best[0].floor):
            best = best[::-1]
        s = 1.0 / k
        ys = np.array([b.cy for b in best]) * s
        xs = np.array([b.cx for b in best]) * s
        lengths = np.array([b.length for b in best]) * s
        path = self._path(best, s, W, H)
        # Restrained parabola (perception/fitting.py) for the parts that need a formula;
        # bigger (nearer) dashes weigh more. In a turn it cannot follow the dashes: then only the path counts.
        fit, kept = fit_center_line(ys, xs, lengths / lengths.max(), W, p.fit)
        dash_len = float(np.mean(lengths))
        resid = np.abs(np.polyval(fit, ys) - xs)
        fit_ok = bool(resid.max() <= p.max_dash_residual * dash_len)
        # Confidence: more dashes = more evidence, and the curve should pass close to the dash centers.
        # 2 dashes -> 0.25 * 0.8 + 0.2 = 0.4 at best; 5+ well-aligned dashes -> 1.0.
        count = min(1.0, (len(ys) - 1) / (p.full_confidence_dashes - 1))
        rms = float(np.sqrt(np.mean(resid ** 2)))
        quality = max(p.bend_quality, 1.0 / (1.0 + rms / max(p.fit_tolerance * dash_len, 1e-6)))
        return DashResult(best, fit, (float(path[:, 1].min()), float(path[:, 1].max())),
                          0.2 + 0.8 * count * quality, debug, path, fit_ok)

    def _path(self, chain: list[Blob], s: float, W: int, H: int) -> np.ndarray:
        """The line through the dashes, near to far, in original pixels. It starts at the near end
        of the first dash and continues a little toward the car (never outside the image)."""
        first, last = chain[0], chain[-1]
        near = np.array([first.cx, first.cy]) - first.dir * first.length / 2
        pts = [near] + [np.array([b.cx, b.cy]) for b in chain] + [np.array([last.cx, last.cy])]
        step = pts[1] - pts[0] if first.elong >= self.p.dir_elongation else pts[2] - pts[1]
        if step[1] < -0.5 * abs(step[0]):  # the line comes toward the car: extend it down
            down = min(self.p.extend_below * H / s, (H - 1) / s - near[1])
            if down > 0:
                pts.insert(0, near - step * down / abs(step[1]))
        pts = np.array(pts[:-1]) * s
        pts[:, 0] = np.clip(pts[:, 0], 0, W - 1)
        pts[:, 1] = np.clip(pts[:, 1], 0, H - 1)
        return pts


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
