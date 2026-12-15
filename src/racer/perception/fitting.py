"""Restrained center-line fit x = f(y), shared by BasicLaneDetector and DashDetector.

With a low, flat camera a free parabola easily turns a few noisy points into an arc that
runs sideways out of the track. So:
  1. Robust: fit a straight line, drop points far from it (a few bad rows at the top or
     bottom must not pull the line out), refit.
  2. Straight by default. A parabola only when there are enough points, the straight line
     is clearly not good enough in absolute terms (not just noise), and the parabola is
     clearly better.
  3. Bend limit: the parabola may deviate from the straight chord between its two ends by
     at most `max_bend` of the image width. A larger bend is scaled down to that limit
     (the quadratic coefficient is clamped) and the line part is refitted.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class CurveFitParams:
    quad_min_points: int = 6  # fewer points -> always a straight line
    quad_evidence: float = 0.4  # parabola only if its weighted squared error < this * the line's
    quad_min_rms: float = 0.01  # ... and the line's RMS error > this fraction of the width (else it is noise)
    max_bend: float = 0.10  # max deviation of the curve from its chord, as a fraction of the width
    outlier_k: float = 3.0  # points farther than this many robust std devs from the line are dropped
    outlier_min: float = 0.01  # ... but never closer than this fraction of the width


def fit_center_line(ys: np.ndarray, xs: np.ndarray, weights: np.ndarray, width: float,
                    p: CurveFitParams) -> tuple[np.ndarray, np.ndarray]:
    """Returns (fit, kept): fit = [a, b, c] for x = a*y^2 + b*y + c (a = 0 for a straight
    line), kept = bool mask of the points that were used (outliers removed)."""
    ys = np.asarray(ys, float)
    xs = np.asarray(xs, float)
    w = np.asarray(weights, float).copy()
    kept = np.ones(len(ys), bool)

    line = np.polyfit(ys, xs, 1, w=w)
    if len(ys) >= 4:
        r = xs - np.polyval(line, ys)
        mad = np.median(np.abs(r - np.median(r))) * 1.4826
        out = np.abs(r) > max(p.outlier_k * mad, p.outlier_min * width)
        if out.any() and (~out).sum() >= max(3, len(ys) // 2):
            kept = ~out
            line = np.polyfit(ys[kept], xs[kept], 1, w=w[kept])
    ys, xs, w = ys[kept], xs[kept], w[kept]
    fit = np.concatenate([[0.0], line])

    if len(ys) >= p.quad_min_points:
        r_line = xs - np.polyval(line, ys)
        sse_line = float(np.sum((w * r_line) ** 2))  # np.polyfit minimizes sum((w*r)^2)
        rms_line = float(np.sqrt(np.mean(r_line ** 2)))
        curve = np.polyfit(ys, xs, 2, w=w)
        sse_curve = float(np.sum((w * (xs - np.polyval(curve, ys))) ** 2))
        if rms_line > p.quad_min_rms * width and sse_curve < p.quad_evidence * sse_line:
            fit = _limit_bend(curve, ys, xs, w, width, p.max_bend)
    return fit, kept


def _limit_bend(curve: np.ndarray, ys: np.ndarray, xs: np.ndarray, w: np.ndarray,
                width: float, max_bend: float) -> np.ndarray:
    """Clamp the quadratic coefficient so the curve deviates from its chord over [min y, max y]
    by at most max_bend * width (for a parabola that deviation is |a| * span^2 / 4)."""
    a = float(curve[0])
    span = float(ys.max() - ys.min())
    if span <= 0:
        return np.concatenate([[0.0], np.polyfit(ys, xs, 1, w=w)])
    a_max = 4.0 * max_bend * width / span ** 2
    if abs(a) <= a_max:
        return curve
    a = np.sign(a) * a_max
    b, c = np.polyfit(ys, xs - a * ys ** 2, 1, w=w)  # refit the line part with a fixed
    return np.array([a, b, c])
