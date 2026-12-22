"""Data contracts passed between modules (SRS 3.3).

v0 note: geometry is still in image pixels of the original frame.
Metric car-frame coordinates (SRS 3.4) arrive with camera calibration in v1.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class Frame:
    image: np.ndarray  # BGR image, original resolution
    index: int  # frame index in the source, starting at 0
    timestamp: float  # seconds since the start of the source
    fps: float  # original frame rate of the source


def path_x_at_rows(path: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """x of a line given as points (near to far) at the given image rows; NaN outside it."""
    order = np.argsort(path[:, 1], kind="stable")
    return np.interp(ys, path[order, 1], path[order, 0], left=np.nan, right=np.nan)


@dataclass
class LaneEstimate:
    """Lane found in one frame. All x/y values are original-frame pixels."""

    rows: np.ndarray  # y of each scan row (bottom to top)
    left: np.ndarray  # x of the left boundary per row (NaN = not found)
    right: np.ndarray  # x of the right boundary per row (NaN = not found)
    left_seen: np.ndarray  # bool: left boundary actually seen (not estimated)
    right_seen: np.ndarray  # bool: right boundary actually seen
    center: np.ndarray  # x of the lane center per row (NaN = not found)
    center_fit: Optional[np.ndarray]  # polynomial x = f(y), or None
    fit_y_range: tuple[float, float]  # y range where the fit is valid (top, bottom)
    confidence: float  # 0..1
    debug_mask: Optional[np.ndarray] = None  # drivable-area mask at work resolution
    row_status: Optional[np.ndarray] = None  # v2: per row 0 skipped, 1 trusted, 2 rejected, 3 beyond
    path: Optional[np.ndarray] = None  # v3.7: (N,2) center line points, near to far; when set, it is THE yellow line

    def center_x_at(self, y: float) -> Optional[float]:
        if self.center_fit is None:
            return None
        return float(np.polyval(self.center_fit, y))

    def center_x_at_rows(self, ys: np.ndarray) -> np.ndarray:
        """x of the yellow line at the given image rows; NaN where it is not drawn."""
        if self.path is not None:
            return path_x_at_rows(self.path, ys)
        if self.center_fit is None:
            return np.full(len(ys), np.nan)
        xs = np.polyval(self.center_fit, ys)
        top, bottom = self.fit_y_range
        return np.where((ys < top) | (ys > bottom), np.nan, xs)

    def both_seen_fraction(self) -> float:
        return float((self.left_seen & self.right_seen).mean())


@dataclass
class LineTrack:
    """One line followed in the top view (v1)."""

    points: np.ndarray  # (N,2) top-view pixels of the line, bottom to top
    fit: Optional[np.ndarray]  # x = f(y) in top-view pixels, or None
    y_range: tuple[float, float]  # (top, bottom) where the fit is supported by data
    coverage: float  # fraction of rows along the line that have line pixels (solid ~1, dashed ~0.5)
    dashed: bool


@dataclass
class BevLane:
    """Lane found in one frame by the v1 top-view detector.

    Top-view units: pixels, px_per_lw pixels per lane width. Image units: original-frame pixels.
    """

    center_bev: np.ndarray  # (N,2) center line, bottom to top (empty = not found)
    left_bev: Optional[LineTrack]
    right_bev: Optional[LineTrack]
    center_img: np.ndarray  # (N,2) center line projected into the camera image
    left_img: np.ndarray  # (N,2) left boundary in the camera image (may be empty)
    right_img: np.ndarray  # (N,2)
    confidence: float  # 0..1
    lane_width_lw: float  # current lane width estimate, in lane widths of the calibration track
    car_bev: np.ndarray  # (2,) car position in the top view
    px_per_lw: int
    tracks: list  # all LineTracks found (for the debug view)
    debug_bev: Optional[np.ndarray] = None  # top-view image with detected line pixels

    def center_x_at_rows(self, ys: np.ndarray) -> np.ndarray:
        """x of the yellow line (camera image) at the given image rows; NaN where not drawn."""
        return _polyline_x_at(self.center_img, ys)

    def both_seen_fraction(self) -> float:
        return float(self.left_bev is not None and self.right_bev is not None)


def _polyline_x_at(pts: np.ndarray, ys: np.ndarray) -> np.ndarray:
    out = np.full(len(ys), np.nan)
    if len(pts) < 2:
        return out
    for i, y in enumerate(ys):
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            if (y0 - y) * (y1 - y) <= 0 and y0 != y1:
                out[i] = x0 + (x1 - x0) * (y - y0) / (y1 - y0)
                break
    return out


@dataclass
class Command:
    wheel: float  # 0..100, 50 = straight, <50 left, >50 right
    speed: float  # 0..100 of max forward speed
