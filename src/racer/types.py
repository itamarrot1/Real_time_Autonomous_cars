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

    def center_x_at(self, y: float) -> Optional[float]:
        if self.center_fit is None:
            return None
        return float(np.polyval(self.center_fit, y))


@dataclass
class Command:
    wheel: float  # 0..100, 50 = straight, <50 left, >50 right
    speed: float  # 0..100 of max forward speed
