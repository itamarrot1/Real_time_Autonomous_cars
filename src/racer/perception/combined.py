"""Combined detector: the dashed center line first, the v0.1 lane region as a fallback.

Why (from the hand-labeled benchmark, tools/score.py):
  - The dash detector is very precise when it finds a chain of dashes (error < 1% of the
    image width), but it finds one in only about a third of the frames.
  - The v0.1 detector always draws a line, but it is often off.
So: when there is a chain of dashes, trust it; otherwise use v0.1.

Both detectors run on EVERY frame, so the fallback keeps its memory up to date and is
ready the moment the dashes are lost.
"""
from __future__ import annotations

from dataclasses import replace
from typing import Optional

import numpy as np

from racer.perception.basic import BasicLaneDetector
from racer.perception.dashes import DashDetector
from racer.types import LaneEstimate


class CombinedDetector:
    def __init__(self, dashes: Optional[DashDetector] = None, fallback=None):
        self.dashes = dashes or DashDetector()
        self.fallback = fallback or BasicLaneDetector()
        self.last_source = ""  # "dashes" or "fallback", for the overlay and debugging

    def detect(self, image: np.ndarray) -> LaneEstimate:
        """Always returns a LaneEstimate, so the controller and overlay work unchanged.
        When dashes are found, only the yellow center line comes from them; the boundary
        dots shown in the detailed overlay still come from the fallback."""
        fb = self.fallback.detect(image)
        d = self.dashes.detect(image)
        if d.fit is not None:
            self.last_source = "dashes"
            return replace(fb, center_fit=d.fit, fit_y_range=d.y_range, confidence=d.confidence)
        self.last_source = "fallback"
        return fb
