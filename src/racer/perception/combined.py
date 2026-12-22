"""Combined detector: the dashed center line first, the v0.1 lane region as a fallback.

Why (from the hand-labeled benchmark, tools/score.py):
  - The dash detector is very precise when it finds a chain of dashes (error < 1% of the
    image width), but it finds one in only about a third of the frames.
  - The v0.1 detector always draws a line, but it is often off.
So: when there is a trustworthy chain of dashes, use it; otherwise use v0.1.

v3.1 - no more jumpy one-frame switches between the two sources:
  1. Continuity: a dash line is compared with the line shown in the previous frame
     (mean sideways distance over the lower part of the image, where both lines exist).
     A dash line made of fewer than `min_dashes` dashes is only plausible when it
     continues the previous line, or the dash line of the previous frame.
  2. Hysteresis: switching TO the dashes needs `enter_frames` frames in a row with a
     plausible dash line that is stable (each continues the one before). While on the
     dashes, a missing or jumping dash line first HOLDS the last dash line (confidence
     decays) and the source is released only after `exit_frames` such frames in a row.
     A dash line that jumps away from the shown line is adopted only once it has been
     stable for `enter_frames` frames (a real change, not a one-frame outlier).
  3. Sync: when the dash line is shown, it is copied into the fallback's memory
     (BasicLaneDetector.sync_center), so the fallback continues from the right place
     when the dashes are lost, instead of from an old line.

Both detectors run on EVERY frame, so the fallback keeps its surface model up to date.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Optional

import numpy as np

from racer.perception.basic import BasicLaneDetector
from racer.perception.dashes import DashDetector, DashResult
from racer.types import LaneEstimate


@dataclass
class CombinedParams:
    # --- continuity ---
    max_jump: float = 0.08  # mean sideways distance allowed between consecutive lines (fraction of width)
    check_rows: tuple[float, float] = (0.6, 0.97)  # image rows compared (fractions of height): the lower part
    min_check_rows: int = 3  # fewer common rows than this = continuity cannot be verified (counts as not continuous)
    min_dashes: int = 3  # fewer dashes are trusted only when the line continues a previous one
    # --- hysteresis ---
    enter_frames: int = 3  # stable plausible dash frames in a row needed to switch to the dashes
    exit_frames: int = 3  # frames in a row without a usable dash line before switching back to the fallback
    hold_decay: float = 0.7  # confidence multiplier per frame while holding the last dash line
    # --- sync ---
    sync_fallback: bool = True  # copy the shown dash line into the fallback's memory


class CombinedDetector:
    def __init__(self, dashes: Optional[DashDetector] = None, fallback: Optional[BasicLaneDetector] = None,
                 params: Optional[CombinedParams] = None):
        self.dashes = dashes or DashDetector()
        self.fallback = fallback or BasicLaneDetector()
        self.p = params or CombinedParams()
        self.last_source = ""  # "dashes", "dashes-hold" or "fallback", for the overlay and debugging
        self._on_dashes = False
        self._prev_out: Optional[LaneEstimate] = None  # line shown in the previous frame
        self._prev_dash: Optional[DashResult] = None  # dash line found in the previous frame (shown or not)
        self._streak = 0  # stable plausible dash frames in a row
        self._miss = 0  # frames in a row without a usable dash line, while on the dashes

    def _jump(self, a, b, shape) -> Optional[float]:
        """Mean sideways distance between two lines over the check rows, as a fraction of the
        width. None when they do not share enough rows to compare."""
        if a is None or b is None:
            return None
        H, W = shape[:2]
        if a.path is not None and b.path is not None:
            # v3.7: distance between the two lines in any direction (in a turn a line runs almost
            # sideways and crosses only a few rows). The shorter line decides, so a longer view is no jump.
            return min(_path_distance(a.path, b.path), _path_distance(b.path, a.path)) / W
        ys = np.linspace(self.p.check_rows[0] * H, self.p.check_rows[1] * H, 12)
        dx = a.center_x_at_rows(ys) - b.center_x_at_rows(ys)
        both = ~np.isnan(dx)
        if both.sum() < self.p.min_check_rows:
            return None
        return float(np.mean(np.abs(dx[both]))) / W

    def _continues(self, a, b, shape) -> bool:
        j = self._jump(a, b, shape)
        return j is not None and j <= self.p.max_jump

    def detect(self, image: np.ndarray) -> LaneEstimate:
        """Always returns a LaneEstimate, so the controller and overlay work unchanged.
        When the dash line is shown, only the yellow center line comes from it; the boundary
        dots shown in the detailed overlay still come from the fallback."""
        p = self.p
        shape = image.shape
        fb = self.fallback.detect(image)
        d = self.dashes.detect(image)
        cand = d if d.fit is not None else None

        cont_out = self._continues(cand, self._prev_out, shape)  # continues the shown line
        cont_dash = self._continues(cand, self._prev_dash, shape)  # continues last frame's dash line
        plausible = cand is not None and (len(cand.chain) >= p.min_dashes or cont_out or cont_dash)
        if plausible:
            self._streak = self._streak + 1 if cont_dash else 1
        else:
            self._streak = 0
        self._prev_dash = cand
        stable = self._streak >= p.enter_frames

        if self._on_dashes:
            if plausible and (cont_out or stable):
                out, self.last_source, self._miss = self._dash_lane(fb, cand), "dashes", 0
            else:
                self._miss += 1
                if self._miss >= p.exit_frames or self._prev_out is None:
                    self._on_dashes = False
                    out, self.last_source = fb, "fallback"
                else:  # hold the last dash line for a few frames
                    held = self._prev_out
                    out = replace(fb, center_fit=held.center_fit, fit_y_range=held.fit_y_range, path=held.path,
                                  confidence=held.confidence * p.hold_decay)
                    self.last_source = "dashes-hold"
        elif plausible and stable:
            self._on_dashes, self._miss = True, 0
            out, self.last_source = self._dash_lane(fb, cand), "dashes"
        else:
            out, self.last_source = fb, "fallback"

        if self.last_source == "dashes" and p.sync_fallback and cand.fit_ok:
            self.fallback.sync_center(out.center_fit, out.fit_y_range, shape)
        self._prev_out = out
        return out

    @staticmethod
    def _dash_lane(fb: LaneEstimate, d: DashResult) -> LaneEstimate:
        return replace(fb, center_fit=d.fit, fit_y_range=d.y_range, confidence=d.confidence, path=d.path)


def _path_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Mean distance from line a to the nearest point of line b (both (N,2) points), in pixels."""
    pa = np.concatenate([np.linspace(p, q, 5) for p, q in zip(a[:-1], a[1:])])
    p0, d = b[:-1], np.diff(b, axis=0)
    t = np.clip(((pa[:, None] - p0) * d).sum(-1) / np.maximum((d * d).sum(-1), 1e-9), 0, 1)
    return float(np.linalg.norm(pa[:, None] - (p0 + t[..., None] * d), axis=-1).min(axis=1).mean())
