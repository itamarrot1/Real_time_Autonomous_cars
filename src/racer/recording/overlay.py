"""Draws the lane center and the commands on a frame (FR-REC-5, FR-REC-6)."""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from racer.types import Command, LaneEstimate

YELLOW = (0, 255, 255)
GREEN = (0, 220, 0)
MAGENTA = (255, 0, 255)
CYAN = (255, 255, 0)
RED = (0, 0, 255)
WHITE = (255, 255, 255)


def draw_overlay(
    image: np.ndarray,
    lane: LaneEstimate,
    cmd: Command,
    level: str = "basic",
    lookahead_y: Optional[float] = None,
    fps: Optional[float] = None,
) -> np.ndarray:
    out = image.copy()
    h, w = out.shape[:2]
    thick = max(2, w // 250)

    # Center line (required: yellow).
    if lane.center_fit is not None:
        y_top, y_bot = lane.fit_y_range
        ys = np.linspace(y_top, y_bot, 40)
        xs = np.polyval(lane.center_fit, ys)
        pts = np.stack([xs, ys], axis=1).astype(np.int32)
        cv2.polylines(out, [pts], False, YELLOW, thick * 2, cv2.LINE_AA)

    if level == "detailed":
        r = max(3, w // 200)
        for y, xl, xr, sl, sr in zip(lane.rows, lane.left, lane.right, lane.left_seen, lane.right_seen):
            if not np.isnan(xl):
                cv2.circle(out, (int(xl), int(y)), r, MAGENTA, -1 if sl else 1, cv2.LINE_AA)
            if not np.isnan(xr):
                cv2.circle(out, (int(xr), int(y)), r, CYAN, -1 if sr else 1, cv2.LINE_AA)
        if lookahead_y is not None:
            x = lane.center_x_at(lookahead_y)
            if x is not None:
                cv2.circle(out, (int(x), int(lookahead_y)), r * 3, RED, thick, cv2.LINE_AA)
        if lane.debug_mask is not None:
            inset_w = w // 4
            inset_h = int(lane.debug_mask.shape[0] * inset_w / lane.debug_mask.shape[1])
            inset = cv2.resize(lane.debug_mask, (inset_w, inset_h), interpolation=cv2.INTER_NEAREST)
            out[h - inset_h:h, w - inset_w:w] = cv2.cvtColor(inset, cv2.COLOR_GRAY2BGR)

    # Commands (required), in the style of the assignment example.
    scale = w / 1000
    lines = [f"Wheel: {cmd.wheel:.0f}%", f"Speed: {cmd.speed:.0f}%"]
    if level == "detailed":
        lines.append(f"Conf: {lane.confidence:.2f}")
        if fps is not None:
            lines.append(f"Proc FPS: {fps:.0f}")
    for i, text in enumerate(lines):
        org = (int(20 * scale), int((45 + i * 40) * scale))
        cv2.putText(out, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0 * scale, (0, 0, 0), int(5 * scale) + 1, cv2.LINE_AA)
        cv2.putText(out, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0 * scale, GREEN, int(2 * scale) + 1, cv2.LINE_AA)
    return out
