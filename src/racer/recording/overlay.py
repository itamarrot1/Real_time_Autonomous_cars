"""Draws the lane center and the commands on a frame (FR-REC-5, FR-REC-6)."""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from racer.types import BevLane, Command, LaneEstimate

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
        if lane.path is not None:  # v3.7: the line through the dashes, also in turns
            pts = lane.path.astype(np.int32)
        cv2.polylines(out, [pts], False, YELLOW, thick * 2, cv2.LINE_AA)

    if level == "detailed":
        r = max(3, w // 200)
        status = lane.row_status if lane.row_status is not None else np.ones(len(lane.rows), np.int8)
        for y, xl, xr, sl, sr, st in zip(lane.rows, lane.left, lane.right, lane.left_seen, lane.right_seen, status):
            if st == 3:
                continue
            if st == 2:  # v2: the reliable range ends at this row
                for x in (xl, xr):
                    if not np.isnan(x):
                        cv2.drawMarker(out, (int(x), int(y)), RED, cv2.MARKER_TILTED_CROSS, r * 4, thick)
                cv2.line(out, (0, int(y)), (w // 30, int(y)), RED, thick)
                continue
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


ORANGE = (0, 165, 255)


def _text_block(out: np.ndarray, lines: list[str]) -> None:
    w = out.shape[1]
    scale = w / 1000
    for i, text in enumerate(lines):
        org = (int(20 * scale), int((45 + i * 40) * scale))
        cv2.putText(out, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0 * scale, (0, 0, 0), int(5 * scale) + 1, cv2.LINE_AA)
        cv2.putText(out, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0 * scale, GREEN, int(2 * scale) + 1, cv2.LINE_AA)


def draw_overlay_bev(
    image: np.ndarray,
    lane: BevLane,
    cmd: Command,
    level: str = "basic",
    target_bev: Optional[np.ndarray] = None,
    target_img: Optional[np.ndarray] = None,
    fps: Optional[float] = None,
) -> np.ndarray:
    """v1 overlay: lines found in the top view, drawn back on the camera image."""
    out = image.copy()
    h, w = out.shape[:2]
    thick = max(2, w // 250)

    if level == "detailed":
        for pts, color in ((lane.left_img, MAGENTA), (lane.right_img, CYAN)):
            if len(pts) >= 2:
                cv2.polylines(out, [pts.astype(np.int32)], False, color, thick, cv2.LINE_AA)
    if len(lane.center_img) >= 2:  # required: lane center in yellow
        cv2.polylines(out, [lane.center_img.astype(np.int32)], False, YELLOW, thick * 2, cv2.LINE_AA)
    if level == "detailed" and target_img is not None:
        cv2.circle(out, tuple(int(v) for v in target_img), max(6, w // 80), RED, thick, cv2.LINE_AA)

    if level == "detailed" and lane.debug_bev is not None:
        top = lane.debug_bev.copy()
        for t in lane.tracks:  # every line found: green = solid, orange = dashed
            ys = np.linspace(t.y_range[0], t.y_range[1], 20)
            pts = np.stack([np.polyval(t.fit, ys), ys], axis=1).astype(np.int32)
            cv2.polylines(top, [pts], False, ORANGE if t.dashed else GREEN, 1, cv2.LINE_AA)
        for t, color in ((lane.left_bev, MAGENTA), (lane.right_bev, CYAN)):
            if t is not None:
                ys = np.linspace(t.y_range[0], lane.car_bev[1], 20)
                pts = np.stack([np.polyval(t.fit, ys), ys], axis=1).astype(np.int32)
                cv2.polylines(top, [pts], False, color, 2, cv2.LINE_AA)
        if len(lane.center_bev) >= 2:
            cv2.polylines(top, [lane.center_bev.astype(np.int32)], False, YELLOW, 2, cv2.LINE_AA)
        if target_bev is not None:
            cv2.circle(top, tuple(int(v) for v in target_bev), 5, RED, 2, cv2.LINE_AA)
        cv2.circle(top, tuple(int(v) for v in lane.car_bev), 5, WHITE, -1)
        inset_w = w // 3
        inset_h = int(top.shape[0] * inset_w / top.shape[1])
        inset = cv2.resize(top, (inset_w, inset_h), interpolation=cv2.INTER_AREA)
        cv2.rectangle(inset, (0, 0), (inset_w - 1, inset_h - 1), WHITE, 1)
        out[h - inset_h:h, w - inset_w:w] = inset

    lines = [f"Wheel: {cmd.wheel:.0f}%", f"Speed: {cmd.speed:.0f}%"]
    if level == "detailed":
        lines.append(f"Conf: {lane.confidence:.2f}")
        if fps is not None:
            lines.append(f"Proc FPS: {fps:.0f}")
    _text_block(out, lines)
    return out
