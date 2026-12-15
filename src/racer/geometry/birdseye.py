"""Bird's-eye view: turns the camera image into a top view of the floor (FR-PRE-2, FR-PRE-4).

Units: everything in the top view is measured in LANE WIDTHS (LW), because there is
no real-world measurement yet. 1 LW = the distance between the two boundary lines
that were clicked during calibration. When the real track is measured, one number
(cm per LW) converts everything to centimeters.

Top-view image layout:
  - the car (the bottom-center of the camera image) sits at the bottom-center,
  - x grows to the right, y grows DOWN (image convention), so "forward" = up,
  - px_per_lw pixels per lane width.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass
class CameraProfile:
    """Car profile fields used by v1 (SRS 3.6). Created by tools/calibrate_birdseye.py."""

    image_size: tuple[int, int]  # (width, height) of the camera image
    ground_points: np.ndarray  # 4x2: near-left, near-right, far-right, far-left (on the boundaries)
    rect_length_lw: float  # forward length of those 4 points, in lane widths
    max_curvature_lw: float  # sharpest turn of the car (1 / turning radius), per lane width
    name: str = ""

    @staticmethod
    def load(path: str | Path) -> "CameraProfile":
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        return CameraProfile(
            image_size=tuple(d["image_size"]),
            ground_points=np.float32(d["ground_points"]),
            rect_length_lw=float(d["rect_length_lw"]),
            max_curvature_lw=float(d.get("max_curvature_lw", 1.5)),
            name=d.get("name", Path(path).stem),
        )


class BirdsEye:
    def __init__(self, profile: CameraProfile, px_per_lw: int = 100,
                 width_lw: float = 4.0, range_lw: float = 3.0):
        self.profile = profile
        self.ppl = px_per_lw
        self.width = int(width_lw * px_per_lw)
        self.height = int(range_lw * px_per_lw)
        W, H = profile.image_size

        # 1) image -> ground coordinates in LW (x right, y forward), near-left point = (0, 0).
        L = profile.rect_length_lw
        to_ground = cv2.getPerspectiveTransform(
            profile.ground_points, np.float32([[0, 0], [1, 0], [1, L], [0, L]])
        )
        # 2) Where the car is on the ground: the bottom-center of the camera image.
        car = cv2.perspectiveTransform(np.float32([[[W / 2, H - 1]]]), to_ground)[0, 0]
        # 3) ground (LW) -> top-view pixels, car at the bottom-center.
        to_pixels = np.float64([
            [self.ppl, 0, self.width / 2 - self.ppl * car[0]],
            [0, -self.ppl, self.height - 1 + self.ppl * car[1]],
            [0, 0, 1],
        ])
        self.H = to_pixels @ to_ground  # image -> top view
        self.H_inv = np.linalg.inv(self.H)  # top view -> image
        self.car = np.float32([self.width / 2, self.height - 1])  # car position in the top view

        # Precompute the per-pixel lookup once; each frame is then one remap (FR-PRE-4).
        self._map_x, self._map_y = self._build_maps(W, H)
        ones = np.full((H, W), 255, np.uint8)
        self.valid = cv2.remap(ones, self._map_x, self._map_y, cv2.INTER_NEAREST,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def _build_maps(self, W: int, H: int) -> tuple[np.ndarray, np.ndarray]:
        xs, ys = np.meshgrid(np.arange(self.width, dtype=np.float64), np.arange(self.height, dtype=np.float64))
        pts = np.stack([xs.ravel(), ys.ravel(), np.ones(xs.size)])
        src = self.H_inv @ pts
        w = src[2]
        # Ground points beyond the horizon have the opposite sign of w: they would
        # "fold back" into the image as ghosts, so they are marked invalid.
        w_car = (self.H_inv @ np.array([self.car[0], self.car[1] - 1, 1.0]))[2]
        ahead = np.sign(w) == np.sign(w_car)
        with np.errstate(divide="ignore", invalid="ignore"):
            map_x = (src[0] / w).reshape(self.height, self.width).astype(np.float32)
            map_y = (src[1] / w).reshape(self.height, self.width).astype(np.float32)
        bad = ~ahead.reshape(self.height, self.width) | ~np.isfinite(map_x) | ~np.isfinite(map_y)
        bad |= (map_y < 0) | (map_y > H - 1) | (map_x < 0) | (map_x > W - 1)
        map_x[bad], map_y[bad] = -1, -1
        return map_x, map_y

    def warp(self, image: np.ndarray) -> np.ndarray:
        return cv2.remap(image, self._map_x, self._map_y, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def to_image(self, pts_bev: np.ndarray) -> np.ndarray:
        """Top-view points (N,2) -> camera-image points (N,2)."""
        if len(pts_bev) == 0:
            return np.zeros((0, 2), np.float32)
        return cv2.perspectiveTransform(np.float32(pts_bev).reshape(-1, 1, 2), self.H_inv).reshape(-1, 2)
