"""FPV camera of the simulated car (FR-SIM-1, FR-SIM-2, FR-SIM-10).

The floor is flat, and the camera is fixed on the car. So for every image pixel, the point
where its ray hits the floor - in the car's own frame - never changes. It is computed once;
each frame only moves those points with the car's pose and looks them up in the track
texture (one cv2.remap). Rays that miss the floor, or hit it far away, see the room
(a panorama around the car).

Lens: equidistant fisheye (r = f * angle), like a wide FPV camera.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from racer.sim.track import Track


@dataclass
class CameraParams:
    width: int = 848
    height: int = 478
    hfov_deg: float = 155.0  # horizontal field of view (fisheye); matched by eye to data/videos/5.mp4
    height_m: float = 0.11  # camera height above the floor
    pitch_deg: float = -4.0  # tilt down (+) or up (-)
    cx_frac: float = 0.5  # optical center, fraction of width / height
    cy_frac: float = 0.5
    max_floor_m: float = 6.0  # floor farther than this is drawn as the room
    blur: float = 1.0  # Gaussian blur sigma, px (0 = off)
    noise: float = 3.0  # image noise, gray levels (0 = off)
    vignette: float = 0.35  # darkening toward the corners (0 = off)
    seed: int = 0


class Camera:
    def __init__(self, params: CameraParams | None = None):
        self.p = params or CameraParams()
        self._rng = np.random.default_rng(self.p.seed)
        self._precompute()
        self._pano = _room_panorama(np.random.default_rng(self.p.seed + 7))

    def _precompute(self) -> None:
        p = self.p
        w, h = p.width, p.height
        f = (w / 2) / np.radians(p.hfov_deg / 2)
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        du, dv = u - p.cx_frac * w, v - p.cy_frac * h
        r = np.hypot(du, dv)
        ang = r / f  # angle from the optical axis
        phi = np.arctan2(dv, du)
        # Ray in camera axes: x right, y down, z forward.
        x = np.sin(ang) * np.cos(phi)
        y = np.sin(ang) * np.sin(phi)
        z = np.cos(ang)
        # Pitch: rotate about x so the optical axis looks down by pitch_deg.
        t = np.radians(p.pitch_deg)
        down = y * np.cos(t) + z * np.sin(t)
        fwd = -y * np.sin(t) + z * np.cos(t)
        right = x
        hit = down > 1e-6
        dist = np.where(hit, p.height_m / np.maximum(down, 1e-6), 0.0)
        g_fwd, g_right = fwd * dist, right * dist
        ground = hit & (np.hypot(g_fwd, g_right) < p.max_floor_m) & (g_fwd > 0)
        self._g_fwd = np.where(ground, g_fwd, 0).astype(np.float32)
        self._g_right = np.where(ground, g_right, 0).astype(np.float32)
        self._ground = ground
        # Room: azimuth (relative to the car's heading) and elevation of every ray, as panorama
        # pixels. Turning the car only shifts the panorama x (wrapped), so this is fixed too.
        self._pano_w, pano_h = 2048, 640
        self._room_x = (np.arctan2(right, fwd) / (2 * np.pi) * self._pano_w).astype(np.float32)
        el = np.arctan2(-down, np.hypot(fwd, right))
        self._room_y = ((_PANO_TOP - el) / (_PANO_TOP - _PANO_BOTTOM) * (pano_h - 1)).astype(np.float32)
        self._mask = ground.astype(np.uint8) * 255
        rr = r / (np.hypot(w, h) / 2)
        vig = np.clip(255 * (1 - p.vignette * rr ** 2), 0, 255).astype(np.uint8)
        self._vignette = cv2.merge([vig, vig, vig])
        # A few noise images, reused at random (drawing fresh noise every frame is slow).
        self._noise = []
        for _ in range(6 if p.noise > 0 else 0):
            n = self._rng.normal(0, p.noise, (h, w)).astype(np.float32)
            pos = np.clip(n, 0, 255).astype(np.uint8)
            neg = np.clip(-n, 0, 255).astype(np.uint8)
            self._noise.append((cv2.merge([pos] * 3), cv2.merge([neg] * 3)))

    def render(self, track: Track, x: float, y: float, yaw: float) -> np.ndarray:
        """BGR image seen from car pose (x, y, yaw) in world meters / radians."""
        p = self.p
        ppm, origin = track.world_to_texture()
        c, s = float(np.cos(yaw)), float(np.sin(yaw))
        # Car frame -> world: forward = (c, s), right = (-s, c) (world y points down); then
        # world -> texture pixels, all in one affine step per axis.
        mx = self._g_fwd * (c * ppm) - self._g_right * (s * ppm) + float((x - origin[0]) * ppm)
        my = self._g_fwd * (s * ppm) + self._g_right * (c * ppm) + float((y - origin[1]) * ppm)
        floor = cv2.remap(track.texture, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        shift = float((yaw % (2 * np.pi)) / (2 * np.pi) * self._pano_w)
        img = cv2.remap(self._pano, self._room_x + shift, self._room_y, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_WRAP)
        cv2.copyTo(floor, self._mask, img)
        img = cv2.multiply(img, self._vignette, scale=1 / 255)
        if self._noise:
            pos, neg = self._noise[int(self._rng.integers(len(self._noise)))]
            img = cv2.subtract(cv2.add(img, pos), neg)
        if p.blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), p.blur)
        return img


_PANO_TOP = np.radians(70.0)  # elevation at the panorama's first row
_PANO_BOTTOM = np.radians(-20.0)  # ... and at its last row


def _room_panorama(rng: np.random.Generator, w: int = 2048, h: int = 640) -> np.ndarray:
    """A plain room around the track: light walls, a darker band of furniture and people
    near the floor, some doors/panels, and the floor color below the horizon."""
    pano = np.empty((h, w, 3), np.float32)
    rows = np.linspace(_PANO_TOP, _PANO_BOTTOM, h)
    horizon = int(np.argmin(np.abs(rows)))
    pano[:] = (200, 205, 208)  # wall
    pano[:int(h * 0.12)] = (225, 228, 230)  # ceiling lights area
    # Furniture / people band just above the floor.
    band_top = horizon - int(h * 0.12)
    for _ in range(40):
        x0 = int(rng.integers(0, w))
        bw = int(rng.integers(20, 160))
        bh = int(rng.integers(10, int(h * 0.12)))
        shade = rng.uniform(40, 150)
        pano[horizon - bh:horizon, x0:x0 + bw] = (shade, shade * rng.uniform(0.9, 1.1), shade * rng.uniform(0.9, 1.2))
    # Wooden panels / doors.
    for _ in range(4):
        x0 = int(rng.integers(0, w))
        pano[band_top - int(h * 0.2):horizon, x0:x0 + int(rng.integers(30, 90))] = (130, 160, 185)
    pano[horizon:] = (95, 110, 125)  # floor seen beyond the floor range
    pano += rng.normal(0, 3, (h, w))[:, :, None].astype(np.float32)
    return np.clip(pano, 0, 255).astype(np.uint8)
