"""Closed-loop driving in the simulator, shared by tools/sim_drive.py and tools/sim_bench.py.

Every frame: the simulator renders the FPV image -> the detector finds the lane -> the
controller computes Wheel/Speed -> the command goes back to the simulated car.
Lock-step: simulated time advances 1/fps per frame, however long the processing takes.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Optional

import cv2
import numpy as np

from racer.control.simple import SimpleController, SimpleControllerParams
from racer.perception.combined import CombinedDetector
from racer.sim.simulator import Simulator, Truth
from racer.types import Command, LaneEstimate

# Controller gains for the closed loop (they depend on the simulated car's max steering
# angle, latency and speed, which are still estimates; retune on the real car).
# v3.5: steer only toward the look-ahead point, with a stronger gain. In the fisheye image
# the sideways offset of that point is roughly the angle to it, so this works like Pure
# Pursuit. The "heading" term (slope of the yellow line) was dropped: by perspective, a
# center line left of the car looks tilted to the right, so that term often steered the
# wrong way. Sweep on 9 hard tracks x 30 s: 0.6/0.3 -> 44% clean, 1.6/0 -> 100% clean.
# Speed 60 -> 50: on track 14, max distance from the center 18 -> 15 cm, lap +3 s.
CLOSED_LOOP_GAINS = {"k_offset": 1.6, "k_heading": 0.0, "speed_max": 50.0}

LEFT_TRACK_M = 1.0  # farther than this from the center line: the run is over


def make_controller(**overrides) -> SimpleController:
    return SimpleController(SimpleControllerParams(**{**CLOSED_LOOP_GAINS, **overrides}))


@dataclass
class DriveResult:
    seconds: float
    track_length_m: float
    laps: int
    lap_times_s: list[float]
    clean_laps: list[bool]  # per completed lap: no out-of-lane event during it
    out_of_lane_events: int
    out_of_lane_time_s: float
    first_out_s: Optional[float]
    left_track: bool  # stopped early: the car got far off the track
    progress_m: float
    offset_mean_m: float
    offset_max_m: float
    proc_mean_ms: float
    proc_p99_ms: float
    extra: dict = field(default_factory=dict)

    @property
    def first_lap_clean(self) -> bool:
        """At least one lap completed, and no out-of-lane event before it (NFR-ROB-1)."""
        return self.laps >= 1 and self.clean_laps[0]

    @property
    def clean_streak(self) -> int:
        """Longest run of consecutive clean laps (gate b: 3 in a row)."""
        best = cur = 0
        for c in self.clean_laps:
            cur = cur + 1 if c else 0
            best = max(best, cur)
        return best


# on_frame(index, image, lane, cmd, truth, proc_seconds)
FrameCallback = Callable[[int, np.ndarray, LaneEstimate, Command, Truth, float], None]


def drive(sim: Simulator, detector: Optional[CombinedDetector] = None,
          controller: Optional[SimpleController] = None, seconds: float = 60.0,
          on_frame: Optional[FrameCallback] = None, stop_when_left: bool = True) -> DriveResult:
    detector = detector or CombinedDetector()
    controller = controller or make_controller()
    W, H, fps = sim.p.camera.width, sim.p.camera.height, sim.p.fps
    n_frames = int(round(seconds * fps))
    times, offsets = [], []
    out_frames = out_events = 0
    was_out = lap_dirty = left = False
    laps, lap_frames, clean_laps = 0, [], []
    first_out = None
    truth = sim.truth
    for i in range(n_frames):
        image = sim.render()
        t0 = time.perf_counter()
        lane = detector.detect(image)
        cmd = controller.step(lane, W, H)
        proc = time.perf_counter() - t0
        truth = sim.step(cmd)

        times.append(proc)
        offsets.append(truth.offset)
        if truth.out_of_lane:
            out_frames += 1
            lap_dirty = True
            if not was_out:
                out_events += 1
                if first_out is None:
                    first_out = truth.t
        was_out = truth.out_of_lane
        if truth.laps > laps:
            laps = truth.laps
            lap_frames.append(i + 1)
            clean_laps.append(not lap_dirty)
            lap_dirty = truth.out_of_lane
        if on_frame is not None:
            on_frame(i, image, lane, cmd, truth, proc)
        if stop_when_left and abs(truth.offset) > LEFT_TRACK_M:
            left = True
            break

    t = np.array(times) * 1000
    off = np.abs(np.array(offsets))
    return DriveResult(
        seconds=round(truth.t, 2), track_length_m=round(sim.track.length, 2), laps=laps,
        lap_times_s=[round(float(x), 2) for x in np.diff([0] + lap_frames) / fps],
        clean_laps=clean_laps, out_of_lane_events=int(out_events),
        out_of_lane_time_s=round(out_frames / fps, 2),
        first_out_s=None if first_out is None else round(first_out, 2), left_track=left,
        progress_m=round(truth.progress, 2), offset_mean_m=round(float(off.mean()), 3),
        offset_max_m=round(float(off.max()), 3), proc_mean_ms=round(float(t.mean()), 2),
        proc_p99_ms=round(float(np.percentile(t, 99)), 2),
    )


class MiniMap:
    """Top-down view of the track with the car's path (green = in lane, red = out)."""

    def __init__(self, sim: Simulator, width: int = 260):
        tex = sim.track.texture
        self.k = width / tex.shape[1]
        self.base = cv2.resize(tex, (width, int(tex.shape[0] * self.k)), interpolation=cv2.INTER_AREA)
        self.ppm, self.origin = sim.track.world_to_texture()
        self.path: list[tuple[tuple[int, int], bool]] = []

    def _px(self, x: float, y: float) -> tuple[int, int]:
        return (int((x - self.origin[0]) * self.ppm * self.k), int((y - self.origin[1]) * self.ppm * self.k))

    def add(self, truth: Truth) -> None:
        self.path.append((self._px(truth.x, truth.y), truth.out_of_lane))

    def draw(self, image: np.ndarray, truth: Truth, add: bool = True) -> None:
        if add:
            self.add(truth)
        m = self.base.copy()
        for (a, _), (b, out) in zip(self.path[:-1], self.path[1:]):
            cv2.line(m, a, b, (0, 0, 255) if out else (0, 170, 0), 2)
        p = self._px(truth.x, truth.y)
        tip = (int(p[0] + 12 * np.cos(truth.yaw)), int(p[1] + 12 * np.sin(truth.yaw)))
        cv2.arrowedLine(m, p, tip, (255, 0, 0), 2, tipLength=0.5)
        h, w = m.shape[:2]
        H, W = image.shape[:2]
        h, w = min(h, H), min(w, W)
        image[0:h, W - w:W] = m[:h, :w]
        cv2.rectangle(image, (W - w, 0), (W - 1, h - 1), (60, 60, 60), 1)
