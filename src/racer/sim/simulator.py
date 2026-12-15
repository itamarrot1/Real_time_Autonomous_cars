"""The simulator: track + car + camera, with ground truth (FR-SIM-7, FR-SIM-8, FR-SIM-9).

Lock-step use (the driving code may take as long as it needs; simulated time advances by a
fixed step per frame):

    sim = Simulator(SimParams(track=TrackParams(seed=3)))
    image = sim.render()
    sim.step(command)        # command takes effect after the car's latency
    sim.truth                # pose, progress, laps, lateral offset, out of lane

Nothing here opens a window, so it runs headless.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from racer.sim.camera import Camera, CameraParams
from racer.sim.car import Car, CarParams
from racer.sim.track import Track, TrackParams
from racer.types import Command


@dataclass
class SimParams:
    track: TrackParams = field(default_factory=TrackParams)
    camera: CameraParams = field(default_factory=CameraParams)
    car: CarParams = field(default_factory=CarParams)
    fps: float = 25.0  # camera frame rate = control rate
    physics_substeps: int = 4  # car steps per frame
    start_s: float = 0.0  # start position along the track, m


@dataclass
class Truth:
    t: float
    x: float
    y: float
    yaw: float
    v: float
    s: float  # position along the track, m
    offset: float  # car center from the road center line, m (> 0 = right)
    progress: float  # total distance driven along the track, m (can go down if driving backwards)
    laps: int
    out_of_lane: bool  # a wheel is beyond a boundary line


class Simulator:
    def __init__(self, params: SimParams | None = None):
        self.p = params or SimParams()
        self.track = Track(self.p.track)
        self.camera = Camera(self.p.camera)
        x, y, yaw = self.track.pose_at(self.p.start_s)
        self.car = Car(x, y, yaw, self.p.car)
        self.frame = 0
        self._last_s = self.p.start_s % self.track.length
        self._progress = 0.0
        self.truth = self._truth()

    @property
    def dt(self) -> float:
        return 1.0 / self.p.fps

    def render(self) -> np.ndarray:
        st = self.car.state
        return self.camera.render(self.track, st.x, st.y, st.yaw)

    def step(self, cmd: Command) -> Truth:
        self.car.command(cmd)
        n = self.p.physics_substeps
        for _ in range(n):
            self.car.step(self.dt / n)
        self.frame += 1
        self.truth = self._truth()
        return self.truth

    def _truth(self) -> Truth:
        st = self.car.state
        s, offset = self.track.locate(st.x, st.y)
        L = self.track.length
        ds = (s - self._last_s + L / 2) % L - L / 2  # shortest signed step along the loop
        self._progress += ds
        self._last_s = s
        half_road = self.p.track.road_width / 2
        out = abs(offset) + self.p.car.width / 2 > half_road
        return Truth(t=self.car.t, x=st.x, y=st.y, yaw=st.yaw, v=st.v, s=s, offset=offset,
                     progress=self._progress, laps=int(max(self._progress, 0.0) // L),
                     out_of_lane=bool(out))
