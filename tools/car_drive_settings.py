"""Drive the real car with the values of a file in settings/ (all driving variables in one file).

    python tools/car_drive_settings.py --check   # only show what differs from v3.13; no car needed
    python tools/car_drive_settings.py           # WATCH: shows the line and the commands, sends NOTHING
    python tools/car_drive_settings.py --drive   # DRIVE

Before the run a small window asks for the track (easy = settings.toml, easy with weak light =
settings_dim.toml, hard = settings_hard.toml)
and the speed: 100% = the speeds of that file. --speed 90 sets it without the window.

Same driving loop and keys as tools/car_drive.py, which does NOT read settings.toml and always
drives with the v3.13 values. A variable that is missing in the file also gets its v3.13 value.
The run folder also gets a copy of the settings file, with the speeds that were really used.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
import tomllib
from collections import deque
from dataclasses import dataclass, fields, is_dataclass, replace
from pathlib import Path

import numpy as np

import car_drive as cd  # tools/car_drive.py; it also adds src/ to the import path
from racer.car import CarLink, CarParams
from racer.control.cruise import CruiseControl, CruiseParams
from racer.control.path import PathController, PathControllerParams, _resample
from racer.keys import HEBREW
from racer.perception.basic import BasicDetectorParams, BasicLaneDetector
from racer.perception.combined import CombinedDetector, CombinedParams
from racer.perception.dashes import DashDetector, DashParams
from racer.perception.motion import MotionEstimator
from racer.recording.race_csv import write_race_csv
from racer.sources.live import RTSP_URL, LiveSource

SETTINGS = cd.ROOT / "settings" / "settings.toml"
SETTINGS_HARD = cd.ROOT / "settings" / "settings_hard.toml"
SETTINGS_DIM = cd.ROOT / "settings" / "settings_dim.toml"  # easy track, weak light
SPEED_RANGE = (60, 130)  # %, limits of the slider
SCALED = (("speed", "straight_speed"), ("speed", "turn_speed"), ("u_turn", "speed"))  # what it changes
HEBREW["ק"] = "e"  # missing in racer/keys.py: with the Hebrew layout, E stopped the car


@dataclass
class CurveParams:
    """Settings of CurvePathController. enabled=False: the v3.13 rule."""
    enabled: bool = False
    bend_angle: float = 12.0  # degrees: the line is "straight" until its direction turned this much
    chord: float = 1.2  # its direction is measured over pieces this long (camera heights)
    median_frames: int = 3  # median over this many frames: far dashes flicker
    steer_free: float = 40.0  # % of full steering: up to here the speed is not limited ...
    steer_limit: float = 70.0  # ... and from here on it is turn_speed; in between: gradual
    exit_speed: float = 0.0  # slower than this, the next two limits are used: it leaves turns earlier. 0 = off
    exit_free: float = 60.0
    exit_limit: float = 100.0


@dataclass
class UTurnParams:
    """Settings of UTurnWatch. enabled=False: every turn gets the same turn_speed."""
    enabled: bool = False
    angle: float = 125.0  # degrees: a turn expected to turn more than this is a U-turn (an ordinary one: 80-120)
    min_turned: float = 25.0  # ... and the car has already turned this much of it
    see_angle: float = 0.0  # degrees: BEFORE the turn, the far end of the line points this much to the side. 0 = off
    see_s: float = 0.35  # ... as the median over this long, because far dashes flicker
    speed: float = 1.5  # wanted speed in a U-turn, and before a sharp turn
    lead: float = 0.0  # s: use the speed expected this much later, as the measured one is old. 0 = off
    slow: float = 0.0  # less Speed % per unit/s faster than that
    max_slow: float = 12.0  # limit of it, %
    radius: float = 2.65  # the car's real turning radius at full steering (measured 2.6-2.7)


@dataclass
class TooFastParams:
    """Less throttle when the car is faster than the wanted speed. cut=0: off (v3.13).
    Measured: at "wanted 2.0" it really drove 4.0 on straights, and did not slow down by itself."""
    cut: float = 0.0  # less Speed % per unit/s faster than wanted + margin
    margin: float = 0.4  # this much faster is still fine
    max_cut: float = 20.0  # limit of it, % (20% = 4 throttle steps)


@dataclass
class MarksParams:
    """Which marks and rows of marks may be the center line. The defaults: all, as in v3.13."""
    dark_only: bool = False  # ignore marks brighter than the road (lamp reflections). Only for dark dashes
    near_first: float = 0.0  # ignore rows that start this much farther away than the nearest row
    # (another track beside ours: its line may be longer than the part of our line that is seen). 0 = off


class MarksDashDetector(DashDetector):
    """EXPERIMENT: the v3.13 detector with the rules of MarksParams."""

    def __init__(self, params: DashParams, marks: MarksParams):
        super().__init__(params)
        self.marks = marks

    def _contrast_mask(self, gray: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        mask, diff = super()._contrast_mask(gray)
        if self.marks.dark_only:
            mask[diff > 0] = 0
        return mask, diff

    def _chains(self, blobs: list, w: int) -> list:
        chains = [c for c in super()._chains(blobs, w) if len(c) >= 2]
        if self.marks.near_first <= 0 or not chains:
            return chains
        start = [min(float(np.linalg.norm(b.floor)) for b in c) for c in chains]
        return [c for c, d in zip(chains, start) if d <= min(start) + self.marks.near_first]


def _directions(path: np.ndarray, chord: float, step: float = 0.2) -> np.ndarray:
    """The line's direction in degrees (right = more), every `step` along it, over pieces `chord` long."""
    pts = _resample(path, step, 12.0)
    n = max(1, round(chord / step))
    if len(pts) <= n + 1:
        return np.empty(0)
    d = pts[n:] - pts[:-n]
    return np.degrees(np.unwrap(np.arctan2(d[:, 0], d[:, 1])))


class UTurnWatch:
    """EXPERIMENT: is the car in a U-turn? Before the turn it looks like an ordinary one, because the
    camera sees only its first part. So: how much the car already turned + how far to the side the far
    end of the line still points. In an ordinary turn that end soon points forward, in a U-turn it does not."""

    def __init__(self, params: UTurnParams, chord: float):
        self.p, self.chord = params, chord
        self.turned = 0.0  # degrees in this turn, right = positive
        self.active = False  # in a U-turn, or a sharp turn is coming
        self._turning = False
        self._clock = self._until = 0.0  # a sharp turn was seen: slow at least until then
        self._views: deque = deque()  # (time, where the far end points)
        self._calm = 0.0  # s without steering to this side
        self._end: deque = deque(maxlen=5)  # where the far end of the line points, from the car

    def see(self, path: np.ndarray) -> None:
        angle = _directions(path, self.chord)
        if len(angle):
            self._end.append(float(angle[-1]))
            self._views.append((self._clock, float(angle[-1])))

    def drive(self, pieces: list[tuple[float, float]], dt: float) -> None:
        """pieces: (distance, steering -1..1) driven since the last picture."""
        self._clock += dt
        while self._views and self._views[0][0] < self._clock - self.p.see_s:
            self._views.popleft()
        if self.p.see_angle > 0 and len(self._views) >= 4:
            if abs(np.median([a for _, a in self._views])) >= self.p.see_angle:
                self._until = self._clock + 1.0
        self._drive(pieces, dt)
        self.active = self._turning or self._clock < self._until

    def _drive(self, pieces: list[tuple[float, float]], dt: float) -> None:
        steering = pieces[-1][1] if pieces else 0.0
        side = np.sign(self.turned) or np.sign(steering)
        self._calm = 0.0 if steering * side > 0.3 else self._calm + dt
        if self._calm > 0.4:
            self.turned, self._turning = 0.0, False
            return
        self.turned += sum(float(np.degrees(dist * k / self.p.radius)) for dist, k in pieces)
        end = float(np.median(self._end)) if self._end else 0.0
        # Line lost in the middle of the turn: the last value stays, so it counts as a U-turn sooner (careful).
        if abs(self.turned) >= self.p.min_turned and abs(self.turned) + max(0.0, end * side) >= self.p.angle:
            self._turning = True


def straight_part(path: np.ndarray, bend_angle: float, chord: float) -> tuple[float, bool]:
    """(distance from the car up to which the line is straight, was a bend found). Compares the
    line's direction farther on with its direction near the car: where the car points is not used."""
    step = 0.2
    start = float(np.linalg.norm(path[0]))  # the nearest dash seen is already some way ahead
    pts = _resample(path, step, 12.0)
    n = max(1, round(chord / step))
    angle = _directions(path, chord, step)
    if len(angle):
        bent = np.flatnonzero(np.abs(angle - angle[0]) > bend_angle)
        if len(bent):
            return start + step * (bent[0] + n / 2), True  # the middle of the piece that points elsewhere
    return start + step * (len(pts) - 1), False


class CurvePathController(PathController):
    """EXPERIMENT: v3.13 steering, but the speed follows the real bend of the line.

    v3.13 measures how far the line stays in front of the CAR. Leaving a turn, the car still points
    sideways, so a straight road looks like a turn and it speeds up late. Here a road is straight
    when the line itself is straight. While the car still steers hard the speed stays limited."""

    def __init__(self, params: PathControllerParams, curve: CurveParams, u_turn: UTurnParams):
        super().__init__(params)
        self.curve = curve
        self.watch = UTurnWatch(u_turn, curve.chord) if u_turn.enabled else None
        self._seen: deque = deque(maxlen=curve.median_frames)
        self._straight = 0.0  # without the steering limit
        self._given = 0.0  # the value put in _clear in the last call

    def step(self, lane, width, height, t, from_dashes=True, measured=None):
        if self.watch is None:
            return super().step(lane, width, height, t, from_dashes, measured)
        dt = 0.04 if self._t is None else float(np.clip(t - self._t, 0.0, 0.5))
        self.watch.drive([(dist, k * self.p.min_radius) for dist, k in self._motion(t - dt, t)], dt)
        self._cruise.u_turn = self.watch.active
        p, speeds = self.p, (self.p.turn_speed, self.p.straight_speed)
        if self.watch.active:
            p.turn_speed = p.straight_speed = min(self.watch.p.speed, p.turn_speed)
        try:
            return super().step(lane, width, height, t, from_dashes, measured)
        finally:
            p.turn_speed, p.straight_speed = speeds  # the keys and the summary show the usual ones

    def _update_clear(self, path: np.ndarray, moved: float) -> None:
        c, p = self.curve, self.p
        if self.watch is not None:
            self.watch.see(path)
        if self._clear <= 0:  # no line for a while: start over
            self._straight = 0.0
            self._seen.clear()
        else:  # step() may have moved the car on without seeing dashes
            self._straight -= max(0.0, self._given - self._clear)
        self._seen.append(straight_part(path, c.bend_angle, c.chord))
        length, bend = sorted(self._seen)[len(self._seen) // 2]
        self._straight = length if bend else max(length, self._straight - moved)
        steering = 2 * abs(self._wheel - 50)
        low, high = (c.exit_free, c.exit_limit) if self._v < c.exit_speed else (c.steer_free, c.steer_limit)
        free = float(np.clip((high - steering) / (high - low), 0, 1))
        limit = p.turn_length + (p.straight_length - p.turn_length) * free
        self._clear = self._given = max(0.01, min(self._straight, limit) if free < 1 else self._straight)


@dataclass
class TurnAssistParams:
    """Settings of TurnAssistCruise. push=0 and fade=0: the v3.13 cruise control."""
    push: float = 0.0  # extra Speed % per unit/s below turn_speed, while steering
    max_push: float = 20.0  # limit of it, %
    fade: float = 0.0  # extra Speed % per minute of driving: the same throttle gives less speed with time


class TurnAssistCruise(CruiseControl):
    """EXPERIMENT: more throttle when the car crawls in a turn, slower than turn_speed.

    v3.13 pushes only with straight wheels, so in long turns the car crawled at 1.1 instead of 1.7.
    Entering a turn too fast gets nothing extra."""

    def __init__(self, params: CruiseParams, assist: TurnAssistParams, controller: PathControllerParams,
                 u: UTurnParams, too_fast: TooFastParams):
        super().__init__(params)
        self.too_fast = too_fast
        self.u, self.u_turn = u, False  # u_turn: set by CurvePathController
        self._speeds: deque = deque()  # (time, measured speed) of the last 0.3 s
        self.assist, self.controller = assist, controller  # turn_speed is read live: keys E / D change it

    def _expected(self, measured: float) -> float:
        """The speed `lead` seconds later, if it goes on growing as in the last 0.3 s."""
        self._speeds.append((self._time, measured))
        while self._speeds[0][0] < self._time - 0.3:
            self._speeds.popleft()
        t = self._time - self._speeds[0][0]
        if self.u.lead <= 0 or t < 0.15:
            return measured
        return max(0.0, measured + float(np.clip((measured - self._speeds[0][1]) / t, 0, 4)) * self.u.lead)

    def step(self, target: float, measured: float | None, dt: float, steering: float = 0.0) -> float:
        need = super().step(target, measured, dt, steering)
        need = min(self.p.high, need + self.assist.fade * min(self._time, 90.0) / 60)
        if measured is None or measured < self.p.rest_speed:  # not known, or starting from standstill
            return need
        measured = self._expected(measured)
        fast = measured - target - self.too_fast.margin
        if self.too_fast.cut > 0 and fast > 0:
            return max(self.p.low, need - min(self.too_fast.max_cut, self.too_fast.cut * fast))
        if self.u_turn and measured > self.controller.turn_speed:
            return max(self.p.low, need - min(self.u.max_slow, self.u.slow * (measured - self.controller.turn_speed)))
        slow = max(0.0, self.controller.turn_speed - measured)
        extra = min(self.assist.max_push, self.assist.push * slow) * min(1.0, 2 * abs(steering))
        return min(self.p.high, need + extra)


def _pick(params, names: str) -> dict:
    return {n: getattr(params, n) for n in names.split()}


def _table(params, skip: tuple = ()) -> dict:
    return {f.name: _table(v) if is_dataclass(v := getattr(params, f.name)) else v
            for f in fields(params) if f.name not in skip}


def defaults() -> dict:
    """The v3.13 values, read from the code itself. Same sections as settings.toml."""
    path, car = PathControllerParams(), CarParams(throttle_start=cd.THROTTLE_LOW, throttle_max=cd.THROTTLE_HIGH)
    return {
        "speed": _pick(path, "straight_speed turn_speed turn_length straight_length straight_tolerance speed_up_rate")
        | {"max_speed": cd.MAX_SPEED},
        "curve": _table(CurveParams()),
        "turn_assist": _table(TurnAssistParams()),
        "u_turn": _table(UTurnParams()),
        "too_fast": _table(TooFastParams()),
        "marks": _table(MarksParams()),
        "steering": _pick(path, "gain lookahead max_wheel_rate"),
        "run": {"seconds": 60.0, "need_dashes": True, "start_after_s": cd.START_AFTER_S, "lost_s": 1.5,
                "lost_in_turn_s": cd.LOST_IN_TURN_S, "no_dashes_s": cd.NO_DASHES_S, "stuck_s": cd.STUCK_S,
                "video_lost_s": cd.VIDEO_LOST_S},
        "memory": _pick(path, "memory_s distrust_s max_jump min_confidence"),
        "car": _pick(path, "delay min_radius")
        | _pick(car, "steer_center steer_span invert_steering throttle_start throttle_max invert_throttle "
                     "send_hz command_timeout_s"),
        "cruise": _table(CruiseParams()),
        "camera": _pick(path, "horizon focal"),
        "motion": {"smooth_s": MotionEstimator().smooth_s, "speed_known_s": cd.SPEED_KNOWN_S},
        "dashes": _table(DashParams(), skip=("horizon", "focal")),  # these two are in [camera]
        "switching": _table(CombinedParams()),
        "fallback": _table(BasicDetectorParams()),
    }


def _merge(base: dict, given: dict, where: str = "") -> dict:
    out = dict(base)
    for name, value in given.items():
        if name not in base:
            raise ValueError(f"unknown name: {where}{name}")
        old = base[name]
        if isinstance(old, dict) != isinstance(value, dict):
            raise ValueError(f"{where}{name} is in the wrong place")
        if isinstance(old, dict):
            out[name] = _merge(old, value, f"{where}{name}.")
            continue
        number = isinstance(value, (int, float)) and not isinstance(value, bool)
        if isinstance(old, bool):
            ok = isinstance(value, bool)
        elif isinstance(old, tuple):
            ok = isinstance(value, list) and len(value) == len(old)
        else:
            ok = number and (isinstance(value, int) or isinstance(old, float))
        if not ok:
            raise ValueError(f"{where}{name} = {value!r}: expected something like {_show(old)}")
        out[name] = tuple(value) if isinstance(old, tuple) else float(value) if isinstance(old, float) else value
    return out


def load(path: Path = SETTINGS) -> dict:
    return parse(path.read_text(encoding="utf-8-sig"))


def scale_speeds(text: str, percent: int) -> str:
    """The text of a settings file with the speeds multiplied by percent / 100. The rest stays as it is."""
    s = parse(text)
    if percent == 100:
        return text
    for section, name in SCALED:
        if not s[section].get("enabled", True):
            continue
        line = f"{name} = {round(s[section][name] * percent / 100, 2)}"
        head = re.search(rf"(?m)^\[{section}\].*$", text)
        if head is None:
            text += f"\n[{section}]\n{line}\n"
            continue
        end = re.search(r"(?m)^\[", text[head.end():])
        stop = head.end() + end.start() if end else len(text)
        body, found = re.subn(rf"(?m)^{name}\s*=\s*[\d.]+", line, text[head.end():stop])
        text = text[:head.end()] + (body if found else f"\n{line}{body}") + text[stop:]
    return f"# Speeds in this copy: {percent}% of the original file.\n" + text


def ask(path: Path, percent: int = 100) -> tuple[Path, int] | None:
    """The window before a run: track and speed. None = closed without starting."""
    import tkinter as tk

    tracks = [("Easy track", SETTINGS), ("Easy track, weak light", SETTINGS_DIM), ("Hard track", SETTINGS_HARD)]
    tracks = [(n, p) for n, p in tracks if p.exists()]
    if path.resolve() not in [p.resolve() for _, p in tracks]:
        tracks.append((f"{path.parent.name}/{path.name}", path))
    root = tk.Tk()
    root.title("Before the run")
    root.attributes("-topmost", True)
    start = next(i for i, (_, p) in enumerate(tracks) if p.resolve() == path.resolve())
    track, speed, info = tk.IntVar(value=start), tk.IntVar(value=percent), tk.StringVar()
    chosen = []

    def show(*_):
        try:
            s = parse(scale_speeds(tracks[track.get()][1].read_text(encoding="utf-8-sig"), speed.get()))
        except (ValueError, OSError) as e:
            info.set(f"Problem in this file: {e}")
            button.config(state="disabled")
            return
        text = f"straight {s['speed']['straight_speed']:.2f}    turn {s['speed']['turn_speed']:.2f}"
        info.set(text + (f"    sharp turn {s['u_turn']['speed']:.2f}" if s["u_turn"]["enabled"] else ""))
        button.config(state="normal")

    def go(*_):
        if button["state"] == "normal":
            chosen.append((tracks[track.get()][1], speed.get()))
            root.destroy()

    def pick():  # the speed of one track does not fit the other
        speed.set(100)
        show()

    for i, (name, _) in enumerate(tracks):
        tk.Radiobutton(root, text=name, variable=track, value=i, command=pick, font=("Segoe UI", 13)).pack(anchor="w", padx=20)
    tk.Label(root, text="Speed, % of the file's speeds", font=("Segoe UI", 11)).pack(pady=(12, 0))
    tk.Scale(root, from_=SPEED_RANGE[0], to=SPEED_RANGE[1], resolution=5, orient="horizontal", length=420,
             variable=speed, command=show, font=("Segoe UI", 13)).pack(padx=20)
    tk.Label(root, textvariable=info, font=("Segoe UI", 12)).pack(pady=6)
    button = tk.Button(root, text="Start (Enter)", command=go, font=("Segoe UI", 13, "bold"))
    button.pack(pady=(4, 14))
    root.bind("<Return>", go)
    root.bind("<Escape>", lambda _: root.destroy())
    show()
    root.after(100, root.focus_force)
    root.mainloop()
    return chosen[0] if chosen else None


def parse(text: str) -> dict:
    s = _merge(defaults(), tomllib.loads(text))
    curve, u_turn = s["curve"], s["u_turn"]
    speed, steering, run, car = s["speed"], s["steering"], s["run"], s["car"]
    for ok, message in (
        (0.5 <= speed["turn_speed"] <= speed["straight_speed"] <= speed["max_speed"] <= 6,
         "speeds must be: 0.5 <= turn_speed <= straight_speed <= max_speed <= 6"),
        (0 < speed["turn_length"] < speed["straight_length"], "turn_length must be smaller than straight_length"),
        (0 < steering["gain"] <= 5, "gain must be between 0 and 5"),
        (steering["lookahead"] > 0 and steering["max_wheel_rate"] > 0, "lookahead and max_wheel_rate must be above 0"),
        (0 <= car["delay"] <= 2 and car["min_radius"] > 0, "delay must be 0..2 and min_radius above 0"),
        (128 < car["throttle_start"] <= car["throttle_max"] <= 175, "throttle must be: 128 < start <= max <= 175"),
        (car["steer_span"] > 0 and 0 <= car["steer_center"] - car["steer_span"]
         and car["steer_center"] + car["steer_span"] <= 255, "steer_center -/+ steer_span must stay in 0..255"),
        (car["send_hz"] >= 5 and 0.1 <= car["command_timeout_s"] <= 1, "send_hz must be >= 5, command_timeout_s 0.1..1"),
        (all(0 < run[n] <= 10 for n in run if n.endswith("_s")), "the *_s times in [run] must be above 0, up to 10"),
        (5 <= curve["bend_angle"] <= 90 and 0.4 <= curve["chord"] <= 4 and 1 <= curve["median_frames"] <= 9,
         "curve: bend_angle must be 5..90, chord 0.4..4, median_frames 1..9"),
        (0 <= curve["steer_free"] < curve["steer_limit"] <= 100, "curve: 0 <= steer_free < steer_limit <= 100"),
        (0 <= curve["exit_free"] < curve["exit_limit"] <= 100, "curve: 0 <= exit_free < exit_limit <= 100"),
        (0 <= s["turn_assist"]["push"] <= 60 and 0 <= s["turn_assist"]["max_push"] <= 30,
         "turn_assist: push must be 0..60, max_push 0..30"),
        (0 <= s["too_fast"]["cut"] <= 30 and 0 <= s["too_fast"]["margin"] <= 3 and 0 <= s["too_fast"]["max_cut"] <= 50,
         "too_fast: cut must be 0..30, margin 0..3, max_cut 0..50"),
        (0 <= s["marks"]["near_first"] <= 10, "marks: near_first must be 0..10"),
        (0 <= s["turn_assist"]["fade"] <= 20, "turn_assist: fade must be 0..20"),
        (curve["enabled"] or not u_turn["enabled"], "u_turn needs [curve] enabled = true"),
        (100 <= u_turn["angle"] <= 200 and 0 <= u_turn["min_turned"] <= 90 and u_turn["radius"] > 0,
         "u_turn: angle must be 100..200, min_turned 0..90, radius above 0"),
        (0 <= u_turn["see_angle"] <= 120 and 0.1 <= u_turn["see_s"] <= 1 and 0 <= u_turn["lead"] <= 1,
         "u_turn: see_angle must be 0..120, see_s 0.1..1, lead 0..1"),
        (0.5 <= u_turn["speed"] <= 6 and 0 <= u_turn["slow"] <= 20 and 0 <= u_turn["max_slow"] <= 20,
         "u_turn: speed must be 0.5..6, slow and max_slow 0..20"),
        (run["seconds"] > 0, "seconds must be above 0"),
    ):
        if not ok:
            raise ValueError(message)
    return s


def _show(value) -> str:
    return json.dumps(value)


def changes(s: dict, base: dict | None = None, where: str = "") -> list[str]:
    out = []
    for name, old in (base or defaults()).items():
        if isinstance(old, dict):
            out += changes(s[name], old, f"{where}{name}.")
        elif s[name] != old:
            out.append(f"{where}{name} = {_show(s[name])}  (v3.13: {_show(old)})")
    return out


def _build(cls, values: dict):
    """A parameter object from a section; a section inside it (fit) is a parameter object too."""
    base = cls()
    return replace(base, **{k: replace(getattr(base, k), **v) if isinstance(v, dict) else v for k, v in values.items()})


def make_controller_params(s: dict, **live) -> PathControllerParams:
    names = {f.name for f in fields(PathControllerParams)}
    values = {k: v for part in ("speed", "steering", "memory", "car", "camera") for k, v in s[part].items() if k in names}
    return PathControllerParams(**(values | live))


def make_controller(s: dict, params: PathControllerParams) -> PathController:
    curve = CurveParams(**s["curve"])
    u_turn = UTurnParams(**s["u_turn"])
    controller = CurvePathController(params, curve, u_turn) if curve.enabled else PathController(params)
    cruise, assist = _build(CruiseParams, s["cruise"]), TurnAssistParams(**s["turn_assist"])
    too_fast = TooFastParams(**s["too_fast"])
    extra = assist.push > 0 or assist.fade > 0 or u_turn.enabled or too_fast.cut > 0
    controller._cruise = TurnAssistCruise(cruise, assist, params, u_turn, too_fast) if extra else CruiseControl(cruise)
    return controller


def make_detector(s: dict) -> CombinedDetector:
    marks, params = MarksParams(**s["marks"]), _build(DashParams, s["dashes"] | s["camera"])
    dashes = DashDetector(params) if marks == MarksParams() else MarksDashDetector(params, marks)
    return CombinedDetector(dashes,
                            BasicLaneDetector(_build(BasicDetectorParams, s["fallback"])),
                            _build(CombinedParams, s["switching"]))


def make_motion(s: dict) -> MotionEstimator:
    return MotionEstimator(smooth_s=s["motion"]["smooth_s"], **s["camera"])


def make_car_params(s: dict) -> CarParams:
    names = {f.name for f in fields(CarParams)}
    return CarParams(**{k: v for k, v in s["car"].items() if k in names})


def apply(s: dict) -> None:
    """Make the driving loop of car_drive.py build its parts from the settings (in this program only)."""
    cd.CombinedDetector = lambda: make_detector(s)
    cd.MotionEstimator = lambda: make_motion(s)
    cd.PathControllerParams = lambda **live: make_controller_params(s, **live)
    cd.PathController = lambda params: make_controller(s, params)
    cd.MAX_SPEED, cd.SPEED_KNOWN_S = s["speed"]["max_speed"], s["motion"]["speed_known_s"]
    for name in ("start_after_s", "lost_in_turn_s", "no_dashes_s", "stuck_s", "video_lost_s"):
        setattr(cd, name.upper(), s["run"][name])


def drive(s: dict, src, car, out: Path) -> dict:
    apply(s)
    r = s["run"]
    return cd.run(src, car, out, r["seconds"], r["lost_s"], s["steering"]["gain"], r["need_dashes"],
                  s["speed"]["turn_speed"], s["speed"]["straight_speed"])


def main() -> int:
    ap = argparse.ArgumentParser(description="Autonomous driving with the values of settings.toml")
    ap.add_argument("--drive", action="store_true", help="allow sending commands (default: watch only)")
    ap.add_argument("--check", action="store_true", help="only check the file and show the changes")
    ap.add_argument("--settings", type=Path, default=SETTINGS)
    ap.add_argument("--speed", type=int, metavar="PERCENT", help="speed without the window; 100 = as in the file")
    ap.add_argument("--url", default=RTSP_URL)
    args = ap.parse_args()
    percent = 100 if args.speed is None else args.speed
    if not SPEED_RANGE[0] <= percent <= SPEED_RANGE[1]:
        ap.error(f"--speed must be {SPEED_RANGE[0]}..{SPEED_RANGE[1]}")
    if args.speed is None and not args.check:
        answer = ask(args.settings)
        if answer is None:
            print("Closed. Nothing was started.")
            return 0
        args.settings, percent = answer
    try:
        text = scale_speeds(args.settings.read_text(encoding="utf-8-sig"), percent)
        s = parse(text)
    except (ValueError, OSError) as e:  # a TOML syntax error is a ValueError too
        print(f"Problem in {args.settings.name}: {e}\nNothing was started.")
        return 1
    changed = changes(s)
    print(f"Speed: {percent}% of {args.settings.name}")
    print(f"{args.settings.name}: " + ("same as v3.13" if not changed else f"{len(changed)} changed"))
    for line in changed:
        print("  " + line)
    if args.check:
        return 0

    print(cd.__doc__[cd.__doc__.index("With --drive"):].split("Output:")[0])
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    out = cd.ROOT / "runs" / "car" / "drive" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / "settings.toml").write_text(text, encoding="utf-8")
    summary = drive(s, src, CarLink(make_car_params(s)) if args.drive else None, out)
    print(json.dumps(summary, indent=2))
    try:
        write_race_csv(out)
    except (ValueError, OSError) as e:  # the other files are already saved
        print(f"race.csv was not written: {e}")
    print(f"Saved: {out}")
    for part, name in (("speed", "straight_speed"), ("speed", "turn_speed"), ("steering", "gain")):
        if summary[name] != s[part][name]:
            print(f"Changed with the keys. To keep it, write in settings.toml [{part}]:  {name} = {summary[name]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
