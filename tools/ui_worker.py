"""One run for the browser interface (tools/ui.py starts this program; do not start it by hand).

It runs the project's own programs, unchanged. Only their window and keyboard are replaced: the pictures
go to the browser, and the keys come from it.
  sim    a random simulated track        (racer/sim/drive.py, like tools/sim_drive.py)
  real   the simulated real hard track   (tools/sim_real.py, with the settings of settings/settings_hard.toml)
  video  a recorded video                (run.py)
  car    the real car                    (tools/car_drive_settings.py, or tools/car_drive.py = v3.13)

Input, one line each: a key ("SPACE", "g", "q" ...). End of input = the interface is gone = quit, so the
car never drives on without someone who can stop it.
Output: messages, each [length][JSON][length][JPEG, may be empty].
"""
from __future__ import annotations

import base64
import collections
import csv
import json
import os
import struct
import sys
import threading
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "tools")]

# Messages get their own pipe; everything that programs print goes to the log.
_pipe = os.fdopen(os.dup(1), "wb")
os.dup2(2, 1)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

VIEW_WIDTH = 960
_lock = threading.Lock()


def send(message: dict, jpeg: bytes = b"") -> None:
    text = json.dumps(message).encode()
    with _lock:
        try:
            _pipe.write(struct.pack(">I", len(text)) + text + struct.pack(">I", len(jpeg)) + jpeg)
            _pipe.flush()
        except OSError:
            pass  # the interface is gone; the end of the input stops the run


class Screen:
    """Sends the newest picture from its own thread. A slow browser loses pictures, it never delays driving."""

    def __init__(self):
        self._new = threading.Condition()
        self._item = None
        self._busy = False
        threading.Thread(target=self._work, daemon=True).start()

    def show(self, image: np.ndarray, info: dict) -> None:
        with self._new:
            self._item = (image, info)
            self._new.notify()

    def _work(self) -> None:
        while True:
            with self._new:
                while self._item is None:
                    self._new.wait()
                (image, info), self._item, self._busy = self._item, None, True
            h, w = image.shape[:2]
            if w > VIEW_WIDTH:
                image = cv2.resize(image, (VIEW_WIDTH, int(h * VIEW_WIDTH / w)), interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                send({"type": "frame", **info}, jpeg.tobytes())
            self._busy = False

    def flush(self) -> None:
        end = time.time() + 1
        while (self._item is not None or self._busy) and time.time() < end:
            time.sleep(0.01)


class Keys:
    """Keys from the interface. A stop is never left waiting behind other keys."""

    def __init__(self):
        self._keys: collections.deque = collections.deque()
        self.quit = False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in sys.stdin:
            key = {"SPACE": " "}.get(line.strip(), line.strip())
            if key == "q":
                self.quit = True
            if key in ("q", " "):
                self._keys.clear()
            if key:
                self._keys.append(key)
        self.quit = True

    def pop(self, *_) -> str:
        if self.quit:
            return "q"
        try:
            return self._keys.popleft()
        except IndexError:
            return ""


screen, keys = Screen(), Keys()


class Stopped(Exception):
    """The user pressed Stop."""


def relative(folder: Path) -> str:
    return Path(folder).resolve().relative_to(ROOT).as_posix()


# ---------------------------------------------------------------- the real car

class _Rows:
    """Stands in for csv.writer in the driving loop: writes the same rows and remembers the last one."""
    names: list = []
    last: dict = {}

    def __init__(self, file):
        self._w = csv.writer(file)

    def writerow(self, row) -> None:
        if not _Rows.names:
            _Rows.names = list(row)
        else:
            _Rows.last = dict(zip(_Rows.names, row))
        self._w.writerow(row)


def run_car(job: dict) -> None:
    import car_drive as cd
    import car_drive_settings as cds

    _Rows.names, _Rows.last = [], {}
    state = {"went": None, "reason": "", "before": 0.0}
    real_run = cd.run

    def show(_, image):
        x = _Rows.last
        now, driving = time.perf_counter(), x["state"] == "DRIVING"
        if driving and state["went"] is None:
            state["went"] = now
        if not driving and state["went"] is not None:
            state["before"], state["went"] = state["before"] + now - state["went"], None
        clock = state["before"] + (now - state["went"] if state["went"] else 0)
        screen.show(image, {"wheel": float(x["wheel"]), "speed": float(x["speed"]), "state": x["state"],
                            "source": x["source"], "confidence": float(x["confidence"]), "time": clock,
                            "measured": float(x["measured_speed"]) if x["measured_speed"] else None,
                            "wanted": float(x["wanted_speed"])})

    def run(src, car, out, *args, **kw):
        send({"type": "started", "folder": relative(out)})
        summary = real_run(src, car, out, *args, **kw)
        screen.flush()
        send({"type": "saving"})
        state["result"] = {"folder": relative(out), "driving_seconds": summary["driving_seconds"],
                           "stops": summary["stops"], "fps": summary["loop_fps"]}
        return summary

    # Replaced in this program only; the files of the driving programs are not changed.
    cv2.imshow, cv2.destroyAllWindows = show, lambda: None
    cd.csv = types.SimpleNamespace(writer=_Rows)
    cd.read_key, cd.run = keys.pop, run
    problem = []
    for module in (cd, cds):
        def opened(url, _make=module.LiveSource):
            try:
                return _make(url)
            except RuntimeError as e:
                problem.append(str(e))
                raise
        module.LiveSource = opened
    drive = ["--drive"] if job.get("drive") else []
    if job["settings"] == "v3.13":
        sys.argv, main = ["car_drive.py", *drive], cd.main
    else:
        sys.argv, main = ["car_drive_settings.py", "--settings", str(ROOT / "settings" / job["settings"]),
                          "--speed", str(int(job["percent"])), *drive], cds.main
    code = main()
    if problem:
        send({"type": "error", "text": "No video from the car. Turn the car on, connect this computer to the car's "
                                       "WiFi network, and try again."})
    elif code or "result" not in state:
        send({"type": "error", "text": "The run could not start. Details are in runs/ui/worker.log."})
    else:
        send({"type": "done", **state["result"]})


# ---------------------------------------------------------------- a recorded video

def run_video(job: dict) -> None:
    import run as offline

    path = Path(job["path"])
    cap = cv2.VideoCapture(str(path))
    fps, total = cap.get(cv2.CAP_PROP_FPS) or 25.0, int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    opened = cap.isOpened()
    cap.release()
    if not opened:
        send({"type": "error", "text": "This file could not be opened as a video. Try an MP4 file."})
        return
    n, last = 0, {}
    real_step = offline.CombinedPipeline.step

    def step(self, image):
        lane, cmd = real_step(self, image)
        last.update(wheel=cmd.wheel, speed=cmd.speed, confidence=lane.confidence, source=self.detector.last_source)
        return lane, cmd

    def show(_, image):
        nonlocal n
        n += 1
        screen.show(image, {**last, "state": "CHECKING", "time": n / fps, "progress": n / total if total else None})

    offline.CombinedPipeline.step = step
    cv2.imshow, cv2.destroyAllWindows = show, lambda: None
    cv2.waitKey = lambda *_: ord("q") if keys.quit else -1
    folder = ROOT / "runs" / offline.__version__ / path.stem
    send({"type": "started", "folder": relative(folder)})
    sys.argv = ["run.py", "--video", str(path), "--show", "--overlay", "basic"]
    code = offline.main()
    screen.flush()
    if code:
        send({"type": "error", "text": "The video could not be checked. Details are in runs/ui/worker.log."})
        return
    s = json.loads((folder / "summary.json").read_text())
    send({"type": "done", "folder": relative(folder), "frames": s["frames"], "ms": s["proc_mean_ms"],
          "line": s.get("frames_with_yellow_line"), "stopped": keys.quit})


# ---------------------------------------------------------------- the simulators

def _map(texture: np.ndarray, size: int = 700) -> None:
    k = size / max(texture.shape[:2])
    small = cv2.resize(texture, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    jpeg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
    send({"type": "map", "w": small.shape[1], "h": small.shape[0], "image": base64.b64encode(jpeg).decode()})


def _recorder(name: str, fps: float, size: tuple[int, int], info: dict):
    from racer.recording.recorder import RunRecorder

    rec = RunRecorder(ROOT / "runs" / "sim", "ui", f"{time.strftime('%Y%m%d_%H%M%S')}_{name}", fps, size, info)
    send({"type": "started", "folder": relative(rec.folder)})
    return rec


def run_sim(job: dict) -> None:
    from racer.perception.combined import CombinedDetector
    from racer.recording.overlay import draw_overlay
    from racer.sim.drive import drive
    from racer.sim.simulator import SimParams, Simulator
    from racer.sim.track import TrackParams
    from racer.types import Frame

    seed, seconds = int(job["seed"]), float(job["seconds"])
    p = SimParams(track=TrackParams(seed=seed))
    sim, detector = Simulator(p), CombinedDetector()
    texture = sim.track.texture
    _map(texture)
    ppm, origin = sim.track.world_to_texture()
    th, tw = texture.shape[:2]
    rec = _recorder(f"track{seed}", p.fps, (p.camera.width, p.camera.height), {"mode": "simulation", "seed": seed})
    outs, was_out, start = 0, False, time.perf_counter()

    def on_frame(i, image, lane, cmd, truth, proc):
        nonlocal outs, was_out
        view = draw_overlay(image, lane, cmd)
        rec.write(Frame(image=image, index=i, timestamp=i / p.fps, fps=p.fps), cmd, view)
        outs, was_out = outs + (truth.out_of_lane and not was_out), truth.out_of_lane
        screen.show(view, {"wheel": cmd.wheel, "speed": cmd.speed, "state": "DRIVING", "time": truth.t,
                           "source": detector.last_source, "confidence": lane.confidence, "laps": truth.laps,
                           "out": bool(truth.out_of_lane), "outs": int(outs), "progress": truth.t / seconds,
                           "x": (truth.x - origin[0]) * ppm / tw, "y": (truth.y - origin[1]) * ppm / th,
                           "yaw": truth.yaw})
        if keys.quit:
            raise Stopped
        time.sleep(max(0.0, start + truth.t - time.perf_counter()))  # not faster than real time

    result = {}
    try:
        r = drive(sim, detector, seconds=seconds, on_frame=on_frame)
        result = {"laps": r.laps, "lap_times": r.lap_times_s, "outs": r.out_of_lane_events, "left": r.left_track,
                  "seconds": r.seconds}
    except Stopped:
        result = {"stopped": True, "outs": int(outs)}
    finally:
        rec.write_summary(result)
        rec.close()
    screen.flush()
    send({"type": "done", "folder": relative(rec.folder), **result})


def run_real(job: dict) -> None:
    import car_drive_settings as cds
    import sim_real
    from racer.recording.overlay import draw_overlay
    from racer.sim.real import PX, RealCarParams, RealSim
    from racer.types import Frame

    s = cds.load(cds.SETTINGS_HARD)
    seconds, fps = float(job["seconds"]), 20.0
    sim = RealSim(RealCarParams(), size=(800, 450))
    _map(sim.texture)
    th, tw = sim.texture.shape[:2]
    k = PX * sim.texture.shape[1] / sim.lane.shape[1]  # track units -> texture pixels
    detector, motion = cds.make_detector(s), cds.make_motion(s)
    controller = cds.make_controller(s, cds.make_controller_params(s))
    rec = _recorder("hard_track", fps, (sim.w, sim.h), {"mode": "simulation", "track": "real hard track"})
    outs, was_out, lost, laps, left, start = 0, False, 0.0, [], False, time.perf_counter()
    for i in range(int(seconds * fps)):  # the same loop as drive() in tools/sim_real.py
        if keys.quit:
            break
        image = sim.render()
        lane = detector.detect(image)
        motion.update(image, sim.t + 1)
        v = motion.speed if sim.t + 1 - motion.measured_t < 0.6 else None
        cmd = controller.step(lane, sim.w, sim.h, sim.t + 1, measured=v,
                              from_dashes=detector.last_source.startswith("dashes"))
        sim.command(cmd.wheel, round(sim_real.LOW + (sim_real.HIGH - sim_real.LOW) * cmd.speed / 100))
        m = sim.margin()
        outs, was_out = outs + (m < 0 and not was_out), m < 0
        if sim.progress >= len(laps) + 1:
            laps.append(sim.t)
        view = draw_overlay(image, lane, cmd)
        rec.write(Frame(image=image, index=i, timestamp=sim.t, fps=fps), cmd, view)
        screen.show(view, {"wheel": cmd.wheel, "speed": cmd.speed, "state": "DRIVING", "time": sim.t,
                           "source": detector.last_source, "confidence": lane.confidence, "laps": len(laps),
                           "out": bool(m < 0), "outs": int(outs), "progress": sim.t / seconds,
                           "x": sim.x * k / tw, "y": sim.y * k / th, "yaw": sim.yaw})
        lost = lost + 1 / fps if lane.confidence < controller.p.min_confidence else 0.0
        if lost > 2.5 or m < -4:
            left = True
            break
        sim.step(1 / fps)
        time.sleep(max(0.0, start + sim.t - time.perf_counter()))
    result = {"laps": len(laps), "lap_times": [round(float(x), 1) for x in np.diff([0] + laps)], "outs": int(outs),
              "left": left, "seconds": round(sim.t, 1), "stopped": keys.quit}
    rec.write_summary(result)
    rec.close()
    screen.flush()
    send({"type": "done", "folder": relative(rec.folder), **result})


def main() -> int:
    job = json.loads(os.environ["RACER_JOB"])
    try:
        {"car": run_car, "video": run_video, "sim": run_sim, "real": run_real}[job["mode"]](job)
    except Exception as e:  # noqa: BLE001 - whatever happened, the user must see that the run ended
        import traceback

        traceback.print_exc()
        send({"type": "error", "text": f"The run stopped because of an error: {type(e).__name__}. "
                                       "Details are in runs/ui/worker.log."})
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
