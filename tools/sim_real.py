"""Drive the REAL hard track in the simulator, with exactly the program that drives the car.

    python tools/sim_real.py                  # one 60 s run, with a video and a view from above
    python tools/sim_real.py --runs 8         # several runs, each with other random conditions
    python tools/sim_real.py --reverse        # the other driving direction

The track, the camera and the car's reactions were measured from our recordings (racer/sim/real.py).
Output, in runs/sim_real/<version>/: run<N>.mp4, from_above.jpg (red = a wheel is out of the lane), results.csv
"""
from __future__ import annotations

import argparse
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racer import __version__  # noqa: E402
from racer.control.path import PathController, PathControllerParams  # noqa: E402
from racer.perception.combined import CombinedDetector  # noqa: E402
from racer.perception.motion import MotionEstimator  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.sim.real import PX, RealCarParams, RealSim  # noqa: E402

LOW, HIGH = 138, 160  # throttle bytes at Speed 0 and 100, as in tools/car_drive.py


def conditions(seed: int) -> dict:
    """Run 0: the car as measured. Other runs: a slightly different car, battery, delay and light."""
    if seed == 0:
        return {"car": {}, "light": 1.0, "fps": 20.0}
    r = np.random.default_rng(1000 + seed)
    return {"car": {"steer_gain": r.uniform(0.95, 1.05), "steer_bias": r.uniform(-2, 2), "delay": r.uniform(0.16, 0.25),
                    "battery": r.uniform(-1.0, 1.0)},
            "light": r.uniform(0.75, 1.1), "fps": r.uniform(17, 22)}


def drive(seed: int = 0, seconds: float = 60.0, params: dict | None = None, video: Path | None = None,
          reverse: bool = False, cond: dict | None = None, controller=None, lens=None, size=(1280, 720)) -> dict:
    cv2.setNumThreads(1)
    cond = cond or conditions(seed)
    sim = RealSim(RealCarParams(**cond["car"]), seed=seed, reverse=reverse, light=cond["light"], lens=lens, size=size)
    detector, motion = CombinedDetector(), MotionEstimator()
    controller = controller or PathController(PathControllerParams(**(params or {})))
    dt = 1 / cond["fps"]
    out = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), cond["fps"], (sim.w, sim.h)) if video else None
    path, laps, outs, was_out, lost_t, reason = [], [], 0, False, 0.0, ""
    for i in range(int(seconds / dt)):
        image = sim.render()
        lane = detector.detect(image)
        motion.update(image, sim.t + 1)
        v = motion.speed if sim.t + 1 - motion.measured_t < 0.6 else None
        cmd = controller.step(lane, sim.w, sim.h, sim.t + 1, measured=v,
                              from_dashes=detector.last_source.startswith("dashes"))
        sim.command(cmd.wheel, round(LOW + (HIGH - LOW) * cmd.speed / 100))
        m = sim.margin()
        path.append((sim.t, sim.x, sim.y, sim.yaw, m, sim.v, cmd.wheel, sim.progress))
        if m < 0 and not was_out:
            outs += 1
        was_out = m < 0
        if sim.progress >= len(laps) + 1:
            laps.append(sim.t)
        if out:
            view = draw_overlay(image, lane, cmd)
            text = f"time {sim.t:.1f} s  lap {len(laps) + 1}  " + ("OUT OF LANE" if m < 0 else "in lane")
            cv2.putText(view, text, (10, sim.h - 15), 0, 0.8, (0, 0, 255) if m < 0 else (0, 140, 0), 2)
            out.write(view)
        lost_t = lost_t + dt if lane.confidence < controller.p.min_confidence else 0.0
        if lost_t > 2.5 or m < -4:
            reason = "lost the lane"
            break
        sim.step(dt)
    if out:
        out.release()
    p = np.array(path)
    return {"seed": seed, "laps": round(sim.progress, 2), "first_lap_s": round(laps[0], 1) if laps else None,
            "times_out": outs, "seconds_out": round(float((p[:, 4] < 0).sum() * dt), 1),
            "worst_margin": round(float(p[:, 4].min()), 2), "stopped": reason, "path": p}


def draw_from_above(results: list[dict], file: Path) -> None:
    sim = RealSim()
    view = cv2.resize(sim.texture, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    for r in results:
        p = r["path"]
        for a, b in zip(p[:-1], p[1:]):
            color = (0, 0, 255) if b[4] < 0 else (0, 130, 0)
            cv2.line(view, tuple(int(c * PX) for c in a[1:3]), tuple(int(c * PX) for c in b[1:3]), color, 2, cv2.LINE_AA)
    cv2.imencode(".jpg", view)[1].tofile(file)  # imwrite fails on Hebrew paths


def _job(args):
    return drive(args[0], args[1], video=args[2], reverse=args[3])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=int, default=1, help="number of runs; run 0 is the car as measured")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--reverse", action="store_true", help="drive the track the other way round")
    a = ap.parse_args()
    folder = ROOT / "runs" / "sim_real" / (__version__ + ("_reverse" if a.reverse else ""))
    folder.mkdir(parents=True, exist_ok=True)
    jobs = [(s, a.seconds, folder / f"run{s}.mp4" if s == 0 else None, a.reverse) for s in range(a.runs)]
    with ProcessPoolExecutor(min(3, a.runs)) as pool:
        results = list(pool.map(_job, jobs))
    draw_from_above(results, folder / "from_above.jpg")
    with open(folder / "results.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([k for k in results[0] if k != "path"])
        for r in results:
            row = [v for k, v in r.items() if k != "path"]
            w.writerow(row)
            print(dict(zip([k for k in r if k != "path"], row)))
    good = sum(r["times_out"] == 0 and r["laps"] >= 1 for r in results)
    print(f"\nFull lap(s) without leaving the lane: {good} of {len(results)} runs. Folder: {folder}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
