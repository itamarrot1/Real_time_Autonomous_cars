"""Drive the simulated car with our own pipeline, in a closed loop (gate b).

    python tools/sim_drive.py --seed 0 --seconds 60

Every frame: the simulator renders the FPV image -> CombinedDetector finds the lane ->
SimpleController computes Wheel/Speed -> the command goes back to the simulated car.
The same detector and controller run on the recorded videos (run.py); nothing is changed
for the simulator.

Lock-step: simulated time advances 1/fps per frame, however long the processing takes.

Output, in runs/sim/<version>/seed<N>/ (same files as run.py):
  overlay.mp4   FPV view with the yellow line and the commands, plus a top-down map
  commands.csv  time, frame, wheel, speed
  info.json     all parameters;  summary.json  laps, lap times, out-of-lane, timing
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from racer import __version__  # noqa: E402
from racer.control.simple import SimpleController, SimpleControllerParams  # noqa: E402
from racer.perception.combined import CombinedDetector  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.recording.recorder import RunRecorder  # noqa: E402
from racer.sim.simulator import SimParams, Simulator, Truth  # noqa: E402
from racer.sim.track import TrackParams  # noqa: E402
from racer.types import Frame  # noqa: E402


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

    def draw(self, image: np.ndarray, truth: Truth) -> None:
        self.path.append((self._px(truth.x, truth.y), truth.out_of_lane))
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


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0, help="track seed (same seed = same track)")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--latency", type=float, default=None, help="command latency, s (default: car model)")
    ap.add_argument("--max-speed", type=float, default=None, help="car speed at Speed 100, m/s")
    # Controller gains for the closed loop. The SimpleController defaults were set by eye on
    # recorded videos (open loop) and oscillate in closed loop; these come from a sweep on
    # track seeds 0-2 (no out-of-lane in 20 s). They depend on the car's max steering angle.
    ap.add_argument("--k-offset", type=float, default=0.6)
    ap.add_argument("--k-heading", type=float, default=0.3)
    ap.add_argument("--speed-max", type=float, default=60.0, help="controller's top Speed, %%")
    ap.add_argument("--runs-dir", default="runs/sim")
    ap.add_argument("--show", action="store_true", help="show the video while driving")
    args = ap.parse_args()

    params = SimParams(track=TrackParams(seed=args.seed))
    if args.latency is not None:
        params.car.latency = args.latency
    if args.max_speed is not None:
        params.car.max_speed = args.max_speed
    sim = Simulator(params)
    detector = CombinedDetector()
    controller = SimpleController(SimpleControllerParams(
        k_offset=args.k_offset, k_heading=args.k_heading, speed_max=args.speed_max))
    W, H, fps = params.camera.width, params.camera.height, params.fps
    recorder = RunRecorder(
        args.runs_dir, version=__version__, name=f"seed{args.seed}", fps=fps, size=(W, H),
        info={"version": __version__, "mode": "simulation", "sim": asdict(params),
              "detector": {"combined": asdict(detector.p), "dashes": asdict(detector.dashes.p),
                           "fallback": asdict(detector.fallback.p)},
              "controller": asdict(controller.p)},
    )
    minimap = MiniMap(sim)
    print(f"Track seed {args.seed}: {sim.track.length:.1f} m per lap. Run folder: {recorder.folder}")

    n_frames = int(round(args.seconds * fps))
    times, offsets, out_frames, lap_frames = [], [], 0, []
    out_events, was_out, laps = 0, False, 0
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
        out_frames += truth.out_of_lane
        out_events += truth.out_of_lane and not was_out
        was_out = truth.out_of_lane
        if truth.laps > laps:
            laps = truth.laps
            lap_frames.append(i + 1)

        overlay = draw_overlay(image, lane, cmd, level="basic",
                               lookahead_y=controller.lookahead_y(H), fps=1.0 / max(proc, 1e-6))
        minimap.draw(overlay, truth)
        state = "OUT OF LANE" if truth.out_of_lane else "in lane"
        cv2.putText(overlay, f"t {truth.t:5.1f}s  laps {truth.laps}  {state}", (10, H - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255) if truth.out_of_lane else (0, 160, 0), 2)
        frame = Frame(image=image, index=i, timestamp=i / fps, fps=fps)
        recorder.write(frame, cmd, overlay)
        if i % max(1, n_frames // 9) == 0:
            recorder.add_snapshot(i, overlay)
        if args.show:
            cv2.imshow("sim", overlay)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        if abs(truth.offset) > 1.0:  # far off the track: nothing more to learn from this run
            print(f"Stopped at {truth.t:.1f}s: the car left the track")
            break

    recorder.close()
    if args.show:
        cv2.destroyAllWindows()
    t = np.array(times) * 1000
    off = np.abs(np.array(offsets))
    lap_times = np.diff([0] + lap_frames) / fps
    summary = {
        "seconds": round(truth.t, 2),
        "track_length_m": round(sim.track.length, 2),
        "laps": laps,
        "lap_times_s": [round(float(x), 2) for x in lap_times],
        "progress_m": round(truth.progress, 2),
        "mean_speed_mps": round(truth.progress / max(truth.t, 1e-6), 3),
        "out_of_lane_events": int(out_events),
        "out_of_lane_time_s": round(out_frames / fps, 2),
        "offset_mean_m": round(float(off.mean()), 3),
        "offset_max_m": round(float(off.max()), 3),
        "proc_mean_ms": round(float(t.mean()), 2),
        "proc_p99_ms": round(float(np.percentile(t, 99)), 2),
    }
    recorder.write_summary(summary)
    print("Summary:")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
