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
from dataclasses import asdict
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from racer import __version__  # noqa: E402
from racer.perception.combined import CombinedDetector  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.recording.recorder import RunRecorder  # noqa: E402
from racer.sim.drive import CLOSED_LOOP_GAINS, MiniMap, drive, make_controller  # noqa: E402
from racer.sim.simulator import SimParams, Simulator  # noqa: E402
from racer.sim.track import TrackParams  # noqa: E402
from racer.types import Frame  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0, help="track seed (same seed = same track)")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--latency", type=float, default=None, help="command latency, s (default: car model)")
    ap.add_argument("--max-speed", type=float, default=None, help="car speed at Speed 100, m/s")
    # Closed-loop gains: see CLOSED_LOOP_GAINS in racer/sim/drive.py.
    ap.add_argument("--k-offset", type=float, default=CLOSED_LOOP_GAINS["k_offset"])
    ap.add_argument("--k-heading", type=float, default=CLOSED_LOOP_GAINS["k_heading"])
    ap.add_argument("--speed-max", type=float, default=CLOSED_LOOP_GAINS["speed_max"], help="controller's top Speed, %%")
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
    controller = make_controller(k_offset=args.k_offset, k_heading=args.k_heading, speed_max=args.speed_max)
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

    def on_frame(i, image, lane, cmd, truth, proc):
        overlay = draw_overlay(image, lane, cmd, level="basic",
                               lookahead_y=controller.lookahead_y(H), fps=1.0 / max(proc, 1e-6))
        minimap.draw(overlay, truth)
        state = "OUT OF LANE" if truth.out_of_lane else "in lane"
        cv2.putText(overlay, f"t {truth.t:5.1f}s  laps {truth.laps}  {state}", (10, H - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255) if truth.out_of_lane else (0, 160, 0), 2)
        recorder.write(Frame(image=image, index=i, timestamp=i / fps, fps=fps), cmd, overlay)
        if i % max(1, n_frames // 9) == 0:
            recorder.add_snapshot(i, overlay)
        if args.show:
            cv2.imshow("sim", overlay)
            cv2.waitKey(1)

    res = drive(sim, detector, controller, seconds=args.seconds, on_frame=on_frame)
    if res.left_track:
        print(f"Stopped at {res.seconds:.1f}s: the car left the track")
    recorder.close()
    if args.show:
        cv2.destroyAllWindows()
    summary = {k: v for k, v in asdict(res).items() if k != "extra"}
    recorder.write_summary(summary)
    print("Summary:")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
