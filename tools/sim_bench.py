"""Benchmark the driving pipeline on many simulated tracks (FR-TRN-4, FR-TRN-7, NFR-ROB-1).

    python tools/sim_bench.py                      # dev set: track seeds 0-19, 60 s each
    python tools/sim_bench.py --set test           # test set: seeds 1000-1049 (do not tune on it)
    python tools/sim_bench.py --seeds 0-4 --seconds 30
    python tools/sim_bench.py --k-offset 0.5 --name gains_try   # compare a change

Runs headless and in parallel, with exactly the same detector and controller as
tools/sim_drive.py. For each track it reports laps, lap times, clean laps (no wheel out of
the lane during the lap) and lane exits. Same seeds -> same tracks, so two runs can be
compared fairly.

Output, in runs/sim_bench/<version>/<name>/:
  results.csv    one row per track
  summary.json   totals and the pass/fail of the targets below
  failures.jpg   for every track with a lane exit: the view 1 s before and at the first exit

Targets (docs/SRS.md):
  NFR-ROB-1  first lap without leaving the lane on >= 90% of the tracks
  AT-2       3 clean laps in a row (gate b)
"""
from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import sys
import time
from collections import deque
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from racer import __version__  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.sim.drive import CLOSED_LOOP_GAINS, MiniMap, drive, make_controller  # noqa: E402
from racer.sim.simulator import SimParams, Simulator  # noqa: E402
from racer.sim.track import TrackParams  # noqa: E402

SETS = {"dev": range(0, 20), "test": range(1000, 1050)}
ROB1_TARGET = 0.9  # NFR-ROB-1
STREAK_TARGET = 3  # AT-2


def parse_seeds(text: str) -> list[int]:
    """'0-19', '0,3,7' or '0-4,10'."""
    out: list[int] = []
    for part in text.split(","):
        a, _, b = part.strip().partition("-")
        out.extend(range(int(a), int(b) + 1) if b else [int(a)])
    return out


def run_one(job: dict) -> dict:
    """One track (runs in a worker process)."""
    cv2.setNumThreads(1)  # the workers already run in parallel
    seed = job["seed"]
    params = SimParams(track=TrackParams(seed=seed))
    if job["latency"] is not None:
        params.car.latency = job["latency"]
    if job["max_speed"] is not None:
        params.car.max_speed = job["max_speed"]
    sim = Simulator(params)
    controller = make_controller(**job["gains"])
    H = params.camera.height
    minimap = MiniMap(sim, width=200)
    recent: deque = deque(maxlen=int(params.fps) + 1)  # the last second, to show what led to the exit
    shots: list[np.ndarray] = []

    def picture(i, image, lane, cmd, truth, label):
        img = draw_overlay(image, lane, cmd, level="basic", lookahead_y=controller.lookahead_y(H))
        minimap.draw(img, truth, add=False)
        cv2.putText(img, f"seed {seed}  t {truth.t:.1f}s  {label}", (10, H - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        return img

    def on_frame(i, image, lane, cmd, truth, proc):
        minimap.add(truth)
        recent.append((i, image, lane, cmd, truth))
        if job["snapshots"] and truth.out_of_lane and not shots:
            before = recent[0]
            shots.append(picture(*before, label="1 s before"))
            shots.append(picture(i, image, lane, cmd, truth, label="FIRST EXIT"))

    t0 = time.perf_counter()
    res = drive(sim, controller=controller, seconds=job["seconds"], on_frame=on_frame)
    row = asdict(res)
    row.update(seed=seed, first_lap_clean=res.first_lap_clean, clean_streak=res.clean_streak,
               n_clean_laps=int(sum(res.clean_laps)), wall_s=round(time.perf_counter() - t0, 1))
    return {"row": row, "shots": shots}


def contact_sheet(rows: list[list[np.ndarray]], width: int = 1280) -> np.ndarray:
    lines = []
    for pair in rows:
        line = np.hstack(pair)
        k = width / line.shape[1]
        lines.append(cv2.resize(line, (width, int(line.shape[0] * k)), interpolation=cv2.INTER_AREA))
    return np.vstack(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", choices=sorted(SETS), default="dev", help="named set of track seeds")
    ap.add_argument("--seeds", help="explicit seeds instead of --set, e.g. 0-19 or 0,3,7")
    ap.add_argument("--seconds", type=float, default=60.0, help="driving time per track (the race is 60 s)")
    ap.add_argument("--jobs", type=int, default=max(1, (mp.cpu_count() or 2) - 1), help="parallel workers")
    ap.add_argument("--latency", type=float, default=None, help="command latency, s (default: car model)")
    ap.add_argument("--max-speed", type=float, default=None, help="car speed at Speed 100, m/s")
    ap.add_argument("--k-offset", type=float, default=CLOSED_LOOP_GAINS["k_offset"])
    ap.add_argument("--k-heading", type=float, default=CLOSED_LOOP_GAINS["k_heading"])
    ap.add_argument("--speed-max", type=float, default=CLOSED_LOOP_GAINS["speed_max"], help="controller's top Speed, %%")
    ap.add_argument("--bend-gain", type=float, default=None, help="how strongly bends reduce Speed (controller default if not set)")
    ap.add_argument("--name", help="output folder name (default: the set name, or 'custom')")
    ap.add_argument("--no-snapshots", action="store_true", help="skip failures.jpg (a bit faster)")
    ap.add_argument("--runs-dir", default=str(ROOT / "runs" / "sim_bench"))
    args = ap.parse_args()

    seeds = parse_seeds(args.seeds) if args.seeds else list(SETS[args.set])
    name = args.name or ("custom" if args.seeds else args.set)
    gains = {"k_offset": args.k_offset, "k_heading": args.k_heading, "speed_max": args.speed_max}
    if args.bend_gain is not None:
        gains["bend_gain"] = args.bend_gain
    jobs = [{"seed": s, "seconds": args.seconds, "latency": args.latency, "max_speed": args.max_speed,
             "gains": gains, "snapshots": not args.no_snapshots} for s in seeds]
    out_dir = Path(args.runs_dir) / __version__ / name
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Version {__version__}: {len(seeds)} tracks x {args.seconds:.0f} s, {args.jobs} workers -> {out_dir}")

    t0 = time.perf_counter()
    results: list[dict] = []
    with mp.Pool(args.jobs) as pool:
        for r in pool.imap_unordered(run_one, jobs):
            row = r["row"]
            results.append(r)
            mark = "clean" if row["out_of_lane_events"] == 0 else f"OUT x{row['out_of_lane_events']} (first {row['first_out_s']}s)"
            print(f"  seed {row['seed']:>4}: {row['laps']} laps, {row['n_clean_laps']} clean, {mark}"
                  + ("  LEFT TRACK" if row["left_track"] else ""), flush=True)
    results.sort(key=lambda r: r["row"]["seed"])
    rows = [r["row"] for r in results]

    # --- results.csv ---
    cols = ["seed", "laps", "n_clean_laps", "clean_streak", "first_lap_clean", "out_of_lane_events",
            "first_out_s", "out_of_lane_time_s", "left_track", "lap_times_s", "seconds", "track_length_m",
            "progress_m", "offset_mean_m", "offset_max_m", "proc_mean_ms", "proc_p99_ms"]
    with open(out_dir / "results.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for row in rows:
            w.writerow({**row, "lap_times_s": " ".join(str(x) for x in row["lap_times_s"])})

    # --- summary.json ---
    n = len(rows)
    all_laps = [x for row in rows for x in row["lap_times_s"]]
    rob1 = sum(r["first_lap_clean"] for r in rows) / n
    streak = sum(r["clean_streak"] >= STREAK_TARGET for r in rows) / n
    summary = {
        "version": __version__, "tracks": n, "seeds": seeds, "seconds_per_track": args.seconds,
        "gains": gains, "latency_s": args.latency, "max_speed_mps": args.max_speed,
        "first_lap_clean_rate": round(rob1, 3),
        "meets_NFR_ROB_1 (>= 0.9)": rob1 >= ROB1_TARGET,
        "three_clean_laps_rate": round(streak, 3),
        "no_exit_at_all_rate": round(sum(r["out_of_lane_events"] == 0 for r in rows) / n, 3),
        "left_track_count": int(sum(r["left_track"] for r in rows)),
        "out_of_lane_events_total": int(sum(r["out_of_lane_events"] for r in rows)),
        "laps_mean": round(float(np.mean([r["laps"] for r in rows])), 2),
        "clean_laps_mean": round(float(np.mean([r["n_clean_laps"] for r in rows])), 2),
        "lap_time_mean_s": round(float(np.mean(all_laps)), 2) if all_laps else None,
        "proc_mean_ms": round(float(np.mean([r["proc_mean_ms"] for r in rows])), 2),
        "failed_seeds": [r["seed"] for r in rows if r["out_of_lane_events"] > 0],
        "wall_time_s": round(time.perf_counter() - t0, 1),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    # --- failures.jpg ---
    shots = [r["shots"] for r in results if r["shots"]]
    sheet = out_dir / "failures.jpg"
    if shots:
        ok, buf = cv2.imencode(".jpg", contact_sheet(shots), [cv2.IMWRITE_JPEG_QUALITY, 85])
        sheet.write_bytes(buf.tobytes())  # (cv2.imwrite fails on non-ASCII paths on Windows)
    elif sheet.exists():
        sheet.unlink()  # no failures this time: do not leave an old sheet behind

    print("Summary:")
    for k, v in summary.items():
        if k != "seeds":
            print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
