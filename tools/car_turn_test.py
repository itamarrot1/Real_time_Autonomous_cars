"""Measure how sharply the real car turns for each steering value (about 50 s).

    python tools/car_turn_test.py

Put the car ON THE MAT, where it sees dashes or lines, with about 1.5 x 1.5 m free around it.
It drives short, slow bursts BY ITSELF, one steering value each, and stops between them.
Put it back in the middle during a pause if needed.
SPACE (or any key) = stop and quit.

For each value: the turning radius = distance driven / angle turned, both measured from the
video (perception/motion.py), in camera heights. Smaller = sharper. The radius does not depend
on how fast the car happened to drive (the first version of this tool measured only the angle).
Output: a table, and runs/car/turn/<time>/turn.json + raw.mp4.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racer.car import CENTER, CarLink  # noqa: E402
from racer.keys import read_key  # noqa: E402
from racer.perception.motion import MotionEstimator  # noqa: E402
from racer.sources.live import RTSP_URL, LiveSource  # noqa: E402

# Steering bytes to try, twice each. The driving code uses 24..192 (Wheel 0..100, straight = 108).
# Question: does the car turn sharper beyond 192 (right) and below 24 (left)?
STEER = (192, 225, 255, 24, 1) * 2
SETTLE_S = 0.9  # ignore the start of a burst: the command's delay (0.5 s) and the wheels turning


def run(src, car, throttle: int, burst_s: float, pause_s: float, writer) -> list[dict]:
    n, results = 0, []

    def phase(steer: int, thr: int, seconds: float, text: str):
        """Send one command for `seconds`. Returns (distance, angle) driven after SETTLE_S; None = quit."""
        nonlocal n
        motion, t0, last = MotionEstimator(smooth_s=0.01), time.perf_counter(), None
        distance = angle = 0.0
        while (t := time.perf_counter() - t0) < seconds:
            got = src.latest(n, timeout_s=0.3)
            if got is None:
                car.send_raw(CENTER, CENTER)
                print("Video lost: stopped.")
                return None
            car.send_raw(steer, thr)
            n, _, image = got
            writer.write(image)
            motion.update(image, t)
            if last is not None and t > SETTLE_S and motion.speed is not None:
                distance += max(0.0, motion.speed) * (t - last)
                angle += motion.turn_rate * (t - last)
            last = t
            view = cv2.resize(image, (960, 540))
            cv2.putText(view, text, (10, 40), 0, 1.0, (0, 0, 255), 2)
            cv2.imshow("turn test - SPACE stops", view)
            if read_key(1):
                car.send_raw(CENTER, CENTER)
                print("Stopped by key.")
                return None
        return distance, angle

    for s in STEER:
        if phase(s, CENTER, pause_s, f"pause, next: steering {s}") is None:
            break
        got = phase(s, throttle, burst_s, f"steering {s}")
        if got is None:
            break
        distance, angle = got
        ok = distance > 0.5 and abs(angle) > 0.05  # else: it hardly moved, nothing to learn
        results.append({"steering_byte": s, "distance": round(distance, 2), "turned_deg": round(float(np.degrees(angle)), 1),
                        "radius": round(distance / abs(angle), 2) if ok else None})
        print(f"  steering {s:3d}: drove {distance:4.1f}, turned {np.degrees(angle):+6.1f} deg, radius"
              f" {results[-1]['radius'] if ok else 'not measured (hardly moved)'}", flush=True)
    car.send_raw(CENTER, CENTER)
    print("\nAverage radius (smaller = sharper):")
    for s in sorted({r["steering_byte"] for r in results}):
        rs = [r["radius"] for r in results if r["steering_byte"] == s and r["radius"]]
        print(f"  steering {s:3d}: {np.mean(rs):.2f}" if rs else f"  steering {s:3d}: -")
    return results


def main() -> int:
    ap = argparse.ArgumentParser(description="Measure the real car's turning")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--throttle", type=int, default=148, help="throttle byte (148 = slow driving)")
    ap.add_argument("--burst", type=float, default=2.2, help="seconds of driving per steering value")
    args = ap.parse_args()
    print(__doc__.split("For each value")[0])
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    out = ROOT / "runs" / "car" / "turn" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    try:
        input("Car on the mat, about 1.5 x 1.5 m free around it? Press Enter to start (Ctrl+C to cancel) ")
        print("right > 0, left < 0")
        writer = cv2.VideoWriter(str(out / "raw.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 25, (src.width, src.height))
        with CarLink() as car:
            results = run(src, car, max(CENTER, min(CENTER + 32, args.throttle)), args.burst, 2.5, writer)
        writer.release()
    finally:
        src.close()
        cv2.destroyAllWindows()
    (out / "turn.json").write_text(json.dumps({"throttle": args.throttle, "burst_s": args.burst, "results": results}, indent=2))
    print(f"Saved: {out / 'turn.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
