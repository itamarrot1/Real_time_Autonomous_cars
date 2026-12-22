"""Measure how much the real car turns for each steering value (about 40 s).

    python tools/car_turn_test.py

Put the car on the floor with about 2 x 2 m of free space around it, facing something with
detail (furniture, not a blank wall). It drives short, slow bursts BY ITSELF, one steering
value each, and stops between them. Put it back in the middle during a pause if needed.
SPACE (or any key) = stop and quit.

The turn is measured from the video: when the car turns left, the far background moves right.
Also measured: the pull to one side when the steering is straight, and the delay from a
command until the picture starts to turn. Output: a table, and runs/car/turn/<time>/turn.json.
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
from racer.sources.live import RTSP_URL, LiveSource  # noqa: E402

# Steering bytes to try. The driving code uses 64..192; the byte itself allows 0..255, and
# the last pair checks whether the car turns more beyond 64..192.
STEER = (128, 96, 160, 64, 192, 1, 255)
FOV_DEG = 120.0  # width of the camera's view (from the product page), to turn pixels into degrees


class YawMeter:
    """Adds up the car's turn (degrees, right > 0) from frame-to-frame background motion."""

    def __init__(self):
        self._prev = None
        self.yaw = 0.0

    def add(self, image: np.ndarray) -> float:
        g = cv2.cvtColor(cv2.resize(image, (640, 360)), cv2.COLOR_BGR2GRAY)[20:185, 100:540]
        if self._prev is not None:
            p = cv2.goodFeaturesToTrack(self._prev, 150, 0.01, 6)
            if p is not None:
                q, ok, _ = cv2.calcOpticalFlowPyrLK(self._prev, g, p, None, winSize=(41, 41), maxLevel=4)
                dx = (q - p)[ok.ravel() == 1][:, 0, 0]
                if len(dx) > 8:
                    self.yaw -= float(np.median(dx)) * FOV_DEG / 640
        self._prev = g
        return self.yaw


def run(src, car, throttle: int, burst_s: float, pause_s: float) -> list[dict]:
    meter, n, results = YawMeter(), 0, []

    def phase(steer: int, thr: int, seconds: float, text: str):
        """Send one command for `seconds`; returns [(time, yaw)], or None to quit."""
        nonlocal n
        log, t0 = [], time.perf_counter()
        while (t := time.perf_counter() - t0) < seconds:
            got = src.latest(n, timeout_s=0.3)
            if got is None:
                car.send_raw(CENTER, CENTER)
                print("Video lost: stopped.")
                return None
            car.send_raw(steer, thr)
            n, _, image = got
            log.append((t, meter.add(image)))
            view = cv2.resize(image, (960, 540))
            cv2.putText(view, f"{text}  turned {meter.yaw - log[0][1]:+.0f} deg", (10, 40), 0, 1.0, (0, 0, 255), 2)
            cv2.imshow("turn test - SPACE stops", view)
            if read_key(1):
                car.send_raw(CENTER, CENTER)
                print("Stopped by key.")
                return None
        return log

    for s in STEER:
        if phase(s, CENTER, pause_s, f"pause, next: steering {s}") is None:
            break
        a = phase(s, throttle, burst_s, f"steering {s}")
        if a is None:
            break
        b = phase(s, CENTER, 0.6, "stopping")  # the video is late: the end of the turn arrives here
        if b is None:
            break
        t = np.array([x for x, _ in a] + [x + burst_s for x, _ in b])
        yaw = np.array([y for _, y in a] + [y for _, y in b])
        yaw -= yaw[0]
        rate = np.gradient(np.interp(np.arange(0, t[-1], 0.1), t, yaw), 0.1)
        moved = np.flatnonzero(np.abs(yaw) > 1.0)
        results.append({"steering_byte": s, "turned_deg": round(float(yaw[-1]), 1),
                        "turn_rate_deg_s": round(float(np.sign(yaw[-1]) * np.percentile(np.abs(rate), 80)), 1),
                        "delay_s": round(float(t[moved[0]]), 2) if len(moved) else None})
        print(f"  steering {s:3d}: turned {yaw[-1]:+6.1f} deg, about {results[-1]['turn_rate_deg_s']:+.0f} deg/s,"
              f" started after {results[-1]['delay_s']} s", flush=True)
    return results


def main() -> int:
    ap = argparse.ArgumentParser(description="Measure the real car's turning")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--throttle", type=int, default=148, help="throttle byte (148 = slow driving)")
    ap.add_argument("--burst", type=float, default=2.0, help="seconds of driving per steering value")
    args = ap.parse_args()
    print(__doc__.split("The turn is")[0])
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    try:
        input("Car on the floor, about 2 x 2 m free around it? Press Enter to start (Ctrl+C to cancel) ")
        print("right > 0, left < 0")
        with CarLink() as car:
            results = run(src, car, max(CENTER, min(CENTER + 32, args.throttle)), args.burst, 2.5)
    finally:
        src.close()
        cv2.destroyAllWindows()
    out = ROOT / "runs" / "car" / "turn" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / "turn.json").write_text(json.dumps({"throttle": args.throttle, "burst_s": args.burst, "results": results}, indent=2))
    print(f"Saved: {out / 'turn.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
