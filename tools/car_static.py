"""Step 2 with the real car: STATIC test, CAR LIFTED, WHEELS IN THE AIR (SRS test level 1).

    python tools/car_static.py               # with the live video
    python tools/car_static.py --no-video    # commands only (if the video is not working yet)

Put the car on a box so the wheels turn freely, then check, one at a time:
  1. Steering direction: press A. Do the front wheels turn LEFT? (If they turn right,
     the steering is inverted: write it down, invert_steering = True.)
  2. Straight: press C (Wheel 50). Are the wheels straight? If not, fix with [ and ]
     (trim, 1 byte per press) until they are.
  3. Full lock: hold A, then D, to the ends. Do the wheels reach the end before Wheel 0 / 100?
  4. Throttle: press W once at a time (1 byte per press, from 128 = stop). Press M at the
     FIRST value where the wheels start turning: that is throttle_start.
     Do they turn FORWARD? (If backward: invert_throttle = True.)
  5. Stop: press SPACE: do the wheels stop at once?
  6. Watchdog: while the wheels turn, press K (freeze the program for 2 s without sending
     commands). The program's watchdog must stop the car within about 0.5 s.
  7. Quit with Q: the car must stop.

Keys: type them in the video window OR in this console window (either keyboard layout):
  A / D   Wheel -10 / +10        C   Wheel 50 (straight)       [ / ]   trim -1 / +1 byte
  W / S   throttle byte +1 / -1  SPACE  stop the motor         M   mark "wheels start moving"
  K       freeze 2 s (watchdog test)                           Q / Esc  stop and quit

At the end: runs/car/static/<time>/calibration.json with the values found. Copy them into
CarParams (src/racer/car.py).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racer.car import CENTER, CarLink, CarParams  # noqa: E402
from racer.keys import read_key  # noqa: E402
from racer.sources.live import RTSP_URL, LiveSource  # noqa: E402

MAX_THROTTLE_STEP = 16  # never more than 128 +/- 16 in this tool: the car is a toy and the test is static


def main() -> int:
    ap = argparse.ArgumentParser(description="Static wheels-up test of the real car")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()

    print(__doc__.split("Keys")[0])
    input("Is the car LIFTED, wheels in the air? Press Enter to start (Ctrl+C to cancel) ")
    out = ROOT / "runs" / "car" / "static" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)

    src = None
    if not args.no_video:
        try:
            src = LiveSource(args.url)
        except RuntimeError as e:
            print(e)
            print("Continuing without video (commands only).")

    params = CarParams()
    car = CarLink(params)
    wheel, throttle = 50.0, CENTER
    marks, events = [], []
    last_key = "-"
    n = 0
    try:
        while True:
            car.send_raw(car.steering_byte(wheel), throttle)  # also refreshes the watchdog
            image = None
            if src is not None and src.alive:
                got = src.latest(n, timeout_s=0.05)
                if got is not None:
                    n, _, image = got
            if image is None:
                image = np.full((360, 640, 3), 40, np.uint8)  # no video: a gray panel
            view = image.copy()
            s_byte, t_byte = car.current
            lines = [f"Wheel {wheel:.0f}  -> steering byte {s_byte}  (straight = {params.steer_center})",
                     f"throttle byte {t_byte}  ({t_byte - CENTER:+d} from stop)",
                     f"packets sent {car.packets_sent}  watchdog stops {car.watchdog_stops}  last key {last_key!r}",
                     "A/D wheel  C center  [/] trim  W/S throttle  SPACE stop  M mark  K freeze  Q quit"]
            for i, t in enumerate(lines):
                cv2.putText(view, t, (10, 30 + 30 * i), 0, 0.65, (0, 255, 255), 2)
            cv2.imshow("car static test - CAR LIFTED", view)
            key = read_key(30)
            if key:
                last_key = key
                print(f"  key {key!r}  ->  Wheel {wheel:.0f}, throttle byte {throttle}")
            if key in ("\x1b", "q"):
                break
            if key == "a":
                wheel = max(0.0, wheel - 10)
            elif key == "d":
                wheel = min(100.0, wheel + 10)
            elif key == "c":
                wheel = 50.0
            elif key == "[":
                params.steer_center -= 1
            elif key == "]":
                params.steer_center += 1
            elif key == "w":
                throttle = min(CENTER + MAX_THROTTLE_STEP, throttle + 1)
            elif key == "s":
                throttle = max(CENTER - MAX_THROTTLE_STEP, throttle - 1)
            elif key == " ":
                throttle = CENTER
            elif key == "m":
                marks.append(throttle)
                print(f"  marked: wheels start moving at throttle byte {throttle} ({throttle - CENTER:+d})")
            elif key == "k":
                print("  freezing 2 s: the watchdog should stop the car...")
                stops = car.watchdog_stops
                time.sleep(2.0)
                result = ("not tested (motor was off)" if throttle == CENTER
                          else "stopped" if car.watchdog_stops > stops else "NOT STOPPED")
                events.append({"watchdog_test": result})
                print(f"  watchdog: {result}")
                throttle = car.current[1]  # stay stopped after the test
    finally:
        car.close()  # sends STOP several times
        if src is not None:
            src.close()
        cv2.destroyAllWindows()

    result = {
        "steer_center": params.steer_center,
        "throttle_marks": marks,
        "suggested_throttle_start": min((m for m in marks if m > CENTER), default=None),
        "events": events,
        "params_used": asdict(params),
        "to_fill_by_eye": {"invert_steering": "A turned the wheels left? (yes = False)",
                           "invert_throttle": "W turned the wheels forward? (yes = False)"},
    }
    (out / "calibration.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    print(f"Saved: {out / 'calibration.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
