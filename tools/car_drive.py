"""Step 3 with the real car: AUTONOMOUS driving on the track (Live mode, gate to AT-3).

    python tools/car_drive.py            # WATCH: shows the yellow line and Wheel/Speed, sends NOTHING
    python tools/car_drive.py --drive    # DRIVE: the car starts only when you press G

Start with WATCH: push the car along the track by hand and check that the yellow line
stays on the lane center. Only then use --drive.

Every camera frame: newest image -> CombinedDetector -> SimpleController -> UDP command.

The car stops when:
  - you press SPACE, or any key that is not listed below;
  - the lane is lost (no line, or low confidence) for longer than --lost-s;
  - no new video frame arrives for longer than --lost-s;
  - the program hangs (the watchdog in racer/car.py);
  - --seconds have passed since G, or the program ends.
After any stop it stays stopped until you press G again.
NOTE: the detector can be confident and still wrong. Keep a finger on SPACE.

Keys (video window or console window, either keyboard layout):
  G  go        SPACE  stop        W / S  faster / slower (throttle byte +1 / -1)
  ] / [  stronger / weaker steering (gain +0.1 / -0.1)        Q / Esc  stop and quit

Output: runs/car/drive/<time>/ with original.mp4, overlay.mp4, commands.csv
(time, frame, wheel, speed, state, confidence, source, throttle) and summary.json.
"""
from __future__ import annotations

import argparse
import csv
import json
import queue
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racer import __version__  # noqa: E402
from racer.car import CENTER, CarLink, CarParams  # noqa: E402
from racer.keys import read_key  # noqa: E402
from racer.perception.combined import CombinedDetector  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.sim.drive import make_controller  # noqa: E402
from racer.sources.live import RTSP_URL, LiveSource  # noqa: E402
from racer.types import Command  # noqa: E402

THROTTLE_CAP = CENTER + 24  # W can never go above this
THROTTLE_SPAN = 6  # throttle bytes between the slowest and the fastest driving speed
STOP = Command(wheel=50.0, speed=0.0)
# Slower than in the simulator (50 / 35), because of the delay. The real video delay is about
# 0.36 s, plus processing. Sim track 14, 30 s, distance from the lane center:
#   speed 50: delay 0.4 s -> max 19 cm (clean), 0.5 s -> swings wider and wider, leaves the track
#   speed 30: delay 0.5 s -> max 14 cm (clean), 0.6 s -> leaves the lane
# Speed 30 in the simulator is about 0.36 m/s: roughly 1 m in 3 s. Tune W / S to that pace.
LIVE_SPEED = {"speed_max": 30.0, "speed_min": 25.0}


class VideoRecorder:
    """Writes both videos in a background thread, so disk work does not slow the driving loop.
    The loop may skip camera frames; frames are repeated so the videos play at real speed."""

    def __init__(self, folder: Path, fps: float, size: tuple[int, int]):
        cc = cv2.VideoWriter_fourcc(*"mp4v")
        self._out = [cv2.VideoWriter(str(folder / n), cc, fps, size) for n in ("original.mp4", "overlay.mp4")]
        self._fps, self._written, self.dropped = fps, 0, 0
        self._q: queue.Queue = queue.Queue(maxsize=50)
        self._thread = threading.Thread(target=self._work)
        self._thread.start()

    def add(self, t: float, original: np.ndarray, overlay: np.ndarray) -> None:
        try:
            self._q.put_nowait((t, original, overlay))
        except queue.Full:
            self.dropped += 1  # the disk is too slow: lose a video frame, never delay driving

    def _work(self) -> None:
        while (item := self._q.get()) is not None:
            t, *images = item
            while self._written <= t * self._fps:
                for out, image in zip(self._out, images):
                    out.write(image)
                self._written += 1

    def close(self) -> None:
        self._q.put(None)
        self._thread.join()
        for out in self._out:
            out.release()


def run(src, car, out: Path, seconds: float = 60.0, lost_s: float = 0.5, k_offset=None) -> dict:
    """The driving loop. car=None: watch only, nothing is sent."""
    detector = CombinedDetector()
    gains = dict(LIVE_SPEED) if k_offset is None else {**LIVE_SPEED, "k_offset": k_offset}
    controller = make_controller(**gains)
    recorder = VideoRecorder(out, src.fps, (src.width, src.height))
    csv_file = open(out / "commands.csv", "w", newline="", encoding="utf-8")
    log = csv.writer(csv_file)
    log.writerow(["time", "frame", "wheel", "speed", "state", "confidence", "source", "throttle"])
    driving, reason = False, "press G to start" if car else "watch only"
    n, frames, t0 = 0, 0, time.perf_counter()
    good_t = go_t = t0
    drive_s, proc, stops = 0.0, [], []

    def stop(why: str) -> None:
        nonlocal driving, reason, drive_s
        if driving:
            drive_s += time.perf_counter() - go_t
            stops.append({"time": round(time.perf_counter() - t0, 2), "reason": why})
            print(f"  STOP: {why}")
        driving, reason = False, why
        if car:
            car.send(STOP)

    try:
        while True:
            got = src.latest(n, timeout_s=lost_s)
            if got is None:
                stop("no new video frame")
                if not src.alive:
                    break
                if read_key(1) in ("q", "\x1b"):
                    break
                continue
            n, arrival, image = got
            start = time.perf_counter()
            lane = detector.detect(image)
            cmd = controller.step(lane, src.width, src.height)
            now = time.perf_counter()
            proc.append(now - start)

            # ---- safety: decide whether the car may move ----
            if lane.center_fit is not None and lane.confidence >= controller.p.min_confidence:
                good_t = now
            if driving:
                if car.watchdog_stops > watchdog0:
                    stop("the program was too slow (watchdog)")
                elif now - good_t > lost_s:
                    stop("lane lost")
                elif now - go_t > seconds:
                    stop(f"{seconds:.0f} s finished")
            sent = cmd if driving or not car else STOP
            if car:
                car.send(sent)

            # ---- show and record ----
            state = "DRIVING" if driving else "WATCH" if not car else "STOPPED"
            view = draw_overlay(image, lane, sent if driving else cmd)
            info = [f"{state}" + ("" if driving else f": {reason}"),
                    f"{detector.last_source}  gain {controller.p.k_offset:.1f}  {proc[-1] * 1000:.0f} ms"]
            if car:
                info.append(f"throttle {car.current[1]} (straight: {car.throttle_byte(LIVE_SPEED['speed_max'])})"
                            f"  time {now - go_t if driving else 0:.1f} s")
            for i, text in enumerate(info):
                cv2.putText(view, text, (10, src.height - 15 - 32 * i), 0, 0.8,
                            (0, 0, 255) if driving else (0, 140, 255), 2)
            recorder.add(arrival - t0, image, view)
            log.writerow([f"{arrival - t0:.3f}", n, f"{sent.wheel:.1f}", f"{sent.speed:.1f}", state,
                          f"{lane.confidence:.2f}", detector.last_source, car.current[1] if car else ""])
            frames += 1
            cv2.imshow("car drive", cv2.resize(view, (960, int(960 * src.height / src.width))))

            # ---- keys ----
            key = read_key(1)
            if key in ("q", "\x1b"):
                break
            if key in ("[", "]"):
                controller.p.k_offset = max(0.1, round(controller.p.k_offset + (0.1 if key == "]" else -0.1), 2))
            elif not car or not key:
                pass
            elif key in ("w", "s"):
                top = car.p.throttle_max + (1 if key == "w" else -1)
                car.p.throttle_max = max(CENTER + THROTTLE_SPAN + 1, min(THROTTLE_CAP, top))
                car.p.throttle_start = car.p.throttle_max - THROTTLE_SPAN
            elif key == "g":
                if not driving and time.perf_counter() - good_t <= lost_s:
                    controller = make_controller(**LIVE_SPEED, k_offset=controller.p.k_offset)  # start from standstill
                    driving, go_t, watchdog0 = True, time.perf_counter(), car.watchdog_stops
                    print("  GO")
                elif not driving:
                    reason = "cannot start: no lane found"
            else:
                stop("stopped by key")
    finally:
        if car:
            stop("program ended")
            car.close()  # first of all: stop the car
        src.close()
        recorder.close()
        csv_file.close()
        cv2.destroyAllWindows()
    total = time.perf_counter() - t0
    ms = np.array(proc or [np.nan]) * 1000
    summary = {"version": __version__, "mode": "drive" if car else "watch", "seconds": round(total, 1),
               "driving_seconds": round(drive_s, 1), "stops": stops, "frames_processed": frames,
               "loop_fps": round(frames / total, 1), "proc_ms_mean": round(float(ms.mean()), 1),
               "proc_ms_p99": round(float(np.percentile(ms, 99)), 1), "video_frames_dropped": recorder.dropped,
               "k_offset": controller.p.k_offset, "throttle_max": car.p.throttle_max if car else None}
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description="Autonomous driving of the real car")
    ap.add_argument("--drive", action="store_true", help="allow sending commands (default: watch only)")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--seconds", type=float, default=60.0, help="stop this long after G")
    ap.add_argument("--throttle", type=int, default=CarParams.throttle_max, help="throttle byte at Speed 100")
    ap.add_argument("--k-offset", type=float, default=None, help="steering gain (default: from the simulator)")
    ap.add_argument("--lost-s", type=float, default=0.5, help="stop after this long without a lane or video")
    args = ap.parse_args()
    top = max(CENTER + THROTTLE_SPAN + 1, min(THROTTLE_CAP, args.throttle))

    print(__doc__.split("Output:")[0])
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    out = ROOT / "runs" / "car" / "drive" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    car = CarLink(CarParams(throttle_start=top - THROTTLE_SPAN, throttle_max=top)) if args.drive else None
    summary = run(src, car, out, args.seconds, args.lost_s, args.k_offset)
    print(json.dumps(summary, indent=2))
    print(f"Saved: {out}")
    if car:
        print(f"Same settings next time:  --drive --throttle {summary['throttle_max']} --k-offset {summary['k_offset']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
