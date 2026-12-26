"""Step 3 with the real car: AUTONOMOUS driving on the track (Live mode, gate to AT-3).

    python tools/car_drive.py            # WATCH: shows the yellow line and Wheel/Speed, sends NOTHING
    python tools/car_drive.py --drive    # DRIVE: the car starts BY ITSELF when it sees the center dashes

Start with WATCH: push the car along the track by hand and check that the yellow line
stays on the lane center. Only then use --drive.

Every camera frame: newest image -> CombinedDetector -> PathController -> UDP command.

With --drive no key is needed: the car starts after seeing the center dashes for 1.5 s.
It stops, and continues BY ITSELF when the dashes are seen steadily again, when:
  - the lane is lost for longer than --lost-s (until then it follows the last line it saw,
    so a short loss in a turn does not stop it);
  - no center dashes are seen for 3 s (it probably left the track; see --no-dashes);
  - no new video frame arrives for 0.5 s, or the program hangs (watchdog in racer/car.py).
It stops and STAYS stopped until you press G when:
  - you press SPACE, or any key that is not listed below;
  - the car does not move for 4 s although the motor is on;
  - --seconds of the run have passed.
NOTE: the detector can be confident and still wrong. Keep a finger on SPACE.

Keys (video window or console window, either keyboard layout):
  SPACE  stop        G  go again        W / S  faster / slower on STRAIGHTS (wanted speed +0.1 / -0.1)
                                        E / D  faster / slower in TURNS
  ] / [  stronger / weaker steering (gain +0.1 / -0.1)        Q / Esc  stop and quit

Output: runs/car/drive/<time>/ with original.mp4, overlay.mp4, commands.csv
(time, frame, wheel, speed, state, confidence, source, throttle, measured_speed, wanted_speed) and summary.json,
plus race.csv: time, frame, wheel, speed for every frame of the videos.
Speeds are in camera heights per second; the program measures them from the video.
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
from racer.control.path import PathController, PathControllerParams  # noqa: E402
from racer.keys import read_key  # noqa: E402
from racer.perception.combined import CombinedDetector  # noqa: E402
from racer.perception.motion import MotionEstimator  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.recording.race_csv import write_race_csv  # noqa: E402
from racer.sources.live import RTSP_URL, LiveSource  # noqa: E402
from racer.types import Command  # noqa: E402

# Throttle byte at Speed 1 and Speed 100. The cruise control moves between them to hold the wanted
# speed. Measured: 138 does not move our car from standstill, 148 does, 160 is fast (4 units/s).
THROTTLE_LOW, THROTTLE_HIGH = CENTER + 10, CENTER + 32
MAX_SPEED = 5.0  # units per second; the keys can never ask for more
LOST_IN_TURN_S = 1.0  # extra patience at full steering: in a U-turn the line leaves the picture for a while
STUCK_S = 4.0  # driving, but the picture does not move for this long: blocked by something
SPEED_KNOWN_S = 0.6  # a measured speed older than this is not used
STOP = Command(wheel=50.0, speed=0.0)
START_AFTER_S = 1.5  # center dashes must be seen this long, without a break, before moving
VIDEO_LOST_S = 0.5
NO_DASHES_S = 3.0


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


def run(src, car, out: Path, seconds: float = 60.0, lost_s: float = 1.5, gain: float = PathControllerParams.gain,
        need_dashes: bool = True, turn: float = PathControllerParams.turn_speed,
        straight: float = PathControllerParams.straight_speed) -> dict:
    """The driving loop. car=None: watch only, nothing is sent."""
    detector = CombinedDetector()
    motion = MotionEstimator()
    controller = PathController(PathControllerParams(gain=gain, turn_speed=turn, straight_speed=straight))
    recorder = VideoRecorder(out, src.fps, (src.width, src.height))
    csv_file = open(out / "commands.csv", "w", newline="", encoding="utf-8")
    log = csv.writer(csv_file)
    log.writerow(["time", "frame", "wheel", "speed", "state", "confidence", "source", "throttle",
                  "measured_speed", "wanted_speed"])
    driving, reason = False, "waiting for the center dashes" if car else "watch only"
    auto = car is not None  # start / continue without a key; SPACE turns it off, G turns it on
    n, frames, t0 = 0, 0, time.perf_counter()
    good_t = go_t = dash_t = moved_t = t0
    steady_t = None  # since when the lane has been seen without a break
    run_t = None  # start of the current timed run
    watchdog0 = 0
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
            got = src.latest(n, timeout_s=VIDEO_LOST_S)
            if got is None:
                stop("no new video frame")
                steady_t = None
                if not src.alive:
                    break
                key = read_key(1)
                if key in ("q", "\x1b"):
                    break
                if key and key != "g":  # a stop key also counts while the video is stuck
                    auto, reason = False, "stopped by key"
                continue
            n, arrival, image = got
            start = time.perf_counter()
            lane = detector.detect(image)
            motion.update(image, arrival)
            v = motion.speed if arrival - motion.measured_t < SPEED_KNOWN_S else None
            cmd = controller.step(lane, src.width, src.height, arrival, measured=v,
                                  from_dashes=detector.last_source.startswith("dashes"))
            now = time.perf_counter()
            proc.append(now - start)

            # ---- safety: decide whether the car may move ----
            good = lane.center_fit is not None and lane.confidence >= controller.p.min_confidence
            if good:
                good_t = now
            on_dashes = good and detector.last_source == "dashes"
            if on_dashes:
                dash_t = now
            if not driving or v is None or v > 0.15:
                moved_t = now
            if on_dashes or (good and not need_dashes):
                steady_t = steady_t or now
            else:
                steady_t = None
            if driving:
                if car.watchdog_stops > watchdog0:
                    stop("the program was too slow (watchdog)")
                elif now - good_t > lost_s + (LOST_IN_TURN_S if abs(cmd.wheel - 50) > 40 else 0):
                    stop("lane lost")
                elif need_dashes and now - dash_t > NO_DASHES_S:
                    stop("no center dashes: off the track?")
                elif now - moved_t > STUCK_S:
                    stop("the car does not move: blocked?")
                    auto = False
                elif now - run_t > seconds:
                    stop(f"{seconds:.0f} s finished")
                    auto, run_t = False, None
            elif auto and steady_t and now - steady_t >= START_AFTER_S:
                controller = PathController(controller.p)  # from standstill
                driving, go_t, watchdog0 = True, now, car.watchdog_stops
                run_t = run_t or now
                print("  GO")
            sent = cmd if driving or not car else STOP
            if car:
                car.send(sent)

            # ---- show and record ----
            state = "DRIVING" if driving else "WATCH" if not car else "STOPPED"
            view = draw_overlay(image, lane, sent if driving else cmd)
            info = [f"{state}" + ("" if driving else f": {reason}"),
                    f"{detector.last_source}  gain {controller.p.gain:.1f}  {proc[-1] * 1000:.0f} ms"]
            if car:
                info.append(f"throttle {car.current[1]} "
                            f" speed {'?' if v is None else f'{v:.1f}'}, wanted {controller.target:.1f}"
                            f"  time {now - run_t if run_t else 0:.1f} s")
            for i, text in enumerate(info):
                cv2.putText(view, text, (10, src.height - 15 - 32 * i), 0, 0.8,
                            (0, 0, 255) if driving else (0, 140, 255), 2)
            recorder.add(arrival - t0, image, view)
            log.writerow([f"{arrival - t0:.3f}", n, f"{sent.wheel:.1f}", f"{sent.speed:.1f}", state,
                          f"{lane.confidence:.2f}", detector.last_source, car.current[1] if car else "",
                          "" if v is None else f"{v:.2f}", f"{controller.target:.2f}"])
            frames += 1
            cv2.imshow("car drive", cv2.resize(view, (960, int(960 * src.height / src.width))))

            # ---- keys ----
            key = read_key(1)
            if key in ("q", "\x1b"):
                break
            if key in ("[", "]"):
                controller.p.gain = max(0.1, round(controller.p.gain + (0.1 if key == "]" else -0.1), 2))
            elif not car or not key:
                pass
            elif key in ("w", "s"):
                p = controller.p
                p.straight_speed = round(max(p.turn_speed, min(MAX_SPEED, p.straight_speed + (0.1 if key == "w" else -0.1))), 1)
            elif key in ("e", "d"):
                p = controller.p
                p.turn_speed = round(max(0.5, min(p.straight_speed, p.turn_speed + (0.1 if key == "e" else -0.1))), 1)
            elif key == "g":
                if not driving:
                    auto, run_t, reason = True, None, "waiting for the center dashes"
            else:
                stop("stopped by key")
                auto = False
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
               "gain": controller.p.gain, "turn_speed": controller.p.turn_speed,
               "straight_speed": controller.p.straight_speed}
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description="Autonomous driving of the real car")
    ap.add_argument("--drive", action="store_true", help="allow sending commands (default: watch only)")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--seconds", type=float, default=60.0, help="length of a run")
    ap.add_argument("--straight", type=float, default=PathControllerParams.straight_speed, help="speed on straights")
    ap.add_argument("--turn", type=float, default=PathControllerParams.turn_speed, help="speed in turns")
    ap.add_argument("--gain", type=float, default=PathControllerParams.gain, help="steering gain")
    ap.add_argument("--lost-s", type=float, default=1.5, help="stop after this long without a lane")
    ap.add_argument("--no-dashes", action="store_true", help="the track has no dashed center line: do not require one")
    args = ap.parse_args()
    turn = max(0.5, min(MAX_SPEED, args.turn))
    straight = max(turn, min(MAX_SPEED, args.straight))

    print(__doc__.split("Output:")[0])
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    out = ROOT / "runs" / "car" / "drive" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    car = CarLink(CarParams(throttle_start=THROTTLE_LOW, throttle_max=THROTTLE_HIGH)) if args.drive else None
    summary = run(src, car, out, args.seconds, args.lost_s, args.gain, not args.no_dashes, turn, straight)
    print(json.dumps(summary, indent=2))
    try:
        write_race_csv(out)
    except (ValueError, OSError) as e:  # the other files are already saved
        print(f"race.csv was not written: {e}")
    print(f"Saved: {out}")
    if car:
        print(f"Same settings next time:  --drive --turn {summary['turn_speed']} --straight {summary['straight_speed']} --gain {summary['gain']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
