"""Step 1 with the real car: VIDEO ONLY. Sends nothing to the car, so it is always safe.

    python tools/car_probe.py                 # show the live video, measure the frame rate
    python tools/car_probe.py --record 20     # also save 20 s of raw video (for the simulator / tests)
    python tools/car_probe.py --scan          # the stream does not open: look for the car's address
    python tools/car_probe.py --url rtsp://...   # another stream address

Before running: turn the car on, wait for the green light on the camera, and connect the
computer to the car's WiFi network (the computer then has no internet; that is normal).

What it shows and measures:
  - The live image, with the frame rate actually received and the image size.
  - Delay (latency) test: the window also shows a running clock. Point the car's camera
    at this window: the camera sees an OLDER clock value than the one drawn now. Press P
    to save a screenshot; the difference between the two clocks is the video delay.
  - At the end: runs/car/probe/<time>/summary.json (+ raw.mp4 with --record).

Keys (click the window first): P = screenshot, Q / Esc = quit.
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racer.sources.live import CAR_IP, RTSP_URL, LiveSource  # noqa: E402

# Addresses that cheap WiFi cars / cameras commonly use, and RTSP paths to try.
SCAN_IPS = [CAR_IP, "172.16.10.1", "192.168.1.1", "192.168.0.1", "192.168.4.1", "192.168.10.1", "192.168.25.1"]
SCAN_PATHS = ["/live/ch00_1", "/live/ch00_0", "/webcam", "/11", "/"]


def _write_image(path: Path, image: np.ndarray) -> None:
    path.write_bytes(cv2.imencode(".jpg", image)[1].tobytes())  # works on non-English paths too


def scan() -> None:
    print("My network addresses:", ", ".join(sorted({a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)})))
    print("Looking for an open RTSP port (554) on common car addresses...")
    found = []
    for ip in SCAN_IPS:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.7)
        ok = s.connect_ex((ip, 554)) == 0
        s.close()
        print(f"  {ip:15s} {'OPEN' if ok else '-'}")
        if ok:
            found.append(ip)
    for ip in found:
        for path in SCAN_PATHS:
            url = f"rtsp://{ip}{path}"
            cap = cv2.VideoCapture(url)
            ok = cap.isOpened() and cap.read()[0]
            cap.release()
            print(f"  {url:40s} {'VIDEO OK' if ok else '-'}")
            if ok:
                print(f"\nUse:  python tools/car_probe.py --url {url}")
                return
    print("\nNo stream found. Check that the computer is on the car's WiFi network,"
          " and that the car's video opens in its phone app.")


def main() -> int:
    ap = argparse.ArgumentParser(description="Live video check for the real car (sends no commands)")
    ap.add_argument("--url", default=RTSP_URL)
    ap.add_argument("--record", type=float, default=0.0, help="seconds of raw video to save (0 = none)")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after this many seconds (0 = until Q)")
    ap.add_argument("--scan", action="store_true", help="look for the car's stream address")
    args = ap.parse_args()
    if args.scan:
        scan()
        return 0

    out = ROOT / "runs" / "car" / "probe" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    print(f"Opening {args.url} ...")
    try:
        src = LiveSource(args.url)
    except RuntimeError as e:
        print(e)
        return 1
    print(f"Connected: {src.width}x{src.height}, stream says {src.fps:.1f} fps. Output: {out}")

    writer = None
    if args.record > 0:
        writer = cv2.VideoWriter(str(out / "raw.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), src.fps, (src.width, src.height))
    t0 = time.perf_counter()
    n, shown, gaps, last_arrival = 0, 0, [], None
    try:
        while src.alive:
            got = src.latest(n, timeout_s=2.0)
            if got is None:
                print("No new frame for 2 s: the stream was lost.")
                break
            n, arrival, image = got
            if last_arrival is not None:
                gaps.append(arrival - last_arrival)
            last_arrival = arrival
            now = time.perf_counter() - t0
            if writer is not None and now <= args.record:
                writer.write(image)
            shown += 1
            fps = 1.0 / np.mean(gaps[-25:]) if gaps else 0.0
            # Display: the camera image, and a clock panel for the delay test.
            view = image.copy()
            cv2.putText(view, f"{fps:4.1f} fps received  {src.width}x{src.height}  frame {n}", (10, 30), 0, 0.8, (0, 255, 0), 2)
            if writer is not None:
                cv2.putText(view, "REC" if now <= args.record else "rec done", (10, 65), 0, 0.8, (0, 0, 255), 2)
            clock = np.full((view.shape[0], 360, 3), 255, np.uint8)
            cv2.putText(clock, f"{now:7.2f}", (10, view.shape[0] // 2), 0, 2.2, (0, 0, 0), 5)
            cv2.putText(clock, "clock now", (10, view.shape[0] // 2 + 50), 0, 0.8, (0, 0, 0), 2)
            panel = np.hstack([view, clock])
            cv2.imshow("car probe (video only) - P screenshot, Q quit", panel)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("p"):
                _write_image(out / f"shot_{shown:05d}.jpg", panel)
                print(f"  saved shot_{shown:05d}.jpg (clock now {now:.2f} s; read the clock the camera sees)")
            if args.seconds and now >= args.seconds:
                break
    finally:
        elapsed = time.perf_counter() - t0
        src.close()
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()
    g = np.array(gaps) if gaps else np.array([np.nan])
    summary = {
        "url": args.url, "width": src.width, "height": src.height, "stream_fps": src.fps,
        "seconds": round(elapsed, 2), "frames_received": src.received, "frames_shown": shown,
        "fps_received": round(1.0 / float(np.mean(g)), 2) if gaps else None,
        "frame_gap_ms_median": round(float(np.median(g)) * 1000, 1) if gaps else None,
        "frame_gap_ms_max": round(float(np.max(g)) * 1000, 1) if gaps else None,
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
