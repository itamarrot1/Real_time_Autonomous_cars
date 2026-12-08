"""Entry point (FR-UI-1).

v0 supports Offline video mode only:
    python run.py --video data/videos/5.mp4
    python run.py --video data/videos/5.mp4 --show --overlay detailed

Output goes to runs/<version>/<video name>/:
    overlay.mp4, commands.csv, info.json, summary.json, snapshots.jpg
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from racer import __version__  # noqa: E402
from racer.control.simple import SimpleController  # noqa: E402
from racer.perception.basic import BasicLaneDetector  # noqa: E402
from racer.recording.overlay import draw_overlay  # noqa: E402
from racer.recording.recorder import RunRecorder  # noqa: E402
from racer.sources.video import VideoFileSource  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description="Autonomous FPV RC car — v0 (offline video mode)")
    ap.add_argument("--video", required=True, help="path to a recorded FPV video")
    ap.add_argument("--overlay", choices=["basic", "detailed"], default="detailed")
    ap.add_argument("--show", action="store_true", help="show a live window (q = quit)")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = all)")
    ap.add_argument("--snapshots", type=int, default=12, help="save N evenly spaced overlay frames")
    ap.add_argument("--runs-dir", default=str(ROOT / "runs"))
    args = ap.parse_args()

    try:
        source = VideoFileSource(args.video)
    except (FileNotFoundError, RuntimeError) as e:
        print(f"Error: {e}")
        return 1

    detector = BasicLaneDetector()
    controller = SimpleController()
    total = source.frame_count if args.max_frames <= 0 else min(args.max_frames, source.frame_count)
    snap_at = set(np.linspace(0, max(total - 1, 0), args.snapshots).astype(int)) if args.snapshots else set()

    recorder = RunRecorder(
        args.runs_dir,
        version=__version__,
        name=Path(args.video).stem,
        fps=source.fps,
        size=(source.width, source.height),
        info={
            "version": __version__,
            "mode": "offline_video",
            "source": str(Path(args.video).resolve()),
            "fps": source.fps,
            "size": [source.width, source.height],
            "detector": asdict(detector.p),
            "controller": asdict(controller.p),
        },
    )
    print(f"Version: {__version__}")
    print(f"Video: {args.video}  {source.width}x{source.height} @ {source.fps:.2f} fps, {source.frame_count} frames")
    print(f"Run folder: {recorder.folder}")

    times, confidences = [], []
    n = 0
    for frame in source.frames():
        if args.max_frames and n >= args.max_frames:
            break
        t0 = time.perf_counter()
        lane = detector.detect(frame.image)
        cmd = controller.step(lane, source.width, source.height)
        proc = time.perf_counter() - t0
        times.append(proc)
        confidences.append(lane.confidence)

        overlay = draw_overlay(
            frame.image, lane, cmd, level=args.overlay,
            lookahead_y=controller.lookahead_y(source.height), fps=1.0 / max(proc, 1e-6),
        )
        recorder.write(frame, cmd, overlay)
        if frame.index in snap_at:
            recorder.add_snapshot(frame.index, overlay)
        if args.show:
            cv2.imshow("racer v0", overlay)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        n += 1

    source.close()
    recorder.close()
    if args.show:
        cv2.destroyAllWindows()

    t = np.array(times) * 1000
    period = 1000 / source.fps
    conf = np.array(confidences)
    summary = {
        "frames": n,
        "frame_period_ms": round(period, 1),
        "proc_mean_ms": round(float(t.mean()), 2),
        "proc_p99_ms": round(float(np.percentile(t, 99)), 2),
        "meets_NFR_PERF_1 (mean <= 0.5T)": bool(t.mean() <= 0.5 * period),
        "meets_NFR_PERF_2 (p99 <= T)": bool(np.percentile(t, 99) <= period),
        "mean_confidence": round(float(conf.mean()), 3),
        "low_confidence_rate (<0.3)": round(float((conf < 0.3).mean()), 3),
    }
    recorder.write_summary(summary)
    print("Summary:")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
