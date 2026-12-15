"""Entry point (FR-UI-1). Offline video mode.

    python run.py --video data/videos/5.mp4
    python run.py --video data/videos/5.mp4 --show
    python run.py --video data/videos/5.mp4 --pipeline bev       (v1: bird's-eye lane lines)
    python run.py --video data/videos/5.mp4 --pipeline basic     (v0.1)
    python run.py --video data/videos/5.mp4 --pipeline surface   (v2.0)

The default pipeline is the current version (v3: dashed center line + v0.1 fallback).
The bev pipeline needs a camera profile with the bird's-eye calibration
(profiles/car/<video name>.json).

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
from racer.recording.recorder import RunRecorder  # noqa: E402
from racer.sources.video import VideoFileSource  # noqa: E402

# Each pipeline writes to its own version folder, so results stay comparable.
PIPELINE_VERSION = {"combined": __version__, "surface": "v2.0", "bev": "v1", "basic": "v0.1"}


class BasicPipeline:
    """v0.1: lane region in the camera image (perception/basic.py)."""

    def __init__(self, width: int, height: int):
        from racer.control.simple import SimpleController
        from racer.perception.basic import BasicLaneDetector

        self.detector, self.controller = BasicLaneDetector(), SimpleController()
        self.w, self.h = width, height

    def step(self, image):
        lane = self.detector.detect(image)
        return lane, self.controller.step(lane, self.w, self.h)

    def draw(self, image, lane, cmd, level, fps):
        from racer.recording.overlay import draw_overlay

        return draw_overlay(image, lane, cmd, level=level, lookahead_y=self.controller.lookahead_y(self.h), fps=fps)

    def params(self) -> dict:
        return {"detector": asdict(self.detector.p), "controller": asdict(self.controller.p)}


class SurfacePipeline(BasicPipeline):
    """v2: drivable surface in the camera image with a reliable range (perception/surface.py)."""

    def __init__(self, width: int, height: int):
        from racer.control.simple import SimpleController
        from racer.perception.surface import SurfaceLaneDetector

        self.detector, self.controller = SurfaceLaneDetector(), SimpleController()
        self.w, self.h = width, height


class CombinedPipeline(BasicPipeline):
    """v3: dashed center line first, v0.1 lane region as a fallback (perception/combined.py).
    Best on the hand-labeled benchmark (tools/score.py)."""

    def __init__(self, width: int, height: int):
        from racer.control.simple import SimpleController
        from racer.perception.combined import CombinedDetector

        self.detector, self.controller = CombinedDetector(), SimpleController()
        self.w, self.h = width, height

    def params(self) -> dict:
        return {"detector": {"combined": asdict(self.detector.p), "dashes": asdict(self.detector.dashes.p),
                             "fallback": asdict(self.detector.fallback.p)},
                "controller": asdict(self.controller.p)}


class BevPipeline:
    """v1: lane lines in the bird's-eye view (perception/lines_bev.py) + Pure Pursuit."""

    def __init__(self, profile_path: Path):
        from racer.control.pure_pursuit import PurePursuitController, PurePursuitParams
        from racer.geometry.birdseye import BirdsEye, CameraProfile
        from racer.perception.lines_bev import BevLineDetector

        self.profile = CameraProfile.load(profile_path)
        self.profile_path = profile_path
        self.be = BirdsEye(self.profile)
        self.detector = BevLineDetector(self.be)
        self.controller = PurePursuitController(PurePursuitParams(max_curvature_lw=self.profile.max_curvature_lw))

    def step(self, image):
        lane = self.detector.detect(image)
        return lane, self.controller.step(lane)

    def draw(self, image, lane, cmd, level, fps):
        from racer.recording.overlay import draw_overlay_bev

        t_bev = self.controller.target_bev
        t_img = self.be.to_image(t_bev[None])[0] if t_bev is not None else None
        return draw_overlay_bev(image, lane, cmd, level=level, target_bev=t_bev, target_img=t_img, fps=fps)

    def params(self) -> dict:
        return {"camera_profile": str(self.profile_path), "detector": asdict(self.detector.p),
                "controller": asdict(self.controller.p)}


def main() -> int:
    ap = argparse.ArgumentParser(description="Autonomous FPV RC car (offline video mode)")
    ap.add_argument("--video", required=True, help="path to a recorded FPV video")
    ap.add_argument("--pipeline", choices=["combined", "surface", "bev", "basic"], default="combined")
    ap.add_argument("--profile", help="camera profile (default: profiles/car/<video name>.json)")
    ap.add_argument("--overlay", choices=["basic", "detailed"], default="detailed")
    ap.add_argument("--show", action="store_true", help="show a live window (q = quit)")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = all)")
    ap.add_argument("--snapshots", type=int, default=12, help="number of frames in snapshots.jpg")
    ap.add_argument("--runs-dir", default=str(ROOT / "runs"))
    args = ap.parse_args()

    try:
        source = VideoFileSource(args.video)
    except (FileNotFoundError, RuntimeError) as e:
        print(f"Error: {e}")
        return 1

    name = Path(args.video).stem
    if args.pipeline == "bev":
        profile = Path(args.profile) if args.profile else ROOT / "profiles" / "car" / f"{name}.json"
        if not profile.exists():
            print(f"Error: camera profile not found: {profile}\n"
                  f"Create it with: python tools/calibrate_birdseye.py --video {args.video}")
            return 1
        pipe = BevPipeline(profile)
    elif args.pipeline == "basic":
        pipe = BasicPipeline(source.width, source.height)
    elif args.pipeline == "combined":
        pipe = CombinedPipeline(source.width, source.height)
    else:
        pipe = SurfacePipeline(source.width, source.height)
    version = PIPELINE_VERSION[args.pipeline]

    total = source.frame_count if args.max_frames <= 0 else min(args.max_frames, source.frame_count)
    snap_at = set(np.linspace(0, max(total - 1, 0), args.snapshots).astype(int)) if args.snapshots else set()
    recorder = RunRecorder(
        args.runs_dir, version=version, name=name, fps=source.fps, size=(source.width, source.height),
        info={"version": version, "pipeline": args.pipeline, "mode": "offline_video",
              "source": str(Path(args.video).resolve()), "fps": source.fps,
              "size": [source.width, source.height], **pipe.params()},
    )
    print(f"Version: {version} ({args.pipeline} pipeline)")
    print(f"Video: {args.video}  {source.width}x{source.height} @ {source.fps:.2f} fps, {source.frame_count} frames")
    print(f"Run folder: {recorder.folder}")

    times, confidences, both_seen, shape, trusted = [], [], [], [], []
    # Fixed image rows where the yellow line is sampled to measure how much it jumps.
    shape_ys = np.linspace(0.6, 0.95, 5) * source.height
    la_col = int(np.argmin(np.abs(shape_ys - 0.72 * source.height)))
    n = 0
    for frame in source.frames():
        if args.max_frames and n >= args.max_frames:
            break
        t0 = time.perf_counter()
        lane, cmd = pipe.step(frame.image)
        proc = time.perf_counter() - t0
        times.append(proc)
        confidences.append(lane.confidence)
        both_seen.append(lane.both_seen_fraction())
        shape.append(lane.center_x_at_rows(shape_ys) / source.width)
        if getattr(lane, "row_status", None) is not None:
            trusted.append(float((lane.row_status == 1).mean()))

        overlay = pipe.draw(frame.image, lane, cmd, args.overlay, fps=1.0 / max(proc, 1e-6))
        recorder.write(frame, cmd, overlay)
        if frame.index in snap_at:
            recorder.add_snapshot(frame.index, overlay)
        if args.show:
            cv2.imshow(f"racer {version}", overlay)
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
        "both_boundaries_seen_rate": round(float(np.mean(both_seen)), 3),
    }
    if trusted:  # v2: how much of the scan range was trusted (1 = all rows)
        summary["trusted_rows_mean"] = round(float(np.mean(trusted)), 3)
    # Stability: how much the yellow line moves between consecutive frames,
    # as a fraction of the image width (lower = steadier).
    shape_arr = np.array(shape)
    jumps = np.abs(np.diff(shape_arr, axis=0))
    if len(jumps):
        la = jumps[:, la_col]
        with np.errstate(invalid="ignore"):
            counted = (~np.isnan(jumps)).sum(axis=1)
            line = np.where(counted > 0, np.nansum(jumps, axis=1) / np.maximum(counted, 1), np.nan)
        summary.update({
            "lookahead_jump_median": round(float(np.nanmedian(la)), 4) if np.isfinite(la).any() else None,
            "lookahead_jump_p90": round(float(np.nanpercentile(la, 90)), 4) if np.isfinite(la).any() else None,
            "line_jump_median": round(float(np.nanmedian(line)), 4),
            "line_jump_p90": round(float(np.nanpercentile(line, 90)), 4),
            "frames_line_jump_over_5pct": round(float(np.mean(np.nan_to_num(line) > 0.05)), 3),
            "frames_with_yellow_line": round(float(np.mean(~np.isnan(shape_arr).all(axis=1))), 3),
        })
    recorder.write_summary(summary)
    print("Summary:")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
