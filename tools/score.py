"""Score every lane detector against the hand labels (benchmark on real videos, SRS ch. 6).

    python tools/score.py --video data/videos/5.mp4
    python tools/score.py --video data/videos/5.mp4 --detectors surface dashes

Labels come from tools/label_center.py (data/labels/<video name>.json).

How a frame is scored:
  - The labeled line (the clicked points, in click order) is sampled at 20 points spread
    evenly ALONG the line, so a line that turns sideways is measured correctly too.
  - For each sample: distance to the nearest point of the detector's yellow line, in any
    direction, as a fraction of the image width (capped at 20%, so one far point does
    not dominate). A yellow line that is too short is far from the part it misses.
  - error  = mean of those distances.
  - "good" = the detector drew a line AND error <= 5% of the image width.
  - A frame where the detector drew nothing is "missing" (also a failure).
  - Frames labeled "no road visible" are not scored.

The detectors keep memory between frames, so the whole video is played in order up to the
last labeled frame, exactly as in a real run.

Output: a table in the terminal, and runs/score/<video name>/ with summary.json and one
image per detector (green = label, yellow = detector).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

N_SAMPLES = 20  # samples along the labeled line
N_PRED_ROWS = 120  # rows where the detector's line is read
GOOD_ERROR = 0.05  # fraction of the image width
ERROR_CAP = 0.20  # fraction of the image width


def make_detector(name: str, video: Path):
    if name == "basic":
        from racer.perception.basic import BasicLaneDetector
        return BasicLaneDetector()
    if name == "surface":
        from racer.perception.surface import SurfaceLaneDetector
        return SurfaceLaneDetector()
    if name == "dashes":
        from racer.perception.dashes import DashDetector
        return DashDetector()
    if name == "combined":
        from racer.perception.combined import CombinedDetector
        return CombinedDetector()
    if name == "bev":
        from racer.geometry.birdseye import BirdsEye, CameraProfile
        from racer.perception.lines_bev import BevLineDetector
        profile = ROOT / "profiles" / "car" / f"{video.stem}.json"
        if not profile.exists():
            print(f"  (skipping bev: no camera profile {profile})")
            return None
        return BevLineDetector(BirdsEye(CameraProfile.load(profile)))
    raise ValueError(name)


def broken_label(v: dict) -> bool:
    """Labels from the first tool version were sorted by height, which breaks a line that
    turns back sideways: it shows up as a zigzag (the x direction reverses)."""
    if v.get("ordered") or len(v["points"]) < 3:
        return False
    p = np.array(v["points"], float)
    dx = np.diff(p[:, 0])
    dx = dx[np.abs(dx) > 20]  # ignore tiny hand jitter (pixels)
    return len(dx) > 1 and bool((np.diff(np.sign(dx)) != 0).any())


def resample(points: np.ndarray, n: int) -> np.ndarray:
    """n points spread evenly along a polyline (by length, not by image row)."""
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, points[:, 0]), np.interp(t, s, points[:, 1])], 1)


def dist_to_polyline(p: np.ndarray, line: np.ndarray) -> np.ndarray:
    """Distance from each point in p (N,2) to the nearest point of the polyline (M,2)."""
    a, b = line[:-1], line[1:]
    ab = b - a
    ap_ = p[:, None, :] - a[None]
    t = np.clip((ap_ * ab[None]).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-9)[None], 0, 1)
    closest = a[None] + t[..., None] * ab[None]
    return np.linalg.norm(p[:, None, :] - closest, axis=-1).min(axis=1)


def score_frame(lane, points, width, height) -> dict:
    label = resample(np.array(points, float), N_SAMPLES)
    ys = np.linspace(0, height - 1, N_PRED_ROWS)
    xs = lane.center_x_at_rows(ys)
    have = ~np.isnan(xs)
    pred = np.stack([xs[have], ys[have]], 1)
    if len(pred) < 2:
        return {"found": False, "error": None, "good": False, "label": label.tolist(), "pred": []}
    d = np.minimum(dist_to_polyline(label, pred) / width, ERROR_CAP)
    err = float(d.mean())
    return {"found": True, "error": err, "good": err <= GOOD_ERROR, "label": label.tolist(), "pred": pred.tolist()}


def tile(frame, res, raw_points, tile_w=480) -> np.ndarray:
    k = tile_w / frame.shape[1]
    t = cv2.resize(frame, (tile_w, int(frame.shape[0] * k)), interpolation=cv2.INTER_AREA)
    raw = (np.array(raw_points) * k).astype(np.int32)  # exactly what was clicked
    cv2.polylines(t, [raw], False, (0, 255, 0), 3, cv2.LINE_AA)
    for p in raw:
        cv2.circle(t, tuple(int(v) for v in p), 4, (0, 255, 0), -1)
    if len(res["pred"]) > 1:
        cv2.polylines(t, [(np.array(res["pred"]) * k).astype(np.int32)], False, (0, 255, 255), 2, cv2.LINE_AA)
    verdict = "GOOD" if res["good"] else ("WRONG" if res["found"] else "MISSING")
    color = (0, 200, 0) if res["good"] else (0, 0, 255)
    err = f"{res['error'] * 100:.1f}%" if res["error"] is not None else "-"
    cv2.rectangle(t, (0, 0), (tile_w, 24), (0, 0, 0), -1)
    cv2.putText(t, f"#{res['frame']} {verdict} err {err}", (5, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    return t


def grid(tiles, cols=5) -> np.ndarray:
    blank = np.zeros_like(tiles[0])
    tiles = tiles + [blank] * (-len(tiles) % cols)
    return np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])


def main() -> int:
    ap = argparse.ArgumentParser(description="Score lane detectors against hand labels")
    ap.add_argument("--video", required=True)
    ap.add_argument("--labels", help="default: data/labels/<video name>.json")
    ap.add_argument("--detectors", nargs="+", default=["basic", "surface", "bev", "dashes", "combined"])
    ap.add_argument("--out", help="default: runs/score/<video name>")
    args = ap.parse_args()

    video = Path(args.video)
    if not video.exists():
        print(f"Error: Video not found: {video}\nThe videos are not stored in the repository: use your own recording.")
        return 1
    labels_path = Path(args.labels) if args.labels else ROOT / "data" / "labels" / f"{video.stem}.json"
    if not labels_path.exists():
        print(f"Error: no labels at {labels_path}\nCreate them with: python tools/label_center.py --video {video}")
        return 1
    labels = json.loads(labels_path.read_text(encoding="utf-8"))["frames"]
    scored = {int(f): v["points"] for f, v in labels.items()
              if v["visible"] and len(v["points"]) >= 2 and not broken_label(v)}
    skipped = sorted(int(f) for f, v in labels.items() if v["visible"] and broken_label(v))
    if skipped:
        print(f"Skipping labels distorted by the old point sorting (re-label to include them): {skipped}")
    if not scored:
        print("Error: no labeled frames with a visible road")
        return 1

    detectors = {n: d for n in args.detectors if (d := make_detector(n, video)) is not None}
    results = {n: [] for n in detectors}
    tiles = {n: [] for n in detectors}

    cap = cv2.VideoCapture(str(video))
    width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
    height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    last = max(scored)
    print(f"Playing {video.name} frames 0..{last}, {len(scored)} labeled frames, detectors: {', '.join(detectors)}")
    for i in range(last + 1):
        ok, frame = cap.read()
        if not ok:
            break
        for name, det in detectors.items():
            lane = det.detect(frame)
            if i in scored:
                res = score_frame(lane, scored[i], width, height)
                res["frame"] = i
                results[name].append(res)
                tiles[name].append(tile(frame, res, scored[i]))
    cap.release()

    out = Path(args.out) if args.out else ROOT / "runs" / "score" / video.stem
    out.mkdir(parents=True, exist_ok=True)
    summary = {}
    print(f"\n{'detector':<10}{'good':>8}{'found':>8}{'median err':>12}   (good = line found and error <= 5% of width)")
    for name, rs in results.items():
        n = len(rs)
        errs = [r["error"] for r in rs if r["found"]]
        s = {
            "frames": n,
            "good_rate": round(sum(r["good"] for r in rs) / n, 3),
            "found_rate": round(sum(r["found"] for r in rs) / n, 3),
            "median_error": round(float(np.median(errs)), 4) if errs else None,
            "per_frame": {r["frame"]: {"good": r["good"], "found": r["found"], "error": r["error"]} for r in rs},
        }
        summary[name] = s
        med = f"{s['median_error'] * 100:.1f}%" if s["median_error"] is not None else "-"
        print(f"{name:<10}{s['good_rate'] * 100:>7.0f}%{s['found_rate'] * 100:>7.0f}%{med:>12}")
        # cv2.imwrite fails silently on Windows paths with non-ASCII letters (e.g. Hebrew folders).
        ok, buf = cv2.imencode(".jpg", grid(tiles[name]))
        if ok:
            (out / f"{name}.jpg").write_bytes(buf.tobytes())
    (out / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(f"\nImages and summary: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
