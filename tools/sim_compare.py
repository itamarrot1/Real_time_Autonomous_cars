"""Show simulated FPV frames next to real ones (FR-SIM-12).

    python tools/sim_compare.py --video data/videos/5.mp4 --frames 25 516 393

Each row: real frame | simulated frame. The simulated car stands on the center line of a
random track, at places with similar curvature (straight, gentle bend, sharp bend).
Writes runs/sim/compare.jpg.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from racer.sim.camera import Camera, CameraParams  # noqa: E402
from racer.sim.track import Track, TrackParams  # noqa: E402


def pick_places(track: Track, n: int) -> list[float]:
    """Arc lengths from straightest to most curved (lookahead heading change)."""
    ahead = 40  # points (~ a fraction of a meter)
    yaw = np.arctan2(track.tangent[:, 1], track.tangent[:, 0])
    turn = np.abs(np.angle(np.exp(1j * (np.roll(yaw, -ahead) - yaw))))
    order = np.argsort(turn)
    picks = [order[int(q * (len(order) - 1))] for q in np.linspace(0, 1, n)]
    return [float(track.s[i]) for i in picks]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", default="data/videos/5.mp4")
    ap.add_argument("--frames", type=int, nargs="+", default=[25, 516, 393])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="runs/sim/compare.jpg")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit(f"Error: could not open {args.video}\nThe videos are not stored in the repository: use your own recording with --video.")
    W = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    H = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    track = Track(TrackParams(seed=args.seed))
    cam = Camera(CameraParams(width=W, height=H))

    rows = []
    for idx, s in zip(args.frames, pick_places(track, len(args.frames))):
        cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
        ok, real = cap.read()
        if not ok:
            raise SystemExit(f"Cannot read frame {idx}")
        sim = cam.render(track, *track.pose_at(s))
        cv2.putText(real, f"real #{idx}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        cv2.putText(sim, "sim", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        rows.append(np.hstack([real, sim]))
    grid = np.vstack(rows)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".jpg", grid)  # imencode: cv2.imwrite fails on non-ASCII paths
    out.write_bytes(buf.tobytes())
    print(f"Wrote {out}")


if __name__ == "__main__":
    main()
