"""Label the lane center by hand, on evenly spaced frames of a video (ground truth for tools/score.py).

    python tools/label_center.py --video data/videos/5.mp4
    python tools/label_center.py --video data/videos/5.mp4 --frames 30
    python tools/label_center.py --video data/videos/5.mp4 --only 332 393   (re-label these frames)

What to click: the CENTER OF THE ROAD the car drives on (usually the dashed line).
If there is no center marking, click the middle between the two outer boundaries.
Click points IN ORDER ALONG THE LINE, starting near the car (bottom of the image) and
following the line as far as you can still see it - also when it turns sideways.
The points are kept in the order you clicked them.

Keys:
    left click    add a point
    right click   remove the last point (also: u)
    c             clear all points of this frame
    Enter / n     save this frame and go to the next one
    x             "no road visible" (the frame is skipped by the scoring)
    b             back to the previous frame
    q / Esc       save and quit (run again later to continue where you stopped)

Labels are saved to data/labels/<video name>.json after every frame.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VIEW_W = 1280  # display width; points are stored in original-frame pixels


def load(path: Path) -> dict:
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8"))
    return {"frames": {}}


def save(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=1), encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description="Label the lane center on video frames")
    ap.add_argument("--video", required=True)
    ap.add_argument("--frames", type=int, default=25, help="how many frames to label (evenly spaced)")
    ap.add_argument("--labels", help="labels file (default: data/labels/<video name>.json)")
    ap.add_argument("--only", nargs="+", type=int, help="visit only these frame numbers (to re-label them)")
    args = ap.parse_args()

    video = Path(args.video)
    out = Path(args.labels) if args.labels else ROOT / "data" / "labels" / f"{video.stem}.json"
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        print(f"Error: could not open {video}")
        return 1
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    W = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    H = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    s = VIEW_W / W

    data = load(out)
    data.update({"video": video.name, "size": [W, H], "frame_count": total})
    # Skip the first second (the car is usually still standing / being placed).
    if args.only:
        idxs, pos = sorted(args.only), 0
    else:
        idxs = [int(i) for i in np.linspace(min(25, total - 1), total - 1, args.frames)]
        # Resume at the first frame that has no label yet.
        pos = next((i for i, f in enumerate(idxs) if str(f) not in data["frames"]), 0)

    points: list[list[float]] = []
    win = "label center - click from bottom to top, Enter = next"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            points.append([x / s, y / s])
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()

    cv2.setMouseCallback(win, on_mouse)

    while 0 <= pos < len(idxs):
        f = idxs[pos]
        cap.set(cv2.CAP_PROP_POS_FRAMES, f)
        ok, frame = cap.read()
        if not ok:
            pos += 1
            continue
        view = cv2.resize(frame, (VIEW_W, int(H * s)), interpolation=cv2.INTER_AREA)
        prev = data["frames"].get(str(f))
        points[:] = [list(p) for p in prev["points"]] if prev else []

        while True:
            img = view.copy()
            pts = (np.array(points) * s).astype(np.int32) if points else np.zeros((0, 2), np.int32)
            if len(pts) > 1:
                cv2.polylines(img, [pts], False, (0, 255, 0), 2, cv2.LINE_AA)
            for p in pts:
                cv2.circle(img, tuple(int(v) for v in p), 5, (0, 255, 0), -1)
            status = "no road" if prev and not prev["visible"] and not points else f"{len(points)} points"
            text = f"frame {f}  ({pos + 1}/{len(idxs)})  {status}   Enter=next  x=no road  b=back  u=undo  c=clear  q=quit"
            cv2.rectangle(img, (0, 0), (img.shape[1], 28), (0, 0, 0), -1)
            cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(win, img)
            key = cv2.waitKey(30) & 0xFF
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                key = ord("q")
            if key in (13, 10, ord("n")):
                if len(points) == 1:
                    continue  # one point is not a line: add another, or press x
                if points:  # kept in click order: along the line, starting near the car
                    data["frames"][str(f)] = {"visible": True, "ordered": True,
                                              "points": [[round(x, 1), round(y, 1)] for x, y in points]}
                    save(out, data)
                pos += 1
                break
            if key == ord("x"):
                data["frames"][str(f)] = {"visible": False, "points": []}
                save(out, data)
                pos += 1
                break
            if key == ord("b"):
                pos = max(0, pos - 1)
                break
            if key == ord("u") and points:
                points.pop()
            if key == ord("c"):
                points.clear()
            if key in (ord("q"), 27):
                save(out, data)
                cv2.destroyAllWindows()
                done = sum(str(i) in data["frames"] for i in idxs)
                print(f"Saved {out} ({done}/{len(idxs)} frames labeled)")
                return 0

    cv2.destroyAllWindows()
    save(out, data)
    print(f"Done. Saved {out} ({len(data['frames'])} frames labeled)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
