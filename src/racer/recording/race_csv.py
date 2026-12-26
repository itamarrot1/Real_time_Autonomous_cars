"""race.csv: one row per frame of the recorded video (FR-REC-3, FR-REC-4).

commands.csv has one row per frame the program PROCESSED (about 20 per second). The videos are
written at the frame rate of the stream (30), so some of their frames repeat the previous picture.
This file has the assignment's columns `time, frame, wheel, speed` for every video frame:
  time       seconds from the start of the video
  frame      frame number in original.mp4 and overlay.mp4, from 0
  wheel      0 = full left, 50 = straight, 100 = full right
  speed      throttle, 0..100 %
  processed  1 = a new picture, 0 = the previous picture and command, repeated
"""
from __future__ import annotations

import csv
from pathlib import Path

import cv2


def write_race_csv(folder: str | Path) -> int:
    """Read commands.csv and original.mp4 of a run, write race.csv next to them. Returns the number of rows."""
    folder = Path(folder)
    cap = cv2.VideoCapture(str(folder / "original.mp4"))
    fps, frames = cap.get(cv2.CAP_PROP_FPS), int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    with open(folder / "commands.csv", newline="", encoding="utf-8") as f:
        commands = list(csv.DictReader(f))
    out = []
    for c in commands:  # the same rule as VideoRecorder in tools/car_drive.py
        new = 1
        while len(out) <= float(c["time"]) * fps:
            out.append([f"{len(out) / fps:.3f}", len(out), c["wheel"], c["speed"], new])
            new = 0
    if len(out) != frames:
        raise ValueError(f"{folder.name}: {len(out)} rows, but the video has {frames} frames")
    with open(folder / "race.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["time", "frame", "wheel", "speed", "processed"])
        w.writerows(out)
    return len(out)
