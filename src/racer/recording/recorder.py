"""Saves the outputs of one run (FR-REC-2, FR-REC-3, FR-REC-9).

Folder layout: runs/<version>/<video name>/
  overlay.mp4     overlay video at the original frame rate
  commands.csv    time, frame, wheel, speed, processed (one row per source frame)
  info.json       source, version, all parameters used
  summary.json    timing and quality metrics
  snapshots.jpg   one sheet with evenly spaced overlay frames, for quick review

Re-running the same version on the same video replaces that folder's files,
so each version keeps exactly one result per video.

In offline video mode the original video already exists, so info.json stores
a reference to it instead of a copy.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np

from racer.types import Command, Frame

OUTPUT_FILES = ("overlay.mp4", "commands.csv", "info.json", "summary.json", "snapshots.jpg")


def _write_image(path: Path, image: np.ndarray) -> None:
    # cv2.imwrite fails silently on non-ASCII paths on Windows, so encode in memory.
    ok, buf = cv2.imencode(path.suffix or ".jpg", image)
    if ok:
        path.write_bytes(buf.tobytes())


class RunRecorder:
    def __init__(self, runs_dir: str | Path, version: str, name: str, fps: float,
                 size: tuple[int, int], info: dict):
        self.folder = Path(runs_dir) / version / name
        self.folder.mkdir(parents=True, exist_ok=True)
        for f in OUTPUT_FILES:  # only our own output files are replaced
            (self.folder / f).unlink(missing_ok=True)
        self._video = cv2.VideoWriter(
            str(self.folder / "overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, size
        )
        self._csv_file = open(self.folder / "commands.csv", "w", newline="")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(["time", "frame", "wheel", "speed", "processed"])
        (self.folder / "info.json").write_text(json.dumps(info, indent=2, default=str))
        self._snapshots: list[tuple[int, np.ndarray]] = []

    def write(self, frame: Frame, cmd: Command, overlay: np.ndarray, processed: bool = True) -> None:
        self._csv.writerow(
            [f"{frame.timestamp:.3f}", frame.index, f"{cmd.wheel:.1f}", f"{cmd.speed:.1f}", int(processed)]
        )
        self._video.write(overlay)

    def add_snapshot(self, index: int, image: np.ndarray, tile_width: int = 480) -> None:
        h, w = image.shape[:2]
        tile = cv2.resize(image, (tile_width, int(h * tile_width / w)), interpolation=cv2.INTER_AREA)
        cv2.putText(tile, f"#{index}", (tile_width - 90, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(tile, f"#{index}", (tile_width - 90, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        self._snapshots.append((index, tile))

    def _write_sheet(self, cols: int = 3) -> None:
        if not self._snapshots:
            return
        tiles = [t for _, t in self._snapshots]
        while len(tiles) % cols:
            tiles.append(np.zeros_like(tiles[0]))
        rows = [cv2.hconcat(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
        _write_image(self.folder / "snapshots.jpg", cv2.vconcat(rows))

    def write_summary(self, summary: dict) -> None:
        (self.folder / "summary.json").write_text(json.dumps(summary, indent=2))

    def close(self) -> None:
        self._video.release()
        self._csv_file.close()
        self._write_sheet()
