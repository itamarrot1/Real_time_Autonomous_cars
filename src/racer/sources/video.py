"""Frame source that reads a recorded video file (FR-SRC-1, FR-SRC-4)."""
from __future__ import annotations

from pathlib import Path
from typing import Iterator

import cv2

from racer.types import Frame


class VideoFileSource:
    def __init__(self, path: str | Path):
        self.path = Path(path)
        if not self.path.exists():
            raise FileNotFoundError(f"Video not found: {self.path}")
        self._cap = cv2.VideoCapture(str(self.path))
        if not self._cap.isOpened():
            raise RuntimeError(f"Could not open video: {self.path}")
        self.fps = self._cap.get(cv2.CAP_PROP_FPS) or 25.0
        self.width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.frame_count = int(self._cap.get(cv2.CAP_PROP_FRAME_COUNT))

    def frames(self) -> Iterator[Frame]:
        index = 0
        while True:
            ok, image = self._cap.read()
            if not ok:
                break
            yield Frame(image=image, index=index, timestamp=index / self.fps, fps=self.fps)
            index += 1

    def close(self) -> None:
        self._cap.release()
