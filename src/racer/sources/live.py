"""Live frame source: the car's camera stream over WiFi (FR-SRC-3, FR-SRC-4, OI-4).

The car's camera sends video over RTSP (a "live video URL"). OpenCV opens it like a file.

Why a background thread (SRS ch. 3, "capture worker"):
  A live stream does not wait for us. If the driving loop is slower than the camera,
  OpenCV keeps the unread frames in a queue, and we would drive on video that is
  seconds old. So a thread reads frames as fast as they arrive and keeps ONLY the
  newest one; the driving loop always gets the most recent view of the world.
"""
from __future__ import annotations

import threading
import time
from typing import Iterator, Optional

import cv2

from racer.types import Frame

# Defaults from the WiFi car's documented interface (github.com/naomital/my-car-control).
CAR_IP = "172.16.11.1"
RTSP_URL = f"rtsp://{CAR_IP}/live/ch00_1"


class LiveSource:
    def __init__(self, url: str = RTSP_URL, open_timeout_s: float = 10.0):
        self.url = url
        self._cap = cv2.VideoCapture(url)
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self._cap.isOpened():
            raise RuntimeError(
                f"Could not open the car's video stream: {url}\n"
                "  1. Is the car on, and is the computer connected to the car's WiFi network?\n"
                "  2. Try the same URL in VLC (Media > Open Network Stream).\n"
                "  3. If VLC also fails, the car may use another address: run tools/car_probe.py --scan")
        self.fps = self._cap.get(cv2.CAP_PROP_FPS) or 25.0
        self._lock = threading.Lock()
        self._image = None
        self._count = 0  # frames received from the camera
        self._arrival = 0.0  # time.perf_counter() when the newest frame arrived
        self._running = True
        self._t0 = time.perf_counter()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        # Wait for the first frame, so width/height are known.
        deadline = time.perf_counter() + open_timeout_s
        while self._image is None:
            if time.perf_counter() > deadline or not self._running:
                self.close()
                raise RuntimeError(f"The stream opened but no frame arrived within {open_timeout_s:.0f} s: {url}")
            time.sleep(0.01)
        self.height, self.width = self._image.shape[:2]

    def _reader(self) -> None:
        while self._running:
            ok, image = self._cap.read()
            if not ok:
                self._running = False  # stream lost
                break
            with self._lock:
                self._image, self._count, self._arrival = image, self._count + 1, time.perf_counter()

    @property
    def alive(self) -> bool:
        return self._running

    @property
    def received(self) -> int:
        """Frames received from the camera so far (some are dropped when the loop is slower)."""
        return self._count

    def latest(self, last_count: int = 0, timeout_s: float = 1.0) -> Optional[tuple[int, float, "cv2.Mat"]]:
        """The newest frame that is newer than frame number `last_count`:
        (frame number, arrival time, image). Waits for it; None if none arrives in time."""
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline and self._running:
            with self._lock:
                if self._count > last_count:
                    return self._count, self._arrival, self._image
            time.sleep(0.002)
        return None

    def frames(self) -> Iterator[Frame]:
        """Same interface as VideoFileSource.frames(): newest frames only, until the stream is lost."""
        n, index = 0, 0
        while True:
            got = self.latest(n)
            if got is None:
                break
            n, arrival, image = got
            yield Frame(image=image, index=index, timestamp=arrival - self._t0, fps=self.fps)
            index += 1

    def close(self) -> None:
        self._running = False
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
        self._cap.release()
