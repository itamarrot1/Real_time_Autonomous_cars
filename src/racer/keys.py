"""Keyboard input shared by the real-car tools (tools/car_static.py, tools/car_drive.py)."""
from __future__ import annotations

import cv2

try:
    import msvcrt  # Windows: read keys typed in the console window too
except ImportError:
    msvcrt = None

# Hebrew keyboard layout -> the English key at the same place, so the keys work in both layouts.
HEBREW = {"ש": "a", "ג": "d", "ב": "c", "'": "w", "ד": "s", "צ": "m", "ל": "k", "ע": "g", "/": "q"}


def read_key(wait_ms: int = 30) -> str:
    """One key press from the video window OR from the console window ("" if none).
    Upper case (Caps Lock) and the Hebrew layout give the same key as English lower case."""
    ch = ""
    k = cv2.waitKeyEx(wait_ms)
    if k not in (-1, 255):
        code = k & 0xFFFF
        # A window may report a Hebrew letter as one byte of the Windows Hebrew code page.
        ch = bytes([code]).decode("cp1255", "ignore") if 0xE0 <= code <= 0xFA else chr(code)
    if not ch and msvcrt is not None and msvcrt.kbhit():
        ch = msvcrt.getwch()
    return HEBREW.get(ch, ch).lower()
