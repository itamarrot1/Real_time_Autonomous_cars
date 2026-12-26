"""Write race.csv (one row per video frame: time, frame, wheel, speed) for recorded runs.

    python tools/race_csv.py runs/car/drive/<time> [more run folders]

car_drive.py already does this at the end of every run; this tool is for older recordings.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from racer.recording.race_csv import write_race_csv  # noqa: E402

if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for folder in sys.argv[1:]:
        print(f"{folder}: {write_race_csv(folder)} rows")
