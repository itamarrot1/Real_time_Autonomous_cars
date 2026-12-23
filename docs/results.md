# Results on the Real Car

Three runs in a row on 2026-12-23, version v3.13, default settings (`car_drive.py --drive`), 60 seconds each.
**All three drove the full 60 seconds without stopping and completed at least one full lap.**

| Run | Track | Lap time | Laps in the run | Notes |
|---|---|---|---|---|
| 1 (17:25) | Hard | about 37 s | about 1.4 | The program started while the car was still held in the hand, so only about 52 s were on the track |
| 2 (17:26) | Easy | about 28 s | about 2.1 | |
| 3 (17:28) | Hard | about 37 s | about 1.6 | |

- **Hard track:** the long track with two U-turns. **Easy track:** the short one.
- Lap times are measured from the car's own video: the time between two passes of the same place (accuracy about 1 s).
- **Still to confirm:** whether every wheel stayed inside the lane in the U-turns of the hard track. The car is far from the center line there (about 2 camera heights), and its own camera does not show the wheels. A video from the side is needed.

## Other runs of the same day

| Time | Version | Track | Result |
|---|---|---|---|
| 15:10 | v3.13 | Easy | One lap in about 29 s, then blocked by another car |
| 17:08 | v3.13 | Easy | 60 s without stopping, about 2 laps of 28 s |
| 17:10 | v3.13 | Hard | Failed: the outer line was taken for the center dashes, and the car left the track |
| 17:10 | v3.13 | Hard, opposite direction | Failed: ran wide in a left turn |
| 17:16 | v3.12 | Hard | Failed: lost the center line after about 12 s, and the car left the track |
