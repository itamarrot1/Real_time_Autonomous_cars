# Results on the Real Car

## Best runs so far (2026-12-28)

Same car and the same detection and steering code as v3.13. New are the speed and throttle settings and a few extra rules, all in a separate experiments tool
(`tools/car_drive_settings.py`). `tools/car_drive.py` still drives v3.13. Both runs in the table drove the full 60 seconds without stopping.

| Track | v3.13 (2026-12-23) | Now (2026-12-28) | Improvement |
|---|---|---|---|
| **Easy** | about 28 s per lap, about 2.1 laps | 13.3, 12.9, 11.8 and 12.3 s: **4 laps in about 51 s** | a lap is more than twice as fast |
| **Hard** (two U-turns) | about 37 s per lap, about 1.6 laps | about 30 s per lap: **2 laps in about 60 s** | about 7 s less per lap, and the U-turns stay inside the lane |

| Run | Settings |
|---|---|
| Easy, 12:13 | `settings/settings_dim.toml` at 90% speed |
| Hard, 14:35 | `settings/settings_hard.toml` at 95% speed |

In one attempt (13:18) the car completed **3 laps of the hard track in about 60 s** (first two laps 20.8 and 19.2 s) with faster experimental settings.
They are not reliable: the next two runs with them failed, after about 13 s and 17 s. So they are not included in this repository.

**What made it faster**
- Higher speeds, with throttle values that fit the real speed of the car.
- It speeds up earlier after a turn: it measures the bend of the line itself, not where the car points.
- Easy track: it ignores dashes that start much farther away than the nearest ones, so it does not follow another part of the track.

**Limits of these runs**
- **Hard track: one mistake per lap.** A phone video from above shows that in the left turn after the first U-turn about half of the car
  crosses the solid line on the outside of that turn, for about 0.8 s, and comes back by itself. This happened in both laps, so it is not a clean run.
  In the rest of the run, checked in close-ups about every half second, the car stayed inside the lane, also in both U-turns and in the turn after the second one.
- **The 3-lap attempt was not clean either.** The car went over the outer line in all three laps, in the right turn after the second U-turn, and came back by itself.
  The v3.13 run had a different problem: its right wheels crossed the inner line in the U-turns.
- **Easy track:** in pictures taken every half second over the four laps, the car was never seen over the outer line. The wheels and the inner line cannot be judged from the car's own camera.
- The easy run of 12:13 and the 3-lap attempt were not filmed from above, so their wheels were not checked.
- The easy run in the [recordings](#the-files-of-a-run) is not the fastest one (12:13) but the next one, at 12:18, because it was filmed from above:
  4 laps in about 54 s, same settings. **No wheel was seen crossing an outer line in any of the 4 laps.** This was checked in more than 200 pictures from the
  video from above, about three every second, with closer pictures of the turns. The car stays close to the center dashes almost all the time.
- **Not reliable yet on the hard track.** With `settings/settings_hard.toml`, two of
  three runs on this track drove the full 60 seconds: this one and the one before it, at 100% speed (25.8 and 23.5 s per lap, not filmed from above). On the easy track a second run
  with the same settings also completed 4 laps (12.8 to 14.3 s each), but at 100% speed the car left the track.
- Lap times are measured from the car's own video, as before. The room, the light and the battery were not the same on the two days.

## The three runs of 2026-12-23 (v3.13)

Three runs in a row on 2026-12-23, version v3.13, default settings (`car_drive.py --drive`), 60 seconds each.
**All three drove the full 60 seconds without stopping and completed at least one full lap around the track.**

| Run | Track | Lap time | Laps in the run | Notes |
|---|---|---|---|---|
| 1 (17:25) | Hard | about 37 s | about 1.4 | The program started while the car was still held in the hand, so only about the last 52 s were on the track |
| 2 (17:26) | Easy | about 28 s | about 2.1 | |
| 3 (17:28) | Hard | about 37 s | about 1.6 | |

- **Hard track:** the long track with two U-turns. **Easy track:** the short one.
- Lap times are measured from the car's own video: the time between two passes of the same place (accuracy about 1 s).
- **Not a clean lap yet (hard track).** A phone video of run 3 from above shows that the car stayed on the track all the
  time, but its right wheels crossed the inner boundary in every U-turn: 3 U-turns out of 3. It turns too early, not too wide.
  Two other right corners are very close to the line. In the rest of the run it stayed inside the lane.
- **Easy track: a full lap in about 28 s, and no wheel was seen crossing an outer line.** A phone video of run 2 from above shows almost
  two laps (54 s), checked in close-ups along the whole loop. The margin is very small: in the first lap the left rear wheel drives
  **on** the inner line for about a second on the right side of the track. In the bottom left corner the car passes the inner line so
  closely in both laps that its body hides the line. The wheel positions there are estimated: about on the line, and in the second lap too close to tell.
- Run 1 was not checked from above.
- So the goal of **3 clean laps out of 3** ([SRS](SRS.md), AT-3) is **not met yet**: all lap times are well under 60 s, but the hard-track lap is not clean.

## Known limits: why the U-turns are not clean
Found from the recordings of these runs. The three problems affect each other, so fixing one alone can make another worse.

| Problem | What we measured |
|---|---|
| **Enters the turns too fast.** At full steering the program adds throttle, so that the car does not stall. This cancels most of the slowing down. | The formula gives throttle byte 149 for a fast straight and also 149 for a slow U-turn. On the hard track the car was faster than 2.5 units/s in about 20% of the frames near full steering (the wanted speed there is 1.2). |
| **Turns too early.** The camera points slightly up, but the program assumes that it is level, so the road looks closer than it is. | Distances come out about 1.25-1.3 times too short. |
| **The center line leaves the picture in the middle of a U-turn.** The car then steers by the line it remembers. | In one U-turn of run 1 the wheel stayed at 100% for 4.3 s, partly from memory. |

Correcting only the distance was tried on 2026-12-26 in the simulator: the car lost the lane, because the early turn also keeps the line in the picture. That change was not kept.

Unit: camera heights, measured by the program from the video.

## The files of a run
Every run folder has `original.mp4`, `overlay.mp4` and **`race.csv`**: `time, frame, wheel, speed`, one row for every frame of the videos.
- The videos have 30 frames per second, as the car's stream reports. The program processes about 20 per second, so some video frames repeat the previous picture. The extra column `processed` is 0 for them.
- Checked for the three runs: the number of rows equals the number of video frames (2200, 2127 and 2282), and the values match the numbers drawn on the overlay in 12 sampled frames.
- `commands.csv` has more details, one row for every processed frame.
- The videos are too big for this repository. Five runs are [in this folder](https://drive.google.com/drive/folders/1NDDEcNsy8LbJ75Cc569bEwfAK0_7j-tZ): the three of 2026-12-23, and two of 2026-12-28 (easy 12:18 and hard 14:35), with the background blurred to protect the privacy of people in the room. The unblurred originals are available on request.

## Other runs of the same day

| Time | Version | Track | Result |
|---|---|---|---|
| 15:10 | v3.13 | Easy | One lap in about 29 s, then blocked by another car |
| 17:08 | v3.13 | Easy | 60 s without stopping, about 2 laps of 28 s |
| 17:10 | v3.13 | Hard | Failed: the outer line was taken for the center dashes, and the car left the track |
| 17:10 | v3.13 | Hard, opposite direction | Failed: ran wide in a left turn |
| 17:16 | v3.12 | Hard | Failed: lost the center line after about 12 s, and the car left the track |
