# Real-time Autonomous Control of an FPV RC Car

**The Amazing Race (Ex4):** a mini RC car that drives around a track by itself, using only the video from its own camera. An ordinary laptop does all the driving. No GPU and no neural networks.

![One lap on the easy track: the car's camera with the yellow line, and the track from above](docs/images/easy_track_lap.gif)

*One full lap on the easy track, about 28 seconds, shown at double speed. Top: what the car sees, with the lane center it found in yellow. Bottom: the same moment from above. The second car is parked; near the end of the lap it is moved by hand to another place.*

**Best results on the real car so far**

| Track | v3.13 (2026-12-23) | New settings (2026-12-28) |
|---|---|---|
| Easy track | about 28 s per lap | about 12.6 s per lap, **4 laps in about 51 s** |
| Hard track, with two U-turns | about 37 s per lap | about 30 s per lap, **2 laps in about 60 s** |

On the easy track, a run filmed from above shows 4 laps in about 54 s, and no wheel was seen crossing an outer line. The new hard-track run is not clean yet: the car crosses the solid line in one turn of every lap, and comes back by itself. In one attempt it completed 3 laps, but those settings are not reliable and are not included here. Details are in the [results](docs/results.md).

**[Recordings of five runs](https://drive.google.com/drive/folders/1NDDEcNsy8LbJ75Cc569bEwfAK0_7j-tZ)**: three with v3.13 (2026-12-23) and two with the new settings (2026-12-28: 4 laps of the easy track and 2 laps of the hard track, both also filmed from above). Each has the original video, the overlay video and a CSV file. The background was blurred to protect the privacy of people in the room.

---

## The Problem
The car carries a small FPV (first-person-view) camera. From that video alone, the laptop has to decide how to drive, about 20 times per second:

```
camera frame  →  where is the lane?  →  where should I drive?  →  steering + throttle  →  car moves  →  next frame
```

- **Minimum to pass:** one full lap in under 60 seconds without leaving the lane.
- **Goal:** as many laps as possible in 60 seconds.
- **No human in the loop:** once a run starts, the computer makes every driving decision.
- **Out of lane** means that any single wheel crosses an outer boundary. Crossing the dashed center line is allowed.

## Scope
**Included:**
- Finding the lane center in real time, and drawing it in yellow together with the Wheel and Speed commands.
- Driving the real car over WiFi.
- An FPV simulator with random tracks, for testing without the car.
- Recording of every run: original video, overlay video and a CSV file.
- Tools for labeling, scoring and benchmarking.
- Safety stops: lane lost, video lost, car blocked, program frozen, or a key press.

**Not included:** driving in reverse, avoiding obstacles or other cars, and changes to the car's hardware.

---

## Installation
You need Windows, [Python](https://www.python.org/downloads/) 3.12 and [Git](https://git-scm.com/downloads). The commands below are for the Windows Command Prompt: press `Win + R`, type `cmd` and press Enter.

**1. Download the project**
```cmd
git clone https://github.com/itamarrot1/Real_time_Autonomous_cars.git
cd Real_time_Autonomous_cars
```

**2. Install what it needs** (NumPy and OpenCV, in a separate environment)
```cmd
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

**3. Start the server**
```cmd
.venv\Scripts\python tools\ui.py
```
The interface opens in the browser, at http://127.0.0.1:8765. To check that everything works, press **Start driving** in the Simulator screen; no car or video is needed. To close the server, press `Ctrl + C` in the terminal.

**Shortcut:** double-clicking `start.bat` does steps 2 and 3 for you.

---

## Running

### The browser interface
Start the server as in step 3 above. It has four screens:

| Screen | What you can do |
|---|---|
| Simulator | Watch the program drive a simulated car, with a map from above. No car needed |
| Check a video | Drop in a video from the car's camera and see the yellow line and the commands |
| Real car | Check the connection, choose the track and the speed, drive, and stop |
| Recordings | Watch the saved runs, with a graph of the steering and the throttle |

The server answers only on your own computer. The commands below do the same without the browser.

### 1. The simulator
```cmd
.venv\Scripts\python tools\sim_drive.py --seed 14 --seconds 60 --show
```
Each `--seed` number is a different track. The results are saved in `runs/sim/`.

### 2. A recorded video
```cmd
.venv\Scripts\python run.py --video path\to\video.mp4 --show
```
Draws the yellow line and the Wheel/Speed commands on the video, and writes a CSV file. The results are saved in `runs/`. Videos are not stored in this repository, so use your own FPV recording.

### 3. The real car
**Prepare:**
1. Turn the car on and connect the computer to **the car's WiFi network**. The computer then has no internet; that is normal.
2. Put the car on the track, on the dashed center line, facing the driving direction.
3. Clear the track. The program does not recognize obstacles, other cars or feet.

**Check the video** (sends nothing to the car):
```cmd
.venv\Scripts\python tools\car_probe.py
```

**Watch only:** shows the yellow line and the commands, but does not move the car:
```cmd
.venv\Scripts\python tools\car_drive.py
```

**Drive:** the car starts **by itself** about 1.5 seconds after it sees the center dashes, and stops after 60 seconds:
```cmd
.venv\Scripts\python tools\car_drive.py --drive
```

**Drive with the newer, faster settings** (experimental, see the [results](docs/results.md)). A window asks for the track and the speed:
```cmd
.venv\Scripts\python tools\car_drive_settings.py --drive
```

| Track | Choice in the window | Speed | Settings file |
|---|---|---|---|
| Easy | Easy track, weak light | 90% | `settings/settings_dim.toml` |
| Hard | Hard track | 95% | `settings/settings_hard.toml` |

`settings/settings.toml` is the file for the easy track in good light. `car_drive.py` does not read these files.

Keep a finger on **SPACE**: it stops the car at once.

| Key | What it does |
|---|---|
| `SPACE` | Stop |
| `G` | Go again |
| `W` / `S` | Faster / slower on straights |
| `E` / `D` | Faster / slower in turns |
| `]` / `[` | Stronger / weaker steering |
| `Q` or `Esc` | Stop and quit |

The keys are for stopping and tuning. During a race the car drives without them.

### If something does not work

| Problem | What to try |
|---|---|
| The video does not open (without a connection, the message comes only after about a minute and a half) | Is the car on, and is the computer on the car's WiFi? Look for the camera's address with `tools\car_probe.py --scan` |
| The car does not start | It must see the dashed center line. On a track without one, add `--no-dashes` |
| "the car does not move: blocked?" | Free the car, then press `G` |
| It cuts turns on the inside | Press `[` (weaker steering) |
| It runs wide in turns | Press `]` (stronger steering), or `D` (slower in turns) |
| Another car or another track surface | Calibrate again: `tools\car_static.py` (car lifted, wheels in the air), then `tools\car_turn_test.py` |

---

## What You Get After a Run
Every run on the real car gets its own folder, `runs/car/drive/<date_time>/`:

| File | Content |
|---|---|
| `original.mp4` | The video from the car |
| `overlay.mp4` | The same video with the yellow line and the commands |
| `race.csv` | Time, frame, wheel and speed, one row for every frame of the videos |
| `commands.csv` | The same and more details, one row for every frame the program processed |
| `summary.json` | Driving time, reasons for stopping, processing speed |

**Reading the overlay video:**
- **Yellow line:** the lane center that the program found.
- **Wheel:** 0% = full left, 50% = straight, 100% = full right.
- **Speed:** how much throttle is given, 0–100%.
- **Small text at the bottom:**
  - `speed` and `wanted`: the real speed, measured from the video, and the speed the program wants. The unit is camera heights per second.
  - `dashes`, `dashes-hold` or `fallback`: the line comes from the center dashes, from the dashes seen a moment ago, or from the shape of the road.
  - `gain`: steering strength. `ms`: processing time of the frame.

---

## How It Works

| Step | What happens | Code |
|---|---|---|
| **1. See** | Finds the center dashes and connects them into one line. If there are none, estimates the center from the shape of the road. | `src/racer/perception/` |
| **2. Measure** | Compares each frame with the previous one, to know how fast the car really moves. | `perception/motion.py` |
| **3. Steer** | Moves the line to where the car *will be* in half a second (the delay of the car and its video), then steers toward a point on it ("pure pursuit"). | `control/path.py` |
| **4. Control speed** | Fast when the line ahead is straight, slow in turns. Works like a car's cruise control. | `control/cruise.py` |
| **5. Send** | Sends the commands over WiFi, and stops the car if the program freezes. | `car.py` |

No colors are hard-coded: the program looks for marks that stand out from the road around them, dark on bright or bright on dark.

## Benchmark and Tuning
There is no neural network to train. "Training" here means trying different settings and measuring which ones drive better.

| Tool | What it does |
|---|---|
| `tools/sim_bench.py` | Drives many random simulated tracks and counts clean laps |
| `tools/sim_real.py` | Drives a simulated copy of the real hard track with the same program that drives the car, and shows from above where it leaves the lane |
| `tools/label_center.py` | Marks the true lane center by hand on real video frames |
| `tools/score.py` | Compares the detected line with the hand labels |
| `tools/sim_compare.py` | Shows simulated frames next to real ones |

The labeling, scoring and comparing tools need a video from the car's camera, which is not stored in this repository. Each tool explains itself at the top of its file. The test strategy is in [SRS chapter 6](docs/SRS.md#6-verification-and-benchmark), and the measured numbers are in [SRS 8.4](docs/SRS.md#84-measured-values).

## Known Limits
- **Tight U-turns are the hardest part.** On the hard track the car turns too early, and its inner wheels cross the inner boundary there. The reasons are in the [results](docs/results.md#known-limits-why-the-u-turns-are-not-clean).
- **The same throttle does not always give the same speed**, so the car sometimes surges after a slow turn.
- **Other cars, shoes and similar objects** on the track are not recognized.

## Project Status

| Part | Status |
|---|---|
| Lane center and Wheel/Speed overlay on videos | ✅ Done |
| Simulator with closed-loop driving | ✅ Done |
| Driving the real car, full laps in under 60 seconds | ✅ Done |
| Keeping all wheels inside the lane in the U-turns of the hard track | 🚧 In progress |
| SRS | ✅ [Written](docs/SRS.md), including [what was built and what was not](docs/SRS.md#8-implementation-status) |
| Review of existing simulators | ✅ [Written](docs/simulators.md) |
| Results summary | ✅ [Written](docs/results.md) |
| Recorded races: videos and CSV | ✅ Five runs recorded |
| Class demo | ⏳ To do |

## Repository Structure
```
start.bat       Shortcut: installs what is missing and starts the server
run.py          Run on a recorded video
tools/          Programs to run: real car, simulator, benchmark, labeling
  ui.py           the server of the browser interface (ui_worker.py runs the programs, ui_page/ is the page)
src/racer/      The driving software
  perception/     finding the lane, measuring speed
  control/        steering and speed
  sim/            the simulator
  sources/        video from a file or from the car
  recording/      overlay and CSV
  car.py          commands to the real car
docs/           SRS, results, review of simulators and the assignment text
data/labels/    Hand-labeled frames for scoring
data/tracks/    Picture of the real hard track, for the simulator
settings/       Speed and steering values for each track (car_drive_settings.py)
profiles/       Camera settings
runs/           Results of your runs (not stored in git)
```

## Documents
- [Software Requirements Specification (SRS)](docs/SRS.md)
- [Results on the real car](docs/results.md)
- [Review of existing simulators](docs/simulators.md)
- [Assignment text](docs/assignment.md)

## Author
An individual project by [itamarrot1](https://github.com/itamarrot1). The car's WiFi commands are based on [my-car-control](https://github.com/naomital/my-car-control).

## License
[MIT](LICENSE)
