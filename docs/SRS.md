# Software Requirements Specification (SRS)
## Real-time Autonomous Control of an FPV RC Car — "The Amazing Race"

| Field | Value |
|---|---|
| Document version | 2.0 |
| Date | 2026-12-28 (first version: 2026-12-08) |
| Status | Matches system version v3.13 and the speed settings of 2026-12-28 |
| Author | itamarrot1 |

> This version is shorter than version 1.0. Every requirement now has its status next to it. Some requirements were reworded to match what was built, and the parts of the plan that were not built are listed together in [8.3](#83-planned-but-not-built). Version 1.0, with the full original plan and its stricter targets, is in the Git history.

**Status marks:** ✅ met · 🟡 partly met · ❌ not met · ❔ built, but not measured

---

## 1. Introduction

### 1.1 Purpose
This document says what the system must do, how it is built, how it is tested, and what was achieved. It is meant for the developer, for the course staff, and for students who want to run or extend the project.

### 1.2 Problem Statement
Given a live video from an FPV RC car, the system must close a real-time control loop (camera → decision → steering and throttle), so that the car completes as many laps as possible in 1 minute without leaving the lane.

The minimum for passing is **one full lap in under 60 seconds without leaving the lane**.

### 1.3 Scope
**Included:** finding the lane center, steering and speed control, a simulator, processing of recorded videos, recording of every run, and tools for tuning and benchmarking.

**Not included:** driving in reverse, obstacles or other cars on the track, and changes to the car's hardware.

### 1.4 Definitions

| Term | Meaning |
|---|---|
| **FPV** | First-Person View: the video from the camera on the car. |
| **Lane** | The whole road between the two **outer** lines. |
| **Out of lane** | **Any single wheel** crosses an outer line. Crossing the dashed center line is allowed. |
| **Center line** | The middle of the lane, computed from the dashes or from the shape of the road. |
| **Wheel** | Steering command, 0–100%. 50% = straight, below 50% = left, above 50% = right. |
| **Speed** | Throttle command, 0–100%. |
| **Overlay** | The video with the center line in yellow and the Wheel and Speed values. |
| **Confidence** | A 0–1 score of how reliable the detected line is. |

---

## 2. Overall Description

### 2.1 Product Perspective
The software runs on a laptop, between a source of frames and a receiver of commands:

```
Frame source  ──►  Driving software  ──►  Command receiver
(simulator /       (find the lane →       (simulated car /
 video file /       choose a path →        overlay and CSV /
 car's camera)      steer and drive)       real car)
```

The real car is connected through its own WiFi network: an RTSP video stream comes in, and small UDP packets with steering and throttle go out, 20 times per second.

### 2.2 Operating Modes

| Mode | What it is for | Does the car react? |
|---|---|---|
| **Recorded video** | Checking the lane detection, and producing the overlay and the CSV | No |
| **Simulator** | Developing and comparing versions without the car | Yes, a simulated car |
| **Real car** | Races and demo | Yes |
| **Benchmark** | Many simulated tracks, or hand-labeled frames | Measures only |

### 2.3 Environment and Constraints
1. **No human in the loop:** once a run starts, the software makes every driving decision.
2. **CPU only**, on an ordinary Windows laptop. No GPU.
3. **Python 3** with open-source libraries only. No internet is needed while driving.
4. **Forward only.**
5. **No fixed track colors in the code.** The look of the road is learned while driving.
6. **KISS:** simple, explainable methods. No neural network.

### 2.4 Assumptions
- **A1.** The track is one closed road on a flat floor, between two outer lines. A dashed center line is expected; without one, an option must be set.
- **A2.** The road is wider than the car, and its width is about constant.
- **A3.** The car starts inside the lane, facing the driving direction.
- **A4.** The light may change moderately, but the lines stay visible.
- **A5.** People and objects may appear outside the lane, but not inside it.
- **A6.** The camera is fixed to the car.

---

## 3. System Architecture

### 3.1 Overview

```
camera (RTSP over WiFi)
   → LiveSource           newest frame only
   → CombinedDetector     center dashes first; the shape of the road as a fallback
   → MotionEstimator      real speed, measured from the video
   → PathController       steering toward a point on the line, after predicting the delay
   → CruiseControl        throttle that holds the wanted speed
   → CarLink              UDP commands, 20 times per second, with a watchdog
```

The recorder runs next to this loop and writes the videos and the CSV files.

### 3.2 Modules

| Module | Code | Responsibility |
|---|---|---|
| **Frame source** | `src/racer/sources/` | Frames from a file or from the car, with a time and an index |
| **Perception** | `src/racer/perception/` | Finding the center line, and measuring the real speed |
| **Control** | `src/racer/control/` | Steering and throttle |
| **Car link** | `src/racer/car.py` | Sending commands to the car; stops the car if the program freezes |
| **Simulator** | `src/racer/sim/` | Camera view, car motion, random tracks, lap counting |
| **Recording** | `src/racer/recording/` | Overlay and CSV |

### 3.3 Data Contracts
Modules pass these data types to each other (`src/racer/types.py`):

| Type | Content |
|---|---|
| `Frame` | The image, its time and its index |
| `LaneEstimate` | The center line, the outer lines when they are visible, and the confidence |
| `Command` | Wheel and Speed |

### 3.4 Coordinate System and Units
The points of the detected line are converted from the picture to positions on the floor. The unit is the **camera's height above the floor**, not meters, so speeds are in camera heights per second. The lens is not corrected, so distances come out too short ([results](results.md#known-limits-why-the-u-turns-are-not-clean)).

### 3.5 Execution Model
- **Recorded video and simulator:** one frame after the other. In the simulator, the same seed gives the same run.
- **Real car:** three parts work at the same time. One always keeps only the **newest** frame, one drives, and one records. A slow disk or a slow frame therefore does not make the car drive by old pictures.
- **Skipped frames:** the CSV has one row for every frame of the video. For a frame that the program skipped, the row has the command that was active at that moment, and `processed` is 0.

### 3.6 Settings
- The default values, including those measured for our car, are in the code.
- The files in `settings/` change the speed and steering values for each track, without changing the code (`tools/car_drive_settings.py`).

### 3.7 Safety Stops
The car stops when the lane is lost, when the video stops, when the car is blocked, when the program freezes, when the run time ends, or when a key is pressed.

---

## 4. Functional Requirements

**Must** = needed for the assignment. **Should** = improves the result. The numbers are those of version 1.0, so some are missing: those were not built or were dropped, and are listed in [8.3](#83-planned-but-not-built).

### 4.1 Frame Sources (SRC)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-SRC-1 | Read frames from a recorded video, at its original frame rate. | Must | ✅ |
| FR-SRC-2 | Receive frames from the simulator. | Must | ✅ |
| FR-SRC-3 | Receive frames from the car's live camera. | Must | ✅ |
| FR-SRC-4 | Every frame has a time and an index. | Must | ✅ |
| FR-SRC-5 | On the real car, always use the newest frame. | Must | ✅ |
| FR-SRC-6 | Choose the source without changing code. | Must | ✅ |

### 4.2 Track and Camera Calibration (CAL)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-CAL-6 | Learn the look of the road automatically, with no calibration step for a new track. | Must | 🟡 The look is learned while driving; the speed settings are per track |
| FR-CAL-7 | Show the detected line before driving, so the user can check it. | Must | ✅ Watch mode |
| FR-CAL-10 | Adapt gradually to changes in light while driving. | Should | ✅ |

### 4.3 Preprocess (PRE)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-PRE-2 | Convert the detected line to positions on the floor (3.4). | Must | 🟡 The lens is not corrected |
| FR-PRE-3 | Search only the part of the picture where the road can be. | Must | 🟡 The values are in the code |

### 4.4 Perception (PER)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-PER-1 | Produce a `LaneEstimate` (3.3) for every processed frame. | Must | ✅ |
| FR-PER-2 | Do not rely on a fixed color. | Must | ✅ |
| FR-PER-3 | Find the outer lines where they are visible. | Must | 🟡 Used only in the fallback |
| FR-PER-4 | Find the road surface, so that a center can be computed without dashes. | Should | ✅ |
| FR-PER-6 | Use the center dashes, but never treat them as a border. | Must | ✅ |
| FR-PER-7 | When only one outer line is visible, estimate the other one from the road width. | Must | ✅ |
| FR-PER-8 | Combine the detection methods. | Must | 🟡 Dashes first, road shape second; no weighting |
| FR-PER-9 | Keep the line stable over time. When detection fails for a moment, keep the last line. | Must | ✅ |
| FR-PER-10 | Do not take objects outside the lane as lines. | Should | 🟡 Once, the outer line was taken for the dashes |

### 4.5 Path (PLN)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-PLN-1 | Follow the center line. | Must | ✅ |
| FR-PLN-6 | Choose the speed from the shape of the line ahead. | Must | ✅ |
| FR-PLN-7 | Slow down **before** a turn, to make up for the delay. | Must | ✅ |

### 4.6 Controller (CTL)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-CTL-1 | Produce Wheel and Speed, 0–100%, forward only. | Must | ✅ |
| FR-CTL-2 | Steer toward a point ahead on the line. | Must | ✅ |
| FR-CTL-3 | Limit how fast the steering changes. | Must | ✅ |
| FR-CTL-4 | Limit how fast the speed changes. | Should | 🟡 Only when speeding up |

### 4.7 Commands (OUT)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-OUT-1 | Send commands to the simulated car. | Must | ✅ |
| FR-OUT-2 | Send commands to the real car. | Must | ✅ |
| FR-OUT-3 | For a recorded video, only draw and save the commands. | Must | ✅ |
| FR-OUT-4 | Convert Wheel and Speed to the car's own signals. | Must | 🟡 Works; the values are in the code |
| FR-OUT-5 | Tools to measure this conversion for another car. | Should | ✅ |

### 4.8 Recording and Overlay (REC)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-REC-1 | Save the original video of every run on the car. | Must | ✅ |
| FR-REC-2 | Save the overlay video, at the same frame rate. | Must | ✅ |
| FR-REC-3 | Save a CSV with `time, frame, wheel, speed`, one row for every video frame. | Must | ✅ |
| FR-REC-4 | For a skipped frame, record the command that was active (3.5). | Must | ✅ |
| FR-REC-5 | Show the center line in yellow, with the Wheel and Speed values. | Must | ✅ |
| FR-REC-6 | Show more details for debugging: confidence, processing time, measured speed. | Should | 🟡 Most of them |
| FR-REC-8 | Recording must not delay the driving. | Must | ✅ |
| FR-REC-9 | A separate folder for every run, with the settings that were used. | Should | 🟡 v3.13 saves the main settings only |

### 4.9 Safety (SAF)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-SAF-1 | Stop when no new frame arrives. | Must | ✅ |
| FR-SAF-2 | Stop when the lane is lost for too long. | Must | ✅ |
| FR-SAF-3 | Stop when the program freezes or fails. | Must | ✅ |
| FR-SAF-4 | A key stops the car at once. | Must | ✅ |
| FR-SAF-5 | The last command before the program closes is always a stop. | Must | ✅ |

### 4.10 Simulator (SIM)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-SIM-1 | Draw the view of the car's camera, with adjustable height, tilt and field of view. | Must | ✅ |
| FR-SIM-2 | Imitate the wide, distorted lens. | Must | ✅ |
| FR-SIM-3 | Imitate the motion of the car, with limits on steering and speed. | Must | ✅ |
| FR-SIM-4 | Imitate the delay between a command and its effect. | Must | ✅ |
| FR-SIM-5 | Create random tracks. | Must | 🟡 The layout changes, not the colors |
| FR-SIM-6 | The same seed gives the same track. | Must | ✅ |
| FR-SIM-7 | Know the true position of the car, and count laps and lane exits. | Must | ✅ |
| FR-SIM-8 | Give the same result on a slow and on a fast computer. | Must | ✅ One step for every frame |
| FR-SIM-9 | Run without a window, for the benchmark. | Must | ✅ |
| FR-SIM-10 | Imitate blur, noise and changes of light. | Should | 🟡 No changes of light |
| FR-SIM-12 | Show simulated and real frames side by side. | Must | ✅ |

### 4.11 Training and Benchmark (TRN)

**The training mechanism.** The system has no neural network. "Training" means tuning by measurement:
1. Change one setting.
2. Measure it in the simulator or on labeled frames.
3. Try it on the real car, and record the run.
4. Keep the change only if the recordings show that it drives better.

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-TRN-4 | A benchmark on a fixed set of simulated tracks. | Must | ✅ `tools/sim_bench.py` |
| FR-TRN-5 | A benchmark on real frames that were labeled by hand. | Must | ✅ `tools/score.py` |
| FR-TRN-6 | A simple tool for labeling frames. | Should | ✅ `tools/label_center.py` |
| FR-TRN-7 | Count laps and lane exits automatically in the simulator. | Must | ✅ |
| FR-TRN-8 | Count laps and check the wheels on the real car, from the recordings. | Must | 🟡 Four of the five published runs were filmed from above and checked |

### 4.12 User Interface (UI)

| ID | Requirement | Priority | Status |
|---|---|---|---|
| FR-UI-1 | Every mode starts with one command, or from the browser interface. | Must | ✅ |
| FR-UI-2 | Show the overlay while the system runs. | Must | ✅ |
| FR-UI-3 | Start, stop and emergency stop. | Must | ✅ |
| FR-UI-4 | Change settings without editing code. | Must | 🟡 Speed and steering, not everything |
| FR-UI-5 | Error messages say what to do. | Should | ✅ |

---

## 5. Non-Functional Requirements

**T** is the time between two frames of the camera: 33–40 ms.

| ID | Requirement | Priority | Status |
|---|---|---|---|
| NFR-HW-3 | No GPU is needed. | Must | ✅ |
| NFR-PERF-1 | Mean processing time of a frame is at most 0.5·T. | Must | ❌ 39–43 ms. The program skips frames instead of falling behind |
| NFR-PERF-2 | 99% of the frames are processed within T. | Must | ❌ 50–76 ms |
| NFR-PERF-4 | The total delay, from a command to its visible effect, is measured. | Must | ✅ About 0.35 s |
| NFR-PERF-5 | The simulator uses the measured delay. | Must | 🟡 Only in the copy of the hard track |
| NFR-PERF-6 | A recorded video is processed at its original frame rate. | Must | 🟡 About so on average, but not for every frame |
| NFR-ROB-1 | A clean lap on at least 90% of 50 random simulated tracks. | Must | ❌ Not run in full. Last larger test (v3.4): 15 of 20 tracks |
| NFR-ROB-2 | The center line is accurate in at least 90% of the labeled frames. | Must | 🟡 95% in one video, 47% in the other |
| NFR-ROB-5 | A failure in single frames does not take the car out of the lane. | Should | 🟡 |
| NFR-SAFE-1 | The stop key takes effect within 100 ms. | Must | ❔ |
| NFR-SAFE-2 | The car stops after 0.5 s without a new frame. | Must | ✅ |
| NFR-SAFE-3 | The car stops within 0.5 s after the program freezes. | Must | ❔ |
| NFR-USE-1 | Installation takes a few commands. | Must | ✅ Tested on a fresh copy on 2026-12-28 |
| NFR-USE-3 | The README explains how to start every mode. | Must | ✅ |
| NFR-ENV-2 | All libraries are open source, and are installed with `pip`. | Must | ✅ |
| NFR-ENV-3 | Runs on Windows. | Must | ✅ Used with Python 3.12 only |
| NFR-REP-1 | The same seed and settings give the same simulated run. | Must | ✅ |

---

## 6. Verification and Benchmark

This chapter is the testing strategy (assignment task 8).

### 6.1 Test Levels
A change moves to the next level only after it passes the one before it.

| Level | What is tested | How |
|---|---|---|
| **1. Video** | Finding the center line | Overlay on recorded videos, and comparison with hand-labeled frames |
| **2. Simulator** | Driving, without risk to the car | Random tracks, and a copy of the real hard track |
| **3. Car in the air** | Steering direction, throttle and stops | `tools/car_static.py`, with the wheels lifted |
| **4. Car on the track** | Full runs of 60 seconds | Recordings, and a phone video from above |

### 6.2 Test Data
- **Labeled frames:** 49 frames from 2 videos, with the center line marked by hand (`data/labels/`).
- **Simulated tracks:** seeds 0–19 for development, and seeds 1000–1049 for the final test only.
- **Copy of the real hard track:** made from a phone video (`data/tracks/`).

### 6.3 Metrics

| Metric | Meaning | Measured from |
|---|---|---|
| **Laps per minute** | Full laps in a run of 60 seconds | Simulator, or the car's video |
| **Lap time** | Time between two passes of the same place | Simulator, or the car's video |
| **Lane exits** | How many times a wheel crossed an outer line | Simulator, or a video from above |
| **Line accuracy** | Distance between the detected and the labeled center | Labeled frames |
| **Processing time** | Mean and 99th percentile for a frame | Log of the run |
| **Total delay** | From a command to its visible effect | Recordings of the car |

### 6.4 Acceptance Tests

| ID | Test | Pass criterion | Status |
|---|---|---|---|
| **AT-1** | Overlay on recorded videos (gate a) | Center line, Wheel and Speed, in real time | 🟡 Works on 2 videos; single frames are sometimes late |
| **AT-2** | Driving in the simulator (gate b) | Clean laps | 🟡 Clean laps on many random tracks, not on all. Not clean on the copy of the hard track |
| **AT-3** | Minimum race, real car | 3 clean laps out of 3, each under 60 s | 🟡 Easy track: 4 laps in a row with no crossing seen. Hard track: not clean |
| **AT-4** | Race target, real car | More laps per minute than the first version | ✅ Easy track: from about 2 laps to 4. Hard track: from about 1.6 to 2 |

### 6.5 Race Recording (assignment task 9)
Every run on the car has its own folder with the original video, the overlay video and the CSV. A phone video from above is added when possible, because the car's own camera does not show the wheels.

---

## 7. Open Issues

| Question | Answer |
|---|---|
| What counts as out of lane? | One wheel over an outer line. Crossing the dashed line is allowed. |
| How is the car controlled, and how is the video received? | UDP commands and RTSP video, over the car's WiFi network. |
| Which laptop is used in the demo? | Open. All measurements are from one laptop (8.4). |
| How many attempts are there in the race, and how are they counted? | Open. |

---

## 8. Implementation Status

### 8.1 Assignment Requirements

| Assignment task | Status |
|---|---|
| 1. Repository, problem and scope | ✅ [README](../README.md) |
| 2. SRS | ✅ This document |
| 3. Review of simulators | ✅ [Review](simulators.md) |
| 4. Simulation close to the real car | ✅ Our own simulator, with a copy of the real hard track |
| 5. Control loop in the simulation | ✅ |
| 6. Overlay with the lane center, Wheel and Speed | ✅ |
| 7. Training mechanism and benchmark | ✅ Tuning by measurement (4.11), in the simulator and on real videos |
| 8. Testing strategy | ✅ Chapter 6 |
| 9. Recorded races | ✅ Five runs: original video, overlay video and CSV |
| 10. Demo in class | ⏳ To do |
| 11. Summary of the results | ✅ [Results](results.md) |

| Race requirement | Easy track | Hard track, with two U-turns |
|---|---|---|
| One lap in under 60 s | ✅ About 13 s | ✅ About 30 s |
| Staying in the lane | ✅ No crossing seen in 4 laps | 🟡 Crosses the line once per lap, and comes back by itself |
| No human in the loop | ✅ | ✅ |

### 8.2 Main Design Decisions

| Decision | Why |
|---|---|
| Center dashes first, the shape of the road second | On the labeled frames, the dashes were much more precise than any other method |
| Convert only the points of the line, not the whole picture | Simpler and faster |
| Measure the real speed from the video | The same throttle gives different speeds |
| Our own simulator | It has our track, our camera and our car's delay, and runs without a GPU |
| Random tracks use an earlier, simpler controller | The final controller was built for the real car. It is tested in the copy of the hard track and on the car, **not** on the random tracks |

### 8.3 Planned but Not Built
The first plan was more ambitious than the assignment. These parts were left out because of limited time with the car, and to keep the system simple:

| Part | Requirements in version 1.0 |
|---|---|
| Lens calibration with a printed pattern, and other calibration tools | FR-CAL-1 to -5, -8, FR-PRE-1, -4 |
| Saved profiles for each track and car | FR-CAL-9, FR-PER-11, NFR-MNT-4 |
| Checking the distance of the wheels from the outer lines while driving | FR-PLN-3 |
| Racing line, and other driving modes | FR-PLN-2, -4, -5, -8, -9, FR-CTL-5 |
| Automatic parameter search, and automatic lap counting on the car | FR-TRN-1, -2, -3, -9 |
| Neural network, and a separate detector for the edge of the track | FR-PER-5, -12, FR-TRN-10 |
| Safety stops and track defects in the simulator | FR-SAF-6, FR-SIM-11 |
| Unit tests, a style checker, automatic checks on every push, and a table with the results of every version | VER-1 to -5, NFR-MNT-2, -3 |
| Other targets that were not met or not tested: a delay of the software below T, steady steering on straights, accuracy relative to the lane width, Linux and macOS, a test with a student from outside the project | NFR-PERF-3, NFR-ROB-3, -4, NFR-ENV-1, -4, NFR-USE-2, -4 |
| Small details: choosing how much the overlay shows, the time of every processing step, saving every setting | FR-REC-7, -10, NFR-REP-2 |
| General rules that are now covered by 2.3, 3.2 and 8.4 | NFR-HW-1, -2, NFR-MNT-1, NFR-SAFE-4 |

**Next, in order of value:** cleaner turns on the hard track, one setting that fits every track, and a check of the wheels against the outer lines.

### 8.4 Measured Values
Measured on a laptop with an Intel i7-7500U (2 cores), without a GPU.

| What | Result |
|---|---|
| Easy track, real car | v3.13: about 28 s per lap. New settings: about 12–14 s, 4 laps in about 51–54 s |
| Hard track, real car | v3.13: about 37 s per lap. New settings: about 30 s, 2 laps in about 60 s |
| Processing time, real car (3 runs of v3.13) | Mean 39–43 ms, 99% within 50–76 ms |
| Frames processed per second, real car | 19–21 |
| Center line on labeled frames | `5.mp4`: 95% good, median error 1.0% of the image width. `2026110811270800.mp4`: 47% good, median error 5.1% |
| Delay from a command to its visible effect | About 0.35 s |

"Good" means an average error of up to 5% of the image width.
