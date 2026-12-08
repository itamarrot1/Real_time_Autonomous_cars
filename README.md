# Real-time Autonomous Control of an FPV RC Car

**The Amazing Race (Ex4):** software that drives a mini RC car around a track on its own, using only the video from the car's on-board camera. The goal is as many laps as possible in one minute, without leaving the lane.

---

## The Problem
An RC car carries a small FPV (first-person-view) camera. Given only that live video feed, the laptop has to close a real-time control loop:

```
camera frame  →  where is the lane?  →  where should I drive?  →  steering + throttle  →  car moves  →  next frame
```

- **Minimum to pass:** one full lap in under 60 seconds without leaving the lane.
- **Goal:** maximize the number of laps in 60 seconds.
- **No human in the loop:** once a run starts, the computer makes every driving decision.
- **Out of lane** means that **any single wheel** crosses an outer boundary. Crossing a center marking (for example, a dashed middle line) is allowed.

## Scope
**In scope:**
- Lane detection that works on **different tracks, colors and markings**. There are no hard-coded colors; the system learns each track in a short calibration.
- Two driving modes:
  - **Center:** follows the middle of the lane.
  - **Racing:** uses the lane width to take wider, faster turns.
- An FPV **simulator** that is as close as possible to the real car, and generates random tracks for testing and tuning.
- An **offline video mode** that draws the lane center and the commands on recorded videos.
- **Full recording** of every run: original video, overlay video, and a CSV of `time, frame, wheel, speed` at the original frame rate.
- **Calibration, tuning ("training") and benchmark tools.**
- A **safety watchdog** that stops the car on camera loss, low confidence, or an emergency-stop key.

**Out of scope:** driving in reverse, changing lanes, multiple cars or obstacles, and hardware changes to the car. The full scope and the track assumptions are in the [SRS](docs/SRS.md) (sections 1.3 and 2.7).

## Approach
One driving pipeline is shared by every mode. Only the frame source and the command destination change:

```
 Frame Source ─► Preprocess ─► Perception ─► Planner ─► Controller ─► Command Sink
 (simulator /    (undistort,   (lane         (where in   (Wheel,       (simulator /
  video file /    bird's-eye    boundaries    the lane    Speed)        real car /
  live camera)    view)         + center)     to drive)                 log only)
```

**Command convention:**
- **Wheel:** 0–100%. 50% = straight, below 50% = left, above 50% = right.
- **Speed:** 0–100% of maximum forward speed.

The architecture is described in detail in [SRS chapter 3](docs/SRS.md#3-system-architecture).

## Project Status

| Phase | Goal | Status |
|---|---|---|
| **P0 — Foundations** | README, SRS, technical review of simulators | 🚧 In progress: SRS ✅ (draft 0.9), README ✅, simulator review ⏳ |
| **P1a — Offline perception** (gate a) | Lane center and Wheel/Speed overlay on recorded FPV videos, in real time | ⏳ Not started |
| **P1b — Simulation** (gate b) | Simulator close to the real car, plus a closed control loop | ⏳ Not started |
| **→ Car handover** | Demonstrate P1a and P1b to course staff | ⏳ |
| **P2 — Real car integration** | Live video and car control; one lap in < 60 s | ⏳ Not started |
| **P3 — Optimization** | Tuning, racing line, higher speed | ⏳ Not started |
| **P4 — Race and demo** | Recorded races, in-class demo, results summary | ⏳ Not started |

Legend: ✅ done · 🚧 in progress · ⏳ not started

## Documents
- [Software Requirements Specification (SRS)](docs/SRS.md): requirements, architecture, test strategy and open issues.
- Simulator technical review: _coming soon_.
- Results summary: _coming soon_.

## Repository Structure
Folders are created as code is added to them. The planned layout:

```
docs/          Documents: SRS, simulator review, results
src/racer/     The driving software: sources, preprocess, perception, planning,
               control, sinks, recording, safety, config
sim/           The simulator (or the adapter to an existing one)
tools/         Calibration, labeling, benchmark and training tools
profiles/      Configuration profiles: car/, track/, driving/
tests/         Automated tests
data/          Small test data (labeled frames). Videos are not stored in the repository.
runs/          Output of each run: videos, CSV, logs (not tracked by git)
```

## Getting Started
_Coming soon._ Installation will take three steps: clone the repository, install the requirements with `pip`, and run a single command. Only a standard laptop is required (no GPU).

## Team
_TBD_

## License
[MIT](LICENSE)
