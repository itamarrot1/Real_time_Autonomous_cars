# Software Requirements Specification (SRS)
## Real-time Autonomous Control of an FPV RC Car — "The Amazing Race"

| Field | Value |
|---|---|
| Document version | 0.1 (draft) |
| Date | 2026-12-08 |
| Status | In progress — chapters 1–2 drafted |
| Authors | _TBD_ |

---

## 1. Introduction

### 1.1 Purpose
This document specifies the requirements for a software system that autonomously drives a mini RC car around a closed track, using only the video stream from the car's on-board FPV (first-person-view) camera.

It is meant for:
- **The development team**, as the reference for design, implementation and testing.
- **Course staff**, to check that the system meets the assignment requirements (Ex4).
- **Future users** (students who are not necessarily from CS) who want to run, calibrate or extend the system.

### 1.2 Problem Statement
Given a live video feed from an FPV RC car, the system must close a real-time control loop (camera → decision → steering and throttle commands) so that the car completes as many laps as possible in 1 minute without leaving the lane.

The minimum for passing is **one full lap in under 60 seconds without leaving the lane**.

### 1.3 Scope
**In scope:**
- **Perception:** detecting the drivable lane (boundaries and center) from FPV frames, on tracks with different layouts, colors and markings.
- **Planning:** choosing a target path inside the lane, from a simple center-following mode up to a time-saving racing line.
- **Control:** computing steering (Wheel) and throttle (Speed) commands in real time. Reverse is not supported.
- **Simulation:** an FPV driving simulator that is as close as possible to the real car and video, and that can generate varied tracks.
- **Offline video mode:** running the pipeline on recorded videos and producing an overlay video plus a command log.
- **Recording:** for every run, saving the original video, the overlay video and a CSV of commands at the original frame rate.
- **Calibration, tuning ("training") and benchmarking tools.**

**Out of scope:**
- Hardware design or modification of the RC car.
- Multi-car racing, overtaking or obstacle avoidance.
- Driving in reverse.
- Tracks that break the assumptions listed in chapter 2 (for example, multi-lane roads or non-flat surfaces).

### 1.4 Definitions and Acronyms

| Term | Meaning |
|---|---|
| **FPV** | First-Person View: the video from a camera mounted on the car. |
| **Frame** | A single image from the video stream. |
| **Lane / Corridor** | The drivable area between the left and right track boundaries. |
| **Boundary** | The left or right limit of the lane (a painted line, tape, or the edge of the track surface). |
| **Center line** | The geometric middle of the lane. It is **computed**, and does not have to be painted on the track. |
| **Racing line** | A target path inside the lane that reduces lap time (outside, then inside, then outside through a turn). |
| **Apex** | The point of a turn where the racing line is closest to the inner boundary. |
| **Wheel** | Steering command, 0–100%. 50% = straight, below 50% = left, above 50% = right. |
| **Speed** | Throttle command, 0–100% of maximum forward speed. |
| **Overlay** | A video where the detected center line (in yellow), the planned path and the Wheel/Speed values are drawn on top of the original frames. |
| **ROI** | Region of Interest: the part of the frame that is processed (for example, below the horizon). |
| **BEV** | Bird's-Eye View: the frame warped so it looks as if taken from above. |
| **Confidence** | A 0–1 score of how reliable the current lane detection is. |
| **Lap** | One full traversal of the closed track, back to the starting point. |
| **Domain randomization** | Generating simulated tracks with random layouts, colors, textures and lighting, so the system is tested on (and can learn from) many variations. |
| **KISS** | "Keep It Simple, Stupid": a design principle that prefers simple, understandable solutions. |

### 1.5 References
1. Ex4 assignment: "The Amazing Race: Real-time Autonomous Control of RC cars" (course document).
2. Sample FPV videos supplied by the course (assignment video and additional videos folder). _Links TBD._
3. Car-control "starting point" supplied by the course. _Link TBD._
4. Sample FPV recording from another team's car (`5.mp4`, 60 seconds, 25 fps, 848×478). It is **one illustrative example only**: it shows typical real-world difficulties, but no design decision may be based on this video alone.
5. IEEE Std 830-1998, *Recommended Practice for Software Requirements Specifications*, used as the structural template for this document.

### 1.6 Document Overview
- **Chapter 2 (Overall Description):** the system context, operating modes, users, environment, assumptions and constraints.
- **Chapter 3 (System Architecture):** a high-level view of the processing pipeline and its interchangeable modules.
- **Chapter 4 (Functional Requirements):** numbered, testable requirements for each module.
- **Chapter 5 (Non-Functional Requirements):** performance, robustness, usability and maintainability.
- **Chapter 6 (Verification and Benchmark):** acceptance criteria, metrics and test strategy.
- **Chapter 7 (Open Issues):** questions that are still unresolved.
- **Appendix A (Traceability):** maps each assignment item to the requirements that cover it.

---

## 2. Overall Description

### 2.1 Product Perspective
The system is a standalone software application that runs on a laptop. It sits between a **frame source** and a **command sink**:

```
Frame source  ──►  Autonomous driving pipeline  ──►  Command sink
(simulator /       (perception → planning →          (simulator / log + overlay /
 video file /       control)                           real car)
 live FPV camera)
```

The pipeline is identical in all cases; only the source and the sink change. The system has two external interfaces whose details are not yet known:
- **Live video input** from the car's FPV camera (receiver/capture method _TBD_).
- **Command output** to the car, through the course-supplied "starting point" (_TBD_).

### 2.2 Development Phases
The assignment is staged: the physical car is handed over only after the preliminary requirements are demonstrated. The product is therefore delivered in phases, and each phase ends with a demonstrable exit criterion.

| Phase | Goal | Exit criterion |
|---|---|---|
| **P0 — Foundations** | Repository, README, SRS, technical review of simulators. | Documents reviewed and committed. |
| **P1a — Offline perception** (gate a) | On recorded FPV videos, compute the lane center in real time and show an overlay with Wheel and Speed. | Overlay video and CSV produced in real time on the course videos. |
| **P1b — Simulation** (gate b) | A simulator close to the real car and video, with a closed control loop driving the simulated car. | The simulated car completes laps on several simulated tracks without leaving the lane. |
| **→ Car handover** | P1a and P1b are demonstrated to course staff. | Car received. |
| **P2 — Real car integration** | Connect to the live video and to the car controls; calibrate the camera; measure latency. | The car completes one full lap in under 60 seconds autonomously. |
| **P3 — Optimization** | Tuning, the racing line, and higher speed. | Lap count improves over the P2 baseline. |
| **P4 — Race and demo** | Recorded races, in-class demo and results summary. | All recordings and the final report delivered. |

Until P2, the simulator is the only closed-loop test environment. Therefore the simulator's fidelity (chapter 4) is a first-class requirement and not a side tool.

### 2.3 Operating Modes

| Mode | Frame source | Command sink | Closed loop? | Main use |
|---|---|---|---|---|
| **Offline video** | Recorded video file | Overlay video and CSV | No | Perception development and gate (a) |
| **Simulation** | Simulator | Simulated car | Yes | Control development, gate (b), tuning |
| **Live** | FPV camera | Real RC car | Yes | Races and demo |
| **Calibration** | Any | None | — | Camera, track-appearance and lane-width calibration |
| **Batch benchmark** | Simulator (headless) or videos | Metrics report | Either | Tuning ("training") and regression testing |

In a recorded video the next frame does not depend on our commands. Offline mode can therefore validate **perception**, but not **driving behavior**. Driving behavior is validated in Simulation and Live modes.

### 2.4 User Classes

| User | Needs |
|---|---|
| **Development team** | Full access to all modes, parameters, logs and tools. |
| **Course staff** | Run the demo and the gate checks with minimal setup; inspect recordings and results. |
| **General student (non-CS)** | Install with a few commands, calibrate a new track without editing code, and run a race from a single command (KISS). |

### 2.5 Operating Environment
- **Hardware:** a standard laptop. A **CPU only** is required. GPU acceleration is out of scope for the current version.
- **OS:** Windows (primary). Linux and macOS are supported on a best-effort basis.
- **Software:** Python 3 with open-source libraries only, installed through a single requirements file.
- **Network:** not required at runtime, except for whatever link the car itself needs (_TBD_).

### 2.6 Design and Implementation Constraints
1. **No human in the loop:** once a run starts, all driving decisions are made by the software.
2. **Real time:** every frame must be processed within the source's frame period. The exact budget is set in chapter 5.
3. **Forward only:** Speed is 0–100%, with no reverse.
4. **No track-specific values in code:** colors, region of interest, horizon position, lane width, camera geometry and controller gains are **configuration values or calibration results**, never hard-coded constants. The defaults must not be derived from a single sample video.
5. **KISS:** prefer simple, explainable methods. A more complex method (for example, a learned model) is added only when a measured benchmark shows that it is needed.
6. **Same pipeline everywhere:** the perception, planning and control code is shared by all operating modes without modification.
7. **Full recording:** every run (in any closed-loop or offline mode) can produce the original video, the overlay video and a CSV of `time, frame, wheel, speed` at the original frame rate.

### 2.7 Assumptions and Dependencies

**Track assumptions** define the class of tracks the system must handle. Any track that meets them is supported, whatever its colors, materials or layout.
- **A1.** The track is a single closed lane on a flat surface.
- **A2.** The lane can be told apart visually from its surroundings, by boundary markings, by a different surface appearance, or both. A center marking is optional.
- **A3.** The lane width is roughly constant along the track and wider than the car.
- **A4.** The car starts inside the lane, facing along the track direction.
- **A5.** Lighting can vary moderately across the track and over time, but the lane remains visible to the camera.
- **A6.** Objects and people may appear outside the lane, but there are no obstacles inside it.

**Car and camera assumptions:**
- **A7.** The camera is mounted rigidly on the car, so its pose relative to the car does not change during a run.
- **A8.** The car accepts steering and throttle commands from the laptop in real time, through the course-supplied interface.

**Dependencies:**
- **D1.** The car is supplied by the course after P1a and P1b are completed.
- **D2.** The control interface ("starting point") and the live-video method are supplied by the course (_details TBD_).
- **D3.** Sample FPV videos are supplied by the course. They are used for development and testing, but each one shows only one track and setup. The system must not be tuned to any single video.

## 3. System Architecture
_To be written._

## 4. Functional Requirements
_To be written._

## 5. Non-Functional Requirements
_To be written._

## 6. Verification and Benchmark
_To be written._

## 7. Open Issues
_To be written._

## Appendix A — Traceability to Assignment
_To be written._
