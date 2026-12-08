# Software Requirements Specification (SRS)
## Real-time Autonomous Control of an FPV RC Car — "The Amazing Race"

| Field | Value |
|---|---|
| Document version | 0.1 (draft) |
| Date | 2026-12-08 |
| Status | In progress — chapters 1–3 and 7 drafted |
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
- Changing lanes while driving.
- Tracks that break the assumptions listed in chapter 2 (for example, non-flat surfaces).

**Optional future extension (not required for the current version):**
- **Sub-lane mode:** treating a center marking as a boundary and driving in only one half of the road (for example, the right half, like on a normal two-way road). The architecture must make this possible to add later, but it will not be implemented unless the core system is complete and time allows.

### 1.4 Definitions and Acronyms

| Term | Meaning |
|---|---|
| **FPV** | First-Person View: the video from a camera mounted on the car. |
| **Frame** | A single image from the video stream. |
| **Lane / Corridor** | The whole drivable road between the two **outer** boundaries. If the road has a center marking (for example, a dashed line), it is only a marking. It is **not** a boundary, and the car may cross it. |
| **Out of lane** | **Any single wheel** crosses an outer boundary. Therefore the whole footprint of the car, plus a safety margin, must stay inside the lane at all times. Crossing the center marking is **not** out of lane. |
| **Boundary** | The left or right outer limit of the lane (a painted line, tape, or the edge of the track surface). |
| **Center marking** | An optional line painted along the middle of the road. When visible, it is used as an extra cue for finding the center line. |
| **Center line** | The geometric middle of the lane. It is **computed** from all available cues (boundaries, surface, center marking), and does not have to be painted on the track. |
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
- **A1.** The track is a single closed road on a flat surface, bounded by two outer boundaries. It may have a center marking, which the car is allowed to cross (see the definition of *Lane* in 1.4).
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

This chapter describes the high-level structure of the system: its modules, the data they exchange, and how they run. It defines **what** each part is responsible for. The algorithms inside each part are specified in chapter 4.

### 3.1 Overview

```
                      ┌──────────────────── Config & Calibration ────────────────────┐
                      │        (car profile · track profile · driving profile)        │
                      ▼               ▼               ▼              ▼                ▼
 ┌──────────┐   ┌────────────┐   ┌────────────┐   ┌─────────┐   ┌────────────┐   ┌──────────┐
 │  Frame   │──►│ Preprocess │──►│ Perception │──►│ Planner │──►│ Controller │──►│ Command  │
 │  Source  │   │            │   │ (detectors │   │         │   │            │   │  Sink    │
 │          │   │            │   │  + fusion) │   │         │   │            │   │          │
 └──────────┘   └────────────┘   └────────────┘   └─────────┘   └────────────┘   └──────────┘
      │                                │               │              │               ▲
      │                                ▼               ▼              ▼               │
      │                         ┌──────────────────────────────────────────┐          │
      └────────────────────────►│        Recorder & Overlay (background)    │          │
                                └──────────────────────────────────────────┘          │
                                ┌──────────────────────────────────────────┐          │
                                │             Safety Watchdog              │──────────┘
                                └──────────────────────────────────────────┘   (can force stop)
```

### 3.2 Modules

| Module | Responsibility | Input | Output |
|---|---|---|---|
| **Frame Source** | Delivers camera frames with a timestamp and frame index. Implementations: simulator, video file, live camera. | — | `Frame` |
| **Preprocess** | Undistorts the lens, applies the region of interest, and warps to the bird's-eye view. The geometry comes from calibration, and the undistortion and warp are combined into one precomputed mapping. | `Frame` | Prepared image(s) |
| **Perception** | Runs the active detectors and fuses their results into one estimate of the lane. | Prepared image(s) | `LaneEstimate` |
| **Planner** | Chooses the target path inside the lane and the target speed, according to the driving mode (Center / Racing) and the safety margin. | `LaneEstimate` | `PlannedPath` |
| **Controller** | Converts the planned path into steering and throttle commands. | `PlannedPath` | `Command` |
| **Command Sink** | Delivers the command. Implementations: simulated car, real car, log only (offline video). | `Command` | — |
| **Recorder & Overlay** | Writes the original video, the overlay video and the CSV log, without delaying the driving loop. | Frames, estimates, commands | Files |
| **Safety Watchdog** | Monitors the system and forces a stop when an unsafe condition is detected (3.8). | System status | Stop command |
| **Config & Calibration** | Loads profiles and runs the calibration procedures that produce them (3.6). | Profile files, calibration frames | Parameters for all modules |

### 3.3 Data Contracts
Modules communicate **only** through the data types below. This allows any module implementation to be replaced without changing the others.

| Type | Main content |
|---|---|
| `Frame` | Image, capture timestamp, frame index, source frame rate. |
| `LaneEstimate` | Left boundary, right boundary and center line, each as a polyline in the car frame (3.4), each with its own confidence (or *not visible*). Also: lane width estimate, overall confidence (0–1), and which detectors contributed. |
| `PlannedPath` | Target path (polyline in the car frame), look-ahead point, target speed, and the active driving mode. |
| `Command` | Wheel (0–100%, 50 = straight), Speed (0–100%), timestamp, and a source tag (controller / watchdog). |

### 3.4 Coordinate System and Units
- All geometry after Preprocess is expressed in **metric units, in the car frame**. The origin is at the car (camera footprint on the ground), the x-axis points forward and the y-axis points left.
- The mapping from image pixels to the car frame is produced by **camera calibration**, and stored in the car profile.
- Using metric units makes parameters such as lane width, safety margin and look-ahead distance meaningful across different cameras, cars and the simulator, and allows a direct comparison between simulation and reality.

### 3.5 Execution Model

The execution model depends on the operating mode:

| Mode | Model | Reason |
|---|---|---|
| Offline video | Single sequential loop; every frame is processed. | The file waits for us, so there is no real-time pressure. Processing time is still measured. |
| Simulation | Single sequential loop. The simulator can either wait for each command (lock-step), or run in real time with simulated latency. | Lock-step makes runs repeatable for tuning. Real-time mode tests the system under realistic timing. |
| Live | Three concurrent workers (below). | The real world does not wait for us, so latency has to be kept to a minimum. |

**Live mode workers:**
1. **Capture worker:** reads frames from the camera as soon as they arrive, and keeps **only the newest one**. Older, unprocessed frames are dropped, so the driving loop always works on the most recent view of the world.
2. **Driving loop (main):** takes the newest frame, then runs Preprocess → Perception → Planner → Controller → Command Sink. It hands its results to the recorder without waiting.
3. **Recording worker:** receives **every** source frame, together with the results, through a queue, and writes them to disk at its own pace. Slow disk writes never delay steering.

**Recording rule for dropped frames:** the CSV has one row per **source** frame, as the assignment requires. For a frame that the driving loop skipped, the row records the command **in effect** at that moment (the last command sent), and a `processed` column marks whether that frame was actually processed.

### 3.6 Configuration Profiles
All tunable values live in three separate profiles, so that one part can be changed without touching the others:

| Profile | Contents | Changes when… |
|---|---|---|
| **Car profile** | Camera calibration (lens distortion, mounting height and angle), steering and throttle mapping, car dimensions, maximum speed, measured latency. | The car or the camera changes. |
| **Track profile** | Learned track appearance (surface and markings), lane width, region-of-interest settings. | The track changes. Created by the calibration procedure, without editing code. |
| **Driving profile** | Driving mode (Center / Racing), aggressiveness, safety margin, controller gains, speed limits, active detectors. | We tune behavior. This is the profile that "training" optimizes. |

### 3.7 Perception: Detector Plug-ins and Fusion
- Each lane-detection method is a separate **detector** with a common interface: it receives the prepared image(s) and returns a partial lane estimate with a confidence.
- The initial detectors are planned to be: **marking detector** (boundary lines and center marking), **surface detector** (drivable-area appearance) and **edge detector** (where the track surface ends). Their algorithms are specified in chapter 4.
- The **fusion** step combines the available detector outputs, weighted by confidence, into one `LaneEstimate`, and uses earlier frames to keep the estimate stable (temporal smoothing).
- The driving profile selects which detectors are active. New detectors (for example, a learned segmentation model) can be added without changing existing code, and compared through the benchmark (chapter 6).

### 3.8 Safety Watchdog
The watchdog forces Speed = 0 when any of these happens:
- No new frame has arrived within a configurable timeout (for example, the camera disconnected).
- The overall lane confidence stays below a configurable threshold for longer than a configurable time.
- The driving loop stops responding or raises an unhandled error.
- The operator presses the emergency-stop key.

The watchdog is active in **all** closed-loop modes, including simulation, so that it is tested before the real car is available.

### 3.9 Simulator Integration
- Any simulator connects through an **adapter** that implements the same two interfaces: Frame Source (renders the car's camera view) and Command Sink (applies Wheel/Speed to the simulated car).
- Therefore the simulator can be replaced without changing the driving code.
- The choice of simulator is made in the technical review (assignment task 3). The fidelity requirements for the simulator are specified in chapter 4.

### 3.10 Extension Points
The architecture is designed so that the following can be added later without changing the existing structure:

| Extension | Where it plugs in |
|---|---|
| Learned lane detector (segmentation model) | A new detector in Perception (3.7). |
| Sub-lane mode (driving in one half of the road) | Perception output (center marking treated as a boundary) plus a Planner option. |
| Track memory (learning the turn sequence over laps) | A Planner component that uses earlier laps. |
| GPU acceleration | Inside individual modules, without changing the interfaces. |
| A different simulator or car | A new adapter (3.9) or car profile (3.6). |

## 4. Functional Requirements
_To be written._

## 5. Non-Functional Requirements
_To be written._

## 6. Verification and Benchmark
_To be written._

## 7. Open Issues

| # | Question | Why it matters | Ask / owner | Status |
|---|---|---|---|---|
| OI-1 | What counts as "getting out of the lane"? Is one wheel crossing an outer boundary already out, or only the whole car? | Sets the safety margin, and how far the racing line may go toward the boundaries. | Course staff | **Resolved:** one wheel out = out of lane (see *Out of lane* in 1.4). |
| OI-2 | Confirm that the whole road between the outer boundaries is the lane, and that crossing the center marking is allowed. | The current design assumes this (1.4, A1). If it is wrong, sub-lane mode becomes mandatory. | Course staff | **Resolved:** crossing the center marking is allowed, and the racing mode is expected to use it. |
| OI-3 | How does the laptop send commands to the car (the "starting point")? | Defines the command-sink interface for Live mode. | Course material | Open |
| OI-4 | How is the live FPV video received on the laptop, and what is its latency? | Defines the frame-source interface, and the latency to model in the simulator. | Team measurement (P2) | Open — to be measured by the team once the car is received. Until then, the simulator uses a configurable latency with a conservative estimate. |
| OI-5 | Links to the assignment video and the additional videos folder. | Needed for P1a and the benchmark set. | Course material | **Partly resolved:** the videos are available, but most of them show tracks similar to the sample. Real-video variety is limited, so track variety must come mainly from the simulator (domain randomization). |

## Appendix A — Traceability to Assignment
_To be written._
