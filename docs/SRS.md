# Software Requirements Specification (SRS)
## Real-time Autonomous Control of an FPV RC Car — "The Amazing Race"

| Field | Value |
|---|---|
| Document version | 0.1 (draft) |
| Date | 2026-12-08 |
| Status | In progress — chapters 1–4 and 7 drafted |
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

### 4.0 Conventions
- **IDs:** each requirement has an ID of the form `FR-<AREA>-<n>`, and is referenced by it in tests (chapter 6) and in the traceability appendix.
- **Priority (MoSCoW):**
  - **Must:** required to pass the assignment gates or the minimum race requirement.
  - **Should:** important for a good result, but not blocking.
  - **Could:** implemented only if time allows.
- **Baseline approach:** some sections end with a short note on the algorithm we plan to start with. These notes are **not binding**: a requirement is met by any method that satisfies it.
- Performance figures (time budgets, rates) are specified in chapter 5, not here.

### 4.1 Frame Sources (SRC)

| ID | Requirement | Priority |
|---|---|---|
| FR-SRC-1 | The system shall read frames from a recorded video file, together with the frame index and the original frame rate. | Must |
| FR-SRC-2 | The system shall receive frames from the simulator through the simulator adapter. | Must |
| FR-SRC-3 | The system shall receive frames from the car's live FPV video feed. | Must |
| FR-SRC-4 | Every frame shall carry a capture timestamp and a frame index. | Must |
| FR-SRC-5 | In Live mode, the source shall always provide the newest available frame, and drop older unprocessed frames (3.5). | Must |
| FR-SRC-6 | The source in use (file / simulator / live) shall be chosen by configuration or a command-line option, without any code change. | Must |

### 4.2 Calibration (CAL)

**Camera calibration (once per car / camera):**

| ID | Requirement | Priority |
|---|---|---|
| FR-CAL-1 | The system shall provide a guided tool that computes the lens-distortion parameters from images of a printed calibration pattern (for example, a checkerboard on an A4 page). | Must |
| FR-CAL-2 | The system shall provide a guided tool that computes the image-to-ground mapping, from four points at known distances on the floor that the user clicks in a frame. | Must |
| FR-CAL-3 | Camera calibration results shall be saved to the car profile. | Must |
| FR-CAL-4 | In Simulation mode, the camera parameters shall be taken directly from the simulator configuration, with no calibration step. | Must |
| FR-CAL-5 | Each calibration tool shall explain every step on screen, so that it can be used by a non-CS student. | Should |

**Track calibration (once per track):**

| ID | Requirement | Priority |
|---|---|---|
| FR-CAL-6 | With the car placed inside the lane (assumption A4), the system shall automatically learn the track appearance (surface, and boundary markings where present) and the lane width. | Must |
| FR-CAL-7 | The system shall show the result of automatic track calibration (the detected lane drawn on the frame), so the user can confirm it. | Must |
| FR-CAL-8 | The user shall be able to correct the track calibration manually, by marking the surface and the boundaries on a frame, without editing code. | Should |
| FR-CAL-9 | Track calibration results shall be saved to the track profile. | Must |
| FR-CAL-10 | During driving, the learned track appearance shall adapt gradually to changes in lighting. | Should |

> **Baseline approach:** standard camera calibration from a checkerboard pattern, plus a 4-point homography for the ground plane. For track appearance: sample the image area directly in front of the car as "surface", and model the markings as what stands out from it.

### 4.3 Preprocess (PRE)

| ID | Requirement | Priority |
|---|---|---|
| FR-PRE-1 | The system shall correct lens distortion using the car profile. | Must |
| FR-PRE-2 | The system shall transform the image into a bird's-eye view in metric car-frame coordinates (3.4). | Must |
| FR-PRE-3 | The region of interest (for example, the area below the horizon) shall be set from the profiles, and not hard-coded. | Must |
| FR-PRE-4 | Distortion correction and the bird's-eye transform shall be precomputed once, and applied to each frame as one mapping step. | Should |

### 4.4 Perception (PER)

| ID | Requirement | Priority |
|---|---|---|
| FR-PER-1 | For every processed frame, the system shall produce a `LaneEstimate` (3.3): left boundary, right boundary and center line, each with a confidence or marked *not visible*, plus an overall confidence. | Must |
| FR-PER-2 | Lane detection shall not rely on any fixed color. It shall rely on the track appearance learned in calibration, and on the contrast between markings and surface. | Must |
| FR-PER-3 | The system shall detect boundary markings (continuous or dashed) where present. | Must |
| FR-PER-4 | The system shall detect the drivable surface area, so that a lane can be found even without painted boundaries. | Should |
| FR-PER-5 | The system shall detect the edge of the track surface against its surroundings. | Could |
| FR-PER-6 | When a center marking is present, the system shall use it as an extra cue for the center line, but shall **not** treat it as a boundary (1.4). | Must |
| FR-PER-7 | When only one boundary is visible, the system shall estimate the other one from the calibrated lane width. | Must |
| FR-PER-8 | The fusion step shall combine all active detectors, weighted by their confidence. | Must |
| FR-PER-9 | The estimate shall be smoothed over time. When detection fails in a single frame, the system shall use the previous estimate instead of producing a sudden jump. | Must |
| FR-PER-10 | Dark or bright objects outside the lane (people, furniture, shadows) and isolated track defects (folds, seams) shall not be accepted as boundaries. | Should |
| FR-PER-11 | Which detectors are active shall be set in the driving profile. | Must |
| FR-PER-12 | A learned segmentation model can be added as an extra detector. | Could |

> **Baseline approach:** threshold the bird's-eye image against the learned surface appearance (adaptive, not color-specific). Then find marking pixels with a sliding-window search, fit smooth curves for each boundary and for the center marking, and combine them with confidence weights and temporal filtering.

### 4.5 Planner (PLN)

| ID | Requirement | Priority |
|---|---|---|
| FR-PLN-1 | **Center mode:** the planned path shall follow the computed center line. | Must |
| FR-PLN-2 | **Racing mode:** the planned path shall use the lane width to take turns along a wider radius (outside before the turn, inside at the apex, outside on exit), and may cross the center marking. | Should |
| FR-PLN-3 | In every mode, the planned path shall keep the whole car footprint plus the configured safety margin inside the outer boundaries (definition of *Out of lane*, 1.4). | Must |
| FR-PLN-4 | The aggressiveness of Racing mode (how much of the lane width may be used) shall be configurable. | Should |
| FR-PLN-5 | When the overall confidence is below a configurable threshold, the planner shall fall back to Center mode. | Should |
| FR-PLN-6 | The planner shall compute a target speed from: (a) the curvature of the path ahead, (b) the overall confidence, and (c) the maximum speed in the profiles. | Must |
| FR-PLN-7 | Slowing down for a turn shall start **before** the turn, using the path ahead, to make up for system latency. | Must |
| FR-PLN-8 | **Track memory:** using the turn sequence learned in earlier laps to prepare for turns before they are visible. | Could |
| FR-PLN-9 | **Sub-lane mode:** driving in one half of the road, with the center marking treated as a boundary (1.3). | Could |

### 4.6 Controller (CTL)

| ID | Requirement | Priority |
|---|---|---|
| FR-CTL-1 | The controller shall produce Wheel (0–100%, 50% = straight, below 50% = left, above 50% = right) and Speed (0–100%, forward only). | Must |
| FR-CTL-2 | The steering command shall be computed from a look-ahead point on the planned path, and the look-ahead distance shall be configurable. | Must |
| FR-CTL-3 | The steering command shall be smoothed, and its rate of change limited, to prevent oscillation. | Must |
| FR-CTL-4 | Speed changes shall be rate-limited (acceleration and braking limits from the car profile). | Should |
| FR-CTL-5 | The look-ahead distance may grow with speed. | Could |

> **Baseline approach:** Pure Pursuit: steer along the arc that passes through the look-ahead point, converted to Wheel % through the steering mapping in the car profile.

### 4.7 Command Sinks (OUT)

| ID | Requirement | Priority |
|---|---|---|
| FR-OUT-1 | The system shall send each command to the simulated car through the simulator adapter. | Must |
| FR-OUT-2 | The system shall send each command to the real car through the course-supplied interface (OI-3). | Must |
| FR-OUT-3 | In Offline video mode, commands shall be logged and drawn only. | Must |
| FR-OUT-4 | The mapping from Wheel/Speed % to the car's actual signals (center trim, steering limits, throttle range) shall be set in the car profile. | Must |
| FR-OUT-5 | The system shall provide a simple tool to calibrate that mapping (for example, finding the Wheel value at which the car drives straight). | Should |

### 4.8 Recording and Overlay (REC)

| ID | Requirement | Priority |
|---|---|---|
| FR-REC-1 | For every run, the system shall save the **original video** at the original frame rate. | Must |
| FR-REC-2 | For every run, the system shall save an **overlay video** at the original frame rate. | Must |
| FR-REC-3 | For every run, the system shall save a **CSV** with one row per source frame, with the columns `time, frame, wheel, speed` (as the assignment requires), followed by `processed`. | Must |
| FR-REC-4 | For a source frame that was not processed, the CSV row shall record the command in effect at that moment (3.5). | Must |
| FR-REC-5 | The **basic** overlay shall show the computed center line in yellow, and the current Wheel and Speed values. | Must |
| FR-REC-6 | The **detailed** overlay shall also show the detected boundaries, the planned path (in another color), the confidence, the processing rate (FPS) and the driving mode. | Should |
| FR-REC-7 | The overlay level (basic / detailed) shall be selected in the configuration. | Should |
| FR-REC-8 | Recording shall not delay the driving loop (3.5). | Must |
| FR-REC-9 | Each run shall be saved in its own folder, together with a copy of the profiles used, so that any run can be reproduced and compared. | Should |
| FR-REC-10 | The system shall log the processing time of each pipeline stage for every frame. | Should |

### 4.9 Safety (SAF)

| ID | Requirement | Priority |
|---|---|---|
| FR-SAF-1 | The watchdog shall command Speed = 0 when no new frame arrives within a configurable timeout. | Must |
| FR-SAF-2 | The watchdog shall command Speed = 0 when the overall confidence stays below a configurable threshold for longer than a configurable time. | Must |
| FR-SAF-3 | The watchdog shall command Speed = 0 when the driving loop stops responding or fails with an error. | Must |
| FR-SAF-4 | An emergency-stop key shall stop the car at once in every closed-loop mode. | Must |
| FR-SAF-5 | When the program exits for any reason, the last command sent to the car shall be a stop command. | Must |
| FR-SAF-6 | The watchdog shall be active in Simulation mode as well as in Live mode. | Must |

### 4.10 Simulator (SIM)

| ID | Requirement | Priority |
|---|---|---|
| FR-SIM-1 | The simulator shall render the car's camera view with configurable camera height, tilt, field of view, resolution and frame rate. | Must |
| FR-SIM-2 | The simulator shall model lens distortion similar to the real FPV camera. | Must |
| FR-SIM-3 | The simulator shall model the car's motion with a kinematic model (for example, a bicycle model) that has a limited steering angle, acceleration and maximum speed, all configurable. | Must |
| FR-SIM-4 | The simulator shall model a configurable latency between a command and its effect. | Must |
| FR-SIM-5 | The simulator shall generate random tracks that vary in layout, surface and marking colors, lane width, and whether a center marking is present (domain randomization). | Must |
| FR-SIM-6 | The simulator shall support a fixed random seed, so that the same tracks can be reproduced. | Must |
| FR-SIM-7 | The simulator shall report ground truth: car pose, lane position, laps completed and out-of-lane events. | Must |
| FR-SIM-8 | The simulator shall support both lock-step and real-time execution (3.5). | Must |
| FR-SIM-9 | The simulator shall be able to run without a display (headless), for batch tuning. | Must |
| FR-SIM-10 | The simulator shall model lighting changes, motion blur, image noise and objects outside the track. | Should |
| FR-SIM-11 | The simulator shall model track defects (folds, seams, reflections) and wheel slip. | Could |
| FR-SIM-12 | The system shall provide a tool that shows a simulated frame next to a real frame from a similar viewpoint, to demonstrate how close the simulation is to reality. | Must |

### 4.11 Training and Benchmark (TRN)

| ID | Requirement | Priority |
|---|---|---|
| FR-TRN-1 | The system shall provide an automatic search over driving-profile parameters (for example, look-ahead distance, speeds, aggressiveness, detection thresholds), run in the headless simulator. | Must |
| FR-TRN-2 | The search objective shall reward laps per minute, and apply a heavy penalty to every out-of-lane event. | Must |
| FR-TRN-3 | The search shall run on many random tracks, and the selected parameters shall be validated on held-out tracks that were not used in the search. | Must |
| FR-TRN-4 | The system shall provide a benchmark that runs a given profile on a fixed set of simulated tracks, and reports the metrics defined in chapter 6. | Must |
| FR-TRN-5 | The system shall provide a perception benchmark on real videos, against a small set of manually labeled frames. | Must |
| FR-TRN-6 | The system shall provide a simple tool for labeling the lane in real frames. | Should |
| FR-TRN-7 | In the simulator, laps and out-of-lane events shall be counted automatically (from FR-SIM-7). | Must |
| FR-TRN-8 | On the real car, laps and out-of-lane events shall be counted by an observer and checked against the recorded videos. | Must |
| FR-TRN-9 | Automatic lap counting on the real car. | Could |
| FR-TRN-10 | Training a learned lane-segmentation model on simulator data (to be used as FR-PER-12). | Could |

### 4.12 User Interface (UI)

| ID | Requirement | Priority |
|---|---|---|
| FR-UI-1 | Every mode shall start with a single command (for example, `python run.py --mode sim`). | Must |
| FR-UI-2 | A live window shall show the overlay while the system runs. | Must |
| FR-UI-3 | The live window shall support keys for start, stop and emergency stop. | Must |
| FR-UI-4 | All settings shall be changed through the profile files or command-line options, without editing code. | Must |
| FR-UI-5 | Errors shall be reported with clear messages that say what to do (for example, "camera not found — check the receiver connection"). | Should |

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
