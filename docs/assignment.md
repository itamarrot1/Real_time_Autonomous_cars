# Ex4: The Amazing Race: Real-time Autonomous Control of RC cars

> Transcribed from the course document `I2SE_Exe4.docx` (screenshots, 2026-12-15). Links in the original (sample video, starting point, extra FPV videos folder) are not reproduced here.

**Goal**: Design an end-to-end system for an autonomous driving framework for a mini RC car.

**Note**: This assignment should be addressed as a "need-to-work" challenge: make sure your solution fully addresses the requirements and can actually be demonstrated in a live demo.

**Problem statement**: Given a video feed from an FPV RC car, design a real-time control loop allowing the RC car to perform as many racing loops as possible in 1 minute (without getting out of the lane).

## Guidelines

1. The actual track may change, yet the minimal requirement in order to pass is to perform a full (single) loop on the given track in under 1 minute, without getting off the track (stay in the lane).
2. Each group will get an RC mini car for testing, yet in order to get such a car you need to demonstrate the following two preliminary requirements:
   a. Given a video (FPV from the car), compute in real time the middle line and mark it (say in yellow) and mark the required controls in terms of wheel and speed (see image example - 55% wheel is a bit right of forward).
   b. Find (or construct) a related simulation for an FPV car simulation: demonstrate your control solution on the simulation, and make sure the simulation is as close as possible to the physical video (FPV car).
3. The actual racing will be held in TA sessions and in class; your goal is to maximize the number of laps without getting off the track in 1 minute.
4. The RC car control should be done without any "human in the loop" - your computer should be doing all the controlling autonomously; here is a starting point (link in original).
5. Your repository should be **applicable** for the common student (not just CS) → **KISS** and fun.

## To Do

1. **Create** a repository, define the problem and the scope of the project (all in the README).
2. Define an **SRS** document (Software Requirements Spec).
3. Perform a short technical **review** on related simulations.
4. Find or construct your **optimal simulation** (should be **as close as possible** to the real video and control nature of the RC mini car).
5. Given a simulation video, **design** a control loop framework for driving the car in the simulation.
6. Given a video from the RC car, add an **overlay** showing the lane center and your required controls: Wheel and Speed (no reverse needed).
7. Define the **training mechanism** & benchmark for the car, both in simulation and on real videos.
8. Define a testing strategy.
9. **Perform** a set of races; make sure to record everything: Original video, Overlay Video, CSV file with `<time, frame, wheel, and speed>` commands at the original video frame rate.
10. Perform a well-recorded **demo** in class.
11. Conclude the assignment; write down a short description of the **framework results**.

## Q & A

1. Are there additional FPV videos?
   Ans: Sure, see this folder (link in original).
