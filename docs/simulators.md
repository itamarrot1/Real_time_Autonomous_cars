# Review of Existing Simulators

**Question:** is there a ready simulator that can stand in for our car, or do we need to build one?

**Short answer:** Donkey Car is the closest one. Still, we built our own small simulator, because the things that matter most here are our track, our camera and our car's delay, and a laptop without a GPU has to run it.

This is a review of the documentation (checked on 2026-12-26). We did not install or benchmark the other simulators.

## What we need
1. **The same view:** a camera about 10 cm above the floor, with a wide, distorted lens.
2. **The same track:** a mat with two solid lines and a dashed center line, and an easy way to make new tracks.
3. **The same car:** steering and throttle commands that take effect late, as they do over WiFi.
4. **The truth:** the simulator must know when a wheel leaves the lane.
5. **Simple:** runs on an ordinary Windows laptop, without a GPU, after a short installation.

## Comparison

| Simulator | Good for us | Not good for us |
|---|---|---|
| **[Donkey Car](https://docs.donkeycar.com/guide/deep_learning/simulator/)** ([Python package](https://github.com/tawnkramer/gym-donkeycar)) | Made for small RC cars. Camera view, steering and throttle. Field of view and fisheye can be set. Reports the distance from the center line and lap times. Ready to run on Windows. | Fixed list of tracks; changing the scenes needs the [Unity project](https://github.com/tawnkramer/sdsandbox). We found no setting for a command delay. |
| **[CARLA](https://carla.readthedocs.io/en/latest/start_quickstart/)** | Very realistic. Many sensors, with [lens distortion](https://carla.readthedocs.io/en/latest/ref_sensors/). | Full-size cars in cities. Recommends a GPU with 8 GB and uses about 20 GB of disk. The [new version](https://carla-ue5.readthedocs.io/en/latest/start_quickstart/) asks for 16 GB and 225 GB. |
| **[AirSim](https://github.com/microsoft/AirSim)** | Drones and cars, with a camera and a Python interface. | Based on the Unreal game engine, so a new track means building a new scene. Microsoft has [stopped developing it](https://microsoft.github.io/AirSim/). |
| **[Gazebo](https://gazebosim.org/docs/latest/getstarted/)** | The common robotics simulator. Any robot can be described, and there is a [wide-angle camera](https://gazebosim.org/api/sensors/9/classgz_1_1sensors_1_1WideAngleCameraSensor.html). | We would have to build the car and the track ourselves. [Windows support](https://gazebosim.org/docs/latest/install_windows/) is marked experimental and is for Windows 11. |
| **[Udacity](https://github.com/udacity/self-driving-car-sim)** | Simple, with a camera on the car. Known from lane-following courses. | Its owners call the repository deprecated. Full-size roads, and changes need Unity. |
| **[CarRacing](https://gymnasium.farama.org/environments/box2d/car_racing/)** (Gymnasium) | Small and easy to install. A new random track every time. | The picture is from **above** (96x96 pixels), not from the car. It cannot test our lane detection. |

## What we decided
We built our own simulator with only Python, NumPy and OpenCV. The floor is flat, so the camera picture can be computed directly from a top view of the track, without a game engine.

| Need | Our simulator |
|---|---|
| Same view | Wide lens, camera height and tilt, blur and noise. `tools/sim_compare.py` shows simulated and real frames side by side |
| Same track | **Random tracks** (`tools/sim_drive.py`), and a **copy of the real hard track** made from a phone video (`tools/sim_real.py`) |
| Same car | Delay, steering and throttle response. For the copy of the real track they were measured from our recordings |
| The truth | Counts laps and every time a wheel leaves the lane |
| Simple | The same installation as the rest of the project |

Two good ideas that others use too: a random track every time (CarRacing), and distance from the center line and lap times as the score (Donkey Car).

## What our simulator does not do well
- **It does not predict the real car exactly.** In the copy of the hard track, v3.13 lost the lane in some runs, while the real car completed laps with it. We use it to compare versions, not to promise a result on the track.
- The random tracks are driven by an earlier, simpler steering program. Only the copy of the real track runs the program that drives the car.
- The room around the track is only a simple drawing, and there are no people, shoes or other cars.
- The real car's speed changes even with the same throttle. We imitate this only with random changes.

The final test is always the real car: see the [results](results.md).
