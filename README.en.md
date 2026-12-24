[中文](README.md) | English | [Architecture (ZH)](ARCHITECTURE.md) | [Measurements (ZH)](BENCHMARKS.md) | [Deployment (ZH)](docs/realtime/deployment.md) | [Offline workflow](docs/offline-fusion.en.md)

# Unitree G1: real-time mapping and navigation

**While it walks, the robot merges LiDAR and camera into one coloured 3D map, and it finds its way and finds objects in places it has never seen.** There is no scan beforehand, there are no markers, and nobody picks matching points by hand. Localisation and obstacle avoidance use only the LiDAR, the IMU and the leg joints. Four x86 cores keep up in real time without a GPU.

> **This is ongoing research, and it has not run on a real robot yet.** The results below come from public recordings of real robots and from simulation, and each one names its source. By default the interface to the robot only records commands and sends none.

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/map-growth-still.webp">
  <img src="docs/images/realtime/map-growth.webp" width="100%" alt="Animation: a coloured 3D map gradually covers the hall of a car museum as the robot walks. The teal line is the path so far, the inset shows what the robot's camera saw at that moment">
</picture>

**This is a real recording, processed scan by scan in the order it was made.** A quadruped carries the same LiDAR as the G1, a MID-360 mounted upside down, for about 160 metres through a car museum. The teal line is the path the system computed, the white dot is the robot, and the inset is what its camera saw at that moment. Voxels are 3 cm wide, the default is 5 cm. The frames were rendered after the run.

## What works today

| Capability | Result | Source |
| --- | --- | --- |
| Localisation with LiDAR and IMU alone | 1.1–9.1 cm error on six routes | Real recordings, quadruped |
| Walking far and coming back | 1.3 m off after 426 m, 0.9 cm once it recognises the place | Real recording, G1 |
| Recovering from a sensor dropout | 68 of 68 places after 2 s without data | Real recordings, G1 |
| Calibrating the camera by itself | 20 s of walking, no target, within 0.06–0.11° of the dataset's calibration | Real recording, quadruped |
| Reaching a coordinate without a map | 35 of 35 new starting points, no collision | Simulated office |
| Finding an object by name | 9 of 10 searches for a fire extinguisher in an unknown office | Simulation, simulated detector |
| From LiDAR scan to released command | 90 ms median, 99% within 150 ms | Simulation, 4 CPU cores |

Test conditions, failures and the commands to repeat every test are in the [measurements](BENCHMARKS.md).

## The LiDAR gives the shape, the camera gives the colour

![Top left: the robot's photo of a red racing car. Bottom left: the LiDAR points from the same viewpoint, shape only. Right: the coloured map from the same viewpoint, with the number 6, the wheel spokes and the film strip on the wall in the right places](docs/images/realtime/fusion.en.webp)

The number on the car, the wheel spokes and the film strip on the wall sit where they belong, and **this photo was not used to build the map**. Over the whole recording, 334 photos were held out like this one. Compared with the map, they reach a peak signal-to-noise ratio of 23.8 dB.

Shape comes from the LiDAR alone. Colour is projected from the pose the robot had when the photo was taken. Surfaces hidden in the photo stay uncoloured, and where several views disagree, the odd ones are left out. This takes neither a neural network nor frame-by-frame registration. [How it works (ZH)](ARCHITECTURE.md#53-彩色地图cppsrccolor_mapcpp)

### A crooked camera corrects itself after a short walk

![Left: fused with the camera turned by 2 degrees, the number is doubled and the colour of the tyre smears onto the wall. Right: fused after the system calibrated itself, number and spokes are clear again](docs/images/realtime/calibration.en.webp)

On the left the camera calibration was deliberately turned by 2°. The number is doubled and the tyre smears onto the wall. On the right the system first calibrated itself with 20 seconds of walking, which left an error of 0.13°. The held-out photos went from 22.1 dB back to 25.1 dB. The dataset's own calibration reaches 25.2 dB. The system also keeps checking whether the camera was knocked, and by default it only warns. [Method and conditions (ZH)](docs/realtime/calibration.md)

## Finding a way, and an object, without a map

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/closed-loop-still.webp">
  <img src="docs/images/realtime/closed-loop.webp" width="100%" alt="Animation: the simulated G1 walks through the coloured map it is building, looks into every room and finally walks up to the fire extinguisher to confirm it">
</picture>

**The simulated G1 enters this office for the first time and looks for a fire extinguisher.** It builds the map and at the same time walks to surfaces its camera has not seen yet. After 163 seconds it stands in front of the extinguisher and confirms it, 0.1 m from the true position, without a collision on the way. Teal is the path walked, white the current route, the orange circle the target. About 15 times real speed, with the walls cut low.

- **Office** with doors and furniture. All 35 starting points that had never been used before were completed without a collision, over a median of 11 metres.
- **People walking about.** Three pedestrians walk back and forth, and two of them never give way. All 23 starting points were completed. These had been used during development. With new starting points there was one contact, when a pedestrian walked into the robot after it had stopped.
- **Low objects at the feet.** The LiDAR in the head cannot see the floor within about 0.9 m of the feet. With something 8–20 cm high placed there before the first step, the robot hit it 10 times out of 10 with the LiDAR alone and avoided it 10 times out of 10 with the factory depth camera.

## From seeing an obstacle to sending a command

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/latency.en.dark.svg">
  <img src="docs/images/realtime/latency.en.light.svg" width="100%" alt="Latency chart. Median 2.5 ms for the odometry, 12 for the local planner, 18 for the local map, 42 from the end of a scan to a usable map, 90 from the end of a scan to the released command. The last one has a P95 of 138, a P99 of 150 and a maximum of 190 ms">
</picture>

A simulated robot with the real processes, measured by the wall clock on four x86 cores. Three runs of about 50 seconds, and every cell shows the worst of the three. The LiDAR delivers a scan every 100 ms and the last one is used until the next arrives, so about half of the bottom row is waiting. The Orin NX has not been measured yet.

## A slow model does not slow the robot down

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/model-delay.en.dark.svg">
  <img src="docs/images/realtime/model-delay.en.light.svg" width="100%" alt="Line chart. With answers 0.2, 0.7 and 1.2 seconds late, using them as a hint arrives 10 times out of 10 without contact. The other four ways drop to 8, 4, 0 and 0 at 1.2 seconds">
</picture>

Robbyant's [LingBot-Navi](https://github.com/Robbyant/lingbot-navi) predicts the next stretch of a route from images. On our CPU one step of its local planner takes 0.9 seconds or more, and when the route it is given is blocked, 56% of its predictions still run into the obstacle. We therefore compared five ways to use its answers. **Only one still arrived every time with answers 1.2 seconds late: the answer is a hint, and the LiDAR planner decides where to walk.**

The chart shows the simulated office without pedestrians, 10 runs per case, with an ideal predictor that knows the route in place of the model, and with the starting points used during development. By default the system only displays the route a model suggests and does not follow it. The [analysis (ZH)](docs/realtime/lingbot-analysis.md) explains which of the published weights are usable on a G1 and what is missing.

## When the sensors drop out

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/dropout.en.dark.svg">
  <img src="docs/images/realtime/dropout.en.light.svg" width="100%" alt="After 0.2, 0.6, 1.0 and 2.0 seconds without data, 61, 11, 6 and 4 of 68 places recovered before the repair, and all 68 recover now">
</picture>

We cut LiDAR and IMU at the same time at 68 places in real G1 recordings. A place counts as recovered if, three seconds later, the pose differs from the run without a dropout by less than 10 cm and 3°. After a longer gap the system does not guess. The robot stops until it recognises the old map, and an operator releases it again.

## How the parts work together

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/overview.en.dark.svg">
  <img src="docs/images/realtime/overview.en.light.svg" width="100%" alt="Diagram. LiDAR, IMU and joint data enter the process for localisation and avoidance, whose commands reach the G1 through the adapter. The camera feeds the mapping process, which supplies the route. Models on a remote GPU are optional">
</picture>

Not hitting anyone and not falling depend only on LiDAR, IMU and joint data. If the camera fails, the map simply stops gaining colour. If the mapping process hangs, the robot follows its last route for at most 5 seconds and then stops. If a remote model disconnects, walking is not affected. Emergency stop, manual takeover, stale commands, lost localisation and lost communication each have their own protection, listed in the [architecture (ZH)](ARCHITECTURE.md#7-失效行为).

## Run it on your computer

You need neither a robot nor a GPU, only Linux with [uv](https://docs.astral.sh/uv/), CMake, Ninja, a C++17 compiler and Eigen (on Ubuntu `apt install cmake ninja-build g++ libeigen3-dev`).

```bash
git clone https://github.com/Nyarlathoteppppp/G1.git
cd G1
bash realtime/run.sh setup         # Python 3.12 environment
bash realtime/run.sh build         # C++ core
bash realtime/run.sh sim-assets    # Unitree's public G1 model and walking policy, for the simulation only
bash realtime/run.sh sim office --detector color --find extinguisher
```

Open `http://127.0.0.1:8765` in a browser and watch the map grow as the robot walks. More scenes, recording, playback and the public datasets are described in [realtime/README.md](realtime/README.md) (ZH).

## No camera on the robot? Colour the map from a phone video

![Top view of the LiDAR map of an office. Teal and orange points have a verified photo colour, blue-grey points have none](docs/images/office-coverage.en.png)

A LiDAR recording from the G1 and a phone video are enough to build a coloured map afterwards. [LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2) estimates camera poses and depth from the video, and a few landmarks picked by hand align it with the metric LiDAR map. The picture shows 2,048,386 measured points of our office, 23.8% of which received a photo colour that can be checked. [Steps and public sample](docs/offline-fusion.en.md)

## What does not work yet

- **No real robot yet**, and no timing on an Orin NX or a GPU. The simulated IMU is less noisy than a real one, and the pedestrians do not behave like people. [Checklist for the first tests (ZH)](docs/realtime/deployment.md#11-实机核实清单)
- **Glass and mirrors** let the laser through or show things that are not there. For now a person has to mark such areas.
- **Thin ropes and rails** are easy to miss. In real data, a 5 mm barrier rope 2–2.5 m away was marked as an obstacle in only 27% of the scans.
- **Long blank corridors** make the position drift along the corridor. The system reports the error, slows down, and stops when it grows too large.
- **Two rooms with identical furniture** cannot be told apart, and the robot may recognise the wrong one.

## Documentation

Most detailed documents are in Chinese.

| Question | Document |
| --- | --- |
| Why is it built this way, and how do the parts interact? | [Architecture](ARCHITECTURE.md) |
| Where does each number come from, and how do I repeat it? | [Measurements](BENCHMARKS.md) |
| What can Robbyant's navigation model do, and what can it not? | [LingBot analysis](docs/realtime/lingbot-analysis.md) |
| How do I connect sensors and calibrate the camera? | [Calibration](docs/realtime/calibration.md) |
| How are commands sent to the G1, and what limits them? | [G1 adapter](docs/realtime/g1-adapter.md) |
| How do I bring it to a real robot? | [Deployment](docs/realtime/deployment.md) |
| Which computer, camera and network do I need? | [Hardware and budgets](docs/realtime/hardware.md) |
| Where do I get the public recordings? | [Datasets](docs/realtime/datasets.md) |
| What was wrong with the earlier offline system? | [Audit](SYSTEM_AUDIT.md) |

Daily notes, failed attempts and the plan for the next steps are on the [research branch](https://github.com/Nyarlathoteppppp/G1/tree/claude/g1-realtime-navigation).

## Licence and credits

Our own code is available under [Apache-2.0](LICENSE), and [NOTICE](NOTICE) defines what that covers. The museum pictures were processed and rendered from LiDAR and camera data of the [GrandTour](https://grand-tour.leggedrobotics.com/) dataset (Frey, Tuna et al., ETH Zurich, [arXiv:2602.18164](https://arxiv.org/abs/2602.18164)) and stay under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). The simulated G1 comes from Unitree's public [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym), BSD-3-Clause. LingBot-Map 2.0 and LingBot-Navi have their own licences. The repository contains no model weights, raw videos or full LiDAR recordings.
