[中文](README.md) | English | [Architecture (ZH)](ARCHITECTURE.md) | [Test results (ZH)](BENCHMARKS.md) | [Deployment guide (ZH)](docs/realtime/deployment.md) | [Offline workflow](docs/offline-fusion.en.md)

# Real-time navigation and offline mapping for the Unitree G1

- **[Explore our office scan](#office-demo)** — We scanned an office with a G1 EDU and filmed it with a phone. Robbyant’s [LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2) reconstructs the scene from video. The [offline tools](fusion/) place landmarks from the footage on the LiDAR map.
- **[Run the navigation simulation](#run-it-on-your-computer)** — The [real-time system](realtime/) maps unfamiliar rooms as it plans a route. Localisation, mapping and obstacle avoidance run on four x86 CPU cores without a GPU. An optional camera supplies images for colour and object recognition. The recognition model can run on a separate machine.

> The office scan came from a physical G1 EDU. Real-time navigation results come from public recordings and simulations. We have yet to test autonomous walking on a physical G1 or measure performance on the Orin NX. By default the robot interface checks commands without transmitting them.

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/map-growth-still.webp">
  <img src="docs/images/realtime/map-growth.webp" width="100%" alt="Animation: a coloured 3D map gradually covers the hall of a car museum as the robot walks. The teal line is the path so far, the inset is the robot's camera picture">
</picture>

**This is a real recording, processed scan by scan in the order it was made.** A quadruped carries the same LiDAR as the G1, a MID-360 mounted upside down, for about 160 metres through a car museum. The teal line is the path the system computed, the white dot is the robot, and the inset is its camera picture, held on the previous photo while people are in view. The small cubes of the map (voxels) are 3 cm wide here and 5 cm by default. The frames were rendered after the run, at about 36 times real speed and without anything higher than about 2.5 m above the floor.

## What works today

| Capability | Result | Source |
| --- | --- | --- |
| Localisation with LiDAR and IMU alone | 1.1–9.1 cm RMS error on six routes of 49–219 m | Real recordings, quadruped |
| Walking far and coming back | Back at the start after 426 m, 1.3 m off. Once it recognises the place, 0.9 cm | Real recording, G1 |
| Recovering from a sensor dropout | Position recovered in 68 of 68 cuts of 2 s | Real recordings, G1 |
| Calibrating the camera by itself | 20 s of walking, no target, 0.1–0.2° from the dataset's calibration | Real recording, quadruped |
| Reaching a coordinate without a map | 40 of 40 new starting points, no collision | Simulated office |
| Reaching a coordinate among people walking about | 37 of 40 new starting points. People bumped into the robot in 7 runs, and it fell in 3 of them | Simulated hall, three pedestrians, two of whom never give way |
| Finding an object by name without a map | Fire extinguisher found within 240 s in 9 of 10 searches from the same starting point | Simulated office, recognition simulated |
| From the end of a LiDAR scan to the command | 90 ms median, 99% within 150 ms | Simulated robot, timed on four CPU cores |

Test conditions, failures and commands are in the [test results (ZH)](BENCHMARKS.md).

## The LiDAR gives the shape, the camera gives the colour

![Top left: the robot's photo of a red racing car. Bottom left: the LiDAR points from the same viewpoint, shape only. Right: the coloured map from the same viewpoint, with the number 6, the wheel and the film strip on the wall in the right places](docs/images/realtime/fusion.en.webp)

Top left is the robot's photo, bottom left the shape measured by the LiDAR alone, and on the right the fused map. The number on the car, the wheel and the film strip on the wall sit where they belong, and **this photo was not used to build the map**.

Over the whole recording, 334 photos were held out like this one as a test. Only the coloured points of the map are compared, after matching the brightness of each photo. The colours differ by 2% (median), and the peak signal-to-noise ratio is 23.8 dB. The test used 3 cm voxels, this picture and the next one 2 cm, to show more detail.

Shape comes from the LiDAR alone. Colour is projected from the pose the robot had when the photo was taken. Surfaces hidden in the photo stay uncoloured. Several views of a surface are averaged with weights, and the ones that disagree count very little. This takes neither a neural network nor frame-by-frame registration. [How it works (ZH)](ARCHITECTURE.md#53-彩色地图cppsrccolor_mapcpp)

### A misaligned camera is recalibrated by a 20-second walk

![Left: fused with a camera calibration that is off by 2 degrees, orange from the car body gets onto the tyre, and there are specks on the wall beside it. Right: fused after the automatic calibration, the edge of the tyre and the wall are clean](docs/images/realtime/calibration.en.webp)

On the left the camera calibration was deliberately changed by 2°. Orange from the car body gets onto the tyre, and orange and grey specks appear on the wall beside it. For the right picture the system first calibrated the camera from 20 seconds of walking, which left an error of 0.13°, and then built the map again. The held-out photos went from 22.1 dB back to 25.1 dB. The dataset's own calibration reaches 25.2 dB. These figures use only the first 70 seconds and 2 cm voxels, so they cannot be compared with the 23.8 dB above.

The starting value has to be within 3°. While running, the system also keeps checking whether the camera was knocked, and by default it only warns. [Method and conditions (ZH)](docs/realtime/calibration.md)

## Finding a way, and an object, without a map

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/closed-loop-still.webp">
  <img src="docs/images/realtime/closed-loop.webp" width="100%" alt="Animation: the simulated G1 walks through the coloured map it is building, looks into every room and finally walks up to the fire extinguisher to confirm it">
</picture>

**The simulated G1 enters this office for the first time and looks for a fire extinguisher.** It has an extra camera facing forward. While it builds the map, it walks to surfaces this camera has not seen yet. 163 seconds after the search began, it stops 1.5 m in front of the extinguisher and confirms it. The position it reports is 0.1 m off, and there was no collision on the way. Teal is the path walked, white the current route, the orange circle the target, and dark blue what the camera has not seen yet. About 15 times real speed. The clock starts at power-on, and walls are drawn only up to 0.4 m.

Recognition is simulated here and answers within about half a second. The real model, OWLv2, needs about 4 seconds per photo on this CPU. Asked for 10 things in the museum recording above, its first answer was right for 7.

The next three results are from simulation too:

- **Office** with four rooms, doors and furniture, always the same layout and goal. The robot arrived from all 40 starting points that had never been used before, without a collision, over a median of 13 metres.
- **People walking about.** Three pedestrians walk back and forth in a hall, and two of them never give way. The robot arrived from 37 of 40 new starting points. In 7 runs a pedestrian walked into it while it was standing or moving out of the way, and in 3 of these it fell.
- **Low objects at the feet.** The LiDAR in the head cannot see the floor within about 0.9 m of the feet. With something 8–20 cm high placed there before the first step and the LiDAR alone, the robot hit it in 8 of 10 runs and fell in 7. With the factory depth camera it never touched it in 10 runs.

## From seeing an obstacle to sending a command

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/latency.en.dark.svg">
  <img src="docs/images/realtime/latency.en.light.svg" width="100%" alt="Latency chart. Median 2.5 ms for the odometry, 12 for the local planner, 18 for the local map, 42 from the end of a scan to a usable map, 90 from the end of a scan to the command. The last one has a P95 of 138, a P99 of 150 and a maximum of 190 ms">
</picture>

A simulated robot with the real processes, running in real time on four x86 cores. Three runs of about 50 seconds, and every number is the worst of the three. The LiDAR delivers a scan every 100 ms and the last one is used until the next arrives, so about half of the bottom row is waiting. The first points of a scan are another 100 ms older. The Orin NX has not been measured yet.

## A slow model does not slow the robot down

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/model-delay.en.dark.svg">
  <img src="docs/images/realtime/model-delay.en.light.svg" width="100%" alt="Line chart. With answers 0.2, 0.7 and 1.2 seconds late, using them as a hint arrives 10 times out of 10 without contact. The other four ways drop to 8, 4, 0 and 0 at 1.2 seconds">
</picture>

[LingBot-Navi](https://github.com/Robbyant/lingbot-navi) from Robbyant (Ant Group) predicts the next stretch of a route from images. On the same CPU one step of its local planner takes 0.9 seconds or more. At 44 places in a real recording from a quadruped, 56% of its predictions still ran into the obstacle when the route it was given was blocked. We therefore compared five ways to use its answers, the five lines in the chart. **Only one still arrived every time with answers 1.2 seconds late: the answer is a hint, and the LiDAR planner decides where to walk.** Without any model the robot also arrived 10 times out of 10 in almost the same time, so the model brings no gain yet.

The chart shows the simulated office without pedestrians, 10 runs per case, with an ideal predictor that knows the route in place of the model, and with the starting points used during development. By default the system only displays the route a model suggests and does not follow it. The [analysis (ZH)](docs/realtime/lingbot-analysis.md) explains which of the published weights are usable on a G1 and what is missing.

## When the sensors drop out

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/dropout.en.dark.svg">
  <img src="docs/images/realtime/dropout.en.light.svg" width="100%" alt="After 0.2, 0.6, 1.0 and 2.0 seconds without data, an earlier version recovered 61, 11, 6 and 4 of 68 positions, and all 68 recover now">
</picture>

We cut LiDAR and IMU at the same time at 68 places in real G1 recordings. A position counts as recovered if, three seconds later, it differs from the run without a dropout by less than 10 cm and 3°. The grey dots show an earlier version of this system. After a longer gap the system does not guess. The robot stops until it recognises the old map, and an operator releases it again.

## How the parts work together

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/overview.en.dark.svg">
  <img src="docs/images/realtime/overview.en.light.svg" width="100%" alt="Diagram. LiDAR, IMU and joint data enter the process for localisation and avoidance, whose commands reach the G1 through the adapter. The camera feeds the mapping process, which supplies the route. Models on a remote GPU are optional">
</picture>

Walking, avoiding obstacles and stopping need only LiDAR, IMU and joint data. Without the colour camera the map gains no more colour and a search ends. Without a depth camera, new low objects at the feet go unseen. If the mapping process hangs, the robot follows its last route for at most 5 seconds and then stops. If a remote model disconnects, walking is not affected. Emergency stop, manual takeover, stale commands, lost localisation and lost communication each have their own protection, listed in the [architecture (ZH)](ARCHITECTURE.md#7-失效行为).

## Run it on your computer

You need neither a robot nor a GPU, only Linux with git, [uv](https://docs.astral.sh/uv/), CMake, make, a C++17 compiler and Eigen (on Ubuntu `apt install git cmake make g++ libeigen3-dev`). The build takes about 3 minutes, and all files together need about 700 MB.

```bash
git clone https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation.git
cd unitree-g1-mapping-and-navigation
bash realtime/run.sh setup         # Python 3.12 environment
bash realtime/run.sh build         # C++ core
bash realtime/run.sh sim-assets    # Unitree's public G1 model and walking policy, for the simulation only
bash realtime/run.sh sim office --detector color --find extinguisher
```

While the last command runs, open `http://127.0.0.1:8765` in a browser and watch the map grow as the robot walks (the page is in Chinese). The program ends by itself after 2–3 minutes, when the robot has found the extinguisher. `--detector color` recognises it by its colour, in place of the real model. More scenes, recording, playback and the public datasets are described in [realtime/README.md](realtime/README.md) (ZH).

<a name="office-demo"></a>

## Office scan · Phone video and G1 LiDAR

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/office-fusion-still.webp">
  <img src="docs/images/office-fusion.webp" width="100%" alt="One office from a fixed viewpoint. The views cycle through the LiDAR scan, the phone reconstruction and the scan coloured from video.">
</picture>

Watch the curved reception desk on the right. The **G1 LiDAR** scan shows its shape. **LingBot-Map 2.0** reconstructs its appearance from the main phone sequence. We picked fixed landmarks visible in both views to align two video batches to the LiDAR frame. The final view keeps each measured position and adds colour only where multiple frames agree. The remaining points stay cyan. This workflow runs without LingBot-Navi.

The animation shows a sample with the floor and ceiling hidden. Of **2,048,386 LiDAR points** in the full map, **486,630 (23.8%)** have colour supported by at least two frames. [Full coverage](docs/images/office-coverage.en.png) · [Per-batch results (ZH)](fusion/results/README.md)

### Explore the public sample in 3D

The [public sample](examples/office.npz) comes from a separate stationary scan near the glass partition. The full office recordings and point cloud stay private. With Bash and [uv](https://docs.astral.sh/uv/) installed, run these commands from the repository root.

```bash
cd fusion
bash run.sh setup
bash run.sh demo
```

Open the generated `fusion/field/office.html` file in a browser. In the [viewer](docs/images/office-viewer.png), switch between LiDAR (雷达), video (视频) and overlay (叠合). Select orange marker 6 to inspect the registration error.

[Offline workflow](docs/offline-fusion.en.md) · [Set up another site (ZH)](fusion/docs/跨场地融合.md) · [Why the navigation system cannot load fused.ply directly](docs/offline-fusion.en.md#navigation)

## What does not work yet

- **No real-robot run for real-time navigation yet**, and no timing on an Orin NX or a GPU. The simulated IMU is less noisy than a real one, and the pedestrians do not behave like people. [Checklist for the first tests (ZH)](docs/realtime/deployment.md#11-实机核实清单)
- **Real-time colour mapping needs a forward view.** The factory camera looks down and does not see walls above 1 m. The public G1 recordings contain no camera data, so real-time colour mapping has only been tried on a quadruped's recording and in simulation. [Choosing a camera (ZH)](docs/realtime/hardware.md)
- **Glass and mirrors** let the laser through or show things that are not there. Nothing handles them yet, and areas cannot be marked as off limits in the software, so such places have to be avoided.
- **Thin ropes and rails** are easy to miss. In real data, a 5 mm barrier rope 2–2.5 m away was marked as an obstacle in only 27% of the scans.
- **Long blank corridors** make the position drift along the corridor. The system reports the error, slows down, and stops when it grows too large. In simulation it arrived from 8 of 10 new starting points, up to 0.9 m off, and stopped on the way from the other 2.
- **Two rooms with identical furniture** cannot be told apart, and the robot may recognise the wrong one.

## Documentation

Most detailed documents are in Chinese.

| Question | Document |
| --- | --- |
| Why is it built this way, and how do the parts interact? | [Architecture](ARCHITECTURE.md) |
| Where does each number come from, and how do I repeat it? | [Test results](BENCHMARKS.md) |
| What can Robbyant's navigation model do, and what can it not? | [LingBot analysis](docs/realtime/lingbot-analysis.md) |
| How do I connect sensors and calibrate the camera? | [Calibration](docs/realtime/calibration.md) |
| How are commands sent to the G1, and what limits them? | [G1 adapter](docs/realtime/g1-adapter.md) |
| How do I bring it to a real robot? | [Deployment](docs/realtime/deployment.md) |
| Which computer, camera and network do I need? | [Hardware and budgets](docs/realtime/hardware.md) |
| Where do I get the public recordings? | [Datasets](docs/realtime/datasets.md) |
| What was wrong with the earlier offline system? | [Audit](SYSTEM_AUDIT.md) |

Daily notes, failed attempts and the plan for the next steps are on the [research branch](https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation/tree/claude/g1-realtime-navigation).

## Licence and credits

Our own code is available under [Apache-2.0](LICENSE), and [NOTICE](NOTICE) defines what that covers. The museum pictures were processed and rendered from LiDAR and camera data of the [GrandTour](https://grand-tour.leggedrobotics.com/) dataset (Frey, Tuna et al., ETH Zurich, [arXiv:2602.18164](https://arxiv.org/abs/2602.18164)) and stay under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). The simulated G1 comes from Unitree's public [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym), BSD-3-Clause. LingBot-Map 2.0 and LingBot-Navi have their own licences. The repository contains no model weights, raw videos or full LiDAR recordings.
