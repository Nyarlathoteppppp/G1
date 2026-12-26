[中文](offline-fusion.md) | English | [Project home](../README.en.md) | [Method (ZH)](method.md) | [Commands (ZH)](../fusion/README.md) | [Field Manual (ZH)](../fusion/docs/现场手册.md)

# Phone video aligned to a G1 LiDAR map (offline workflow)

[Office animation](../README.en.md#office-demo) · [Real-time navigation and simulation (ZH)](../realtime/README.md)

**Locate a landmark from phone footage on a G1 LiDAR map.** Robbyant’s [LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2) estimates camera poses and pixel depths from video. Pick fixed features visible in both captures and the software aligns the reconstruction to the LiDAR map in metres.

[Site guide (ZH)](../fusion/docs/跨场地融合.md) · [Template](../examples/site.json) · [Fusion CLI](../fusion/fieldkit.py) · [Cloud pairs](../fusion/cloud_pair.py) · [CPU port](../map2/port/cpu_infer.py) · [ZIP](https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation/archive/refs/heads/main.zip)

![Top view of all mobile LiDAR returns, grouped by the video set providing verified colour or shown in blue-grey if no colour is available](images/office-coverage.en.png)

**The merged file retains all 2,048,386 points in the mobile office scan.** Teal marks points coloured from five jointly registered videos. Orange marks those coloured from a separate 68-frame clip. Blue-grey marks points without verified colour. Across 1,237 frames, **486,630 distinct returns** have a source pixel and a corroborating view. The 23.8% figure is a fraction of LiDAR returns. It says nothing about walkable floor area. [Measurements and conditions](../fusion/results/README.md)

## Reuse the workflow at a new site

| Inputs you already have | Start here |
| --- | --- |
| LiDAR map and a visual PLY | [Register the two clouds](../fusion/docs/点云配准.md) with paired landmarks and inspect the held-out errors |
| LiDAR map, sampled images and Map2 predictions | [Create a site project](../fusion/docs/跨场地融合.md) to export a full `fused.ply` with pixel provenance |
| Additional clips registered to the same map | [Merge the clips](../fusion/sitefusion/merge.py) and regenerate the [coverage plot](../fusion/sitefusion/overview.py) |
| Raw point cloud and IMU streams plus phone video | [Build the map and extract frames](../fusion/docs/现场手册.md) |

Each new map needs its own configuration and fixed landmarks. Estimate scale, rotation and translation separately for each clip. Captures can be discontinuous as long as each has landmarks on the same map. Keep floor levels and map versions separate. [Two generated test layouts](../fusion/demo/surveys.py) work without sensors or weights.

## Planning a stop in an exhibition hall

Suppose a tour should stop at the East Wing display case. The team needs two positions on the map.

1. **Where is the exhibit?** In two registered frames from different angles, click the centre of the same plaque. Review the result and export the name and surface coordinates to `poi.json`. [Look it up](../fusion/sitefusion/poi.py) by name, alias, or region plus name.
2. **Where should the robot stand?** Measure a spot on the floor in front of the case and save it in `stands.json` under the landmark ID. Run [A*](../fusion/planner.py) to check whether the LiDAR grid contains a path from the start to that spot.

The tools support human annotation and offline route checks. They send no motion commands to the G1.

<a name="navigation"></a>

## Connecting an offline map to navigation

The offline [`fused.ply`](../fusion/sitefusion/merge.py) stores LiDAR points, colours and source references. The real-time system’s `--map` option reads a [map directory](../realtime/runtime/map_files.py) and restores [keyframes, a grid and colour data](../realtime/runtime/stored.py). A directory containing only the offline export lacks that state.

For a request such as “take me to the water dispenser”, the offline landmark gives a point on the dispenser. An integration needs to match the site and map version, transform the landmark into the live map frame, then choose a reachable spot with a clear view using current obstacle data. The [goal selector](../realtime/semantic_memory/resolve.py) exists. Importing offline landmarks and transforming their coordinates still requires integration.

## Reproduce the office alignment

![Single-station Unitree G1 cyan LiDAR scan, LingBot-Map 2.0 coloured visual points, and same-view registered overlay showing the green phone trajectory, blue fit landmarks, and orange held-out check landmarks](images/office-registration.png)

**Static scan and clip 02.** This smaller public example uses a separate LiDAR recording. Cyan points at top left come from a static G1 scan. Coloured points below come from the phone reconstruction. The right panel overlays the two point clouds. Green traces the estimated camera path. The floor and blue points 1–3 constrain the fit. Orange points 4–6 are reserved for evaluation.

The [public sample](../examples/office.npz) includes 339,454 LiDAR returns, 145,000 visual points and 68 camera poses. Use the [six landmark pairs](../examples/landmarks.json) to reproduce the alignment without a robot, GPU or model weights. First-time setup uses Bash and [uv](https://docs.astral.sh/uv/) to fetch Python 3.12 dependencies.

```bash
git clone https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation.git
cd unitree-g1-mapping-and-navigation/fusion
bash run.sh setup
bash run.sh example
```

If you downloaded the ZIP, run `cd fusion` from the extracted repository root and then run the last two commands.

The [example](../fusion/example.py) writes to `fusion/field/example/`. Inspect `transform.json` for the coordinate transform and `residuals.csv` for each landmark’s error. The two clouds and camera trajectory are in `clouds.npz`. The file `visual_in_lidar.ply` contains the coloured visual points in the LiDAR frame.

<details>
<summary>Open the local 3D viewer instructions and screenshot</summary>

To inspect the result, run `bash run.sh demo` in `fusion/` and open `field/office.html` locally. Toggle LiDAR (雷达), video (视频) and overlay (叠合). Select orange marker 6 to compare the estimated position with the measured edge.

![Screenshot of the optional local 3D viewer showing the overlaid office point clouds and held-out landmark error panel](images/office-viewer.png)

</details>

Points 4 and 5 differ by **2.28 cm** and **1.86 cm** from their LiDAR references. Point 6 lies beyond the span of the fit landmarks, with only six returns on the vertical edge. Its error reaches **14.49 cm**. The **8.54 cm** 3D RMSE across those three checks describes local agreement along this partition. [Reproduce the calculation](../examples/METHOD.md)

## Map your own site

The phone and LiDAR can record at different times. Capture fixed features such as door frames and wall corners that are easy to identify in both. When splitting a walk into clips, include some of the same landmarks on each side of a cut.

1. [Build a metric map](../fusion/lidar/README.md) from the G1 point cloud and IMU streams. This produces `mobile.npy` and a record of observation support in `support.npy`.
2. Run [`prepare` and `infer`](../fusion/pipeline.py) on a continuous landscape video. LingBot-Map 2.0 estimates camera poses, intrinsics, depth and confidence for each frame.
3. [Mark fixed features](../fusion/alignment/README.md) and reserve other landmarks to check the fit. If you have per-frame predictions, start with `init` below. Copy the [template](../examples/site.json) to `field/hall_a_v1/project.json` and set the paths relative to that file.

```bash
# Run in fusion/ after setup
D=field/hall_a_v1
bash run.sh site init "$D/project.json" --out "$D/jobs"
# Edit each alignment.json using alignment/picker.html and save it in place
bash run.sh site fuse "$D/jobs" --out "$D/result"
bash run.sh -m sitefusion.overview "$D/result/merged" --out "$D/coverage.png" --language en
```

Inspect `report.json` for rejected clips and `merged/fusion.json` for each clip’s contribution. For drift within a clip, try [joint refinement and rechecking](../fusion/multiclip/README.md). Review and export landmarks in the [local workbench](../fusion/workbench.py).

**Compute requirements.** Our [unofficial Mac CPU port](../map2/port/README.md) uses the public Base Streaming weights without GCR. On an Apple M1 Pro with 16 GB of memory, inference on 68 frames (512×288) from a 13.43-second office clip took **7 min 39 s** using six CPU threads and FP32. This was an offline run. [Experiment details](../map2/README.md)

[Capture checklist](../fusion/docs/现场手册.md) · [Commands](../fusion/README.md) · [Method](method.md) · [Test runner](../fusion/run.sh). Run `bash run.sh test` in `fusion/` with FFmpeg and ffprobe installed. Most detailed guides are in Chinese.

<details>
<summary>Browse source code and guides by module</summary>

- **Working with new sites**. [fusion/fieldkit.py](../fusion/fieldkit.py), [fusion/cloud_pair.py](../fusion/cloud_pair.py), [fusion/sitefusion/merge.py](../fusion/sitefusion/merge.py), [fusion/sitefusion/overview.py](../fusion/sitefusion/overview.py), [fusion/tests/test_fieldkit.py](../fusion/tests/test_fieldkit.py)
- **Public sample and mathematical method**. [fusion/example.py](../fusion/example.py), [fusion/alignment/floor.py](../fusion/alignment/floor.py), [examples/METHOD.md](../examples/METHOD.md), [docs/method.md](method.md)
- **Mobile LiDAR and CPU video inference**. [fusion/lidar/capture.py](../fusion/lidar/capture.py), [fusion/lidar/estimate.py](../fusion/lidar/estimate.py), [fusion/lidar/surfel.cpp](../fusion/lidar/surfel.cpp), [fusion/lidar/map.py](../fusion/lidar/map.py), [map2/port/cpu_infer.py](../map2/port/cpu_infer.py), [map2/port/verify_cache.py](../map2/port/verify_cache.py)
- **Alignment, multi-clip refinement, and cross-clip checks**. [fusion/pipeline.py](../fusion/pipeline.py), [fusion/alignment/align.py](../fusion/alignment/align.py), [fusion/crosscheck.py](../fusion/crosscheck.py), [fusion/multiclip/prepare.py](../fusion/multiclip/prepare.py), [fusion/multiclip/solve.py](../fusion/multiclip/solve.py), [fusion/multiclip/evaluate.py](../fusion/multiclip/evaluate.py), [fusion/multiclip/apply.py](../fusion/multiclip/apply.py)
- **Colouring, workbench, and optional pre-labelling**. [fusion/workbench.py](../fusion/workbench.py), [fusion/sitefusion/paint.py](../fusion/sitefusion/paint.py), [fusion/sitefusion/geometry.py](../fusion/sitefusion/geometry.py), [fusion/sitefusion/poi.py](../fusion/sitefusion/poi.py), [fusion/docs/api.md](../fusion/docs/api.md), [fusion/deepseek_labels.py](../fusion/deepseek_labels.py) (local crop preview by default with no upload, see [fusion/docs/DeepSeek.md](../fusion/docs/DeepSeek.md))
- **Grid planning, local replay, viewer, and archives**. [fusion/edge_plan.py](../fusion/edge_plan.py), [fusion/planner.py](../fusion/planner.py), [fusion/edge_replay.py](../fusion/edge_replay.py), [fusion/demo/build.py](../fusion/demo/build.py), [fusion/docs/局部权重.md](../fusion/docs/局部权重.md), [fusion/edge_kit/README.md](../fusion/edge_kit/README.md), [docs/early-experiments.md](early-experiments.md)

</details>

## What we measured

The following experiments used a mobile LiDAR map. They are separate from the static sample above. See the [report and CSVs](../fusion/results/README.md) for evaluation conditions.

- **Clip 02.** Of 68 frames, 50 passed filtering. Multiple views agreed on colours for 52,848 LiDAR points. Four near-floor check points had a 3D RMSE of 6.07 cm. Higher and more distant structures need further checks.
- **Set 03.** Five clips contained 1,169 frames. After site-specific optimisation, the median distance from held-out visual samples to the nearest LiDAR voxel centroid reached 3.05 cm in the main section and 44.69 cm in the low-overlap tail. The tail needs another capture. These values measure surface agreement and cannot establish robot localisation accuracy.
- **Offline planning.** A* found no path with measured obstacle returns on a 5 cm grid and an assumed 30 cm robot radius. A 3.55 m candidate appeared only after simulated clearing. The optional [LingBot-Navi local planner](../fusion/docs/局部权重.md) ran in open-loop replay on a Mac. Obstacle avoidance and arrival remain untested on the G1 or Jetson.

## Licence

Original project code is available under [Apache-2.0](../LICENSE). The [NOTICE](../NOTICE) excludes office data, upstream models and third-party code. Robbyant licenses its LingBot-Map 2.0 code and base weights under [CC BY-NC 4.0](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt). The optional [LingBot-Navi component](../fusion/docs/局部权重.md) has separate terms. The repository omits raw video, full LiDAR recordings and model weights.
