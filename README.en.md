[中文](README.md) | English | [Method (ZH)](docs/method.md) | [Commands (ZH)](fusion/README.md) | [Field Manual (ZH)](fusion/docs/现场手册.md)

# Unitree G1 LiDAR and Phone Video Site Fusion

Build a metric map from G1 EDU LiDAR and IMU recordings, then align a phone video using shared landmarks. The Python and C++ tools run offline. They support point coloring, human review of semantic landmarks, and grid-based route experiments without sending motion commands.

[Pipeline source](fusion/pipeline.py) · [Registration algorithm](fusion/alignment/align.py) · [Multi-clip solver](fusion/multiclip/solve.py) · [Point coloring](fusion/sitefusion/paint.py) · [Download source ZIP](https://github.com/Nyarlathoteppppp/G1/archive/refs/heads/main.zip)

## Quick Numerical Sample

Running the published single-station office sample requires no map model, no robot, no raw photos, and no browser. The entrypoint [fusion/example.py](fusion/example.py) calls [fusion/alignment/floor.py](fusion/alignment/floor.py) to solve a floor-constrained similarity transform directly from [examples/office.npz](examples/office.npz) and [examples/landmarks.json](examples/landmarks.json) without parsing HTML.

If you already have the source archive, start in the extracted repository, run `cd fusion`, then run the three Bash commands below. Initial setup requires Bash, [uv](https://docs.astral.sh/uv/) and an internet connection to cache Python 3.12 dependencies, and the full end-to-end test suite additionally requires FFmpeg and ffprobe.

```bash
git clone https://github.com/Nyarlathoteppppp/G1.git
cd G1/fusion
bash run.sh setup
bash run.sh example
bash run.sh test
```

- The sample contains 339,454 static LiDAR points, 145,000 visual points, 68 camera frames, and 3 fit plus 3 held-out check landmarks.
- `bash run.sh example` writes `transform.json` (transform matrix and summary metrics), `residuals.csv`, `clouds.npz`, and `visual_in_lidar.ply` into `fusion/field/example/` by default, with `--out` available to override the output path.
- Observed 3D fit RMSE is 1.65 cm and held-out 3D check RMSE is 8.54 cm with a 14.49 cm max error. Derivation and caveats are in [examples/METHOD.md](examples/METHOD.md).

## Source Overview

| Stage | Source Files | Role and Docs |
| --- | --- | --- |
| Public sample solver | [fusion/example.py](fusion/example.py), [fusion/alignment/floor.py](fusion/alignment/floor.py) | Floor-constrained Sim(3) from `examples/office.npz` and `examples/landmarks.json`, see [examples/METHOD.md](examples/METHOD.md) |
| Mobile LiDAR mapping | [fusion/lidar/capture.py](fusion/lidar/capture.py), [fusion/lidar/estimate.py](fusion/lidar/estimate.py), [fusion/lidar/surfel.cpp](fusion/lidar/surfel.cpp), [fusion/lidar/map.py](fusion/lidar/map.py) | Dual-stream CDR decoding, IMU deskewing, C++ surfel plane registration, `mobile.npy` and `support.npy` export, see [fusion/lidar/README.md](fusion/lidar/README.md) |
| Video CPU inference | [map2/port/cpu_infer.py](map2/port/cpu_infer.py), [map2/port/verify_cache.py](map2/port/verify_cache.py) | Streaming CPU SDPA adapter for LingBot-Map 2.0 and cache verification, see [map2/port/README.md](map2/port/README.md) and [map2/README.md](map2/README.md) |
| Single-clip alignment | [fusion/pipeline.py](fusion/pipeline.py), [fusion/alignment/align.py](fusion/alignment/align.py), [fusion/crosscheck.py](fusion/crosscheck.py) | Frame sampling, inference dispatch, depth back-projection or triangulation, 3-point RANSAC Sim(3), held-out gating, and cross-clip checks, see [fusion/alignment/README.md](fusion/alignment/README.md) |
| Optional multi-clip optimization | [fusion/multiclip/prepare.py](fusion/multiclip/prepare.py), [fusion/multiclip/solve.py](fusion/multiclip/solve.py), [fusion/multiclip/evaluate.py](fusion/multiclip/evaluate.py) | Joint pose and scale refinement across clips from initial alignment and manual correspondences, extracted from Set 03 core, see [fusion/multiclip/README.md](fusion/multiclip/README.md) |
| Coloring and semantic review | [fusion/workbench.py](fusion/workbench.py), [fusion/sitefusion/paint.py](fusion/sitefusion/paint.py), [fusion/sitefusion/geometry.py](fusion/sitefusion/geometry.py), [fusion/sitefusion/poi.py](fusion/sitefusion/poi.py) | Visibility-checked LiDAR coloring, local multi-view review server, and stdlib read-only POI export and lookup, see [fusion/docs/api.md](fusion/docs/api.md) |
| Grid routing and replay | [fusion/edge_plan.py](fusion/edge_plan.py), [fusion/planner.py](fusion/planner.py), [fusion/prepare_local.py](fusion/prepare_local.py), [fusion/prepare_replay.py](fusion/prepare_replay.py), [fusion/edge_replay.py](fusion/edge_replay.py) | 5 cm occupancy grid, 4-neighbor A* trial, and optional LingBot-Navi local planner open-loop replay, see [fusion/docs/局部权重.md](fusion/docs/局部权重.md) and [fusion/edge_kit/README.md](fusion/edge_kit/README.md) |

See [docs/method.md](docs/method.md) for the mathematical walkthrough with line links, [fusion/README.md](fusion/README.md) for copyable commands, and [fusion/docs/现场手册.md](fusion/docs/现场手册.md) for field capture and handoff steps.

## Method and New-Site Workflow

1. **Mobile LiDAR base map**. Run `bash lidar/run.sh setup` inside `fusion/` with `clang++` available. [fusion/lidar/capture.py](fusion/lidar/capture.py) estimates gyro bias and gravity from the stationary start and compensates scan motion per point, [fusion/lidar/estimate.py](fusion/lidar/estimate.py) calls [fusion/lidar/surfel.cpp](fusion/lidar/surfel.cpp) for 18 cm local surfel registration and forward-backward merge, and [fusion/lidar/map.py](fusion/lidar/map.py) exports metric `mobile.npy` and `support.npy` at a default 2.5 cm voxel size.
2. **Clip sampling and CPU inference**. `prepare` in [fusion/pipeline.py](fusion/pipeline.py) samples one continuous 16:9 landscape video and records timestamps, and `infer` runs [map2/port/cpu_infer.py](map2/port/cpu_infer.py) at 512×288 to produce per-frame poses, intrinsics, depth, and confidence rather than a point cloud alone.
3. **Manual correspondences and Sim(3) gating**. Correspondences can be entered by editing `field/job/alignment.json` directly or through the optional local page [fusion/alignment/picker.html](fusion/alignment/picker.html). Running `pipeline.py align` invokes [fusion/alignment/align.py](fusion/alignment/align.py) to recover visual landmarks via depth back-projection or ray triangulation, fit Sim(3) via 3-point RANSAC and weighted SVD on `fit` anchors only, validate against independent `check` anchors, and filter eligible frames into `frames.csv` by non-horizontal surface support.
4. **Optional multi-clip refinement**. When initial per-clip alignments and manual correspondences exist, run `bash run.sh -m multiclip.prepare field/clips.json --out field/problem.npz` and `bash run.sh -m multiclip.solve field/problem.npz --out field/refined.npz` inside `fusion/`, implemented in [fusion/multiclip/prepare.py](fusion/multiclip/prepare.py) and [fusion/multiclip/solve.py](fusion/multiclip/solve.py). This module distills the core solver from historical Set 03 and does not reproduce every manual split or site-specific step of that study.
5. **Coloring, multi-view review, and offline grid routing**. [fusion/workbench.py](fusion/workbench.py) drives visibility-checked coloring in [fusion/sitefusion/paint.py](fusion/sitefusion/paint.py) (preserving original LiDAR XYZ) and multi-view fitting in [fusion/sitefusion/geometry.py](fusion/sitefusion/geometry.py), while [fusion/sitefusion/poi.py](fusion/sitefusion/poi.py) exports reviewed surface coordinates to `poi.json`. Field-checked standing locations belong in a separate `stands.json`, which [fusion/edge_plan.py](fusion/edge_plan.py) and [fusion/planner.py](fusion/planner.py) use for 5 cm grid A* trials.

## Measured Results and Limitations

The three datasets reflect distinct captures and evaluation protocols and must not be merged. Full breakdowns and CSV tables are in [fusion/results/README.md](fusion/results/README.md).

- **Public single-station sample** ([examples/METHOD.md](examples/METHOD.md)) aligns 339,454 static MID-360 returns with 145,000 visual points (68 landscape frames) using floor leveling plus 3 fit and 3 held-out check landmarks, yielding 1.65 cm fit RMSE, 8.54 cm check 3D RMSE, and 14.49 cm max error with no external ground truth.
- **Mobile map and Clip 02 generic pipeline** ([fusion/results/README.md](fusion/results/README.md)) builds 2,048,386 points from 4,996 dual-stream scans (2.5 cm voxels, at least 4 scans), passes 50 / 68 frames through generic single-clip alignment, achieves 6.07 cm 3D RMSE on 4 near-floor held-out checks, and colors 52,848 LiDAR points across multiple views.
- **Historical Set 03 site-specific optimization** ([fusion/results/README.md](fusion/results/README.md)) spans 5 clips and 1,169 frames with 244 held-out views, measuring 3.05 cm median surface distance to LiDAR voxel centroids on the main segment (198 views) and 44.69 cm on the low-overlap tail (46 views). This metric reflects surface agreement rather than robot localization accuracy, cannot be reproduced via the generic single-clip flow, and leaves all 4 manual landmarks in draft state.
- **Offline grid A* and local planner limits**. On the 5 cm grid with a 30 cm assumed circular radius, measured obstacle returns yield **no path**, and a route appears only on an isolated copy with assumed clearing (3.55 m, or 3.95 m with a virtual obstacle). Optional LingBot-Navi `LocalPlanner` was evaluated only as open-loop replay on Mac M1 Pro CPU without the global model, reaching 671 ms/step cached FP32 median latency (slower than the 200 ms capture interval), and has not been deployed on Unitree G1 or Jetson hardware.
- **Verification and optional tooling**. Promoting a landmark to `reviewed` requires independent manual picks or corrections on at least two frames with zero pending suggestions, and `poi.json` stores surface references rather than navigation goals. Optional DeepSeek pre-labeling ([fusion/deepseek_labels.py](fusion/deepseek_labels.py), [fusion/docs/DeepSeek.md](fusion/docs/DeepSeek.md)) generates local crop previews without uploading images by default and has no live API accuracy test.

For optional local browser overlay inspection, `bash run.sh demo` (public sample) and `bash run.sh demo --site field/fit/site.json` (private site) remain available via [fusion/demo/build.py](fusion/demo/build.py). Earlier static-scan scripts ([pack.py](pack.py), [build.py](build.py)), portrait SfM ([phone_sfm.py](phone_sfm.py)), and read-only onboard diagnostics ([states.py](states.py), [depth.py](depth.py)) are archived in [docs/early-experiments.md](docs/early-experiments.md).

## License and Scope

Self-developed source code in this repository is licensed under Apache-2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE).

Upstream model weights, third-party code, and the published office sample data ([examples/office.npz](examples/office.npz), [examples/landmarks.json](examples/landmarks.json)) are excluded from the Apache-2.0 license. Using LingBot-Map 2.0 requires complying with [Robbyant/lingbot-map-v2](https://github.com/Robbyant/lingbot-map-v2) and its non-commercial [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt) (CC BY-NC 4.0) along with third-party component terms, and using the optional LingBot-Navi local planner requires complying with the upstream license and NOTICE documented in [fusion/docs/局部权重.md](fusion/docs/局部权重.md). Combined workflows incorporating upstream models are not licensed as a whole for commercial use.

This repository publishes source code, sanitized sample arrays, and summary metrics only. Raw dual-stream recordings, office photos, smartphone videos, model weights, device network settings, and private onboard control code are excluded.
