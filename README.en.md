[中文](README.md) | English

# Unitree G1 LiDAR and Phone Video Site Fusion

This repository adds appearance and human-reviewed semantics from ordinary 16:9 landscape smartphone video onto metric LiDAR maps recorded on a Unitree G1 EDU, producing traceable landmarks, separate standing spots, and offline grid routes. Core tools run offline by default without robot connections or onboard motion control.

## Interactive Office Demo

![Aligned static office LiDAR point cloud and smartphone video preview](fusion/demo/preview.png)

[Download the interactive office overlay](https://raw.githubusercontent.com/Nyarlathoteppppp/G1/main/fusion/demo/office.html), save it locally as an HTML file, and open it in Chrome with WebGL2 enabled. It needs no model downloads or robot hardware, and cannot run directly inside the GitHub file preview page.

The overlay recombines the two published samples already in this repository, [examples/office.html](examples/office.html) and [map2/results/office.html](map2/results/office.html), both of which remain available as standalone previews. Alignment equations and held-out checks are documented in [fusion/demo/METHOD.md](fusion/demo/METHOD.md).

## Workflow

```mermaid
flowchart LR
    A["G1 MID-360 + IMU dual stream"] --> B["Offline metric map mobile.npy"]
    C["Phone 16:9 landscape video"] --> D["Frame sampling + Map2 CPU inference"]
    B --> E["Manual landmarks + single-clip Sim(3)"]
    D --> E
    E --> F["Local workbench multi-view review"]
    F --> G["Landmark index poi.json"]
    H["Field-checked standing spots stands.json"] --> I["5 cm grid A* trial"]
    G --> I
    I --> J["Candidate route + optional replay"]
```

For full field instructions on a new site, see the Chinese manual at [fusion/docs/现场手册.md](fusion/docs/现场手册.md) and the module command index at [fusion/README.md](fusion/README.md).

## Quick Reproduction and New Sites

With Bash and [uv](https://docs.astral.sh/uv/) installed, run the following commands from the repository root to cache dependencies, rebuild the demo, and run the tests.

```bash
cd fusion
bash run.sh setup
bash run.sh demo
bash run.sh test
```

- `bash run.sh setup` pre-fetches Python 3.12 dependencies once with `uv` so later invocations stay offline.
- `bash run.sh demo` reads the two published office previews and regenerates `field/office.html`.
- `bash run.sh test` runs the core unit tests, while the full end-to-end pipeline test requires FFmpeg and ffprobe on the host.
- Before building a metric LiDAR base map for the first time from G1 dual-stream CDR recordings, also run `bash lidar/run.sh setup` inside `fusion`. Dual-stream CDR format details and mapping flags are documented in [fusion/lidar/README.md](fusion/lidar/README.md).

For a new site, inference scripts and weights default to `map2/port` and `map2/Map2/weights` at the repository root, prepared with upstream source and `PYTHONPATH` according to [map2/port/README.md](map2/port/README.md). Copyable command templates live in [fusion/README.md](fusion/README.md) and [fusion/docs/现场手册.md](fusion/docs/现场手册.md).

- Generic single-clip alignment runs through `bash run.sh pipeline.py` subcommands `prepare`, `infer`, and `align`, with manual landmark picking in local browser page `alignment/picker.html`.
- Review and point coloring run via `bash run.sh workbench.py field/fit/site.json serve --open` and `bash run.sh workbench.py field/fit/site.json paint`.
- Private site overlays are generated with `bash run.sh demo --site field/fit/site.json`, writing `field/fit/review/fusion.html`.

## Measured Results and Test Conditions

Each experiment reflects distinct capture and evaluation conditions and must not be mixed. Full breakdowns and aggregated CSV tables are in [fusion/results/README.md](fusion/results/README.md).

| Experiment | Test Conditions and Scope | Observed Results |
| --- | --- | --- |
| Public office sample ([method](fusion/demo/METHOD.md)) | Single-station static MID-360 (339,454 points) aligned to landscape clip (145,000 points, 68 frames), floor leveling plus 3 near-floor partition fit points and 3 near-collinear held-out checks, no external ground truth | Fit RMSE 1.65 cm, 3D check RMSE **8.54 cm**, max **14.49 cm** (farthest partition edge has 6 returns) |
| Mobile map and Clip 02 ([report](fusion/results/README.md)) | G1 EDU MID-360 + IMU 4,996 frames (2.5 cm voxels, at least 4 scans), generic single-clip Sim(3) on 68 landscape frames (5 inliers of 6 fit points), 4 near-floor held-out checks | **2,048,386** map points, **50 / 68** eligible frames, 4-point check RMSE **6.07 cm**, **52,848** colored LiDAR points |
| Long Set 03 historical study ([report](fusion/results/README.md)) | 5 clips totaling 1,169 frames with historical site-specific piecewise optimization (**not reproducible via one-click generic pipeline**), 244 held-out views and 137,121 non-horizontal samples against 3.8 cm LiDAR voxel centroids | Main segment (198 views) median surface distance **3.05 cm**, low-overlap equipment-area tail (46 views) **44.69 cm**, not a localization error metric |
| Historical A* and local planner ([report](fusion/results/README.md)) | 5 cm grid and 30 cm radius on an isolated copy, LingBot-Navi `LocalPlanner` without the global VLM replayed open-loop for 62 steps on M1 Pro 16 GB CPU (5 threads), no Jetson test | Measured returns yield **no path**, assumed clearing gives 3.55 m and virtual obstacle gives 3.95 m, cached FP32 median **671 ms/step** (uncached 2,534 ms, BF16 5,732 ms), all slower than the 200 ms capture interval |

## Human Review and Scope Boundaries

- **Multi-view human verification** requires independent manual picks or corrections on at least two distinct frames with no pending suggestions before a landmark becomes `reviewed`. Accepting projections or model proposals alone cannot certify a landmark. All 4 landmarks in the longer office recording remain drafts.
- **Strict separation of landmarks and standing spots** keeps object surface references in `poi.json` while field-verified standing locations live separately in `stands.json`. Surface coordinates are never treated as navigation goals.
- **Optional DeepSeek pre-labeling** defaults to local crop previews without uploading images and sends requests only when explicitly enabled. Existing tests cover local previews and mocked responses. Live accuracy remains untested (see [fusion/docs/DeepSeek.md](fusion/docs/DeepSeek.md)).
- **Offline routing and replay limits** mean historical A* found no path under measured obstacle returns and needed assumed clearing to produce a route. Optional LingBot-Navi `LocalPlanner` runs only as Mac CPU open-loop replay without the global model, has not been deployed on Jetson hardware, and offers no promise of real motion, obstacle avoidance, arrival, or autonomous semantics.

## Repository Layout, Earlier Experiments, and Upstream Terms

| Path | Role |
| --- | --- |
| [fusion/](fusion/README.md) | Module index for mobile LiDAR mapping, alignment, semantic workbench, grid routing, and replay |
| [fusion/docs/现场手册.md](fusion/docs/现场手册.md) | End-to-end field manual in Chinese from capture to offline replay |
| [fusion/results/README.md](fusion/results/README.md) | Detailed report and CSV files for mobile mapping, Clip 02, Set 03, and local planner replay |
| [map2/README.md](map2/README.md) | Landscape smartphone video LingBot-Map 2.0 CPU offline reconstruction report and scripts |
| [docs/early-experiments.md](docs/early-experiments.md) | Complete archive of earlier static scans, onboard diagnostics, and portrait SfM tests |

Earlier artifacts remain accessible in the repository, including static single-station processing (`pack.py`, `build.py`, and [examples/office.html](examples/office.html)), standalone landscape Map2 output ([map2/results/office.html](map2/results/office.html)), portrait PyCOLMAP testing (`phone_sfm.py`), and read-only onboard diagnostics (`states.py`, `depth.py`), with the full historical write-up archived in [docs/early-experiments.md](docs/early-experiments.md).

This repository publishes source code, recombined public sample previews, and summary statistics only. It excludes raw dual-stream recordings, site photos, smartphone videos, model weights, device network settings, and private onboard control code. Running LingBot-Map 2.0 is governed by the upstream non-commercial [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt) (CC BY-NC 4.0) and third-party component terms, and optional LingBot-Navi local planner files remain subject to their upstream license and NOTICE documented in [fusion/docs/局部权重.md](fusion/docs/局部权重.md).
