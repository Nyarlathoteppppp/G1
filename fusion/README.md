[中文首页](../README.md) | [English README](../README.en.md) | [方法推导](../docs/method.md) | [现场手册](docs/现场手册.md) | [实测报告](results/README.md)

# 场地融合命令与源码索引

本目录汇总移动雷达建图、单段与可选多片配准、多视角语义工作台、只读地标检索、5 cm 栅格 A* 试算及可选局部规划器回放脚本。全部流程默认本机离线执行，不连接机器人，不含机内运动控制程序。以下全部命令默认在 `fusion/` 目录内运行。

## 手里已经有两份模型

| 入口 | 使用条件 | 输出 |
| --- | --- | --- |
| [场地模板](../examples/site.json)与[跨场地操作手册](docs/跨场地融合.md) | 一份米制雷达图、每段的 JPEG 和 Map2 批次 NPZ | 全图 `fused.ply`、颜色和像素证据、分段核验、工作台档案 |
| [点云配准](docs/点云配准.md) | 只有雷达 NPY / PLY 和视觉 PLY | 米制视觉点云、变换和留出点偏差 |
| [合并已配准片段](sitefusion/merge.py) | 同一底图、同一行序、不同片段的 `site.json` 及引用文件 | 一份逐点去重的全图和[着色覆盖图](sitefusion/overview.py) |

先在当前目录执行 `bash run.sh setup`。使用已经建好的逐帧结果时，将路径填入 `field/project.json` 后运行下面三条命令。每张新底图单独建目录、填写 `map_id`、选地标。想先跑一遍可用[两套已知几何的输入](demo/surveys.py)，见[自检步骤](docs/跨场地融合.md)。

```bash
bash run.sh site init field/project.json --out field/jobs
# 逐段打开 alignment/picker.html 填写 field/jobs/clip-XXX/alignment.json
bash run.sh site fuse field/jobs --out field/result
bash run.sh -m sitefusion.overview field/result/merged --out field/coverage.png
```

## 公开样本试算与自检

运行公开单站样本不需要地图模型、机器人、原始照片或浏览器。首次需要 Bash 与 [uv](https://docs.astral.sh/uv/) 联网预取 Python 3.12 依赖，运行完整端到端流程测试另需 FFmpeg 与 ffprobe。

```bash
bash run.sh setup
bash run.sh example
bash run.sh test
```

- `bash run.sh setup` 首次联网缓存依赖，后续命令默认加 `--offline` 离线执行。
- `bash run.sh example` 调用 [example.py](example.py) 与 [alignment/floor.py](alignment/floor.py)，直接读取 [../examples/office.npz](../examples/office.npz)（339,454 雷达点、145,000 视觉点、68 相机帧）与 [../examples/landmarks.json](../examples/landmarks.json)（3+3 地标），默认输出 `field/example/transform.json`（含变换矩阵与统计）、`residuals.csv`、`clouds.npz` 和 `visual_in_lidar.ply`（可用 `--out` 改目录）。实测拟合三维 RMSE 为 1.65 cm，留出核验三维 RMSE 为 8.54 cm、最大 14.49 cm，推导见 [../examples/METHOD.md](../examples/METHOD.md)。
- `bash run.sh test` 运行本目录单元测试。

## 新场地命令流

完整现场采集、质量判读与交接步骤见 [docs/现场手册.md](docs/现场手册.md)。如已有复核后的 `poi.json` 且仅需按名称查询，直接跳到第 4 节只读检索，无需安装视觉或导航模型。

### 1. 移动雷达离线建图

从 G1 双路 CDR 原始录制（`cloud.cdrbin`、`imu.cdrbin`）重建米制底图需要本机 `clang++` 与独立依赖。源码位于 [lidar/capture.py](lidar/capture.py)、[lidar/estimate.py](lidar/estimate.py)、[lidar/surfel.cpp](lidar/surfel.cpp) 与 [lidar/map.py](lidar/map.py)，参数与格式见 [lidar/README.md](lidar/README.md)。

```bash
bash lidar/run.sh setup
bash lidar/run.sh --input field/recording --output field/lidar \
  --stationary-s 5 --height-m 1.235 --imu-delay-ms 5 --inspect
bash lidar/run.sh --input field/recording --output field/lidar \
  --stationary-s 5 --height-m 1.235 --imu-delay-ms 5
```

### 2. 抽帧、Map2 CPU 推理与单段 Sim(3) 配准

视觉推理默认读取仓库根目录的 [../map2/port/cpu_infer.py](../map2/port/cpu_infer.py) 和 `../map2/Map2/weights`，上游源码、权重与 `PYTHONPATH` 准备见 [../map2/port/README.md](../map2/port/README.md)。有雷达观测次数文件时可在 `prepare` 附加 `--support field/lidar/support.npy`。

```bash
bash run.sh pipeline.py prepare field/walk.mp4 field/lidar/mobile.npy field/job \
  --site hall_a_01 --map-id floor1_v1 --region 一楼东区 --step 6
export PYTHONPATH="$PWD/../upstream-lingbot-map-v2"
bash run.sh pipeline.py infer field/job
# 手动填写对应点可直接编辑 field/job/alignment.json，也可本地打开 alignment/picker.html 导出并放回同目录
bash run.sh pipeline.py align field/job field/fit
```

- [pipeline.py](pipeline.py) 串联抽帧、推理与配准，手动对应点既可直接编辑 `field/job/alignment.json`，也可使用可选图形页 [alignment/picker.html](alignment/picker.html)。核心求解与留出点验收在 [alignment/align.py](alignment/align.py)，也可独立执行 `bash run.sh alignment/align.py field/job/alignment.json --out field/fit` 只产出几何结果。
- 每次重新配准均使用新输出目录，避免新位姿混入旧标注。通用 `pipeline.py` 一次处理一个连续 16:9 横屏片段。两段独立配准后的一致性检查见 [crosscheck.py](crosscheck.py) 与 [alignment/README.md](alignment/README.md)。

若希望一次得到核验报告、着色层与完整雷达点云，可在选点之后用 `bash run.sh site fuse field/job --out field/result` 替换最后的 `align`。后续将 `field/fit/site.json` 换成 `field/result/clip-001/site.json`。多个独立片段从本页顶部的场地模板开始。

### 3. 可选多片联合优化

已有各段初配准结果与人工对应点时，可用 [multiclip/prepare.py](multiclip/prepare.py) 与 [multiclip/solve.py](multiclip/solve.py) 做跨片位姿与尺度联合优化，输入格式与参数说明见 [multiclip/README.md](multiclip/README.md)。若前一步使用 `site fuse`，下方 `field/clips.json` 改用 `field/result/clips.json`。

```bash
bash run.sh -m multiclip.prepare field/clips.json --out field/problem.npz
bash run.sh -m multiclip.solve field/problem.npz --out field/refined.npz
bash run.sh -m multiclip.evaluate field/problem.npz field/refined.npz field/lidar/mobile.npy \
  --out field/registration.csv
# 查看分区结果后再应用，初配准和优化后的结果各自保留
bash run.sh -m multiclip.apply field/clips.json field/refined.npz --out field/refined
bash run.sh site merge field/refined/clips.json --out field/refined-merged
```

[evaluate.py](multiclip/evaluate.py) 用留出的帧比较优化前后的表面距离。准备输入时要给每个待评估的区域留出可观测的样本。该模块提炼自历史长片组 03 的核心求解和评估流程，手工分段、匹配边和初值需按场地准备。优化结果另存，不会覆盖后续命令所用的单段配准档案。

### 4. 着色、多视角复核与只读地标

```bash
bash run.sh workbench.py field/fit/site.json check
bash run.sh workbench.py field/fit/site.json paint
bash run.sh workbench.py field/fit/site.json serve --open
python3 sitefusion/poi.py export field/fit/review/catalog.json --out field/poi.json
python3 sitefusion/poi.py lookup field/poi.json 一楼东区展柜
```

- [workbench.py](workbench.py) 调用 [sitefusion/paint.py](sitefusion/paint.py) 做可见性着色（不改动雷达 XYZ），调用 [sitefusion/geometry.py](sitefusion/geometry.py) 与 [sitefusion/server.py](sitefusion/server.py) 在本机回环地址启动复核工作台，接口见 [docs/api.md](docs/api.md)。
- 地标转为 `reviewed` 须至少两帧独立人工选点或修正并清完待定建议。[sitefusion/poi.py](sitefusion/poi.py) 仅使用 Python 标准库，只导出物体表面参考坐标。
- 可选 DeepSeek 预标注源码为 [deepseek_labels.py](deepseek_labels.py) 与 [deepseek_points.py](deepseek_points.py)，默认仅在本机输出裁剪预览且不外发图片，显式加 `--send-to-deepseek` 才调用外部接口，线上效果未作实测，用法见 [docs/DeepSeek.md](docs/DeepSeek.md)。

### 5. 5 cm 栅格 A* 与可选局部回放

`stands.json` 须依据现场核查的可站立空地独立编写，不将物体表面点视作停靠目标。

```bash
bash run.sh edge_plan.py grid field/fit/site.json \
  --bounds-mm -5000 -5000 5000 5000 --floor-m 0 --out field/grid.json
bash run.sh edge_plan.py plan field/poi.json field/stands.json field/grid.json \
  --name 一楼东区展柜 --start-m 0 0 --radius-mm 300 --out field/route.json
```

栅格建图与四邻域 A* 位于 [edge_plan.py](edge_plan.py) 与 [planner.py](planner.py)。办公室历史测试中，保留实测障碍回波时 A* 无路，仅在隔离副本假设清场后才得到候选路线。可选 LingBot-Navi 局部规划器权重提取与开环回放见 [prepare_local.py](prepare_local.py)、[prepare_replay.py](prepare_replay.py)、[edge_replay.py](edge_replay.py)、[bundle_edge.py](bundle_edge.py)、[docs/局部权重.md](docs/局部权重.md) 与 [edge_kit/README.md](edge_kit/README.md)，该模块仅在 Mac CPU 脱离全局模型回放过，未部署到宇树 G1 或 Jetson。

## 源码与文档对照

| 源码入口 | 说明文档 | 主要职责 |
| --- | --- | --- |
| [fieldkit.py](fieldkit.py)、[merge.py](sitefusion/merge.py)、[overview.py](sitefusion/overview.py) | [跨场地融合](docs/跨场地融合.md) | 接入已有模型，逐段核验，保留全图坐标、点序与颜色来源 |
| [cloud_pair.py](cloud_pair.py) | [两份点云配准](docs/点云配准.md) | 由两侧点号或 XYZ 求 Sim(3) 并保留核验误差 |
| [example.py](example.py)、[alignment/floor.py](alignment/floor.py) | [../examples/METHOD.md](../examples/METHOD.md) | 公开单站样本的地面约束相似变换试算，输出矩阵、残差与点云 |
| [lidar/capture.py](lidar/capture.py)、[lidar/estimate.py](lidar/estimate.py)、[lidar/surfel.cpp](lidar/surfel.cpp)、[lidar/map.py](lidar/map.py) | [lidar/README.md](lidar/README.md) | G1 倒装 MID-360 双流 CDR 解析、去畸变、点面估计与体素建图 |
| [pipeline.py](pipeline.py)、[alignment/align.py](alignment/align.py)、[crosscheck.py](crosscheck.py) | [alignment/README.md](alignment/README.md) | 单段横屏抽帧、Map2 推理调度、Sim(3) 配准、留出核验与跨片核查 |
| [multiclip/prepare.py](multiclip/prepare.py)、[multiclip/solve.py](multiclip/solve.py)、[multiclip/evaluate.py](multiclip/evaluate.py)、[multiclip/apply.py](multiclip/apply.py) | [multiclip/README.md](multiclip/README.md) | 可选多片位姿与尺度联合优化，依赖初配准与人工对应 |
| [workbench.py](workbench.py)、[sitefusion/paint.py](sitefusion/paint.py)、[sitefusion/geometry.py](sitefusion/geometry.py)、[sitefusion/poi.py](sitefusion/poi.py) | [docs/api.md](docs/api.md) | 点云着色、本机多视角语义复核与标准库只读地标检索 |
| [deepseek_labels.py](deepseek_labels.py)、[deepseek_points.py](deepseek_points.py) | [docs/DeepSeek.md](docs/DeepSeek.md) | 可选 DeepSeek 预标注，默认本机预览不发图，未测线上 |
| [edge_plan.py](edge_plan.py)、[planner.py](planner.py)、[prepare_local.py](prepare_local.py)、[prepare_replay.py](prepare_replay.py)、[edge_replay.py](edge_replay.py) | [docs/局部权重.md](docs/局部权重.md) | 5 cm 栅格 A* 试算、局部权重提取与 Mac CPU 开环回放 |
| [results/registration.csv](results/registration.csv)、[results/local_planner.csv](results/local_planner.csv) | [results/README.md](results/README.md) | 短片 02、长片组 03 与局部规划器开环回放汇总统计 |

## 可选浏览器查看器与许可

如需在本地浏览器中查看三维点云叠图，可通过 [demo/build.py](demo/build.py) 运行 `bash run.sh demo`（公开样本）或 `bash run.sh demo --site field/fit/site.json`（私有场地，输出 `field/fit/review/fusion.html`）。

本目录自研源码按 Apache-2.0 协议开源，见 [../LICENSE](../LICENSE) 与 [../NOTICE](../NOTICE)。上游模型权重、第三方代码及公开办公室样本数据不纳入 Apache-2.0 授权，使用 LingBot-Map 2.0 须遵守 [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt)（CC BY-NC 4.0）与第三方条款，可选 LingBot-Navi 见 [docs/局部权重.md](docs/局部权重.md)，结合上游模型的整套流程不可视作整体商用授权。早期静态单站与机载只读诊断归档见 [../docs/early-experiments.md](../docs/early-experiments.md)。
