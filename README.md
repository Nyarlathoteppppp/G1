中文 | [English](README.en.md) | [方法推导](docs/method.md) | [命令索引](fusion/README.md) | [现场手册](fusion/docs/现场手册.md)

# 宇树 G1 激光雷达与手机视频场地融合

先用 G1 EDU 的激光雷达和 IMU 录制建立米制地图，再用共同地标把手机视频对齐到地图上。仓库提供离线 Python 和 C++ 实现，可给雷达点着色、复核语义地标、试算栅格路线。程序不下发运动指令。

[处理流程源码](fusion/pipeline.py) · [配准算法](fusion/alignment/align.py) · [多片联合求解](fusion/multiclip/solve.py) · [点云着色](fusion/sitefusion/paint.py) · [下载源码 ZIP](https://github.com/Nyarlathoteppppp/G1/archive/refs/heads/main.zip)

## 快速试算公开样本

复算仓库内的真实办公室单站样本不需要地图模型、机器人、原始照片或浏览器。入口脚本 [fusion/example.py](fusion/example.py) 调用 [fusion/alignment/floor.py](fusion/alignment/floor.py)，直接读取 [examples/office.npz](examples/office.npz) 与 [examples/landmarks.json](examples/landmarks.json) 求解地面约束相似变换，不解析任何 HTML。

执行以下命令。已下载源码时，从解压后的仓库根目录运行 `cd fusion`，再执行下方三行 `bash` 命令。首次需要 Bash 与 [uv](https://docs.astral.sh/uv/) 联网预取 Python 3.12 依赖，运行包含抽帧的完整端到端测试另需 FFmpeg 与 ffprobe。

```bash
git clone https://github.com/Nyarlathoteppppp/G1.git
cd G1/fusion
bash run.sh setup
bash run.sh example
bash run.sh test
```

- 公开样本包含 339,454 个单站静态雷达点、145,000 个视觉重建点、68 个相机帧，以及 3 组拟合地标与 3 组留出核验地标。
- `bash run.sh example` 默认将结果写入 `fusion/field/example/`（可用 `--out` 指定其他目录），输出 `transform.json`（含变换矩阵与统计）、`residuals.csv`、`clouds.npz` 和 `visual_in_lidar.ply`。
- 实测拟合三维 RMSE 为 1.65 cm，留出核验三维 RMSE 为 8.54 cm、最大误差 14.49 cm。推导与误差说明见 [examples/METHOD.md](examples/METHOD.md)。

## 源码总览

| 阶段 | 核心源码 | 主要职责与文档 |
| --- | --- | --- |
| 公开单站试算 | [fusion/example.py](fusion/example.py)、[fusion/alignment/floor.py](fusion/alignment/floor.py) | 读取 `examples/office.npz` 与 `examples/landmarks.json` 求地面约束 Sim(3)，说明见 [examples/METHOD.md](examples/METHOD.md) |
| 移动雷达建图 | [fusion/lidar/capture.py](fusion/lidar/capture.py)、[fusion/lidar/estimate.py](fusion/lidar/estimate.py)、[fusion/lidar/surfel.cpp](fusion/lidar/surfel.cpp)、[fusion/lidar/map.py](fusion/lidar/map.py) | 解析双流 CDR，IMU 去畸变与 C++ 局部平面匹配，导出 `mobile.npy` 与 `support.npy`，说明见 [fusion/lidar/README.md](fusion/lidar/README.md) |
| 视频 CPU 推理 | [map2/port/cpu_infer.py](map2/port/cpu_infer.py)、[map2/port/verify_cache.py](map2/port/verify_cache.py) | LingBot-Map 2.0 流式 CPU SDPA 推理适配与滑窗缓存核验，说明见 [map2/port/README.md](map2/port/README.md) 与 [map2/README.md](map2/README.md) |
| 单段配准与核验 | [fusion/pipeline.py](fusion/pipeline.py)、[fusion/alignment/align.py](fusion/alignment/align.py)、[fusion/crosscheck.py](fusion/crosscheck.py) | 抽帧、推理调度、深度反投影或三角化、三点 RANSAC Sim(3)、留出点验收与跨片检查，说明见 [fusion/alignment/README.md](fusion/alignment/README.md) |
| 可选多片优化 | [fusion/multiclip/prepare.py](fusion/multiclip/prepare.py)、[fusion/multiclip/solve.py](fusion/multiclip/solve.py)、[fusion/multiclip/evaluate.py](fusion/multiclip/evaluate.py) | 基于初配准和人工对应联合优化跨片位姿与尺度，提炼自长片组 03 核心，说明见 [fusion/multiclip/README.md](fusion/multiclip/README.md) |
| 着色与语义复核 | [fusion/workbench.py](fusion/workbench.py)、[fusion/sitefusion/paint.py](fusion/sitefusion/paint.py)、[fusion/sitefusion/geometry.py](fusion/sitefusion/geometry.py)、[fusion/sitefusion/poi.py](fusion/sitefusion/poi.py) | 多视角可见性着色、本机人工复核工作台、标准库只读地标导出与检索，接口见 [fusion/docs/api.md](fusion/docs/api.md) |
| 栅格试算与回放 | [fusion/edge_plan.py](fusion/edge_plan.py)、[fusion/planner.py](fusion/planner.py)、[fusion/prepare_local.py](fusion/prepare_local.py)、[fusion/prepare_replay.py](fusion/prepare_replay.py)、[fusion/edge_replay.py](fusion/edge_replay.py) | 5 cm 栅格建图、四邻域 A* 路径试算及可选 LingBot-Navi 局部规划器离线回放，说明见 [fusion/docs/局部权重.md](fusion/docs/局部权重.md) 与 [fusion/edge_kit/README.md](fusion/edge_kit/README.md) |

完整公式与代码行号索引见 [docs/method.md](docs/method.md)，逐条可执行命令见 [fusion/README.md](fusion/README.md)，新场地采集与交接清单见 [fusion/docs/现场手册.md](fusion/docs/现场手册.md)。

## 方法与新场地流程

1. **双流雷达建图**。在 `fusion/` 运行 `bash lidar/run.sh setup`（需本机 `clang++`）。[fusion/lidar/capture.py](fusion/lidar/capture.py) 从静止开头估计陀螺零偏与重力方向并按逐点时刻去畸变，[fusion/lidar/estimate.py](fusion/lidar/estimate.py) 调用 [fusion/lidar/surfel.cpp](fusion/lidar/surfel.cpp) 在 18 cm 局部体素平面上迭代配准并合并正反轨迹，[fusion/lidar/map.py](fusion/lidar/map.py) 以默认 2.5 cm 体素导出米制 `mobile.npy` 与 `support.npy`。
2. **单段抽帧与 CPU 推理**。[fusion/pipeline.py](fusion/pipeline.py) 的 `prepare` 子命令对单段连续 16:9 横屏视频抽帧并记录时间戳，`infer` 子命令调用 [map2/port/cpu_infer.py](map2/port/cpu_infer.py) 在 512×288 分辨率下输出逐帧位姿、内参、深度与置信度，不依赖仅含外观的彩色点云。
3. **人工对应点与 Sim(3) 验收**。手动建立雷达与图像对应时，既可以直接编辑 `field/job/alignment.json`，也可以在本地打开可选图形选点页 [fusion/alignment/picker.html](fusion/alignment/picker.html)。`pipeline.py align` 调用 [fusion/alignment/align.py](fusion/alignment/align.py)，用深度反投影或射线三角化求视觉地标，仅用 `fit` 点做三点 RANSAC 与加权 SVD，再用独立的 `check` 点验收，并按非水平面支持率筛出 `frames.csv` 中的合格帧。
4. **可选多片联合优化**。已有各段初配准与人工对应时，可在 `fusion/` 运行 `bash run.sh -m multiclip.prepare field/clips.json --out field/problem.npz` 和 `bash run.sh -m multiclip.solve field/problem.npz --out field/refined.npz`，对应源码为 [fusion/multiclip/prepare.py](fusion/multiclip/prepare.py) 与 [fusion/multiclip/solve.py](fusion/multiclip/solve.py)。该模块提炼自历史长片组 03 的核心求解，不覆盖历史场地实验的全部手工分段与外围流程。
5. **着色、复核与离线栅格试算**。[fusion/workbench.py](fusion/workbench.py) 调度 [fusion/sitefusion/paint.py](fusion/sitefusion/paint.py) 做带深度和两帧色差检查的雷达着色（不修改雷达 XYZ），经 [fusion/sitefusion/geometry.py](fusion/sitefusion/geometry.py) 在本机工作台完成多视角人工复核，由 [fusion/sitefusion/poi.py](fusion/sitefusion/poi.py) 导出只读表面坐标 `poi.json`。可停留地面站位须现场核对并单独写入 `stands.json`，再由 [fusion/edge_plan.py](fusion/edge_plan.py) 与 [fusion/planner.py](fusion/planner.py) 在 5 cm 栅格上执行 A* 试算。

## 实测指标与限制

三组数据分别对应独立采集与评测条件，不可混算。完整记录与汇总 CSV 见 [fusion/results/README.md](fusion/results/README.md)。

- **公开单站样本**。静态 MID-360（339,454 点）对齐横屏重建（145,000 点、68 帧），采用地面约束加 3 拟合与 3 留出核验点，拟合三维 RMSE 1.65 cm，核验三维 RMSE 8.54 cm、最大 14.49 cm，无外部测量真值，详见 [examples/METHOD.md](examples/METHOD.md)。
- **移动底图与短片 02 通用单段流程**。4,996 帧双流建图得 2,048,386 点（2.5 cm 体素至少 4 帧），通用单段配准有 50 / 68 帧合格，4 处近地面留出核验三维 RMSE 6.07 cm，52,848 个雷达点取得多视角一致着色，详见 [fusion/results/README.md](fusion/results/README.md)。
- **长片组 03 历史场地专用优化**。5 段共 1,169 帧，244 个预留视角中主段（198 帧）到雷达体素质心的中位表面距离为 3.05 cm，进入低重叠末段（46 帧）升至 44.69 cm。该项反映表面吻合度而非机器人定位误差，不能用通用单段流程复现，4 个手工地标均保持草稿状态，详见 [fusion/results/README.md](fusion/results/README.md)。
- **离线栅格与局部规划器边界**。5 cm 栅格按 30 cm 圆形假设半径计算，保留实测障碍回波时 A* **无路**，仅在隔离副本假设清场后得到 3.55 m 路线（加虚拟障碍 3.95 m）。可选 LingBot-Navi `LocalPlanner` 仅在 Mac M1 Pro CPU 脱离全局大模型执行开环回放，开启缓存的 FP32 中位耗时 671 ms/步，慢于 200 ms 采样间隔，未部署到宇树 G1 或 Jetson，未验证真机避障与到站。
- **人工复核与可选组件**。地标转入已复核须具备至少两帧独立人工选点或修正并清完待定建议，且 `poi.json` 只记录物体表面而不作为导航目标。可选 DeepSeek 预标注（[fusion/deepseek_labels.py](fusion/deepseek_labels.py)、[fusion/docs/DeepSeek.md](fusion/docs/DeepSeek.md)）默认只在本机输出裁剪预览、不外发图片，线上效果未作实测。

如需可选的本地浏览器三维叠图检查，可在 `fusion/` 运行 `bash run.sh demo`（公开样本）或 `bash run.sh demo --site field/fit/site.json`（私有场地，源码 [fusion/demo/build.py](fusion/demo/build.py)）。早期静态单站脚本（[pack.py](pack.py)、[build.py](build.py)）、竖屏 SfM（[phone_sfm.py](phone_sfm.py)）与机载只读诊断（[states.py](states.py)、[depth.py](depth.py)）完整记录归档于 [docs/early-experiments.md](docs/early-experiments.md)。

## 许可与公开范围

本仓库自研源码按 Apache-2.0 协议开源，条款与归属声明见 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)。

上游模型权重、第三方代码以及公开办公室样本数据（[examples/office.npz](examples/office.npz)、[examples/landmarks.json](examples/landmarks.json)）不纳入 Apache-2.0 授权范围。使用 LingBot-Map 2.0 须遵守上游仓库 [Robbyant/lingbot-map-v2](https://github.com/Robbyant/lingbot-map-v2) 的非商业协议 [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt)（CC BY-NC 4.0）及相关第三方条款，使用可选 LingBot-Navi 局部模块须另行遵守 [fusion/docs/局部权重.md](fusion/docs/局部权重.md) 中列出的原项目许可与 NOTICE。包含上游模型的整套工作流不具备整体商用授权。

仓库仅发布源码、公开单站样本数组与汇总统计，不含原始双流录制、办公室照片、手机视频、模型权重、设备网络配置或私有机内控制程序。
