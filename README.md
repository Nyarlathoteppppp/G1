中文 | [English](README.en.md)

# 宇树 G1 激光雷达与手机视频场地融合

本项目用普通手机 16:9 横屏视频，为宇树 G1 EDU 激光雷达建立的米制点云补充外观色彩和经人工复核的语义标注，输出可追溯的地标清单、独立站位和离线栅格路线。核心工具默认离线运行，不连接机器人，也不包含机内运动控制程序。

## 办公室交互演示

![办公室静态雷达点云与手机视频配准叠图预览](fusion/demo/preview.png)

[下载办公室交互叠图演示](https://raw.githubusercontent.com/Nyarlathoteppppp/G1/main/fusion/demo/office.html)并保存为本地 HTML 文件，用支持 WebGL2 的 Chrome 打开即可交互浏览，免下载模型且无需连接设备。GitHub 文件预览页无法直接运行页面中的三维脚本。

该演示直接组合仓库内已发布的[静态单站雷达样例](examples/office.html)与[手机横屏重建样例](map2/results/office.html)，两份原始样例仍保留在仓库中。配准计算与留出核验说明见 [fusion/demo/METHOD.md](fusion/demo/METHOD.md)。

## 流程概览

```mermaid
flowchart LR
    A["G1 MID-360 与 IMU 双流"] --> B["离线米制点云 mobile.npy"]
    C["手机 16:9 横屏视频"] --> D["抽帧与 Map2 CPU 推理"]
    B --> E["人工选点与单段 Sim(3) 配准"]
    D --> E
    E --> F["本机工作台多视角人工复核"]
    F --> G["地标清单 poi.json"]
    H["现场实测站位 stands.json"] --> I["5 cm 栅格 A* 试算"]
    G --> I
    I --> J["候选路线与可选局部回放"]
```

新场地完整采集与核验流程见 [fusion/docs/现场手册.md](fusion/docs/现场手册.md)，模块说明与命令示例见 [fusion/README.md](fusion/README.md)。

## 快速复算与新场地入口

复算需要 Bash 和 [uv](https://docs.astral.sh/uv/)。在仓库根目录执行以下命令。

```bash
cd fusion
bash run.sh setup
bash run.sh demo
bash run.sh test
```

- `bash run.sh setup` 通过 uv 首次联网预取 Python 3.12 依赖缓存，之后默认离线运行。
- `bash run.sh demo` 读取仓库内两份公开办公室样例，重新生成 `field/office.html`。
- `bash run.sh test` 运行核心单元测试，完整端到端流程测试需要本机安装 FFmpeg 和 ffprobe。
- 首次从 G1 双路 CDR 原始录制生成米制雷达底图时，在 `fusion` 目录另行执行 `bash lidar/run.sh setup`，同一双路 CDR 格式与建图参数见 [fusion/lidar/README.md](fusion/lidar/README.md)。

处理新场地时，视觉推理代码和权重默认读取仓库根目录的 `map2/port` 与 `map2/Map2/weights`，上游源码与 `PYTHONPATH` 准备见 [map2/port/README.md](map2/port/README.md)。单段通用入口依次覆盖抽帧、推理、配准、复核、着色与私有叠图生成，具体参数模板列于 [fusion/README.md](fusion/README.md) 与 [fusion/docs/现场手册.md](fusion/docs/现场手册.md)。

- 通用单段配准通过 `bash run.sh pipeline.py` 的 `prepare`、`infer` 和 `align` 三个子命令完成，选点阶段使用本地浏览器打开 `alignment/picker.html`。
- 语义复核与着色通过 `bash run.sh workbench.py field/fit/site.json serve --open` 和 `bash run.sh workbench.py field/fit/site.json paint` 执行。
- 生成私有场地三维叠图运行 `bash run.sh demo --site field/fit/site.json`，输出 `field/fit/review/fusion.html`。

## 实测统计与测试条件

不同采集批次与实验条件的数据彼此独立，不可混算。完整说明与汇总 CSV 见 [fusion/results/README.md](fusion/results/README.md)。

| 实验对象 | 测试条件与范围 | 关键观测结果 |
| --- | --- | --- |
| 公开办公室样例（[方法](fusion/demo/METHOD.md)） | 单站静态 MID-360（339,454 点）配准横屏短片（145,000 点，68 帧），地面对齐加 3 个近地隔断点配准、3 个近乎共线的留出核验点，无外部真值 | 拟合 RMSE 1.65 cm，核验三维 RMSE **8.54 cm**，最大 **14.49 cm**（最远隔断仅 6 个回波） |
| 移动底图与短片 02（[报告](fusion/results/README.md)） | G1 EDU / MID-360 + IMU 4,996 帧建图（2.5 cm 体素至少 4 帧），横屏 68 帧通用单段 Sim(3)（6 个拟合点保留 5 个内点），4 处近地面核验 | 建图 **2,048,386** 点，**50 / 68** 帧可用，4 处核验三维 RMSE **6.07 cm**，**52,848** 个雷达点着色 |
| 长片组 03 历史优化（[报告](fusion/results/README.md)） | 5 段 1,169 帧，历史场地专用分段优化（**非通用流程一键复现**），244 预留视角共 137,121 非水平样本对 3.8 cm 雷达体素质心 | 主段（198 帧）中位点距 **3.05 cm**，转入设备区低重叠末段（46 帧）**44.69 cm**，不能当作定位误差 |
| 历史 A* 与局部规划器（[报告](fusion/results/README.md)） | 5 cm 栅格、30 cm 半径隔离副本，LingBot-Navi `LocalPlanner` 脱离全局大模型在 M1 Pro 16 GB CPU 5 线程开环回放 62 步，未测 Jetson | 保留实测回波**无路**，假设清场 3.55 m、加虚拟障碍 3.95 m，FP32 缓存中位 **671 ms/步**（无缓存 2,534 ms，BF16 5,732 ms），均慢于 200 ms 采样间隔 |

## 人工复核与系统边界

- **多视角人工复核**要求地标候选具备至少两个不同视角的独立人工选点或修正，并处理完所有待定建议后才能转为已复核状态，单靠接受投影或模型候选无法复核。办公室长片组的 4 个地标仍为草稿。
- **地标与站位分开记录**。地标清单仅记录物体表面参考坐标，可供停留的地面站位须经现场确认并单独记录在 `stands.json`，不把物体表面点视作导航目标。
- **DeepSeek 预标注**为可选组件，默认只在本机输出裁剪预览且不外发图片，显式启用外发开关才调用接口，现有测试仅覆盖本地预览与模拟响应（见 [fusion/docs/DeepSeek.md](fusion/docs/DeepSeek.md)）。
- **离线规划与回放**只验证历史数据。A* 保留实测回波时无路，假设清场后才有路线。可选 LingBot-Navi `LocalPlanner` 仅在 Mac CPU 脱离全局大模型执行开环回放，未在 Jetson 实机部署，尚未验证真机避障、到站或全自动语义标注。

## 仓库结构、早期实验与上游条款

| 路径 | 用途 |
| --- | --- |
| [fusion/](fusion/README.md) | 移动雷达建图、单段配准、语义工作台、栅格规划与回放模块索引 |
| [fusion/docs/现场手册.md](fusion/docs/现场手册.md) | 新场地从采集、推理、选点复核到离线试算的完整操作手册 |
| [fusion/results/README.md](fusion/results/README.md) | 移动建图、短片 02、长片组 03 与局部规划器实测报告及 CSV |
| [map2/README.md](map2/README.md) | 横屏手机视频 LingBot-Map 2.0 CPU 离线重建报告与复现脚本 |
| [docs/early-experiments.md](docs/early-experiments.md) | 早期静态雷达扫描、机载诊断与手机竖屏 SfM 初测完整归档 |

早期阶段保留的静态单站处理脚本（`pack.py`、`build.py` 与 [examples/office.html](examples/office.html)）、横屏短片 Map2 独立查看器（[map2/results/office.html](map2/results/office.html)）、竖屏 PyCOLMAP 初测（`phone_sfm.py`）和机载只读诊断脚本（`states.py`、`depth.py`）仍在仓库内，完整原说明归档于 [docs/early-experiments.md](docs/early-experiments.md)。

本仓库仅上传源码、公开样例重组文件和汇总统计，不包含原始双流录制、办公室照片、手机视频、模型权重、设备网络配置或私有机内控制程序。使用 LingBot-Map 2.0 需遵守上游非商业许可 [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt)（CC BY-NC 4.0）及相关第三方条款，使用可选 LingBot-Navi 局部模块时另行核对原项目许可与 NOTICE（见 [fusion/docs/局部权重.md](fusion/docs/局部权重.md)）。
