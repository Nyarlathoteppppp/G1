[项目中文首页](../README.md) | [English README](../README.en.md) | [现场手册](docs/现场手册.md) | [实测报告](results/README.md)

# 场地融合模块使用索引

本目录提供 G1 移动雷达离线建图、手机视频单段配准、多视角语义工作台、只读地标检索、5 cm 栅格 A* 试算及可选局部规划器回放脚本。全部流程默认本机离线执行，不含机器人连接、自动采集或机内运动控制程序。

## 快速自检与公开样例

以下命令均在 `fusion` 目录内执行。

```bash
bash run.sh setup
bash run.sh demo
bash run.sh test
```

- `bash run.sh setup` 首次联网通过 uv 缓存 Python 3.12 依赖，后续命令默认加 `--offline` 离线运行。
- `bash run.sh demo` 读取两份已发布样例 [../examples/office.html](../examples/office.html) 与 [../map2/results/office.html](../map2/results/office.html)，生成 `field/office.html`，算法与核验见 [demo/METHOD.md](demo/METHOD.md)。已发布的交互页面也可从 [office.html](https://raw.githubusercontent.com/Nyarlathoteppppp/G1/main/fusion/demo/office.html) 下载并在 Chrome / WebGL2 本地打开。
- `bash run.sh test` 依次执行 `tests/`、`alignment/` 与 `demo/` 单元测试，完整端到端流程测试需要本机安装 FFmpeg 和 ffprobe。
- 首次从 G1 双路 CDR 原始录制生成米制雷达底图时，另行运行 `bash lidar/run.sh setup` 缓存依赖，同一双路 CDR 格式与建图参数见 [lidar/README.md](lidar/README.md)。

## 新场地命令流

完整现场采集、质量判读与交接步骤见 [docs/现场手册.md](docs/现场手册.md)。如已有复核后的 `poi.json` 且仅做名称检索，可直接跳到本节第 3 步的只读检索，无需安装视觉或导航模型。

### 1. 抽帧、推理与单段配准

Map2 CPU 推理默认读取仓库根目录的 `map2/port` 和 `map2/Map2/weights`，执行前请按 [../map2/port/README.md](../map2/port/README.md) 准备上游代码、权重与 `PYTHONPATH`。如已有雷达观测次数文件，可在 `prepare` 中附加 `--support field/lidar/support.npy`。

```bash
bash run.sh pipeline.py prepare field/walk.mp4 field/lidar/mobile.npy field/job \
  --site hall_a_01 --map-id floor1_v1 --region 一楼东区 --step 6
export PYTHONPATH="$PWD/../upstream-lingbot-map-v2"
bash run.sh pipeline.py infer field/job
# 浏览器本地打开 alignment/picker.html 完成选点，把导出的 alignment.json 放回 field/job/
bash run.sh pipeline.py align field/job field/fit
```

每次重新配准都应使用新的输出目录，避免新版位姿混入旧标注。通用 `pipeline.py` 一次只处理一个连续 16:9 横屏片段，实测报告中的长片组 03 跨段平滑属于历史场地专用优化，不能一键复现。

### 2. 检查、着色、语义工作台与私有叠图

```bash
bash run.sh workbench.py field/fit/site.json check
bash run.sh workbench.py field/fit/site.json paint
bash run.sh demo --site field/fit/site.json
bash run.sh workbench.py field/fit/site.json serve --open
```

`serve --open` 仅在本机回环地址启动工作台，也可在 Mac 双击 `打开语义标注.command` 选择 `site.json`。标注结束后按 Ctrl+C 停止本机服务。`paint` 在独立文件中保存雷达点着色结果，不改动雷达坐标。`bash run.sh demo --site field/fit/site.json` 生成私有场地三维叠图 `field/fit/review/fusion.html`，文件内嵌点云坐标，分享前请确认场地数据可公开。

### 3. 只读地标导出与 A* 路径试算

```bash
python3 sitefusion/poi.py export field/fit/review/catalog.json --out field/poi.json
python3 sitefusion/poi.py lookup field/poi.json 一楼东区展柜
bash run.sh edge_plan.py grid field/fit/site.json \
  --bounds-mm -5000 -5000 5000 5000 --floor-m 0 --out field/grid.json
bash run.sh edge_plan.py plan field/poi.json field/stands.json field/grid.json \
  --name 一楼东区展柜 --start-m 0 0 --radius-mm 300 --out field/route.json
```

`poi.py` 仅使用 Python 标准库，只导出已复核地标的表面参考坐标。`stands.json` 须依据现场核查的可站立空地独立编写，格式见 [docs/现场手册.md](docs/现场手册.md)，不能将物体表面坐标当作站位。

## 模块与文档对照

| 模块或入口 | 说明文档 | 主要职责与边界 |
| --- | --- | --- |
| `lidar/` | [lidar/README.md](lidar/README.md) | 读取 G1 倒装 MID-360 双路 CDR (`cloud.cdrbin` / `imu.cdrbin`)，输出米制 `mobile.npy` 与 `support.npy` |
| `pipeline.py` | [docs/现场手册.md](docs/现场手册.md) | 单段 16:9 横屏视频抽帧 (`prepare`)、调用 `map2/port` CPU 推理 (`infer`) 与配准入口 (`align`) |
| `alignment/` | [alignment/README.md](alignment/README.md) | 浏览器本地选点页 [alignment/picker.html](alignment/picker.html) 与单段 Sim(3) 配准、留出核验及合格帧过滤 |
| `workbench.py` 与 `sitefusion/` | [docs/api.md](docs/api.md) | 本机多视角语义工作台、点云着色 (`paint`)、只读 `poi.py` 导出与精确名称检索 |
| `deepseek_labels.py` | [docs/DeepSeek.md](docs/DeepSeek.md) | 可选 DeepSeek 预标注，默认仅本机裁剪预览且不发图，显式加 `--send-to-deepseek` 才外发 |
| `edge_plan.py` 与 `planner.py` | [docs/现场手册.md](docs/现场手册.md) | 5 cm 雷达栅格建图与四邻域 A* 路线试算，默认假设圆形半径，无实机步态包络标定 |
| `prepare_local.py` 与 `edge_replay.py` | [docs/局部权重.md](docs/局部权重.md) | 可选 LingBot-Navi 局部规划器权重提取与离线回放，评测打包见 [edge_kit/README.md](edge_kit/README.md) |
| `demo/` | [demo/METHOD.md](demo/METHOD.md) | 公开办公室样例配准复算及离线 WebGL2 叠图生成 |
| `results/` | [results/README.md](results/README.md) | 移动建图、短片 02、长片组 03 与局部规划器开环回放统计及 CSV |

## 复核约束、公开范围与上游条款

- **人工复核门槛**要求每个地标在至少两个不同视角拥有独立人工选点或修正，并清完所有待定候选后才能标为 `reviewed`。
- **地标与站位分离**在接口与导出文件中强制保持，地标只提供表面参考坐标，停靠站位必须单独核定。
- **可选组件边界**包括 DeepSeek 预标注仅完成本地预览与模拟响应测试，以及 LingBot-Navi `LocalPlanner` 仅在 Mac CPU 脱离全局大模型做开环回放、未在 Jetson 实机部署。历史 A* 在保留实测回波时无路，假设清场才有路。
- **公开范围与上游许可**方面，本目录仅上传源码、公开样例重组与汇总统计，不含原始双流、照片、视频、权重或私有机内控制代码。使用 Map2 与局部规划器请分别查阅 LingBot-Map 2.0 的非商业协议 [LICENSE.txt](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt)（CC BY-NC 4.0）与第三方条款，以及 [docs/局部权重.md](docs/局部权重.md) 所列原项目许可与 NOTICE。早期实验完整归档见 [../docs/early-experiments.md](../docs/early-experiments.md)。
