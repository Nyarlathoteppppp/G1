中文 | [English](offline-fusion.en.md) | [项目首页](../README.md) | [方法推导](method.md) | [命令索引](../fusion/README.md) | [现场手册](../fusion/docs/现场手册.md)

# 手机视频对齐 G1 雷达地图（离线流程）

[查看办公室融合动图](../README.md#office-demo) · [查看实时导航与仿真](../realtime/README.md)

**把手机画面里的展品标到 G1 的激光雷达地图上。** 蚂蚁灵波（Robbyant）的 [LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2) 从视频估计相机位姿和每个像素的深度。在画面和雷达点云中手动选出相同的固定地标，程序就能把视觉重建对齐到以米为单位的雷达地图。

[换场地操作手册](../fusion/docs/跨场地融合.md) · [配置模板](../examples/site.json) · [融合主程序](../fusion/fieldkit.py) · [两份点云配准](../fusion/cloud_pair.py) · [CPU 适配](../map2/port/cpu_infer.py) · [源码包](https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation/archive/refs/heads/main.zip)

![办公室移动雷达底图的完整俯视投影，青绿和橙色分别是长片组和短片提供的多视角颜色，灰蓝色是其余实测点](images/office-coverage.png)

**办公室移动扫描的全部 2,048,386 个雷达点都保留在图里。** 青绿是 5 段视频组成的长片组，橙色是另拍的 68 帧短片，灰蓝是缺少可靠照片颜色的点。两组共 1,237 帧，去重后有 **486,630 个点**可查回照片和复核帧。23.8% 是已着色点占比，不能换算成可通行面积。[实测条件和分组统计](../fusion/results/README.md)

## 换一个展厅怎样复用

| 手头有什么 | 从哪里开始 |
| --- | --- |
| 一张雷达图和一个视觉 PLY | [选对应点，求米制变换](../fusion/docs/点云配准.md)，核对两份模型是否对齐 |
| 雷达图、逐帧照片和 Map2 预测 | [按模板建项目](../fusion/docs/跨场地融合.md)，逐段配准后输出带照片来源的完整 `fused.ply` |
| 同一张底图上又补拍了视频 | [合并已配准片段](../fusion/sitefusion/merge.py)，更新颜色与[覆盖图](../fusion/sitefusion/overview.py) |
| 只有雷达录制和手机视频 | [从建图与抽帧开始](../fusion/docs/现场手册.md) |

换地图只改场地配置，重新选择能在两边认出的固定地标。每段视频独立估计尺度、方向和位置，不要求所有区域一次拍完。不同楼层或底图版本分别处理。仓库提供[两种可运行的测试布局](../fusion/demo/surveys.py)，无需设备或模型权重。

## 展厅导览怎么用

以“东区展柜”为例，导览团队需要确定两个不同的位置。

1. **展品在哪里？** 从已配准的视频中选两个不同视角，分别点选同一块铭牌的中心。人工复核后把名称和表面坐标导出到 `poi.json`。之后可以用“东区展柜”[按区域和名称查询](../fusion/sitefusion/poi.py)，也支持别名。
2. **机器人站在哪里？** 在展柜前实测一处讲解站位，按地标 ID 写入 `stands.json`。用 [A*](../fusion/planner.py) 在雷达栅格上检查起点到站位之间有没有路。

这个流程用于现场部署前的标注和路线检查。地标由人确认，路径只做离线试算，程序不向 G1 下发运动指令。

<a name="navigation"></a>

## 离线地图怎样接入实时导航

`fusion/` 输出的 [`fused.ply`](../fusion/sitefusion/merge.py) 保存雷达点、颜色和照片来源。实时系统的 `--map` 读取[地图目录](../realtime/runtime/map_files.py)，从中恢复[关键帧、栅格和颜色数据](../realtime/runtime/stored.py)。仅凭离线点云无法恢复这些信息。

以“去饮水机旁边”为例，离线标注给出饮水机的表面位置。接入时需要核对场地和地图版本，把该位置转换到实时地图坐标系，再根据当前障碍物选择能走到、看得见饮水机的站位。[站位计算](../realtime/semantic_memory/resolve.py)已有实现，自动导入离线地标与坐标转换仍待接通。

## 用办公室样本复算配准

![宇树 G1 单站青色雷达点云、LingBot-Map 2.0 彩色视觉点与同一视角配准叠加，含绿色手机轨迹、蓝色拟合地标与橙色留出核验地标](images/office-registration.png)

**单站扫描与短片 02。** 这是另一次采集的小型公开样本，和上面的移动底图分开计算。左上是 G1 单站扫描的青色雷达点，左下是手机重建的彩色点，右侧是两层点云对齐后的结果。绿线是模型估计的手机轨迹。蓝色 1–3 号点和地面约束用于配准，橙色 4–6 号点只用于检验误差。

[公开样本](../examples/office.npz)包含 339,454 个雷达点、145,000 个视觉点和 68 帧手机轨迹。用[六组对应点](../examples/landmarks.json)即可复算配准，无需机器人、GPU 或模型权重。首次用 Bash 和 [uv](https://docs.astral.sh/uv/) 联网准备 Python 3.12 依赖。

```bash
git clone https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation.git
cd unitree-g1-mapping-and-navigation/fusion
bash run.sh setup
bash run.sh example
```

若已下载 ZIP，解压后在仓库根目录执行 `cd fusion`，再运行最后两条命令。

[示例程序](../fusion/example.py) 将结果写入 `fusion/field/example/`。用 `transform.json` 查看坐标变换，用 `residuals.csv` 核对每个点的偏差。`clouds.npz` 保留两套点云和轨迹，`visual_in_lidar.ply` 是转换到雷达坐标系的彩色视觉点。

<details>
<summary>展开本地三维查看器的操作与截图</summary>

在 `fusion/` 运行 `bash run.sh demo`，用浏览器打开生成的 `field/office.html`。切换“雷达”“视频”和“叠合”，点选橙色 6 号标记，对照视觉估计与雷达实测的落点。

![可选本地查看器界面截图，展示公开单站样本点云叠加与留出地标误差明细](images/office-viewer.png)

</details>

4、5 号点的三维偏差为 **2.28 cm、1.86 cm**。6 号点已超出拟合地标的范围，雷达只采到 6 个立边回波，偏差达到 **14.49 cm**。三个核验点的三维 RMSE 为 **8.54 cm**，仅代表这排隔断附近的对齐效果。[查看计算过程](../examples/METHOD.md)

## 用自己的视频和雷达数据建图

两次采集可以分开进行。拍摄时要保留双方都能看清的固定结构，例如门框和墙角。分段拍摄时，建议在上一段结尾和下一段开头拍到同一批地标。

1. [从 G1 点云和 IMU 录制建图](../fusion/lidar/README.md)，输出米制雷达底图 `mobile.npy` 和观测支持记录 `support.npy`。
2. 对连续横屏视频运行 [`prepare` 和 `infer`](../fusion/pipeline.py)。LingBot-Map 2.0 逐帧输出相机位姿、内参、深度和置信度。
3. [选择共同地标](../fusion/alignment/README.md)，用未参与拟合的点核验误差。已经有逐帧结果时，直接从下面的 `init` 开始。[模板](../examples/site.json)中的路径要改成当前场地文件的位置。

```bash
# 在 fusion/ 目录完成 setup 后运行
D=field/hall_a_v1
bash run.sh site init "$D/project.json" --out "$D/jobs"
# 用 alignment/picker.html 给每段的 alignment.json 选点，保存回原目录
bash run.sh site fuse "$D/jobs" --out "$D/result"
bash run.sh -m sitefusion.overview "$D/result/merged" --out "$D/coverage.png"
```

先看 `report.json` 的排除原因和 `merged/fusion.json` 的分段贡献。对长片内部的漂移，可试[多段联合优化与复测](../fusion/multiclip/README.md)。在[本地工作台](../fusion/workbench.py)复核地标后，再导出名称和坐标。

**需要多少算力？** 本项目为官方公开的 Base Streaming 权重做了[非官方 Mac CPU 适配](../map2/port/README.md)。用 Apple M1 Pro 16 GB、6 个 CPU 线程、FP32 处理 13.43 秒办公室视频抽出的 68 帧（512×288），推理耗时约 **7 分 39 秒**。这是离线处理时间，公开基础版不含 GCR。[完整实验记录](../map2/README.md)

[现场采集清单](../fusion/docs/现场手册.md) · [逐步命令](../fusion/README.md) · [算法推导](method.md) · [测试入口](../fusion/run.sh)（在 `fusion/` 运行 `bash run.sh test`，另需 FFmpeg 和 ffprobe）

<details>
<summary>按模块查看源码和文档</summary>

- **跨场地复用**。[fusion/fieldkit.py](../fusion/fieldkit.py)、[fusion/cloud_pair.py](../fusion/cloud_pair.py)、[fusion/sitefusion/merge.py](../fusion/sitefusion/merge.py)、[fusion/sitefusion/overview.py](../fusion/sitefusion/overview.py)、[fusion/tests/test_fieldkit.py](../fusion/tests/test_fieldkit.py)
- **公开样本与方法推导**。[fusion/example.py](../fusion/example.py)、[fusion/alignment/floor.py](../fusion/alignment/floor.py)、[examples/METHOD.md](../examples/METHOD.md)、[docs/method.md](method.md)
- **移动雷达与视觉推理**。[fusion/lidar/capture.py](../fusion/lidar/capture.py)、[fusion/lidar/estimate.py](../fusion/lidar/estimate.py)、[fusion/lidar/surfel.cpp](../fusion/lidar/surfel.cpp)、[fusion/lidar/map.py](../fusion/lidar/map.py)、[map2/port/cpu_infer.py](../map2/port/cpu_infer.py)、[map2/port/verify_cache.py](../map2/port/verify_cache.py)
- **配准、多片与跨片检查**。[fusion/pipeline.py](../fusion/pipeline.py)、[fusion/alignment/align.py](../fusion/alignment/align.py)、[fusion/crosscheck.py](../fusion/crosscheck.py)、[fusion/multiclip/prepare.py](../fusion/multiclip/prepare.py)、[fusion/multiclip/solve.py](../fusion/multiclip/solve.py)、[fusion/multiclip/evaluate.py](../fusion/multiclip/evaluate.py)、[fusion/multiclip/apply.py](../fusion/multiclip/apply.py)
- **着色、工作台与可选辅助**。[fusion/workbench.py](../fusion/workbench.py)、[fusion/sitefusion/paint.py](../fusion/sitefusion/paint.py)、[fusion/sitefusion/geometry.py](../fusion/sitefusion/geometry.py)、[fusion/sitefusion/poi.py](../fusion/sitefusion/poi.py)、[fusion/docs/api.md](../fusion/docs/api.md)、[fusion/deepseek_labels.py](../fusion/deepseek_labels.py)（默认仅本机裁剪预览不发图，见 [fusion/docs/DeepSeek.md](../fusion/docs/DeepSeek.md)）
- **栅格试算、局部回放、查看器与归档**。[fusion/edge_plan.py](../fusion/edge_plan.py)、[fusion/planner.py](../fusion/planner.py)、[fusion/edge_replay.py](../fusion/edge_replay.py)、[fusion/demo/build.py](../fusion/demo/build.py)、[fusion/docs/局部权重.md](../fusion/docs/局部权重.md)、[fusion/edge_kit/README.md](../fusion/edge_kit/README.md)、[docs/early-experiments.md](early-experiments.md)

</details>

## 实测范围

以下实验使用移动雷达底图，与上面的单站示例分开评估。完整条件和 CSV 见[实测报告](../fusion/results/README.md)。

- **短片 02** 的 68 帧中有 50 帧通过筛选，52,848 个雷达点获得照片颜色。4 个近地面核验点的三维 RMSE 为 6.07 cm，高处和远端仍需核验。
- **长片组 03** 共 5 段、1,169 帧。经场地专用优化，预留视角的视觉点到最近雷达体素中心的中位距离从主段的 3.05 cm 增至低重叠末段的 44.69 cm。末段需要补拍。这个指标衡量表面吻合度，无法推断机器人定位精度。
- **离线路线试算**在 5 cm 栅格上假设机器人半径为 30 cm。保留实测障碍时 A* 没找到路。只有在模拟清场后才得到 3.55 m 候选路线。[LingBot-Navi 的局部规划器](../fusion/docs/局部权重.md)仅在 Mac 上做过开环回放，尚未在 G1 或 Jetson 上验证避障与到站。

## 许可

本仓库自研代码采用 [Apache-2.0](../LICENSE)。[NOTICE](../NOTICE) 列明授权范围，办公室样本、上游模型与第三方代码均不在其中。LingBot-Map 2.0 的上游自研代码和基础权重采用 [CC BY-NC 4.0](https://github.com/Robbyant/lingbot-map-v2/blob/main/LICENSE.txt)，使用可选的 [LingBot-Navi](../fusion/docs/局部权重.md) 还需遵守其上游条款。仓库不提供原始视频、完整雷达录制或模型权重。
