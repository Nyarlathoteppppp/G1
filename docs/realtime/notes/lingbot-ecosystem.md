# 蚂蚁灵波（Robbyant / LingBot）导航与建图产品线调查

> 定稿 2026-12-23。
> **证据标注**：【源码】读过代码，给出文件和行号；【实验】本机跑过；【论文】论文或模型卡的说法，没有复现；【官方页】官网、新闻稿、视频；【推断】我的判断。
> **源码版本**：lingbot-navi `3036732`（2026-11-30）、lingbot-map-v2 `27cf2bd`（2026-12-15）、lingbot-map `238d9d7`（2026-12-10）、Map2SLAM `0fa0ffb`（2026-12-04）。今天重新核对过，HF 组织页也没有新增模型。
> **没有跑模型**：除一个天空分割 ONNX 外，本次没有运行任何模型。成功率除写明“真机”外都来自仿真。
> 方括号编号（如 [R4]）指附录 A 的证据条目。Navi 源码细节见同目录 `lingbot-navi-source.md`，G1 接口见 `g1-interfaces.md`。

## 1. 结论

### 1.1 用户说的是哪个模型

**是 LingBot-Navi 1.0（2026-11-26 开源）。同一天发布的 LingBot-Map 2.0 常和它混在一起说。**

- “单目 RGB”是 LingBot-Map 2.0 的特点，“不用先拼成一张全局地图”是 LingBot-Navi 的特点。新闻稿把两者写在同一段（[IT之家](https://www.ithome.com/1/033/445.htm)、[ai-bot.cn](https://ai-bot.cn/lingbot-navi/)），合起来就成了“单目 RGB 无先验地图导航”。【官方页】
- 严格地说，**灵波公开的模型里，没有一个能只靠单目 RGB 在没去过的环境里直接导航**。LingBot-Navi 第一次进入新环境时，先由一段非学习的前沿探索建立记忆，这段探索要米制深度和位姿；模型本身拒绝空记忆。有了记忆，模型才回答“目标在哪、怎么走”。【源码 + 论文】[R1][R4]
- 如果要的就是“RGB + 一句话 → 路点，不要地图”，公开权重里最接近的是 Light Origins 的 **LightNav-0**（Apache-2.0），不是灵波的产品。[R26]

### 1.2 G1 + MID-360 + RGB 相机：用什么、怎么用、不用什么

| 组件 | 结论 | 怎么用，或为什么不用 |
| --- | --- | --- |
| LingBot-Navi 导航模型（4B，Apache-2.0） | **用，当慢速语义层** | 只负责“目标在哪、经过哪些路标”。异步运行在局域网 GPU 或 Jetson Thor 上。用法见下面四条 |
| LingBot-Depth 补全版（Apache-2.0） | **可选，先测再定** | 灵波里唯一能把外部米制深度当输入的模型，可在关键帧上把稀疏雷达深度补稠密。倒装 MID-360 数据上的质量和速度都没人测过 |
| LingBot-Navi 局部规划器（34 MB） | **只做 Shadow 对照** | 输入只有一张 RGB、位姿和路线，没有深度，不查碰撞。避障必须由雷达规划器做 |
| LingBot-Map 1.0 / 2.0 | **不当位姿和几何主干** | 只收图像，接不了雷达、IMU 和外部位姿；尺度任意；没有重定位。2.0 公开权重不含论文主打的漂移修正，且禁止商用。可以离线做对照 |
| Map2SLAM | **不上机** | 要 1–2 张 24 GB GPU，稠密优化等序列结束才做，没有米制尺度，含 GPL-3.0 组件 |
| LHNav（灵波参与，G1 真机） | **现在用不了** | 仓库里只有网页，没有代码和权重；而且每个场景要先重建并专门训练 |
| LingBot-VLA / VA / World / Video / Vision / Touch | **不用** | 不是导航模型 |

把 LingBot-Navi 接到 G1 上的做法：

1. **位置**：论文峰值显存 16.6–18.2 GiB，机载 Orin NX 16 GB 放不下；FP8 版也要 14.3 GiB，没有余量【推断】。给显存 ≥24 GB 的局域网 GPU，或加装 Jetson Thor。G1 带 Thor 已有先例：ASENA 装在机器人上，EgoNav 说可以背在背上（2604.00416 §III-D）。
2. **记忆**：不用 LingBot-Map。用雷达惯性定位的位姿、MID-360 深度和前视 RGB 构建，入口是 `prepare_observations(...)`（`lingbot_navi/spatial_memory/observations.py:98`）。雷达深度要先按 32×32 patch 聚合，否则只有 2–6% 的 patch 有效（见 `lingbot-navi-source.md`）。论文 §3.2 明确说 SLAM 位置可以这样用。
3. **坐标与时间**：全部放进一个重力对齐的坐标系。官方定位滤波会丢弃倾斜超过 2° 的帧（`localization_tf.py:74,152`），双足行走必然超限，要先用 IMU 找平或改门限。结果按**采图时刻**的位姿换算到 odom，过期就丢。
4. **执行**：路线只当路标。局部绕障、限速、停车由雷达规划器和安全层负责，这一层不放任何灵波模型。官方的初始探索绑定 Habitat 的深度和导航网格，不能搬，要用自己的雷达占据栅格加前沿探索代替。

这种分工已有双足先例：智元 X-Nav 在人形 Lingxi X2 上，由 RGB 模型给像素目标，雷达给它测距，目标按采图时刻锚定到里程计，再由避障层绕行，走通了约 100 m 的室内到室外路线（2611.17598，报告没提代码和权重）。【论文】[R19]

### 1.3 另外三条会改变设计的事实

1. **“模型出路点 + 只会刹停的安全罩”不够。** 2026-12-18 的一篇独立评测（共 540 次仿真，含 Unitree G1）里，端到端模型 Alpamayo 默认相机下无碰撞成功率 6.7%。加上 Nav2 的雷达刹停罩后反而降到 4.2%，碰撞从 70.8% 升到 75.8%，摔倒从 5 次升到 9 次。有预建地图的 Nav2 是 76.7%。原因是模型不知道自己被拦下，画面不变就一直往障碍里走，急刹又让双足失稳。所以需要**会绕行的**局部规划器。【论文】[R29][R31]
2. **必须加一台朝前的相机。** G1 自带 D435i 按 URDF 下俯 47.6°，只看得到脚前的地面（见 `g1-interfaces.md`）。我细读过的 12 个 G1 视觉导航系统全都另装了相机，其中 8 个用 D455 [R27]。安装方式影响很大：同一评测里，只把 G1 的相机改成模型训练时的高度、俯角和视场，成功率从 8.3% 升到 43.3%。
3. **“G1 + 倒装 MID-360 + RGB + 无先验地图语义导航”已经有人做过。** NVIDIA 的 ASENA（2026-09）就是这套硬件加 Jetson Thor，四个 G1 演示都没有预建地图 [R28]。系统组合本身不能再当创新点，见第 11 节。

## 2. 容易混淆的说法

| 常见说法 | 实际情况 | 依据 |
| --- | --- | --- |
| LingBot-Navi 是纯 RGB 的 | 几何可以来自单目重建，但米制尺度来自里程计；初始探索要米制深度和位姿 | 论文 §4.2；`map1/geometry.py:18` [R1][R4] |
| LingBot-Navi 不需要地图 | 不需要全局对齐的地图，但要先走一遍建立记忆 | 论文摘要的“两个 regime”[R1] |
| GOAT-Bench 成功率 68.60% | 这是“目标预测”模式，走路由仿真器寻路代劳。模型自己走是 56.09%，配 Map 2.0 是 47.92% | 论文表 3，见 4.2 |
| 端到端 SPL 38.04% / 26.35% | 新闻稿把两种模式接在了一起。端到端 SPL 实为 28.98% / 17.06% | 论文表 3 对照 [IT之家](https://www.ithome.com/1/033/445.htm) |
| LingBot-Navi 依托 LingBot-Map 2.0 | 论文做了实验，但模型是用 Map 1.0 的记忆训练的（§5），公开代码也只接了 Map 1.0 | `requirements.txt:15` [R4] |
| LingBot-Map 2.0 开源了漂移修正（GCR） | 没有。公开的只是第一阶段的纯因果模型 | 见 5.2 |
| README 的 ATE 就是下载权重的成绩 | 不是。那是没公开的联合训练权重，关键帧设置也不同 | `benchmark/README.md:10-14` [R8] |
| Map2SLAM 是 Map 2.0 的一部分，或第三方作品 | 都不是。它是 LingBot-Map 团队的独立项目，有自己的论文和仓库，建立在 **Map 1.0** 上 | [R7][R10] |
| HF 上有 ONNX 版 LingBot-Map | 那个 ONNX 是天空分割网络 | 见 5.3【实验】 |
| LingBot-Map 1.0 实时 20 FPS | 那是数据中心卡 H800。RTX 4090 是 12 FPS | V1 论文表 8–9 [R9] |
| 官方演示是人形机器人在导航 | 是人形上身加**轮式底盘**，没有披露传感器和算力 | 官网视频 [R2][R6] |
| 灵波或 NavFoM 的资料里写着“G1” | 灵波数据集 GM-100 的目录 `AgiBotG1/` 是智元 AgiBot G1；NavFoM 里的 Galbot G1 是银河通用的机器人。都不是宇树 G1 | HF `robbyant/gm100` 数据卡；2509.12129 |
| ABot-N1、ABot-Recon、Qwen-RobotNav 是蚂蚁的 | 前两个是阿里高德，后一个是阿里通义 | [R19][R20] |
| X-Nav | 两篇不同的论文同名：2025 年 RA-L（2507.14731）和 2026 年智元报告（2611.17598） | [R19] |
| LingBot-Depth 2.0、LingBot-VA 2.0 已开源 | 有公告或论文，HF 和 ModelScope 都没有权重 | [R12][R24] |
| SysNav 在 G1 上成功率约 98% | 定量结果全在轮式平台，G1 只有 14 次定性实验 | [R21] |

## 3. 灵波产品线

组织页：[HF robbyant](https://huggingface.co/robbyant)（35 个模型）、ModelScope Robbyant（31 个，内容一致）、[GitHub Robbyant](https://github.com/Robbyant)、GitHub robbyant-research。明细见 [R3][R24]。

| 产品 | 发布 | 许可证 | 输入 → 输出 | 硬件与速度 | 公开了什么，缺什么 |
| --- | --- | --- | --- | --- | --- |
| **LingBot-Navi 1.0** | [2611.35914](https://arxiv.org/abs/2611.35914)，2026-11-26 | 代码、权重 Apache-2.0；数据集 CC BY-NC-SA 4.0 | 记忆点云 + 图像 + 文本 → 目标位置、自身位姿、路线、前沿点 | 见 4.3 | 有：导航模型 16.1 GB、局部规划器 34 MB、评测、演示。缺：Map 2.0 后端、TensorRT/Jetson 引擎、真机代码、训练代码 |
| **LingBot-Map 1.0** | [2604.14141](https://arxiv.org/abs/2604.14141)，2026-04-15（ECCV 2026） | Apache-2.0 | 图像序列 → 位姿、深度、内参（无米制尺度） | H800 20 FPS，RTX 4090 12 FPS，约 13 GB | 有：三个权重（各约 4.6 GB）、推理、评测。缺：训练代码 |
| **LingBot-Map 2.0** | [2611.36099](https://arxiv.org/abs/2611.36099)，2026-11-26 | **CC BY-NC 4.0** | 同上 | 论文在线 27.5 帧/s（新闻稿称 RTX 5090） | 有：第一阶段因果权重 4.6 GB、流式推理、评测。缺：GCR 代码与权重、联合训练权重 |
| **Map2SLAM** | [2611.11169](https://arxiv.org/abs/2611.11169)，2026-11-08 | Apache-2.0，含 GPL-3.0、CC BY-NC-SA 组件 | 视频 → 全局一致轨迹 + 稠密重建 | 1–2 张 ≥24 GB GPU；>28 FPS（518×154，RTX 5090D） | 有：完整代码，用 Map 1.0 权重 |
| **LingBot-Depth 1.0** | [2601.17895](https://arxiv.org/abs/2601.17895)，2026-01-26 | Apache-2.0 | RGB + 残缺米制深度 + 内参 → 稠密米制深度 | 官方速度未找到 | 有：4 个权重（各 1.3 GB），含稀疏补全版。2.0 只有公告 |
| LingBot-Vision | 2607.05247，2026-07-06 | Apache-2.0 | 图像 → 特征 | – | ViT 编码器（small 到 giant） |
| LingBot-VLA 1.0 / 2.0 | 2601.18692 / 2607.06403 | 模型卡写 Apache-2.0 | 图像 + 指令 → 机械臂、全身动作 | – | 操作模型，不做导航 |
| LingBot-VA 1.0 / 2.0 | 2601.21998 / 2607.08639 | 1.0 Apache-2.0 | 视频与动作联合生成 | – | 2.0 没找到权重 |
| LingBot-World 1.0 / 2.0 | 2601.20540 / 2607.07534 | Apache-2.0 / CC BY-NC-SA 4.0 | 图像 + 相机轨迹或动作 → 视频 | – | 世界模型，不做导航 |
| LingBot-Video、LingBot-Touch | 2607.07675 / 2611.12806 | Apache-2.0 | 视频生成 / 触觉编码 | – | 与导航无关 |

灵波还参与了三篇不叫 LingBot 的导航论文：**LHNav**（G1 真机，见第 7 节）、**GA-VLN**（轮式 Stretch 3）、**AutoPath**（雷达局部规划，Go2 + MID-360，代码和权重 Apache-2.0）。[R17][R18]

## 4. LingBot-Navi 1.0

### 4.1 工作过程

1. **没有记忆时**：几何前沿探索。用米制深度和位姿更新 0.1 m 二维栅格，挑能看到最多未知面积的观察点。这部分不是学习模型，源码绑定 Habitat（`close_loop_test/common/policy/init_explore.py:1-7,103`）。小于 0.25 m 的障碍被忽略，没有负障碍处理，已占据的格子永远不会被清空。【源码】
2. **有记忆后**：导航模型（Qwen3.5-4B 主干）读取三维视觉 token 组成的记忆，回答目标位置、自身位姿和路线；找不到目标时给出下一个前沿点。
3. **走路**：局部规划器吃 1 张 RGB、米制位姿和路线，输出 10 个路点和到达概率（`lingbot_navi/local_planner/api.py:62,82`）。公开的闭环评测根本不调用它，只有 `examples/demo.py` 用到，而且写明 `collision_model="none"`（`:326`）。【源码】

### 4.2 成绩（论文表 3，全部是仿真，SR/SPL，%）

| 谁来走路，几何来自哪里 | GOAT 子集 | GOAT 全集 | LingBot 子集 | LingBot 全集 |
| --- | --- | --- | --- | --- |
| 仿真寻路器走，仿真深度位姿 | 68.60/38.04 | 63.71/36.18 | 47.78/26.35 | 47.76/27.58 |
| 仿真寻路器走，Map 1.0 | 61.74/34.04 | 60.27/34.02 | 39.31/22.84 | 42.32/24.75 |
| 仿真寻路器走，Map 2.0 | 67.93/38.84 | 61.28/35.20 | 46.25/26.24 | 45.78/26.99 |
| 模型自己走，仿真深度位姿 | 56.09/28.98 | 52.92/26.98 | 32.36/17.06 | 30.65/15.73 |
| 模型自己走，Map 1.0 | 38.02/18.27 | 36.61/18.98 | 21.39/9.01 | 23.93/12.06 |
| 模型自己走，Map 2.0 | 47.92/23.76 | 40.76/20.87 | 26.39/14.46 | 26.28/14.03 |

- **几何质量直接决定导航成绩**：模型自己走时，把仿真真值几何换成 Map 1.0，GOAT 子集从 56.09% 掉到 38.02%。G1 上用雷达几何替代单目重建，正好补这个短板。【推断】
- 一整回合的多个子任务全部成功的比例很低：Map 2.0 加自己走，GOAT 全集 5.28%，LingBot 全集 0.56%。
- 对照：GPT-6 Astra 智能体在两个子集上为 51.97/39.28 和 26.67/17.74。

### 4.3 延迟与显存（论文表 8–10，TensorRT）

| 硬件 | 记忆编码（18,846 点，一次性） | 单次请求：目标描述 / 坐标 / 参考图 / 定向探索 | 峰值显存 | 局部规划器单步 |
| --- | --- | --- | --- | --- |
| Jetson Thor T5000，BF16 | 3.00 s | 593 / 378 / 629 / 546 ms | 18.1–18.2 GiB | 95 ms |
| Jetson Thor T5000，BF16 原生算子版 | 未给出 | 466 ms（只测了目标描述） | 未给出 | – |
| Jetson Thor T5000，FP8 | 未给出 | 361 ms（只测了目标描述） | 14.3 GiB | 67 ms |
| RTX A6000，BF16 | 1.86 s | 383 / 218 / 383 / 322 ms | 16.6 GiB | 未给出 |

- **编码时间随记忆大小超线性增长**：Thor 上点数从 18.8 k 到 37.7 k 再到 56.5 k，编码从 3.0 s 到 8.0 s 再到 15.7 s，单次请求从 593 ms 到 874 ms。论文说只有记忆不变时才能复用编码，所以每次更新记忆都要付这笔时间。必须限制活动记忆块，并放到后台做。
- **FP8 本身只省约 23%。** 593 ms 的 BF16 版为了复现 PyTorch 结果，用了自定义算子并重算部分状态；换成原生算子、多复用缓存后，BF16 是 466 ms（路点平均差 3.4 cm）。在这个版本上再改 FP8 才到 361 ms。拿 593 对 361 算出的 39% 混了两种改动，论文自己也这样说明。
- FP8 与 PyTorch 的路点平均差 10.9 cm，P95 为 28 cm，最大 32 cm；论文没有测它对成功率的影响。
- 这些数字用的 TensorRT 引擎**没有公开**（全仓库搜索 `tensorrt`、`onnx` 无结果）。PyTorch 版的速度和峰值官方没有给。
- 媒体稿写的 576.76 ms 与论文表 8 的 593.08 ms 不一致，以论文为准。

### 4.4 复现时会碰到的限制

- 相机倾斜超过 2° 的帧不参与定位（`localization_tf.py:74-75,152-153`）。
- 定位初始化至少要 3 个相距 ≥0.5 m 的站位（`fit_candidates`）。
- 单目模式的尺度来自参考位姿的位移比例；没有平移时直接报错 `metric scale is unobservable`（`map1/geometry.py:18`）。
- 每个 Map 1.0 记忆块最多 250 新帧，块与块之间不合并。

## 5. LingBot-Map 1.0、2.0 与 Map2SLAM

### 5.1 对比

| 项目 | Map 1.0 | Map 2.0 公开权重 | Map 2.0 论文完整版（未公开） | Map2SLAM |
| --- | --- | --- | --- | --- |
| 做法 | 因果流式，DINOv2 ViT-L/14 | 因果流式，DINOv3 ViT-L/16 | 在线时因果；定期重整历史，只重算高 12 层并改用双向注意力 | 冻结 Map 1.0，外加回环检索、几何校验、Sim(3) 位姿图 |
| 输入 | 只有图像 | 只有图像 | 只有图像 | 图像文件夹或视频文件 |
| 输出 | C2W 位姿、深度、置信度、内参 | `poses_c2w [N,4,4]`、`intrinsics [N,3,3]`（主点写死在图像中心）、`depth [N,H,W,1]`、`depth_conf [N,H,W]` | 同左 | 全局轨迹 + 稠密重建 |
| 坐标 | OpenCV 轴（x 右、y 下、z 前），世界系由前 8 帧初始化时确定 | 同左 | 同左 | 未单独核实 |
| 尺度 | 任意 | 任意（README:406） | 任意 | 任意 |
| 保留的历史 | 前 8 帧 + 最近 64 关键帧全量，更早每帧只留 6 个 token；持久帧上限 `max_frame_num` 默认 1024，可调 | 前 8 帧 + 最近 64 关键帧全量，更早每帧 5 个 token；持久关键帧硬上限 1024，超过要开新流 | 同左 | 关键帧子图 |
| KV 缓存（按分配代码计算，不含权重和激活） | 窗口 64：10.2 GiB；窗口 16：5.8 GiB（518×378） | 窗口 64：4.3 GiB；窗口 16：1.8 GiB（512×288） | – | 同 Map 1.0 |
| 回环、重定位 | 无 | 无 | 模型内部修正，无显式回环 | 有 |
| 速度 | H800 20.3、RTX 4090 12 帧/s（518×378） | 论文在线 27.5 帧/s；第三方 RTX 4090 约 24 帧/s | 合计 19.2 帧/s | >28 帧/s（518×154，RTX 5090D） |
| 显存 | 13.3 GB（H800） | 12.4–13.7 GB（第三方，64 帧） | 未给出 | 每卡 ≥24 GB |
| KITTI / VBR / Oxford 轨迹误差（m） | 26.30 / 26.71 / 8.14 | **官方没有给** | 在线 17.56 / 17.01 / 6.17；修正后 9.42 / 4.72 / 3.92 | 7.56 / 5.15 / 3.07 |
| 许可证 | Apache-2.0 | CC BY-NC 4.0 | – | Apache-2.0，含 GPL-3.0-only 组件 |

轨迹误差都是 Sim(3) 对齐后的结果，来自两篇论文，协议不同，只能看量级。现在能下载到的灵波纯视觉方案里，长程精度最好的是 Map2SLAM，不是 Map 2.0 公开权重。【论文】[R8][R9][R10]

**拿到手的 2.0 比 1.0 多了什么**：换了主干；KV 缓存少了 57%–69%（按上表计算，部分来自更大的 patch 和更小的输入）；多了逐帧推送接口。论文主打的漂移修正不在里面，许可证反而从 Apache-2.0 收紧为非商用。所以对本项目来说，2.0 公开权重没有明显优势。【推断】

**关键帧策略**：1.0 按固定间隔，窗口版可用光流幅度触发（`gct_stream_window_v2.py:92-175`）。2.0 由调用者决定每帧是否写入持久记忆，demo 默认均匀取 320 个关键帧（`demo.py:22,40-54`）。**流式接口**：2.0 是 `create_stream().online(frame, persistent=True)`，前 7 帧返回空，第 8 帧一次返回 8 帧（`aggregator/stream.py:59-80`）；1.0 的 `inference_streaming(images)` 要整段张量（`gct_stream.py:372`），在线使用得自己拆循环。2.0 在非 CUDA 设备上直接报错（`gcr_stream.py:154`）；1.0 的 demo 可以退回 CPU 和 SDPA（`demo.py:382,427`），官方没有给 CPU 速度。

### 5.2 “没有发布 GCR”是什么意思

GCR（Geometric Context Reconsolidation）是 2.0 的核心：定期让最近的观测反过来修正历史，论文靠它把漂移降下来。训练分两个阶段，**公开的只有第一阶段的纯因果模型**。三处证据一致：

- HF 模型卡：“This checkpoint provides the pure causal streaming base model. It is not the mixed-mode Geometric Context Reconsolidation checkpoint.”
- 源码只接受 `training_mode == "causal"`，否则报错 “this release accepts only pure causal LingBot-Map2 weights”（`lingbot_map2/utils/checkpoint.py:35-41`）。全仓库搜索 `reconsolid`、`bidirectional` 没有结果。
- README 的 TODO 四项都已打勾，**没有承诺以后发布 GCR**（`README.md:87-93`）。

**不要在公开权重上自己打开双向注意力**：论文表 5 显示，这样做 KITTI 误差从 24.04 m 恶化到 72.28 m，要经过混合训练才有效。

### 5.3 ONNX、量化与能否上 Jetson / CPU

- HF 上 `robbyant/lingbot-map` 的 `onnx` 标签对应 `skyseg_batch.onnx`（176 MB）。用 onnxruntime 1.32.0 打开：输入 `[batch,3,320,320]`，7 个输出都是 `[batch,1,320,320]`。它是**天空分割网络**，与重建无关。本机 4 核 CPU 单帧中位 3.9 s（当时机器很忙，只能当上限看）。【实验】[R13]
- 三个官方仓库都没有 ONNX 或 TensorRT 导出代码，也没有给 LingBot-Map 的 Jetson 或 CPU 数字。
- 第三方移植（没有复验）：GGUF（V1 q8 1.26 GB，V2 q8 1.97 GB）、4 bit 量化 1.91 GB、Apple MLX、TorchScript Mobile。RTX 4090 上 GGUF 仍要 51.8 ms/帧、11.3 GB。Orin NX 上的数据**未找到**。[R11][R13]

## 6. LingBot-Depth：唯一能吃雷达深度的灵波模型

- 输入 RGB、残缺的米制深度和内参，输出保持米制尺度的稠密深度。Apache-2.0，约 1.3 GB。[R12]
- 稀疏补全权重 `robbyant/lingbot-depth-postrain-dc-vitl14` 面向 SfM/SLAM 稀疏点，模型卡写明可处理有效像素低于 5% 的输入。倒装 MID-360 投影后正是这种稀疏深度，**但没有人在这种雷达数据上验证过**。
- 速度：官方没有给。第三方有 ONNX 和 RTX 3090 的 TensorRT 引擎；地瓜 RDK S100P 上 640×480 为 1453 ms/帧，并指出 INT8 会压坏深度的动态范围。
- 风险：补出来的深度是网络猜的，玻璃和空洞处可能补出不存在的墙。**只能用来给语义记忆增密，不能写进避障地图。**【推断】

## 7. 真机证据

| 工作 | 与灵波的关系 | 机器人 | 传感器 | 算力 | 控制接口与频率 | 位姿来源 | 结果 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [LingBot-Navi 官网视频](https://technology.robbyant.com/lingbot-navi) | 官方 | 灵波轮式底盘 + 人形上身 | 未披露；画面里避障波束从底盘前沿发出 | 未披露 | 未披露 | 未披露 | 连续 4 个任务，角标写“1X Speed, Fully Autonomous Operation”，没有成功率 |
| LingBot-Navi 论文 | 官方 | **没有真机实验** | – | Jetson Thor 只做了推理计时 | – | – | – |
| [LHNav](https://robbyant-research.github.io/LHNav/)（2611.12136） | 浙大 + 灵波 + 港大 | **Unitree G1** | 头顶 Gemini 335L，只用前视 RGB | 论文没写 | 到达判定 ≤1 Hz，VLA 约 8 Hz，SONIC 50 Hz 关节目标，不走 LocoClient | 动作 token 不需要里程计跟踪；里程计只用来确认站稳 | 家居 5 个目标各 5 次全部成功；要先为该场景重建并训练 |
| GA-VLN（2605.22036） | 中科院计算所 + 灵波 | Stretch 3，轮式 | RGB-D | Wi-Fi 连本地工作站 | 离散动作（前进、转 15°），频率没写 | 机器人自带里程计 | 约 60 m² 公寓定性实验；作者承认没有辅助避障时会贴近障碍 |
| AutoPath（2607.11739，RA-L） | 浙大 + 蚂蚁集团 | **Go2 + MID-360**、TurtleBot4 | 雷达 | 笔记本 RTX 4060 | 局部规划约 20 Hz，单次 48 ms | 论文没写 | 定性演示；输入是雷达，不是 RGB |

结论：**没有找到 LingBot-Navi 或 LingBot-Map 在 Unitree G1 或任何双足机器人上的部署**，官方或第三方都没有。唯一与灵波有关的 G1 真机导航是 LHNav，而它用不了。

## 8. 其他 RGB 无地图导航模型

频率和硬件都是论文、模型卡或官方文档的说法，没有复测。明细见 [R14][R15][R16][R20][R26][R30][R31][R32]。“SR”为仿真 R2R-CE 成功率，各家相机和协议不同，只能看量级。

| 模型（日期，单位） | 输入 → 输出 | 要地图或位姿吗 | 大小 | 频率与硬件 | 开放与许可证 | G1 或其他人形真机 |
| --- | --- | --- | --- | --- | --- | --- |
| **LingBot-Navi 1.0**（2026-11，灵波） | 记忆 + 图像 + 文本 → 目标、位姿、路线 | 建记忆要米制位姿和深度 | 4B，16.1 GB | Thor 378–629 ms/次 | Apache-2.0 | 官方视频里的轮式人形，无 G1 |
| **LightNav-0**（2026-08，Light Origins） | 前视 RGB 历史 + 文本 → 10 个机体系路点 + 指点 | 都不要；执行端用里程计对齐 | 4B，9.7 GB | 桌面 GPU 60–150 ms；**Thor FP8 178 ms，整环 4.5–4.8 Hz** | **代码、权重 Apache-2.0**；SR 68.5 | 自研人形 LightBot-0、LimX 人形（官方文档自述），只有定性结果；无 G1 |
| LightNav-0.5（2026-12） | 10 Hz RGB（针孔、鱼眼、全景、多目）+ 文本或坐标 → 同上 | 坐标目标要里程计 | 4B，9.1 GB | 未找到 Thor 数字 | 自定义许可：研究免费，超过 50 台或 10 万美元收入要另签；SR 76.0 | 只有 MuJoCo 里的 G1 演示 |
| **DualVLN / InternVLA-N1**（2025-12，上海 AI Lab） | RGB + 文本 → 像素目标 + 轨迹 | 要里程计，MPC 跟踪 | 7B，16.8 GB | 慢系统 2 Hz、快系统 30 Hz；远程 RTX 4090，20 GB | 代码 MIT；权重 CC BY-NC-SA 4.0 | **Unitree G1** |
| NavFoM（2025-09） | 1–4 路 RGB + 文本 → 8 个航点 | 不要地图 | 7B | 远程 RTX 4090/5090，≤0.5 s | 没找到代码和权重 | **Unitree G1**、Galbot G1 |
| ASENA-VLN（2026-12，NVIDIA） | RGB 历史 + 文本 → ≤8 个路点 + 停止 | 不要 | 4B，9.7 GB | G1 上的 Thor：FP8 877 ms | 权重仅限非商用研究；SR 69.0（100 回合） | **Unitree G1**（可选工具） |
| Alpamayo 2 Edge for Robotics（2026-12，NVIDIA） | 当前帧 + ≤7 帧历史 + 文本 → 8 个路点 | 室内模式不要 | 2.6B，5.3 GB | 只在 H100 上验证 | 代码 Apache-2.0，权重仅限非商用研究；SR 73.1 | 只有仿真 G1 |
| StreamVLN（2025-07） | RGB + 文本 → 4 个离散动作 | 深度和里程计只用于剪枝 | 7B，16.1 GB | 远程 RTX 4090 0.27 s + 通信 0.2–1.0 s | CC BY-NC-SA 4.0 | 无（Go2） |
| NaVILA（2024-12） | RGB + 文本 → “前进 75 cm”一类指令 | 不要地图；避障靠雷达步态策略 | 8B，17 GB | RTX 4090 约 1 帧/s | 代码 Apache-2.0；权重没有许可证标签 | Booster T1 |
| Uni-NaVid（2024-12） | RGB + 文本 → 4 个离散动作 | 明确不要里程计 | 7B，16.2 GB | 远程 A100 约 5 Hz | 代码 MIT；权重没有许可证标签 | 无（Go2） |
| OmniVLA / OmniVLA-edge（2025-09 / 2026-02） | RGB + 文本、图像或 2D 坐标 → 动作块 | 坐标目标要定位 | 7B 16 GB / **0.43 GB** | 大模型 3 Hz（RTX 4090）；edge 数字未核实 | **MIT** | 无 |
| ViNT / NoMaD（2023） | RGB 历史 + 目标图 → 路点 | 要先录图像拓扑图；NoMaD 可无目标漫游 | 31M / 19M | 默认 4 Hz；NoMaD 可在 Jetson Orin 上跑 | MIT | 无 |
| MBRA / LogoNav（2025-05） | RGB + 图像目标或 GPS 点 → 动作块 | 要 GPS 或跟踪相机 | 0.39 GB | 未核实 | MIT | 无 |
| CityWalker（2024-11） | RGB + 历史位置 + 子目标 → 航点 | 要 GPS，面向户外 | – | RTX 3060 笔记本 1.7 帧/s | Apache-2.0 | 无（Go1） |
| RANGER（2025-12） | 单目 RGB → 在线建图 + 前沿探索找物体 | 在线建图；尺度靠相机高度先验 | 多个现成模型 | 笔记本 RTX 4090 约 1 Hz | 没找到代码 | **Unitree G1**，没有真机成功率 |
| EgoNav（2026-04） | RGB-D + T265 位姿 → 5 s 轨迹分布 | 要位姿，没有语言目标 | – | Orin NX + Thor，约 2 Hz | 未核实 | **Unitree G1**，1137 m |
| Qwen-RobotNav（2026-06，阿里通义） | RGB + 文本 → 航点 | – | 4B | Thor FP8 204 ms | README 写明不放权重 | 无（Go2） |
| Robostral Navigate（2026-07） | 单目 RGB + 文本 → 目标点 + 10 Hz 扩散策略 | 不要 | 8B + 121M | – | 没找到权重 | 无（轮式） |
| ABot-N1（2026-07，阿里高德） | 三目 RGB → 航点 | 平台另有雷达和 RTK | 4B + 2B | AGX Orin 64 GB 10 Hz（缩小版） | 只放了评测代码 | 无（四足） |
| LoopVLN、ATHENA（2026-12，只读了摘要） | RGB + 文本 → 动作 | – | – | – | 未核实 | **Unitree G1**；LoopVLN 3 场景 30/30 |

另有几个带权重的仿真 VLN 模型没有真机证据，只作备查：JanusVLN（Apache-2.0）、OmniNav（Apache-2.0）、SimpleVLN（3B–9B，没有许可证标签）。

### 8.1 哪些适合 G1

- **首选试验对象：LightNav-0。** 许可证干净，Thor 上有实测，自带 ROS 2 栈（`robot_deploy/`），路点按采图时刻的 odom 对齐，写一个适配包就能接新机器人。没有 G1 真机数据，先在仿真里试。
- **有 G1 真机先例：DualVLN。** 但权重非商用，要远程 20 GB 显存。
- **机载轻量候选：OmniVLA-edge、NoMaD。** MIT，体积小；没有人形机器人证据，精度要自己测。
- **不适合**：依赖 GPS 的 MBRA 和 CityWalker；没有公开权重的 NavFoM、Qwen-RobotNav、Robostral、ABot-N1。

### 8.2 LightNav 接 G1 的两个陷阱

1. **速度超限。** 0.5 版随权重发布的动作统计是线速度 1.51–1.62 m/s、角速度 3.14 rad/s，`src/lightnav/embodiment.py:check_prior` 只接受上限在这个范围 ±5% 内的机体，约 1.43–1.70 m/s、2.98–3.30 rad/s。按 G1 填 0.6 m/s、0.35 rad/s 会被拒绝，只能用默认机体参数。【源码推算，没有运行】两版自带的 MPC 默认角速度上限也是 3.0 rad/s。所以只能把输出当**几何路径**，按 G1 限速重新配时，不能当速度指令。
2. **没有避障层。** 论文把反应式避障列为未来工作。输出必须经过会绕行的雷达规划器（见 1.3 第 1 条）。

## 9. 与“G1 + MID-360”最接近的系统

明细见 [R18][R19][R23][R25][R28][R32]。

| 系统 | 硬件 | 要预建地图吗 | 运动接口 | 许可证 | 可以借鉴 | 不能照抄 |
| --- | --- | --- | --- | --- | --- | --- |
| **ASENA**（NVIDIA，2609.39207） | G1 + **倒装 MID-360** + 桅杆全景相机 + Thor | 不要 | SONIC 全身控制 | 代码仓库没找到 | 速度 0.12–0.35 m/s，制动提前 0.60 s，速度指令 2.0 s 过期，心跳 3.0 s；里程计过期即拒绝指令 | 每个任务 10–20 分钟，动作要操作员批准；真机只有定性结果 |
| **SysNav**（CMU，2603.06914） | G1 + MID-360 + Theta Z1 全景 + 笔记本 RTX 4090 | 不要，TARE 探索 | WebRTC 模拟摇杆 | BSD-3，第三方含 GPL | VLM 只做房间级决策；G1 参数 0.75 m/s、40°/s、车体 0.5 m | **节点没有指令超时**（`unitree_control.py:121-160`）；m/s 直接当摇杆量用，节点里没有标定 |
| **HoloAgent-0**（地平线，2606.23565） | G1 + **倒装 MID-360** + 外接 ZED | **要** | `LocoClient.Move` | Apache-2.0，但依赖 GPL-2.0 的 FAST-LIVO2 | Nav2 参数：0.6 m/s、0.35 rad/s、半径 0.3 m；转向死区的补偿经验 | 速度走命名管道，没有时间戳和过期丢弃 |
| **X-Nav**（智元，2611.17598） | 双足人形 Lingxi X2 + 自带前视 RGB + 雷达 | 不要，但用现场的数字孪生微调过 | 自家步态控制器 | 报告没提代码和权重 | **分工与 1.2 的建议相同**：RGB 模型给像素目标，雷达测距，采图时刻锚定到里程计，避障层绕行 | 模型在机外 GPU；约 4 s 才取一帧；只验证了一条路线 |
| FSR-VLN（2509.13733） | G1 + D455 + MID-360 | **要**（场景图） | 未核实 | 未核实 | 快匹配 1.5 s、慢推理 5.5 s 的分工 | 不是无图导航 |
| AutoPath（2607.11739） | Go2 + MID-360 | 不要 | – | Apache-2.0，含权重 | 雷达局部规划，RTX 4060 笔记本 48 ms | 依赖 CUDA 和 Warp，没有导出 |

HoloAgent 的速度整形代码（`pubvel.cpp`）把小转速抬到 0.3 rad/s（原地）或 0.1 rad/s（行走），暗示 G1 高层步态有转向死区。【推断，待实机核实】

## 10. 流式三维重建与空间记忆

### 10.1 流式重建

明细见 [R22]。

**我查过的流式方法里，没有一个能直接接收雷达深度或外部位姿。** 能接收的 MapAnything 和 Depth Anything 3 不是流式的。对 G1 来说，位姿和尺度已经由雷达惯性里程计给出，这类模型的价值在稠密外观和语义，不在定位。

| 方法 | 流式 | 米制 | 速度与显存（硬件） | 外部深度 / 位姿 / 内参 | 回环 | 许可证 |
| --- | --- | --- | --- | --- | --- | --- |
| LingBot-Map 1.0 / 2.0 / Map2SLAM | 是 | 否 | 见 5.1 | 只收图像 | 只有 Map2SLAM 有 | 见 5.1 |
| ABot-Recon（2608.27529，高德） | 是 | 否 | 24.5 帧/s、**6.7 GB 恒定**（H100） | 只收图像 | 可选 | Apache-2.0 |
| CUT3R（2501.12387） | 是 | 声称米制（学出来的） | 29.6 帧/s、3.2 GB（H100，高德测） | 可用相机射线查询，不收深度 | 无 | 未核实 |
| TTT3R（2509.26645） | 是 | 随 CUT3R | 20 帧/s、6 GB；H100 上 25.5 帧/s、4.7 GB（高德测） | 同 CUT3R | 无 | 未核实 |
| Point3R（2507.02863） | 是 | 声称米制 | 0.20 s/帧、5.5 GB | 只收图像 | 无 | 未核实 |
| LONG3R（2507.18255） | 是 | 声称米制 | 21.4 帧/s（论文提到 RTX 3090） | 只收图像 | 无 | 未核实 |
| Stream3R（2508.10893） | 是 | 声称可输出米制 | 12.8 帧/s、5.3 GB（窗口版，H100，高德测） | 只收图像 | 无 | 自定义 |
| StreamVGGT（2507.11539） | 是，缓存无限增长 | 否 | 超过 150 帧显存溢出（TTT3R 论文测） | 只收图像 | 无 | CC BY-NC 4.0 |
| InfiniteVGGT（2601.02281） | 是 | 否 | 7.3 帧/s、16.0 GB（H100，高德测） | 只收图像 | 无 | 未核实 |
| LoGeR（2603.03269） | 分块 | 未核实 | 9.3–12.1 帧/s、18–27 GB（A100） | 只收图像 | 无 | 未核实 |
| MASt3R-SLAM（2412.12392） | 是 | 否（Sim(3)） | 15 帧/s（RTX 4090） | 可用已知内参 | **有** | 未核实 |
| VGGT-SLAM / 2.0（2505.12549 / 2601.19887） | 子图式 | 否 | 6.9 / 8.4 帧/s（RTX 3090）；**2.0 在 Thor 上 3.5 帧/s** | 只收图像 | **有** | 未核实 |
| **VIStream**（2612.04142，2026-12-02） | 是 | **是，靠 IMU** | **Thor：模型 3.2 Hz，优化 9.9 Hz，跟踪 30 Hz** | 融合 IMU | 未核实 | 代码未放出 |
| Depth Anything 3（2511.10647） | 否 | 米制版是 | 参数 22M 到 1.13B | 可选位姿 | – | Small、Base、Metric 为 Apache-2.0；Large、Giant 非商用 |
| MapAnything（2509.13414） | 否 | **是** | 4.9 GB 权重 | **深度、位姿、内参都可选输入** | – | 有 Apache-2.0 版 |

H100 上的横向数字来自 ABot-Recon 论文表 6，同表 LingBot-Map 1.0 为 19.7 帧/s、18.9 GB。那是竞争对手测的，只供参考。

### 10.2 空间记忆

| 工作 | 记忆形式 | 位姿与深度 | 真机 | 备注 |
| --- | --- | --- | --- | --- |
| LingBot-Navi（2611.35914） | 三维视觉 token 点云，分块 | 要米制 | 无（论文） | 可跨任务复用 |
| SuperNav-1.5（2611.29912） | 占据图 + 记忆节点 | 深度或雷达 + 里程计 | Go2 | 可做智能体引导的重定位 |
| SysNav（2603.06914） | 房间、物体场景图 | 雷达 | G1、Go2、轮式 | VLM 只做房间级决策 |
| LoopNav（2612.28129） | 未细读 | D435i | Go2，75 次成功 63 次 | – |
| DejaVenu（2612.06469） | 无米制的位置单元 | 只要 RGB | Go2，远程 GPU | – |
| MG-Nav（2511.22609） | 稀疏图 + VGGT 适配器 | RGB | 未核实 | – |
| CoReMem、MaRSNav、GSMem | BEV / 几何编码器 + VLM / 3DGS | 多为 RGB-D | 未核实 | 2612.01187、2611.38940、2603.19137 |

除前三行外只读了摘要。综述见 2604.16482。

## 11. 对创新点的影响

**已经被占的说法**，写论文时不能再当贡献：

- “首次把无先验地图语义导航放到 G1 + 倒装 MID-360 上”：ASENA、SysNav。
- “用惯性约束抑制流式重建的尺度漂移”：VIStream，还能换成 LingBot-Map 做后端。
- “RGB 模型给目标、雷达测距、里程计锚定、经典避障兜底”的分工：智元 X-Nav。
- “推理延迟补偿”的基本做法已经是行业惯例：按采图时刻锚定到里程计（LightNav、智元 X-Nav 报告），跳过推理期间已经走过的一段（EgoNav、LHNav），把旧帧和新帧一起喂给快系统（Robostral），每个慢系统输出只用一次（DualVLN 在 Thor 上观测年龄 P95 从 2.91 s 降到 0.99 s）。要写成论文，得有误差界或有效性判据这类新东西。

**仍有空间，但要继续查新**（见同目录 `novelty-search.md`）：

- 用**雷达**而不是 IMU 约束流式重建。两篇 LingBot-Map 论文都把 LiDAR/IMU 或测距列为未来工作。
- 双足步态引起的相机俯仰和曝光变化，对语义记忆和 RGB 导航模型的影响。现有评测只比较了静态安装角。
- 模型路点被安全层拦下后，如何把“被拦”的信息反馈给模型。2612.31680 指出了问题，没有给出解法。

## 12. 没查到、没做成、待实机核实

**没查到**

- LingBot-Navi 官方视频里机器人的传感器、算力、位姿来源和成功率。
- Map 2.0 公开权重自己的精度；GCR 权重的发布计划。
- LingBot-Depth 2.0、LingBot-VA 2.0 的权重；LingBot-Depth 的官方速度。
- 任何灵波模型或 LightNav 在 Orin NX 16 GB 上的数据。
- ASENA 的代码仓库链接；RANGER、NavFoM 的代码。

**没做成**

- 官方仓库的 GitHub Issues：`gh api repos/Robbyant/*/issues` 对 8 个仓库都返回“本会话没有该仓库权限”，没有绕过。改用网页和 HF 检索，没有发现 G1 部署报告。
- 想用脚本确认 LightNav-0.5 是否拒绝 G1 限速，执行被权限系统拦下，没有重试。8.2 的结论来自读源码后手算。
- LightNav 的 MuJoCo 演示（含 G1）声称能在 CPU 上跑仿真部分，没有运行。

**待实机核实**

- 前视相机选型、安装高度、俯角和视场，以及与模型训练配置的差距。
- G1 高层步态的转向死区和最小有效速度。
- LingBot-Depth 补全版在倒装 MID-360 深度上的误差，尤其是玻璃和高处。
- G1 能否长期背负并供电 Jetson Thor。

## 附录 A. 证据条目

编号是调查时的先后顺序，这里按主题重排。正文没有写全的行号、原文和数字在这里查。R5（Navi 成绩表）已并入 4.2。

### A.1 灵波官方产品

#### R1. LingBot-Navi 论文（arXiv 2611.35914 v1，2026-11-26，cs.RO）关键事实 — 论文声称

- 系统有两个 regime（摘要、§1、§3.3、图 4）：(1) 没有记忆时由**占据栅格引导的自主初始探索**（非学习：用 metric depth + camera pose 更新 2D grid，按“每动作预计揭示的未知面积”选 frontier viewpoint）；(2) 有记忆后由 Scene-aware Navigation Transformer 做检索/定位/路线。检索无匹配时 VLM 预测下一个 frontier（goal-directed exploration）。
- 初始探索在基准中由 simulator depth+pose 建栅格，并由 reference pathfinder（Habitat NavMesh / 参考占据图）带路（§4.2、附录 B.1）。
- 用 LingBot-Map 时“images supply local geometry, simulator odometry supplies metric scale”（§4.2），即**单目重建的米制尺度来自里程计**。
- §3.2 原文：“A simultaneous localization and mapping (SLAM) system could also supply locally consistent surface positions. Registering those positions across the scene would yield a spatial memory in a single coordinate frame.” → 官方论文明确允许 SLAM 几何替换 LingBot-Map。
- §4.2 原文：“On hardware, a color-and-depth (RGB-D) camera or calibrated stereo pair could supply metric depth, with onboard odometry for mapping” —— 只是“could”，全文没有实体机器人实验。
- 基准机器人（附录 B.1）：半径 0.17 m、身高 1.41 m、相机高 1.25 m（虚拟体）。
- Jetson Thor T5000（128 GB，MAXN，TensorRT BF16）：3 块 18,846 点一次性编码 3.002 s；单次请求 378–629 ms；峰值显存 18.07–18.16 GiB；另有原生算子的 BF16 版 466.42 ms（路点平均差 3.42 cm），在它上面改 FP8 得 361.23 ms（10.86 cm）、14.28 GiB；局部规划器单步 94.98 ms（BF16）/ 66.62 ms（FP8）、0.93/0.66 GiB（表 8、9）。

#### R2. LingBot-Navi 的真机证据 — 官方视频逐帧查看（来源 https://technology.robbyant.com/lingbot-navi 首屏视频，160 s）

- 论文正文没有任何实体机器人实验或数字；但官方项目页首屏视频**有真机**：Robbyant 品牌的**轮式底盘人形上身**机器人，在蚂蚁集团大厅执行 4 个连续任务，画面角标 “1X Speed, Fully Autonomous Operation”（走廊一段为 3X）。字幕：“Active exploration in unseen environments with spatial memory building”“Spatial memory shared across tasks”“Memory-driven navigation over tedious exploration”“Real-time Local Planning”。
- 视频没有说明传感器、算力、位姿来源、频率、成功率；**不是双足，也不是 G1**。

#### R6. 真机视频补充 — 推断

- 官方视频约 113 s 处 “Obstacle Ahead → Rerouting” 的可视化是从**底盘前沿**发出的扇形波束；官方 R2 产品页写有 “omnidirectional steering wheels and integrated perception”。所以这段视频不能作为“纯 RGB 避障”的证据。

#### R3. HF 组织页全量清单（2026-12-23 用 HF API 拉取：35 个模型、10 个数据集、1 个 Space）

- 导航模型只有 1 个：`robbyant/lingbot-navi`（2026-11-26，Apache-2.0，navigation_transformer 16.13 GB + local_planner 34.3 MB）。
- `robbyant/lingbot-map` 的 `onnx` 标签只对应 `skyseg_batch.onnx`（176 MB，天空分割），不是重建模型。仓库里还有未写进 README 的 `lingbot-map-long.pt`（4.63 GB）。
- `robbyant/lingbot-map-v2-base-streaming`：CC BY-NC 4.0，4.63 GB。

#### R24. 其余产品线核实（arXiv abs 页 + HF/ModelScope API，2026-12-23）

- arXiv 对应关系已核实：Vision 2607.05247（2026-07-06，CC BY 4.0）、VLA 2.0 2607.06403（07-07，CC BY 4.0）、World 2.0 2607.07534（07-08）、Video 2607.07675（07-08）、VA 2.0 2607.08639（07-09，CC BY 4.0）、Touch 2611.12806（11-09，CC BY 4.0）。
- 仓库总大小：vla-v2-6b 28.2 GB、vla-4b 16.8 GB、va-base 24.4 GB、world-v2-14b-causal-fast 86 GB、world-base-cam 160 GB、video-moe-30b 130 GB、touch-small 0.17 GB。VLA 模型卡正文写 Apache-2.0（HF 没打标签）。**VA 2.0 只有论文和项目页，HF 与 ModelScope 都没有权重**。
- ModelScope 组织页 31 个 Robbyant 模型，与 HF 一致；导航仍只有 `Robbyant/lingbot-navi`（2026-11-25）；`Robbyant/lingbot-map-v2`（2026-11-26，更新 11-30）对应 HF 的 map-v2-base-streaming；同样没有 GCR 权重、没有 Depth 2.0、没有 VA 2.0。
- ViNT 31M 参数已核对（论文 §3）；NoMaD 19M。

#### R4. LingBot-Navi 源码核实（commit 3036732）— 源码确认

- **初始探索是非学习模块且绑定 Habitat**：`close_loop_test/common/policy/init_explore.py:1-7` 文档串写明 “Depth-based frontier exploration with Habitat waypoint execution”。`integrate_depth(depth, sensor_xyz, sensor_quat, feet_y, …)` 必须给米制深度、位姿和脚底高度；栅格 0.1 m、量程 4 m、障碍层 0.25–1.5 m；FREE 永远不能覆盖 OCCUPIED（动态物体会留下永久鬼影），<0.25 m 的障碍被忽略，没有负障碍处理。
- frontier 的可达路线由外部注入：`controller.py:866` `grid._external_route_planner = self._init_frontier_route` → `project_route()`；GOAT 用 Habitat **真值 NavMesh**（`goat/policy/habitat_follower.py:191` `uses_ground_truth_navmesh=True`），LingBot 基准用**参考占据图**（`lingbot/occ_follower.py`）。
- **公开的闭环评测代码根本不调用学习式局部规划器**：全仓库除 `lingbot_navi/local_planner/` 自身外，只有 `examples/demo.py:258-280` 引用 `LocalPlanner`；`goat/run.py` 写死 `uses_navmesh_execution=True`，`lingbot/run.py` 写死 `navigation_executor='raw_occ_supercover_v1'`。所以 README 的参考成绩（goat 68.26、lingbot-navi 48.75）是 *goal prediction* 模式，不是“模型自己走路”。
- `examples/demo.py`（Demo 5）执行局部规划时 `collision_model="none"`，位置按模型输出直接平移，没有碰撞检查。
- 局部规划器接口 `LocalPlanner.start(route_world)` → `session.step(image, position=, rotation_xyzw=)`：输入 1 张 RGB、米制 Z-up 世界位姿、世界系路线；**没有深度/雷达输入**；输出 10 个 ego 系路点 (10,3)、动作概率 (10,3)、到达概率 (10)。类文档串假设机体系 X 前、Y 左、Z 上，且图像采自机体原点（`checkpoint.py` 强制 `ego_in_recorded_position_m == (0,0,0)`）。
- 单目模式的米制尺度来自参考位姿：`common/map1/geometry.py:align_forward` 用“参考位姿位移总和 / 预测位移总和”求单一 `path_scale`；没有平移时抛 `Map1 metric scale is unobservable`。`common/map1/memory.py:observe` 注释 “Deliberately do not read simulator depth or the simulator FLU pose”，但仍读 `reference_camera`。
- 每个 LingBot-Map 记忆块上限 250 新帧，独立估计的块“never merge … into a preceding simulator/learned memory”（`map1/memory.py`）。
- 定位 TF 只接受水平相机：`localization_tf.py:_add_candidate`（`abs(R[2,0]) > sin(2°)` → `'tilted'`）与 `_update`（同一 2° 门限）。双足行走的俯仰摆动和低头相机会让定位观测被整批丢弃，必须先做重力对齐或改门限。
- TF 初始化至少需要 3 个相互间隔 ≥0.5 m 的站位、内点最大间距 ≥1.5 m（`fit_candidates`）。
- **公开代码只接了 Map 1.0**：配置只有 `"map1": true/false`；`requirements.txt` 钉在 lingbot-map V1 `b9dd1b1d…`；没有 Map 2.0 后端。论文里的 Map 2.0 数字目前不能直接用公开代码复现。
- TensorRT / ONNX / Jetson 导出代码：全仓库 grep 无结果，**未公开**。论文的 Jetson Thor 数字无法直接复现。

#### R7. Map2SLAM（arXiv 2611.11169，2026-11-08；仓库 robbyant-research/map2slam `0fa0ffb`）

- 独立项目，由 LingBot-Map 团队发布，官方 lingbot-map README 在 2026-11-27 的 News 里链接。建立在 **LingBot-Map V1** 上，不是 2.0，也不等于 GCR。
- 需要 1–2 张各 ≥24 GB 显存的 CUDA GPU；Sim(3) 位姿图（无米制尺度）；许可证为 Apache-2.0 + GPL-3.0-only + BSD + OFL + CC-BY-NC-SA 复合。

#### R10. Map2SLAM 补充（论文 2611.11169 flow；源码 0fa0ffb）

- ATE（m，Sim(3) 对齐，论文声称）：KITTI 7.56 / VBR 5.15 / Oxford 3.07；同表 LingBot-Map V1 流式为 26.30 / 26.71 / 8.14，ABot-Recon 13.56 / 9.97 / 5.36。对照未公开的 2.0-GCR（9.42 / 4.72 / 3.92，另一篇论文、协议不同，不能严格比较）：**目前能下载到的、长程精度最好的灵波纯视觉方案是 Map2SLAM，而不是 LingBot-Map 2.0 公开权重**。
- >28 FPS 的条件是 518×**154** 输入（KITTI 宽幅）+ RTX 5090D；README 要求每卡 ≥24 GB。
- 没有回环几何校验时 ATE 从 15.28 → 71.83 m；加校验后 7.53 m（论文 §4.2）→ 任何视觉回环都必须做几何校验，这条对我们的系统同样适用。
- 输入只有图像文件夹或视频文件（`src/map2slam/datasets/{folder,video}.py`），源码 grep 没有 live camera、IMU、LiDAR 或外部位姿接口；稠密优化只在序列结束后执行。

#### R8. LingBot-Map 2.0（arXiv 2611.36099 v1，2026-11-26；源码 27cf2bd；CC BY-NC 4.0）

- **“没有发布 GCR”的确切含义（源码 + README + HF 模型卡三方一致）**：论文分两阶段训练。阶段一“Geometric Streaming Base Model”（§4.1，全程因果注意力）；阶段二“Mixed-Mode Continuous Training”（§4.2，上 12 层混合因果/双向）。公开权重只有阶段一。HF 模型卡原文 “This checkpoint provides the pure causal streaming base model. It is not the mixed-mode Geometric Context Reconsolidation checkpoint.” `utils/checkpoint.py:35-41` 只接受 `training_mode="causal"`；全仓库 grep `reconsolid|bidirectional|revisable` 无命中；`aggregator/stream.py` 也没有论文所说的 `H_k` 归档。README 的 TODO 四项全打勾，没有“计划发布 GCR”的承诺。
- **README 首页的成绩不是公开权重的成绩**：`benchmark/README.md:10-14` 原文 “The released Geometric Streaming Base Model was trained exclusively in causal mode. The paper's **Ours (Online)** results use the jointly trained checkpoint in causal mode. … benchmark defaults to Uniform320 and the paper's main results use Uniform480.” 所以 17.56/17.01/6.17 m（KITTI/VBR/Oxford）来自未公开的联合训练权重 + 480 关键帧；公开权重自己的成绩**官方没有给**。
- **不要尝试在公开权重上自己打开双向注意力**：论文表 5，纯因果权重直接做 GCR，KITTI ATE 从 24.04 → 72.28 m；加长序列与相邻监督后仍从 16.42 → 63.62 m。只有混合模式训练后才有效（14.96 m）。
- 尺度：论文 §3.3 “reconstructs geometry up to an unknown scale”；README “Depth and translation have arbitrary scene scale”。
- 论文“Limitations”原文：“currently operates solely on uncalibrated monocular RGB streams … integrating multi-modal inputs such as **IMU or range measurements to anchor metric scale and motion priors**, and coupling the reconsolidated spatial context with downstream embodied navigation, are natural directions for future work.” 即官方自己承认没有接 IMU/测距。
- 源码接口（只有图像入口，**不能输入外部位姿/深度/内参**）：`GCRStream.create_stream()`（`models/gcr_stream.py:149`，非 CUDA 直接 RuntimeError）→ `Stream.online(frame, *, persistent=True)`（`aggregator/stream.py:59`）；前 7 帧返回 None，第 8 帧一次返回 8 帧。
- 输出（`utils/pose_enc.py:87-119`）：`poses_c2w [N,4,4]`（OpenCV x 右 y 下 z 前，世界系由前 8 帧初始化时确定（论文 §3））、`intrinsics [N,3,3]`（主点写死为图像中心）、`depth [N,H,W,1]`、`depth_conf [N,H,W]`、`pose_enc [N,9]`、`frame_indices`。
- 上限：`max_frames ≤ 1024` 个持久关键帧（`utils/checkpoint.py:68`），超过抛 “committed temporal capacity reached; start a new stream”（`aggregator/stream.py:63-64`）。新 stream 会重新定坐标系与尺度，**没有跨 stream 的重定位**。
- KV：前 8 帧 + 最近 64 关键帧保留全部 patch token，更早关键帧每帧只留 5 个 special token（`layers/flashinfer_cache.py:55-56, 94-98`）。
- 速度（论文图 5）：KITTI 07 全 1101 帧、单 GPU，在线 27.51 views/s；GCR 21.41 关键帧/s；合计 19.17 帧/s。论文正文没写 GPU 型号，新闻稿说是 RTX 5090。

#### R9. LingBot-Map V1（arXiv 2604.14141；源码 238d9d7；Apache-2.0）

- 接口只有图像：`GCTBase.forward(images, …)`（`models/gct_base.py:287`）；demo.py 的参数里没有位姿/深度/内参输入。没有逐帧推送的公开方法，`inference_streaming(images, …)` 吃整段张量（`models/gct_stream.py:372`），在线使用需自己照抄 phase-1/phase-2 两段循环（lingbot-navi 的 `map1/worker.py` 就是这么做的）。
- 位姿是 **C2W**（demo.py:279 “Decode C2W poses, invert to W2C extrinsics for visualization”），与部分旧文档说的 W2C 相反。
- 关键帧：固定间隔 `keyframe_interval`；窗口版另有基于光流幅度的 `flow_threshold` + `max_non_keyframe_gap`（`models/gct_stream_window_v2.py:92-175, 640-662`）。
- 超长序列：`windowed` 模式每窗清空 KV，再用重叠帧的“深度比值中位数 + 单个锚定帧位姿”做 Sim(3) 拼接（`gct_stream_window_v2.py:799-900`），论文 §7 承认会按窗口数累积漂移；没有回环检测。
- 速度/显存（论文声称，518×378）：窗口 64、FlashInfer：**H800 20.29 FPS、13.28 GB；RTX 4090 12 FPS**；窗口 16：H800 26 / 4090 19 FPS，但 Oxford ATE 从 5.4 升到 11.9 m（表 8、9）。即“~20 FPS”是数据中心卡 H800 的数字。
- KV 显存（按公开分配代码计算，`layers/flashinfer_cache.py:129-138` 与 `aggregator/stream.py:226`）：V1 518×378/窗口 64 = 10.15 GiB，窗口 16 = 5.76 GiB；V2 512×288/窗口 64 = 4.32 GiB，窗口 16 = 1.79 GiB。不含权重（4.6 GB FP32，约 2.3 GB BF16）与激活。
- 论文 Future Directions：“supporting distortion-aware camera models, extending LingBot-Map to **dynamic scenes with moving objects**, integrating multi-modal inputs such as **LiDAR or IMU** data …” → 官方承认畸变相机、动态物体、LiDAR/IMU 都还没有支持。

#### R12. LingBot-Depth 对 MID-360 + RGB 的相关性（HF 模型卡，Apache-2.0）

- 输入 RGB + 残缺/稀疏的**米制**深度（+ 内参），输出稠密米制深度，“Metric-Scale Preservation”。
- 有专门的稀疏补全权重 `robbyant/lingbot-depth-postrain-dc-vitl14`：“Recovering dense depth from SfM/SLAM sparse points；Handling extremely sparse inputs (<5% valid pixels)”。这是灵波产品线里**唯一能把外部（雷达）米制深度当输入**的几何模型。
- LingBot-Depth 2.0（2026-07-07 发布新闻）：只公开了作为编码器的 LingBot-Vision，HF/官网均**未找到** 2.0 权重。

#### R13. HF 上 `onnx` 标签的真相 — 实验确认

- 下载官方 `robbyant/lingbot-map/skyseg_batch.onnx`（175,997,119 字节）用 onnxruntime 1.32.0 打开：输入 `['batch',3,320,320] float`，7 个输出均为 `['batch',1,320,320]` → 是 U²-Net 式**天空分割**网络，与重建无关。三个官方仓库里都没有 `torch.onnx` / `onnx.export` / TensorRT 导出代码（grep 确认）。
- 本机 4 核 CPU 单帧中位 3874 ms（当时系统 load average 13.5，与其他任务抢占，只能当上限看）。第三方在 RTX 4090 上报 16–28 ms/帧。
- 第三方对 LingBot-Map 2.0 公开权重的实测（`Asher-1/lingbot-map-gguf` 模型卡，RTX 4090，64 帧，自述）：官方 PyTorch eager 56.6 ms、`torch.compile` 42.3 ms/帧（约 24 FPS），显存峰值 13.7/12.4 GB；GGUF q8_0-f16h 51.8 ms、11.3 GB。→ 即使 4090 也只有约 24 FPS，且要 11–14 GB 显存。

#### R11. 第三方轻量化移植（HF API 检索 2026-12-23；都不是官方，未复验）

- LingBot-Map V1/V2 GGUF：`Asher-1/lingbot-map-gguf`（代码 github.com/Asher-1/lingbot-map-ggml），V1 q8 1264 MB / f16 2316 MB，另有 `lingbot-map2-base-streaming-{bf16 2814,q8_0 1966}` MB；自述只验证了 CUDA 与 Vulkan 后端。
- W4A4 量化：`shuinb/Quantized-LingBot-Map`（1.91 GB；TUM xyz ATE 3.31→3.39 cm，平移 RPE 0.83→1.56 cm，自述）。
- Apple MLX：`uqer1244/mlx_lingbot-map`（fp16 2.3 GB、int8 1.33 GB）；TorchScript Mobile：`DanyCZ22/lingbot-map-mobile`（378×518，1267 MB，无模型卡）。
- LingBot-Navi 没有任何第三方量化/移植（HF 搜索只返回官方 1 个仓库）。
- LingBot-Depth：`WT-MM/lingbot-depth-mlx` 含 720p ONNX（1457 MB）；`nymph-ai/lingbot-depth` 含 ONNX 与 RTX 3090/A5000 的 FP16 TensorRT engine（约 651 MB）；`ruisv/bcdl-lingbot-depth` 在 D-Robotics RDK S100P 上 480×640 实测 1453 ms/帧（自述），并指出 int8 PTQ 会让深度动态范围塌缩。

### A.2 灵波参与、但不叫 LingBot 的论文

#### R17. LHNav：灵波参与、在 Unitree G1 真机上跑过的 RGB 导航论文（不叫 LingBot）

- **LHNav**（arXiv 2611.12136，2026-11-09，浙大 + **Robbyant** + 港大；项目负责人 Zehong Shen、通讯作者 Yujun Shen 均为 Robbyant；项目页 https://robbyant-research.github.io/LHNav/ ，页面写 “HF coming soon”，Code 链到 github.com/robbyant-research/LHNav）。
- 真机：**Unitree G1**，头顶 3D 打印支架装 Orbbec Gemini 335L，**只用前视 RGB**；三层异步：Brain（GPT-6 或 Qwen3.8-27B 规划 + 独立 Qwen VLM 到达判定 ≤1 Hz）→ Cerebellum（GR00T N1.7 微调 VLA，约 **8 Hz**，输出 40 步 SONIC 运动 token + 40 个辅助航点 (x,y,sin,cos,arrival)）→ Brainstem（冻结 SONIC 解码器 50 Hz → PD 关节目标）。延迟补偿：“Returned chunks skip the prefix corresponding to steps executed during inference”。
- 真机结果（Table III）：家居 5 目标各 5 次 100%；改布局 3 目标 × 3 布局 93.3–100%；一条三目的地长程任务 4/5。**前提：“After scene-specific single-goal training with our data engine”——先对该场景重建 3DGS+网格并专门训练**，并需要目标参考图目录。→ 不是陌生环境无先验地图导航。
- 直接输出全身运动 token、绕过 Unitree LocoClient 高层接口；论文未写板载/外部算力。

#### R18. 灵波参与、但不叫 LingBot 的其他导航论文（arXiv 作者单位核实）

- **LHNav 代码仓库核实**：`git clone https://github.com/robbyant-research/lhnav`（`99a690d`，2026-11-11，114 个文件，290 MB）里**只有项目网页和视频**，没有代码、权重、LICENSE；网页写 HF “coming soon”。→ 目前不可用。
- **GA-VLN**（2605.22036，2026-05-21，中科院计算所 + Robbyant）：LLaVA-Video-7B + RGB-D 投影 BEV token + VGGT 特征；真机 Hello Robot Stretch 3（轮式），Wi-Fi 传到工作站；作者承认“without auxiliary obstacle avoidance … paths dangerously close to obstacles”。代码 github.com/jahhaoyang/GA-VLN。
- **AutoPath**（2607.11739，RA-L，2026-05 录用；浙大 + **Ant Group** 的 Yujun Shen）：2D 激光点云 → SDF → 目标对齐的随机局部路径先验 + 轨迹优化；真机 TurtleBot4 与 **Unitree Go2 + Livox MID-360**；笔记本 RTX 4060 约 20 Hz，整条局部规划 48.25 ms（其中 SDF 23.37 ms、网络推理 3.42 ms）。代码 github.com/AwsSleepy/AutoPath。→ 与本项目传感器最接近的蚂蚁系局部规划工作，但输入是雷达而非 RGB。
- **AutoPath 仓库核实**（`/home/user/ref/awssleepy/autopath` `a775d18`，2026-11-28）：Apache-2.0，**附带训练好的 `data/checkpoints/autopath.pt`**；要求 CUDA 12.8 + PyTorch 2.8（NVIDIA Warp），无 ONNX 导出。

### A.3 其他 RGB 导航模型

#### R14. 其他 RGB 导航基础模型：论文正文核实（arXiv PDF，2026-12-23）

- **DualVLN / InternVLA-N1**（2512.08186）：S2 = QwenVL-2.5 7B（2 Hz）给像素目标+latent，S1 = 小 DiT（30 Hz）出轨迹；真机 Turtlebot4 / Go2 / **Unitree G1**，RealSense D455 下倾 15°，**远程 RTX 4090、20 GB 显存**；输出“transformed into world coordinates via odometry and tracked with an MPC controller”；S2 轨迹 token 1.1→0.7 s（KV cache 复用），S1 32 条轨迹 0.03 s（TensorRT）。HF 权重 CC BY-NC-SA 4.0。
- **DualVLN on Jetson Thor**（neurips.cc/virtual/2026/170076，H1 仅物理仿真）：TensorRT+NVFP4 规划中位延迟降 6.8 倍；移植后 SR 0.556→0.458（12 条路径，作者声明不能只归因于量化）；**S1 每个输出只用 1 次而非最多 4 次，观测年龄 P95 2.91→0.99 s**。
- **NavFoM**（2509.12129）：Qwen2-7B，1–4 路 RGB，输出 8 个航点；真机含 **Unitree G1（D455 单目）**、Go2、Galbot G1、无人机；远程 RTX 4090/5090，≤0.5 s/次；执行交给各机器人自带 local planner（可含 LiDAR）。
- **NaVILA**（2412.04453）：8B VLA，RTX 4090 约 1 FPS（AWQ 量化另表），输出中层语言动作（“前进 75 cm”）；真机 Go2 与 **Booster T1（人形）**；避障靠 LiDAR 高程图 RL 步态策略。
- **Uni-NaVid**（2412.06224）：Vicuna-7B，纯 RGB、“does not rely on any odometry”，一次出 4 个离散动作，远程 A100 约 0.2 s（5 Hz）；真机仅 Go2，LiDAR 仅用于机器狗自带底层控制 API。
- **StreamVLN**（2507.05240）：LLaVA-Video 7B（Qwen2-7B），4 动作 0.27 s（远程 RTX 4090）+ 通信 0.2 s 室内 / 1.0 s 室外；真机 Go2；深度/里程计只用于训练无关的体素剪枝。
- **ViNT**（2306.14846）：31M 量级小模型，4 Hz，需要拓扑图/子目标图像；真机 LoCoBot、Go1、Jackal。**NoMaD**（2310.07896）：可直接跑在 Jetson Orin 级。
- **OmniVLA**（2509.19480）：OpenVLA 7B，语言/图像/2D 位姿目标，RTX 4090，3 Hz；另有 edge 小版本；FrodoBots、VizBot、Go1。
- **MBRA/LogoNav**（2505.05592）：图像目标或 GPS 航点；部署时需要 GPS（室外）或跟踪相机（室内）位姿。
- **CityWalker**（2411.17820）：RGB + GPS 位置历史 + 子目标，户外；RTX 3060 笔记本 1.7 FPS（可优化到约 20 FPS，见附录）。

#### R16. 源码仓库核实（/home/user/ref/…）

- InternNav `7a5c624`（2026-03-10）：代码 MIT，数据/权重 CC BY-NC-SA 4.0；README News 2025/09 “Real-world deployment code of InternVLA-N1 released”（`scripts/realworld/`，Go2 支架）；README:228 收录社区“G1 Series Deployment Tutorial (Wuhan University)”。
- visualnav-transformer `dca7981`（GNM/ViNT/NoMaD）：MIT；`deployment/config/robot.yaml`：4 Hz，max_v 0.2 m/s，max_w 0.4 rad/s，需先录 topomap（探索模式 `explore.py` 除外）。
- OmniVLA `5182600`：MIT；权重 HF `NHirose/omnivla-original` / `omnivla-edge`。

#### R19. 容易被当成“蚂蚁 RGB 无图导航”的阿里系/其他工作

- **ABot-N1**（2607.10383，**阿里高德 AMAP CV Lab**，不是蚂蚁灵波）：三目 RGB，慢系统 Qwen-3.5-4B（CoT + 像素目标），快系统 Qwen-3.5-2B → 航点；真机为高德自研四足 TuTu（LiDAR + RTK + 三目），**板载 Jetson AGX Orin 64 GB 闭环 10 Hz**（部署版慢系统换成 Qwen-3.5-2B、快系统换成 306 M DiT）。
- **X-Nav Technical Report**（2611.17598，**AGIBOT 智元**，2026-11-12；与 2025 年同名 RA-L 论文 2507.14731 不是一回事）：双足人形 Lingxi X2，MELIOR 只吃机器人自带 RGB；**LiDAR 给像素目标测距、目标在采集时刻锚定到里程计坐标系**，LiDAR 避障；离板 GPU；约百米室内到室外任务。
- **X-Nav 的接口细节**（正文图 9、§5、§6）：MELIOR-N 输出像素目标（带距离、方位、终点朝向）、极坐标目标、原地转或停止；雷达给像素测距，目标锚定到里程计，避障层绕开静态和动态障碍，下一帧约 4 s 后才取。末段接近由开放词汇检测 + SAM3 + 雷达掩码点完成。不用现场地图，但用 2,500 条数字孪生轨迹做过现场微调；局限是一条路线、一个楼层。

#### R20. 2026 年新的 RGB 导航基础模型（arXiv 摘要与正文）

- **Robostral Navigate**（2607.20785，2026-07-22）：8B，**只吃单目 RGB 流**，在当前图像里点出下一个目标位置；声称无需深度、多相机或先验地图；轮式/足式/空中机器人。HF 未找到权重。
- **Qwen-RobotNav**（2606.18112，2026-06-16，阿里通义）；**OmniNav**（2509.25687，最高 5 Hz）；**JanusVLN**（Apache-2.0，双隐式记忆 = Qwen2.5-VL + VGGT）；**SimpleVLN**（2610.23203，2026-10，HF 有 3B–9B 权重但无许可证标签）。
- **Qwen-RobotNav**（2606.18112，正文 §5.1）：4B 版 FP8 + TensorRT 在 **Jetson Thor 板载 204 ms（4.9 Hz）**，远程服务器含网络 196 ms（5.1 Hz）；真机 **Unitree Go2 自带相机**；作者结论“remote faster on average, on-device more stable”。README:23 写明没有放权重的计划（见 R21）。
- **Robostral Navigate**（正文 §2.2/2.4）：VLM 出像素/位移航点 + 121 M 扩散策略 10 Hz（输入含“VLM 用的旧帧”和“当前帧”两张图来补偿 VLM 延迟）+ 100 Hz 跟踪控制器；真机只有轮式 Galaxea R1 与 Hiwonder JetAuto；未找到开放权重。
- **SysNav**（2603.06914，CMU，https://cmuvln.github.io/）：**与本项目硬件几乎一致的系统：Unitree G1 + Livox MID-360 + Ricoh Theta Z1 全景 RGB，笔记本 RTX 4090**；三层：场景图+VLM 语义（VLM 只做“房间级”决策）→ 层次化探索规划 → 底层控制；轮式/Go2/G1 共 190 次真机实验；代码 github.com/zwandering/SysNav（许可证见 R21）。

#### R21. 仓库与权重开放情况核实（git clone）

- **SysNav** `0fa15cc`（2026-06-12）：**BSD-3**（第三方包含 GPLv3 等），2026-04 放出代码，**有 `unitree_g1` 分支**；ROS 2 Jazzy / Ubuntu 24.04；自带 `arise_slam_mid360` + GTSAM + Livox 驱动；YOLO-E/YOLO-World + SAM2；VLM 走 API（Gemini 或 Qwen，README:283-293）；G1 “controlled via WebRTC”（README:149）。真机 190 次里 G1 只有 14 次**定性**实验；定量 112 次全部在轮式平台（SR 易/中/难 100/97.5/98.3%），**不能当作 G1 成功率引用**。底层用宇树自带步态。
- **Qwen-RobotNav** `f74cf1f`：README:23 “There is currently no plan to release the model weights”。→ 不可用。
- **ABot-N1**（amap-cvlab/ABot-Navigation `2a0aefb`）：只放了基准与评测代码（Apache-2.0），没有模型权重。

#### R26. LightNav-0 / 0.5（Light Origins，非蚂蚁）— 字面意义上最符合“单目 RGB、无先验地图、自然语言导航”的开放权重模型 — 源码 + 模型卡

- **LightNav-0**（arXiv 2608.30935；HF `LightOriginsHQ/LightNav-0` 2026-08-28，**Apache-2.0**，Qwen3-VL-4B，9.7 GB BF16；代码 github.com/lightrobo/LightNav-0 `3015508`，Apache-2.0）。输入：前视 RGB 历史（模型内 256×448，4 fps）+ 一句话；输出：双通道指点（去哪里 / 目标物在哪）+ 10 个机体系路点 `[forward_m, lateral_m, yaw_rad]`。推理时**不要深度、里程计或地图**；执行端用里程计对齐。
- 频率（官方文档）：单块桌面 GPU 约 60–150 ms/步（docs/DEPLOYMENT.md:150）；**Jetson AGX Thor：bf16 268 ms、LLM-only FP8 178 ms，整环 4.5–4.8 Hz，“while driving LimX humanoids in daily testing”**（docs/JETSON_THOR.md:5-7,43-44）。整模型 FP8 会破坏感知（348 步回放 91 次可见性翻转）。论文说 RTX 4090 每 token 约 4 ms。
- 真机：论文图 14 人形（自研 LightBot-0）、Go2、无人机、轮足 TRON 1，零样本，**定性结果**；没有 G1 真机。
- `robot_deploy/`（ROS 2 Humble）：相机 → WebSocket → CasADi MPC（10 Hz，路点按**采图时刻的 odom** 对齐）→ 适配器；Go2 与 TRON1 适配器，自带“写一个适配包即可接新机器人”的接口。`mujoco_demo/` 可在 CPU 上跑仿真。
- **LightNav-0.5**（HF 2026-12-02，Qwen3.5-4B，9.1 GB，自定义许可证：研究免费，商用超过 50 台或累计 10 万美元需另签；代码 `676d5f2`）：10 Hz 输入，支持 pinhole/fisheye/panorama/multiview，支持 PointNav（“Go to the point [x, y, z].”，每次用采图时刻里程计换算）；自报 R2R-CE 76.0 / OVON val-unseen 53.8（pinhole）。`mujoco_demo` 含 **Unitree G1（29 DoF，RL 步态 ONNX，相机装在 torso_link 上方 0.40 m）**，仅仿真。
- **G1 适配陷阱（读源码与清单推算，未运行）**：`src/lightnav/embodiment.py:check_prior` 要求速度上限落在训练分位区间 ±5%。随权重发布的 `action_tokenizer/vlnce/manifest.json` 为 v 1.51–1.621 m/s、w 3.142 rad/s，所以可接受范围约 1.43–1.70 m/s、2.98–3.30 rad/s；G1 的 0.6 m/s、0.35 rad/s 会被拒绝。只能用默认机体参数，把输出当**几何路径**再按 G1 限速重新配时，不能当速度指令。
- 移植：GGUF（Q4_K_M 2.73 GB）；爱芯 AX8860 NPU 0.69–1.52 s/步（第三方模型卡自述）。

#### R31. NVIDIA Alpamayo 2 Edge for Robotics（HF 2026-11-30）— 模型卡

- 2.6B（主干 2.44B + 0.2B 流匹配动作头），5.29 GB BF16；前视 RGB（当前帧 + 最多 7 帧历史，**每走 0.25 m 或转 15° 取一帧**，不是按时间）+ 指令 → `[8,3]` 机体系路点；`indoor` 不需要位姿。代码 Apache-2.0，**权重仅限非商用学术研究**。
- 自报 SR：R2R-CE 73.08、RxR-CE 76.48、OVON val-unseen 63.27、INSIGHT-Bench 56.79（均为仿真）。附 Unitree G1 微调示例：无碰撞成功率 11.94% → 40.08%（仿真，见 2612.31680 引用）。只在 H100 上验证，官方安装不覆盖 aarch64。
- 相机敏感性来自 2612.31680 表 7：G1 默认头相机 8.3%，D455 俯 24.5° 也是 8.3%，换成训练配置（高 0.88 m、FOV 120°、方形画幅）43.3%。
- 该文给出的“急停罩失效”三条原因：策略收不到被拦截的反馈、画面不变就一直预测撞上去；急刹让双足失稳；2D 雷达只看一个高度。

#### R32. 其余核实过、正文没有展开的事实

- **TANGO**（2609.09158）：G1，D455 朝前、D435i 朝下；大模型在 RTX PRO 6000 服务器，SONIC 跟踪器在板载 Orin NX；单次约 0.5 s。【论文】
- **FSR-VLN**（2509.13733 v3）：G1 + D455 + MID-360，位姿来自 FAST-LIVO2；真机 87 条指令；快匹配 1.5 s，慢推理（GPT-4o）5.5 s；需要预先建好的场景图。【论文】
- **InternNav 真机客户端**（`/home/user/ref/internrobotics/internnav` `7a5c624`，`scripts/realworld/`）：订阅 `/camera/camera/color/image_raw`、`/odom_bridge`，发布 `/cmd_vel_bridge`；MPC 期望 0.3 m/s，上限 0.4 m/s、0.4 rad/s（`controllers.py:15`）；服务端写死了指令和单位相机位姿，不能直接用。【源码】
- **HumanoidVLN**（2608.12860）：Isaac Sim 里的 G1/H1 基准，最好的平均成功率 43.55%（JanusVLN）。**LiveVLN**（2604.19536）：重叠推理与执行，等待时间最多减少 77.7%。【论文摘要】
- **HoloNav-0**（HoloAgent-1 的导航部分）：全景 RGB-D、无先验地图主动探索，仓库说 2027 年 1 月放出。与 HarnessNav-0（2612.01281）不是一回事。
- **灵波非导航产品**：World 1.0 示例命令用 8 张 GPU；World 2.0 有 14B 和 1.3B；VLA 2.0 为 6B，可控双臂到含移动底盘的全身；Touch 输入 `[B,T,5,M,3]` 触觉张量。第三方 DuoRT 把 VLA 2.0 跑到 75 ms、约 10 GB（HF vla-v2-6b 讨论 #3，自述）。
- **主要网页**：官网 https://technology.robbyant.com/lingbot-navi 、https://technology.robbyant.com/lingbot-map-v2 ；报道 https://tech.ifeng.com/c/8yOWLKtS27Y 、https://www.pingwest.com/a/319952 、https://hub.baai.ac.cn/view/60128 、https://ai-bot.cn/lingbot-map-2-0/ 、https://pandaily.com/robbyant-lingbot-map-2-lingbot-navi （写明完整 GCR 权重未放出）；Depth 2.0 公告 https://www.roboticstomorrow.com/news/2026/07/07/robbyant-unveils-lingbot-depth-20-and-lingbot-vision-to-redefine-robotic-spatial-perception/26812/

### A.4 G1 上的系统与独立评测

#### R15. 已在 Unitree G1 上真机跑过的 RGB(-D) 导航工作（论文正文核实）

- **RANGER**（2512.24212 v3，2026-04-01）：G1 + D455（只用 RGB，1.29 m，自制 2-DoF 头）；MASt3R-SLAM 在线建图 + CLIP/Grounding DINO/MobileSAM + 前沿探索，零样本找物体；**笔记本 RTX 4090 约 1 Hz**；尺度用“相机高度”先验恢复。→ 真正字面意义上的“单目 RGB、无先验地图”并在 G1 真机验证过；论文未给真机成功率。
- **EgoNav**（2604.00416，2026-04-01）：G1 胸前 D455 双目深度 + T265 SLAM；**Orin NX 上跑视觉记忆/VAE/轨迹控制，Jetson Thor（可背负）跑扩散模型+分割，整环约 2 Hz**；5 s/20 Hz 6-DoF 轨迹分布，按实测延迟丢弃轨迹前段；1137 m / 37.5 min，自主时间 96–99%。没有语言目标。DINOv3 特征让玻璃环境干预率 2.2→0.77 次/min。
- **VGP-Nav**（2606.09268）：G1 + D455 RGB，VGGT 骨干，RTX 5090；**需要预先采集数据库图像+粗占据图**，13/20 成功 → 不是无先验地图。
- **EgoActor**（2602.04515，智源）：G1 + D455 只用 480p 单目 RGB；Qwen3-VL 4B/8B，<1 s/次；输出语言化动作（移动/转头/操作），无地图。
- **FocusNav**（2601.12790）：G1，**板载 LiDAR + 深度相机**的端到端局部导航+步态 RL，不是 RGB。
- **DualVLN、NavFoM**：见 R14，两者都在 G1 上跑过（远程 4090/5090）。

#### R27. G1 上的视觉导航都外加了相机（细读过的 12 个系统）

- D455 共 8 个：RANGER（1.29 m，自制 2-DoF 头）、DualVLN（下倾 15°）、NavFoM、FSR-VLN、VGP-Nav、EgoActor、TANGO（D455 朝前 + D435i 朝下）、EgoNav（装在胸前，另有 T265）。
- 其他 4 个：LHNav（头顶支架 Gemini 335L）、SysNav（Ricoh Theta Z1 全景）、ASENA（桅杆全景 + 头部 OAK）、HoloAgent（`robots/unitree/scripts/run_sensors.sh` 启动外接 ZED）。
- 没有一个只靠 G1 自带的下俯 D435i。与 lingbot-navi-source.md 第 1 节第 10 条一致。

#### R28. ASENA（NVIDIA GEAR，arXiv 2609.39207，2026-09；官网 https://research.nvidia.com/labs/gear/asena/）— 与本项目平台最接近的“无先验地图”G1 系统 — 论文声称

- 平台（附录 A.5）：**Unitree G1 + 倒装 Livox Mid-360（头壳内）+ 桅杆全景相机（Insta360 X5 / Ricoh Theta X，6 Hz JPEG）+ Jetson AGX Thor**，SLAM 桥 10 Hz（每批 ≤20,000 点），本体状态 20 Hz；身体动作由 SONIC 执行。论文自述“机器人的头和身体会部分遮挡倒装雷达”。
- 方法：编码智能体（Codex / Claude Code）写程序调用工具；几何工具用**雷达占据图**规划航点与查碰撞；可选 ASENA-VLN（4B，单目 RGB → 机体系路点）。独立安全层：速度限幅、里程计过期或电量低拒绝指令、心跳停机、人工急停。
- 真机证据：4 个 G1 演示，全部“operate without pre-built maps”，其中 3 个搜索任务在没见过的环境；作者声明**只是定性证据**，单个任务要 10–20 分钟。
- ASENA-VLN 权重 `nvidia/asenavln-4b`（2026-12-02，9.68 GB，**NVIDIA 非商用研究许可**）；模型卡：“has not been validated for unsupervised physical deployment”。G1 的 Jetson Thor 上：BF16 2,806 ms → FP8 + 词表裁剪 877 ms（TensorRT-Edge-LLM，解码占 78%）；同类 LightNav 只解 5 个 token，所以快得多（178 ms）。
- → 对查新影响很大：“G1 + 倒装 MID-360 + RGB + 无先验地图语义导航”作为系统组合**已经有人做过**，不能再当创新点。

#### R23. SysNav 的 G1 接口实况（分支 `unitree_g1` `b9218d5`，2026-06-12）— 源码确认

- 控制走 **WebRTC 模拟遥控器摇杆**，不是 SDK2/LocoClient：`src/unitree_webrtc_ros/unitree_webrtc_ros/unitree_control.py:130-139` 把 `cmd_vel` 的 x/y/yaw 直接写成 `WIRELESS_CONTROLLER` 的 ly/-lx/-rx（m/s 与摇杆量之间没有标定）；节点声明的默认值（`unitree_control.py:29`）和 G1 启动文件加载的 `config/unitree_params.yaml` 都是 `control_mode: "wireless_controller"`；另有 `sport_cmd` 模式（WebRTC 版 `SPORT_CMD["Move"]`），源码 `:140` 注释把它标成 default，是过时注释，而且它的 `future.result()` 没有超时，断线会卡住回调。`robot_ip 192.168.12.1`（`config/unitree_params.yaml`）。
- **该节点没有指令超时/看门狗**：只在收到 `cmd_vel` 回调时发布，文件里没有定时器，也没有“断流即发零速”。照抄会违反本项目的安全规则。
- 规划参数（`src/base_autonomy/local_planner/config/unitree/unitree_g1.yaml`）：车体 0.5×0.5 m、maxSpeed 0.75 m/s、maxYawRate 40°/s、障碍高度阈值 0.1 m、到点阈值 0.3 m。探索用 TARE planner（CMU 的雷达探索规划器），定位用 `arise_slam_mid360`。

#### R25. HoloAgent（地平线 Horizon Robotics，github.com/HorizonRobotics/HoloAgent `4a050fb`，2026-12-23）— 目前公开代码里与本项目硬件最接近的 G1 整栈 — 源码确认

- 论文 HoloAgent-0（2606.23565）写明部署在 **Unitree G1**；几何记忆有 LiDAR 后端（FAST-LIVO 类 LiDAR+IMU+相机）和纯视觉后端两种。许可证：仓库 Apache-2.0，但 LICENSE 自述依赖 **FAST-LIVO2（GPL-2.0-only，限制商用）** 与 HOV-SG。HoloAgent-1（2612.35204）代码“planned for early January 2027”，其中 HoloNav-0 才是“无先验地图主动探索”，输入是**全景 RGB-D**。
- 传感器/定位（`robots/unitree/scripts/run_sensors.sh`、`run_localization.sh`）：`livox_ros_driver2 msg_MID360_launch.py` + 外接 ZED（`start_zedsdk.sh`）；FAST-LIVO2 在线里程计 + 先验地图 NDT 重定位（`agentic_robot/core/src/fast_livo/config/mid360_online_reloc_g1.yaml`：`extrinsic_R = diag(1,-1,-1)` 即**倒装 MID-360**，`ndt_score_threshold 0.35`，`relo_interval 20`）；多处 `taskset -c 4-7`。
- 导航（`robots/unitree/config/nav_params.yaml`）：Nav2 Humble，DWB 10 Hz，`max_vel_x 0.6`、`max_vel_y 0`、`max_vel_theta 0.35`，`robot_radius 0.3`、膨胀 0.5 m、局部代价地图 3×3 m/0.04 m/5 Hz、障碍高度窗 −0.8～0.5 m（相对雷达系）、到点 0.5 m/0.15 rad。
- G1 接口（`robots/unitree/src/g1_move/src/pubvel.cpp`）：`LocoClient.Move(vx,vy,vyaw)`；代码里有真机经验整形：原地转时 |wz|<0.3 抬到 0.3 rad/s，行走时 |wz|<0.1 抬到 0.1；|wz|>0.3 时 vx 限到 0.22 m/s → 暗示 G1 高层步态存在转向死区（推断，待实机核实）。`getvel`→`pubvel` 之间用 `/tmp/vel_fifo` 命名管道，没有时间戳、没有过期丢弃。
- 限制：正式导航依赖**离线建好的地图**（priorDir + 二维栅格），不是无图导航。

#### R29. 独立评测：端到端 VLA 导航 vs Nav2（arXiv 2612.31680，2026-12-18）— 论文声称，**全部是仿真**

- 对象：NVIDIA Alpamayo 2 Edge for Robotics（26 亿参数 VLA，RGB + 语言 → 路点，不要地图；代码 github.com/NVlabs/alpamayo2-edge-robotics）对比 ROS 2 Nav2（G1 用 RKO-LIO + slam_toolbox，有**预建 2D 地图**）。MuJoCo + Isaac Sim，G1 与 Go2，540 次闭环。
- 默认相机、0.60 m 到达且无碰撞：Nav2 **76.7%**、零摔倒；Alpamayo **6.7%**，70.8% 的运行发生碰撞。
- 加上 Nav2 的**反应式**雷达碰撞监视（只减速/停车，不绕行）反而降到 4.2%，碰撞和摔倒都增加。
- G1 相机改成模型基准测试时的配置：8.3% → **43.3%**，仍低于 Nav2 的 70.0%。
- → 两条设计结论：①“VLA 输出 + 一个只会刹停的安全罩”不够，必须有会绕行的局部规划器；②相机安装几何对 RGB 导航模型的影响可达 5 倍，相机高度/俯角/FOV 要按模型训练配置来。比较不完全对等：Nav2 有预建地图。

#### R30. 2026 年 12 月前后的其他 G1 真机语义导航（只读摘要）

- LoopVLN（2612.08956）：高层推理 + 紧凑 VLA 内环，R2R-CE 74.3%，G1 真机 3 场景 30/30。ATHENA（2612.27944）：只给 VLM 感知与移动两类工具，R2R-CE 86.0%（GPT-6-Astra），G1 真机多房间探索。EmbodiedBrain（2611.39655）：记忆库 + BEV，G1 真机。OpenBelief-Nav（2608.13923）：G1 真机 20 次，目标确认 6/10→8/10。STREAM-Nav（2612.21739）：板载雷达、动态人群、全身动作，G1 真机。
- → G1 上的语义导航在 2026 年下半年已经很拥挤，创新点不能是“首次把 VLN 放到 G1”。

### A.5 流式三维重建

#### R22. 流式重建同类工作：论文/HF 核实要点（2026-12-23）

- **VIStream**（2612.04142，**2026-12-02**，MBZUAI）：把流式 3D 模型（默认 HorizonStream，**消融中可换成 LingBot-Map V1，精度相当**）与视觉惯性估计器**紧耦合**，恢复米制尺度、每帧深度尺度；真机 Unitree B2 + D455 + **Jetson AGX Thor：模型推理 303 ms/次 = 3.2 Hz，图优化 47.5 ms = 9.9 Hz，特征跟踪 30 Hz**；桌面 RTX 6000 Ada RTF 0.89。代码“will be made available”。→ “用惯性约束抑制流式重建尺度漂移”已被占；雷达约束版本仍需查新。
- **VGGT-SLAM 2.0**（2601.19887）：RTX 3090 8.4 FPS；**Jetson Thor 3.5 FPS**（子图 4 帧）；SALAD 回环；无米制尺度。
- **ABot-Recon**（2608.27529，高德，HF `acvlab/ABot-Recon` **Apache-2.0**，4.0 GB）：固定 12 帧局部上下文、恒定显存 **6.71 GB、24.45 FPS（H100）**，可选回环；同协议表里报告比 LingBot-Map 更快更省；输出相对位姿+局部点图，无米制。
- **MASt3R-SLAM**（2412.12392）：15 FPS @ RTX 4090，可用已知内参，回环+全局 BA；Sim(3)。
- **TTT3R**（2509.26645）：20 FPS、6 GB，CUT3R 权重+闭式更新。**CUT3R**（2501.12387）：训练目标为米制点图。
- **MapAnything**（2509.13414；HF `facebook/map-anything-apache` Apache-2.0，4.9 GB）：**可选输入内参、位姿、深度、米制尺度因子**，输出米制；但不是流式。
- **Depth Anything 3**（2511.10647）：可选已知位姿；DA3METRIC-LARGE/DA3-SMALL/BASE 为 Apache-2.0，DA3-LARGE/GIANT 为 CC BY-NC；单目米制深度最实用。
- HF 许可证：StreamVGGT CC BY-NC 4.0；STream3R other；VGGT-1B CC BY-NC（另有 Commercial 版需申请）。
- ABot-Recon 论文表 6（同一块 H100、KITTI-02，不含输入存储）：InfiniteVGGT 7.30 FPS/15.95 GB；Stream3R-w 12.76/5.26；CUT3R 29.62/3.16；TTT3R 25.53/4.65；LongStream 10.36/6.62；**LingBot-Map 19.74/18.87**；HorizonStream 8.02/13.04；ABot-Recon 24.45/6.71。
