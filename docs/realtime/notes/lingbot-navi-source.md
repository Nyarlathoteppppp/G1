# LingBot-Navi 源码级分析：闭环评测、全局模型、空间记忆与局部规划器

- 源码：`/home/user/robbyant/lingbot-navi`，commit `3036732`（公开仓库只有这一次提交）。
- 权重：Hugging Face `robbyant/lingbot-navi`，sha `3936d5b8…`（2026-11-26，Apache-2.0）。只用 HTTP range 取了 safetensors 头，没有下载全文件。
- 论文：arXiv 2611.35914v1（2026-11-26），https://arxiv.org/abs/2611.35914 。
- 标记：【源码】读源码确认；【实验】本机 CPU 运行确认（第 12 节给命令、数据来源、负载条件）；【论文】论文声称、未复验；【推算】由源码结构或论文数字算出；【推断】判断。
- 路径简写：`nav/` = `lingbot_navi/navigation_transformer/`，`mem/` = `lingbot_navi/spatial_memory/`，`local/` = `lingbot_navi/local_planner/`，`loop/` = `close_loop_test/`，`ctrl` = `loop/common/policy/controller.py`。

## 1. 一页结论

1. **公开代码能在没有先验地图时工作，但不是靠模型。** 空间记忆为空时，由一段纯几何的 frontier 探索先走 200 步（GOAT）或 1000 步（LingBot 数据集）来建记忆。这段探索用仿真器的深度和真值位姿，不调用模型。模型本身拒绝空记忆。
2. **没有视频流接口。** 输入是一份磁盘上的 `memory.npz`、一张静态图和一句文本。没有时间戳，没有异步，没有过期检查。
3. **不依赖 3DGS。** 3DGS 和网格渲染只服务于演示和评测。模型真正需要的是带 2560 维 Qwen ViT 特征的 0.32 m 体素点。
4. **全局功能必须跑完整的 4B VLM。** 目标定位、图像定位、路线和 frontier 选择都是如此。局部规划器只需要冻结的 ViT 加 34 MB 小头，可以独立使用。
5. **外部 SLAM 位姿可以直接替代图像定位。** 官方闭环自己就把滤波后的位姿拼成一句“定位回答”喂给规划器（`ctrl:180-184`）。
6. **雷达深度可以用，但不能把稀疏投影图原样喂进去。** 源码只读每个 32×32 patch 中心的一个像素。合成实验里，点云累积 0.1–1 s 时原样投影只有 2–6% 的 patch 有效；先按 patch 聚合再喂约 60%。上限由倒装 MID-360 仰角只有约 +7° 决定。
7. **旧雷达地图（几何加颜色）不能直接当记忆用**，因为没有 2560 维特征。必须用带位姿的照片重新抽特征，再和雷达点关联。
8. **官方闭环评测既不测局部规划器，也不测路线质量。** 只取全局路线的终点，中间路径由仿真器真值导航图寻路。论文里同一套系统换成学习型局部规划器后，成功率再掉 11–24 个百分点（Table 3，第 11 节）。
9. **实时瓶颈是记忆重编码。** 记忆一变就要整体重算：Jetson Thor 上 1.88 万点 3.0 s（论文，TensorRT）。公开代码还会在每次请求时重新读盘并重新编码。
10. **G1 自带的 D435i 不适合给它供图。** URDF 里相机下俯 47.6°，只看到身前约 0.5–2.5 m 的地面，超出论文训练的俯仰范围，也会被官方闭环的 2° 水平检查拒绝。需要一台朝前的相机。

## 2. 十二个问题

| # | 问题 | 回答 | 依据 |
| --- | --- | --- | --- |
| 1 | 真正支持无先验地图？ | 流程支持，模型不支持。无记忆时由几何探索器接管，步数上限 200/1000；探索结束后写一个记忆块，再开始语义导航。之后每个导航段结束（到达、失败重试、探索段结束）追加一个块；**行进途中不更新**，周期重规划（每 2 m）也不写记忆 | 空记忆报错 `nav/api.py:30-31`、`nav/model/joint.py:152-153`；探索启动条件 `ctrl:814-815`；步数 `loop/config/exp_config_*.json:9`；探索参数 `loop/common/policy/init_explore.py:17-29`；写记忆时机 `loop/common/session.py:105,137`、`ctrl:330,741`；周期重规划 `ctrl:617-618`；几何地图用仿真深度和位姿更新 `ctrl:839-849` |
| 2 | 能直接输入视频流？ | 不能。`predict()` 一次一图一问（batch=1），记忆只接受 `.npz` 路径。缺：连续帧输入、时间戳、位姿与图像时间对齐、异步调度、过期判断 | `nav/api.py:16-84,127-205`；`nav/generation.py:62-63`；局部规划器用“步数 × 0.1 s”当时间，不用真实时钟 `local/api.py:100,109` |
| 3 | 依赖预先生成的 3DGS？ | 模型不依赖，只读体素特征。评测器依赖：LingBot 数据集的 RGB 由 3DGS 渲染、深度由网格渲染；GOAT 用网格渲染；演示 `_rollout` 也在 3DGS 里跑。所以要在官方 LingBot 评测上复现，需要 3DGS 资产，但真机部署不需要 | `loop/lingbot/render_worker.py:13-14,24-25`、`loop/goat/run.py:91`、`examples/demo.py:246-331`；模型输入 `nav/api.py:78-84` |
| 4 | 必须跑完整 VLM？ | 全局规划必须（32 层语言模型加 16 个空间块）。不需要 VLM 的：记忆构建（只跑 ViT）、局部规划器（ViT 加小头）、几何探索、寻路执行 | `nav/model/joint.py:145-199,350-382`；`mem/features.py:45-126`；`local/checkpoint.py:69,93` |
| 5 | 局部模块能独立用？ | 能。输入：PIL 图、世界系位置 (3) 与四元数 xyzw、世界系路线 [N≥2,3]。输出：当前相机系 10 个路点 (10,3) 米、动作概率 (10,3)（左转/右转/前进）、到达概率 (10)。控制器只执行第 1 个：转 ±15° 或前进最多 0.25 m，然后重新观测。**公开闭环没有用它** | `local/api.py:18-34,81-134`；`local/controller.py:77-114`；详见第 3.4 节 |
| 6 | 能用外部 SLAM 位姿？ | 能，两个入口。记忆构建：`prepare_observations(..., pose)`，相机 FLU、camera-to-world 4×4。路线规划：`task="coordinate"` 传 `current_pose`（首块坐标系，xyz + 四元数 xyzw，w≥0）和一句定位回答文本。官方闭环就是这样把滤波位姿喂进去的 | `mem/observations.py:29-33`；`nav/prompts.py:83-95`；`nav/feedback.py:19-32`；`ctrl:180-184` |
| 7 | 能用雷达给米制深度？ | 能，深度来源不限，只要是米制轴向深度。但只取 patch 中心一个像素，不聚合；0、NaN、超界直接丢，没有最少有效 patch 数的检查。稀疏投影必须先按 patch 聚合，或直接构造 `ObservationBatch`（第 7 节） | `mem/observations.py:54-75,152-163`；论文：320×224 画布（每帧 70 个 patch）召回率仍有 52.48%，640×480（300 个）为 53.57%（Table 6）|
| 8 | 能复用旧雷达地图？ | 几何可以，记忆不行。缺少每个点的 2560 维特征。可以拿旧地图当深度来源：用当时的带位姿照片，渲染或投影旧点云得到每个 patch 的深度，再抽 ViT 特征写成记忆。手机照片需要先有雷达系位姿 | 记忆必需字段 `nav/api.py:24-33`、`mem/preparation.py:56-78` |
| 9 | 导航中能实时建记忆？ | 官方做法是分段离线：每段结束后融合、写盘，每次规划重新读全部块。每次 `predict` 重读 NPZ（随仓库样例 11,394 点，约 0.65 s【实验】）并重新编码。改为内存增量可行：`generate_joint` 已留 `encoded_scenes` 入口，但公开 API 没有传。瓶颈仍是编码（第 5 节） | `loop/common/memory.py:44-83`；`nav/api.py:158-162,188-198`；`nav/generation.py:54-55,107-114` |
| 10 | 公开权重缺什么？ | 见下方清单 | — |
| 11 | 哪些只适用于仿真？ | 见第 9 节 | — |
| 12 | 迁移到 G1 缺什么？ | 见第 10 节 | — |

**第 10 问清单（公开发布里没有的能力）**

- 重定位与到达复核（recheck）：论文 §3.3、Table 4 有，代码里没有（全仓 grep `recheck|relocat` 只有一处无关注释 `init_explore.py:569`）。
- 无记忆时的探索策略：模型不提供，由几何探索器完成。模型只在已有记忆、且检索不到目标时给一个 frontier 点（`nav/prompts.py:23-31`）。
- 停止判断：全局模型没有“到达”输出；局部小头有到达概率，但训练自仿真轨迹。闭环里由执行器按距离判定。
- 动态避障：全部模块都没有。局部规划器只看图像历史，训练数据为静态场景。
- LingBot-Map 2.0 后端：论文主结果用了，公开代码只有 Map 1.0 worker（`loop/common/map1/`）；“map2”只出现在注释里。
- 训练代码：没有（grep `optimizer|.backward(|DataLoader` 无训练脚本）。所以无法按 G1 相机高度和俯仰微调。
- TensorRT / FP8 部署代码：没有。论文的 Jetson Thor 数字无法用公开代码复现。
- GCR 不属于 Navi：它是 LingBot-Map 2.0 的第二阶段训练，公开的是“without GCR”的流式基础模型（`/home/user/robbyant/lingbot-map-v2/README.md:6,46`）。

## 3. 数据流与坐标系

### 3.1 官方闭环（`close_loop_test`）

```
仿真器 RGB-D 640×480, HFOV 90°, 相机高 1.5 m ── 位姿 Habitat Y-up → Robby FLU, camera-to-world
   │ 每个动作推一帧                                  loop/common/session.py:119-126
   ▼
Qwen ViT 抽特征（画布 640×480 → 15×20 = 300 个 patch，每个 2560 维）      mem/features.py:81-126
   │ + patch 中心深度 × 内参 → 相机 FLU → 世界系点                       mem/observations.py:54-94
   ▼
段结束：0.04 m 体素，每个体素随机保留一个真实观测（优先 2–5 m 深度）      loop/common/policy/online_memory.py:113-139
   │ → 每 0.32 m 取第一行 → 写 spatial_mem.npz（一个块）                 mem/fusion.py:98-185
   ▼
每次规划：读入全部块 → 每块独立去均值、绕 Z 随机转角（种子固定）、排序     mem/preparation.py:81-115
   │ → memory.npz（首块坐标系 “first_block_meters”）                    loop/common/memory.py:60-83
   ▼
全局模型：定位当前图 → 滤波（倾斜 >2° 拒绝）→ 目标定位 / 图像定位 / frontier → 坐标导航 80 点路线
   │                                                                  loop/common/planning.py:74-133
   ▼
只取路线终点 → 仿真器真值导航图寻路 → 前进 0.25 m / 转 30°               ctrl:638-657, loop/goat/policy/habitat_follower.py:191
```

### 3.2 坐标约定（全部【源码】）

- 相机系：FLU（+X 前、+Y 左、+Z 上）。深度沿 +X 为正。内参按图像右、下为正定义，代码内部转换（`mem/observations.py:29-33,79-94`）。
- 位姿：camera-to-world（`T_world_camera`），4×4。文本和 API 里的位姿是 `[x,y,z,qx,qy,qz,qw]`，`w≥0`（`nav/feedback.py:19-32`）。
- 模型所有输出都在**首块坐标系**（`first_block_meters`），即首块去均值并随机旋转后的坐标系（`nav/generation.py:26`、`nav/api.py:143`）。`prepare_memory` 会返回这个变换（`mem/preparation.py:105-108`）。
- 多块记忆里，块间位姿由模型预测，首块固定为单位阵（`nav/model/joint.py:184-196`）。**单块记忆没有块间误差**，这是用雷达 SLAM 全局坐标系建单块的主要理由。论文 Table 6 支持：单块公共坐标系的全局定位误差 0.259 m，多块为 0.377 m（HM3D）。
- 仿真世界系与米制 Z-up 世界系的换算见 `loop/common/policy/localization_tf.py:6-10`。

### 3.3 LingBot-Map 1.0 后端（`map1: true`）

整段视频先过 Map 1.0 流式重建，但**尺度和首相机锚点来自仿真器真值相机**（`loop/common/map1/geometry.py:7-25`、`loop/common/map1/memory.py:25-31`），每 250 帧一块。所以“+Map1.0”的 README 数字不是纯单目结果。

### 3.4 局部规划器的精确接口（【源码】 + 检查点元数据【实验】）

- 每步输入最多 6 帧图像（最多 4 个历史关键帧，平移 ≥0.5 m 或旋转 ≥30° 才入选；1 个每 3 步刷新的参考帧；1 个当前帧）。640×480 时每帧 300 个 token，合计约 1826 个 token（1800 图像 + 16 路线点 + 10 查询）。图像不缩放（最小 4096、最大 16.8M 像素），所以 1280×720 会变成每帧 880 个 token。
- 路线：先投影到路线上，取当前点后 0.5 m 到前 4 m 的一段，重采样为 16 点，转到当前相机系（`local/route.py:30-49`）。**ego 系就是相机系**，代码要求相机与机身变换为单位阵（`local/checkpoint.py:56-58`），所以相机有俯仰时要自己先转成水平虚拟相机。
- 输出 10 个槽，每槽间隔约 0.25 m（训练自 0.25 m 步长的真值轨迹【论文】）。官方控制器只用第 1 槽。
- **每一步都对全部图像重跑 ViT**（`local/api.py:108-114`、`local/vision.py:162-187`），没有特征缓存。本仓库 `fusion/edge_cache.py` 的缓存思路正好补这一点：每步只需给新图跑一次 ViT。
- 输入合同很严：ViT 权重哈希、图像处理器哈希都必须与检查点一致（`local/checkpoint.py:87-91`）；四元数须为单位长（误差 1e-3）。

## 4. 任务、提示词、输出与数值编码

所有问题前面都加 `Coordinates are in the first memory block frame.\n`（`nav/prompts.py:9,106-109`）。

| 任务 `task` | 模板（原文） | 回答格式 | 解析结果 | 提示长度（640×480 图） |
| --- | --- | --- | --- | --- |
| `grounding` 目标定位 | `Find all objects matching the following description in the available scene observations.\n\n<description>\n{描述}\n</description>\nReturn objects in ascending center-coordinate order (x, then y, then z). Coordinate tuples are in meters.`（`prompts.py:71-78`）| `Answer: <\|3d_center\|> at (-2.25,-6.96,-0.70)<\|3d_viewpoint\|>, …`（论文图 19）；找不到时固定句 `I could not find any object matching that description in the available scene observations.` | 物体中心 (x,y,z)，视点 (x,y,z,cos,sin) | 71 |
| `localization` 图像定位 | `Where was this image taken in the available spatial memory? Return its pose.`（`prompts.py:14-16`）| `The image pose is <\|3d_pose\|> at (+1.82,-3.73,-0.46), quaternion_xyzw=(-0.0012,+0.0019,+0.7644,+0.6447).`；或 `This image cannot be located in the available spatial memory.` | 位姿 7 维 | 339 |
| `coordinate` 路线规划 | 先放定位问答，再问 `Plan a route to ({x:.6f}, {y:.6f}, {z:.6f}) meters in the first memory block coordinate frame.`（`prompts.py:83-95,115-121`）| `The route is <\|3d_trajectory\|>` | 80 点轨迹（首尾固定为当前位姿与目标） | 447 |
| frontier（续问） | `My current position is ({x:.2f}, {y:.2f}, {z:.2f}). Which frontier should I explore next to find {the described target\|the location shown in the image}? Return its position.`（`prompts.py:23-31`）| 含一个 `<\|3d_center\|>`（`loop/common/planning.py:119-125`） | 一个点 | 134 |
| 候选区分（续问） | `Please describe the differences between these objects.`，回答前缀 `A: (x,y,z) `（`prompts.py:44-55`）| 每行一个候选描述，另有 `I choose {letter}.` | 文本 | — |
| `qa` | 原问题 | 自由文本 | 文本 | 30 |

- **没有**可达性判断或自由形式规划的模板。
- 数值如何进出：**坐标不靠数字 token 预测**。模型生成 `<|3d_center|>`、`<|3d_pose|>`、`<|3d_viewpoint|>` 或 `<|3d_trajectory|>` 后，再做一次前向，由回归头读该位置的隐状态给出数值，轨迹由 16 步流匹配解码（`nav/generation.py:303-352`）。随后把数值以固定小数位的文本强行插回上下文（xyz 两位小数、四元数四位，`nav/feedback.py:35-52`），一个中心点约 17 个 token，一个位姿约 49 个。
- 公开代码每生成一个 token 都重算整段提示，没有提示侧 KV 缓存（`nav/generation.py:173-179`）。单次请求的完整前向次数：定位 9 次、坐标导航 6 次、目标定位 6n+3 次（n 个物体）、“未找到”约 16 次【实验：用随仓库分词器逐 token 计数，脚本 `prompt_tokens.py`】。论文 TensorRT 版直接填入固定模板文字，只需 5/2/4/3 次（目标/坐标/参考图/探索）。

## 5. 空间记忆的规模与代价

- 体素：融合时 0.04 m，进模型前每 0.32 m 保留一个点。论文 Table 7：改成 0.64 m 后召回 36.65%→31.38%，路线误差 0.850→1.009 m，不能靠放大体素省时间。
- token 数 = 点数 + 块数（每块多一个标记，`nav/model/joint.py:176`）。**块与块之间不去重**（`mem/preparation.py:91-104`），走同一条走廊两次就有两份点。用雷达 SLAM 的统一坐标系建单块可以避免。
- 量级：样例 6 块共 11,394 点【实验】；48 m² 合成房间单块约 800 点（稠密深度）/ 620 点（雷达）【实验】。
- 大小：每点原始 10.25 KB（2560×FP32 + xyz）；解码时每点 32 KB 的 KV 前缀（8 个全注意力层，BF16），11,394 点约 374 MB【推算】。
- 编码时间（论文 Jetson Thor，TensorRT）：18,846 点 3.00 s；37,692 点 8.01 s；56,538 点 15.7 s，约按 N^1.45 增长。按此外推，约 5,000 点需 0.4–0.5 s【推算，未实测】。
- **后果**：即使在 Thor 级硬件上，记忆更新也只能到约 0.3 Hz（1.9 万点）至 2 Hz（约 5,000 点，外推），必须后台双缓冲，不能放进控制环。
- **跨任务保留记忆有收益**：论文 Table 5（GOAT 子集，仿真几何）SR 为：跨请求保留全部记忆 68.60%，只留最近约 5 m 行程 61.73%，预先建好高覆盖记忆 75.04%。论文自己注明三组在不同软件版本上运行，不能严格比较。
- 公开代码的额外浪费【源码】：每次规划重读所有块、重写未压缩 NPZ（`loop/common/memory.py:60-83`），每次 `predict` 重读 NPZ 并重新编码（`nav/api.py:158-198`）。
- **内存坑**：`MemoryBuilder(max_voxels=500000)`（闭环默认）构造时就申请 2×50 万×2560 个 FP32（`mem/fusion.py:41`），本机实测约 9.8 GB、5.6 s【实验】。实时系统改到 2–5 万，或自写存储（我的 0.32 m 内存版每帧 300 个 patch 约 2.2 ms【实验】）。

## 6. 相机假设与 G1 头部 D435i

| 假设 | 来源 | 与 G1 的差异 |
| --- | --- | --- |
| 640×480，HFOV 90°，pinhole，fx=320 | `loop/goat/run.py:57-61`、`loop/lingbot/environment.py:25-27`；样例查询图 640×352，fx=320。但随仓库的样例记忆由 HFOV 120° 的视频采集（640×480，fx=184.75，`examples/sample_data/trajectory.json`），说明**建记忆和查询可以用不同视场角的相机** | D435i RGB 标称 69°×42°，视野明显更窄。`predict` 不缩放图像，1280×720 会用 880 个图像 token |
| 相机高 1.5 m（代码）/ 1.25 m（论文 LingBot 数据集） | `loop/goat/run.py:60`、`loop/common/memory.py:39`；论文附录 B | URDF 推算 G1 约 1.25–1.27 m【推算，待实机核实】。训练时查询图做了 0.4–2.0 m 高度增强【论文】，高度本身问题不大 |
| 相机水平 | 滤波器拒绝前向轴倾斜 >2° 的帧（`loop/common/policy/localization_tf.py:66-80,145-156`）；训练俯仰增强 −30° 到 +15°，滚转 ±30°【论文】 | URDF：`d435_joint` 俯仰 0.8308 rad = **下俯 47.6°**，只看到身前约 0.5–2.5 m 的地面。1 m 处只看到约 0.77 m 以下的物体，2 m 处约 0.27 m 以下。超出训练范围 |

结论：G1 自带 D435i 适合看脚下（落差、近处障碍），不适合给 LingBot-Navi 供图。要用它，需要加一台朝前、接近水平的相机（或重新安装），并和雷达做一次外参标定。以它的视野，2 m 外只能看到约 0.27 m 以下，桌面、柜子、标牌都不在画面里，语义记忆会缺大部分目标。

倒装 MID-360 的限制同样重要：最大仰角约 +7°，3 m 外高于约 1.6 m 的物体（吊灯、墙上标牌、高架货物）没有雷达深度，记忆里就没有这些点。需要高处目标时，要加深度相机或单目深度补齐。

## 7. 雷达深度 + 雷达 SLAM 位姿 + Qwen 特征 → 记忆：最小代码路径

**推荐做法（B）：直接构造 `ObservationBatch`，不经过深度图。**

```python
# 每个关键帧（建议 1–2 Hz，移动 ≥0.3 m 或转角 ≥15° 才取）
ext = Qwen3_5ViTExtractor(ckpt_dir, device="cuda:0")      # 画布 640×480，resize_mode="fixed"（等比缩放加黑边）
out = ext.extract(rgb)                                    # rgb: (H,W,3) uint8
feat, patch_rgb, geo = out["features"], out["patch_rgb"], out["spatial_geometry"]   # (15,20,2560) f32, (15,20,3) f32
T_map_cam = interpolate_pose(t_exposure)                  # 雷达 SLAM 位姿插值到曝光时刻，相机 FLU，camera-to-world
pts_map = deskew_to_map(scans, poses)                     # 时间窗约 0.1–0.5 s
pts_cam = transform(inv(T_map_cam), pts_map)              # x 前, y 左, z 上；x_cam = pts_cam[:, 0]
# 画布像素：s = geo["content_width"]/W；u = s*(cx - fx*y/x) + geo["padding_left"]；v = s*(cy - fy*z/x) + geo["padding_top"]
# patch 行列 = (v//32, u//32)。每个 patch 只留最近一层（最近深度 + 0.3 m），再选离 patch 中心最近的点：
# sel 是点下标，mask 是对应的 (row, col) 下标，两者一一对应
batch = ObservationBatch(features=feat[mask],             # (K,2560) float32
                         positions=pts_map[sel],          # (K,3) float32，地图系，重力对齐
                         rgb=patch_rgb[mask],             # (K,3) float32，0–1
                         depths=x_cam[sel],               # (K,) float32，沿相机 +X
                         before_point_filter=K, after_point_filter=K)
```

- 融合：`MemoryBuilder(voxel_size=0.04, feature_dim=2560, max_voxels=20000–50000, preferred_min_depth=2.0, preferred_max_depth=5.0, generator=...)`，或自写 0.32 m 哈希表。
- 准备：`mem/preparation.py:prepare_memory` 只接受磁盘 NPZ（键 `xyz`/`positions` 与 `features`）。在内存里复现它的四步即可：0.32 m 取第一行、去均值、绕 Z 旋转（单块取 0° 也在训练分布内，因为训练是 ±180° 均匀）、按 (x,y,z) 排序。保存 `T_prepared_map`。
- 送入模型（绕过 NPZ）：
  `memory_xyz` (N,3) float32，`memory_features` (N,2560) float32，`block_cu_seqlens=[0,N]` int32，`scene_block_cu_seqlens=[0,1]` int32，`query_scene_indices=[0]` int64（对应 `nav/api.py:78-84`）。记忆版本变化时才调用 `adapter._encode_scene_memories(...)`，结果作为 `generate_joint(..., encoded_scenes=...)` 传入。
- 规划：目标和当前位姿都乘 `T_prepared_map`。`current_pose` 必须是**相机位姿**（FLU，camera-to-world），不是机身位姿，写成 xyz + xyzw，并按训练格式拼一句定位回答（照抄 `ctrl:182-184`）。这样**跳过图像定位**，省 9 次前向，且位姿精度由雷达 SLAM 决定。输出路线乘 `T_map_prepared` 转回地图系。
- 位姿与图像必须同时刻：行走速度 0.5 m/s 时，50 ms 时间误差就是 2.5 cm；转弯 1 rad/s 时约 2.9°。

**备选做法（A）：继续用 `prepare_observations`。** 把聚合后的深度写成 patch 分辨率的小图（如 15×20），内参除以 32，`input_width/height` 仍填画布尺寸。每个点落在 patch 中心射线上，3 m 处横向误差约 15 cm（fx=320），比做法 B 差。

**有效 patch 要多少才够？** 源码没有下限。论文里每帧 70 个 patch 时召回率只降约 1 个百分点，所以按聚合后约 180 个/帧（60%）看密度足够，真正的短板是高处没有雷达点。

## 8. CPU（15 GiB 内存，AMX-BF16）上运行全局模型的可行性

权重构成【实验，只读 safetensors 头】：总计 16.13 GB，1190 个张量。

| 部分 | dtype | 大小 |
| --- | --- | --- |
| 32 层语言模型 | BF16 | 7.14 GB |
| 16 个空间块（`ego.backbone`） | FP32 | 6.88 GB |
| 词表（输出层共用） | BF16 | 1.27 GB |
| ViT | BF16 | 0.667 GB |
| LoRA + 各回归头 | FP32 | 约 0.18 GB |

- 内存：原样加载 16.13 GB，放不进 15 GiB。空间块里的 `SpatialLinear` 每次前向都会把 FP32 权重转成输入 dtype（BF16，`nav/model/ego_blocks/full_spatial.py:21-27`、`nav/model/joint.py:178-179`），所以把这些线性层**存成 BF16 与官方计算完全等价**（归一化层保持 FP32；用官方类实测输出差为 0【实验】）。`Float32Module` 会拦截 `.to(bfloat16)`，要逐个改 `param.data`（`full_spatial.py:7-18`）。总量降到约 12.7 GB【推算】（LoRA 和回归头仍为 FP32），仍偏紧。再拆成“先加载编码部分、编码后释放、再加载解码部分”，峰值约 9.5–10 GB【推算】。官方 `from_pretrained` 一次性加载，需要自写加载器。
- 速度：公开代码在任何设备上都强制使用纯 PyTorch 的线性注意力实现（`nav/api.py:243-260`），它在 CPU 上是主要瓶颈。本机高负载（load 9–13）下，单层 GLA 2.2–5.7 s（提示长 350），24 层约 0.9–2.3 分钟/次前向；一次图像定位要 9 次前向，约 8–20 分钟【推算】。记忆编码 2000 点约 1 分钟（FP32，8 段 × 7.75 s，高负载）。BF16 矩阵乘在本机约为 FP32 的 2–4 倍快。
- 结论：**CPU 只适合离线功能验证**，不适合任何在线用途。ViT 单独在 CPU 上可以离线抽特征。
- GPU 侧参考：论文 Thor 峰值 18.1 GiB（BF16）/ 14.3 GiB（FP8），即 24 GB 独显可以容纳；Orin NX 16 GB 放不下 BF16 全局模型【推断】。局部规划器（ViT 0.67 GB + 头 34 MB）在 Orin NX 上可行，NVIDIA 公布的 Qwen3.5-4B ViT 在 Orin NX 上 265 token 约 73 ms（TensorRT Edge-LLM，见 `deployment-latency.md:24`）。

## 9. 只适用于仿真的部分

- **真值深度与位姿**：记忆、几何探索、执行全部使用（`loop/goat/run.py:91-97` 自述 `uses_simulator_depth_and_pose=True`）。
- **执行器**：GOAT 用真值 navmesh（`loop/goat/policy/habitat_follower.py:191`）；LingBot 数据集用数据集自带的真值占据图（`loop/lingbot/occupancy.py:41-55`、`loop/lingbot/occ_follower.py:67-118`）。
- **动作模型**：离散前进 0.25 m、转 30°，瞬间完成，没有惯性、打滑、晃动。
- **碰撞检测**：由仿真器 `previous_step_collided` 给出（`loop/common/session.py:122`）。演示 `_rollout` 的 `collision_model="none"`（`examples/demo.py:326`）。
- **相机俯仰动作**：首次探索先执行 `look_down`（`ctrl:832-833`）。G1 URDF 中 D435i 是 `fixed` 关节、固定在躯干上，没有独立俯仰；要俯仰只能靠躯干动作【推断，待实机核实】。
- **Map 1.0 尺度**：由仿真相机给定（第 3.3 节）。
- **视角排序**：周期重规划可用仿真深度给观测方向排序，再挑一个方向做定位（`ctrl:146-165`）。
- 进程间用 JSON 管道同步通信，单次最长等待 900 s（`loop/common/client.py`），整个闭环在规划时停住。

## 10. 从仿真到 G1 缺少的组件

1. 朝前相机 + 与 MID-360 的外参和时间同步（第 6 节）。
2. 雷达惯性里程计 / SLAM：提供 10–20 Hz 位姿与去畸变点云，并处理回环后的历史记忆重定位（单块记忆里旧点要按新位姿整体重算）。
3. 雷达 → patch 深度关联与单块记忆存储（第 7 节），记忆版本号与双缓冲编码。
4. 位姿 → 首块坐标系的变换与合成定位回答，替代图像定位；模型图像定位只作为重定位的候选，用几何验证后才采纳。
5. 局部避障：用雷达局部栅格 + DWA/MPPI 类规划器，把全局路线当参考线。学习型局部规划器最多当建议，由确定性规划器复核后再执行。
6. 到达判定、目标复核、失败恢复：公开代码没有真机版本。
7. 路线可行性检查：全局路线训练的净空只有 0.30 m【论文】，G1 肩宽加手臂摆动需要更大余量，必须用本地占据图重新检查。
8. 过期处理：全局结果返回时机器人已移动，应按请求时刻的位姿转换到当前坐标系并判断是否仍有效（公开代码无此机制）。
9. 安全层与 Shadow Mode、LocoClient 适配（见 `g1-interfaces.md`）。

## 11. 论文与公开源码的差异

| 项目 | 论文 | 公开源码 |
| --- | --- | --- |
| 闭环执行 | 两种都测。全集 SR（寻路器 → 学习型局部规划器）：GOAT 仿真几何 63.71→52.92、Map1 60.27→36.61、Map2 61.28→40.76；LingBot 47.76→30.65、42.32→23.93、45.78→26.28。论文注明，学习型执行加重建几何的几组结果，恢复阶段的深度输入有已知问题 | 只有寻路器执行。README 的 68.26/61.12/48.75/41.94% SR（36 个 episode，H20-3E）都属于这一组，不能代表自主行走能力 |
| 到达复核 / 失败重试 | §3.3、Table 4 | 没有 recheck；只有失败后重建记忆再规划（`ctrl:730-742`） |
| Map 2.0 后端 | 主结果之一 | 只有 Map 1.0 |
| 首次探索预算（GOAT） | 200 步计入第一个请求的 500 步预算（附录 B） | 官方脚本用 `--independent-initial-exploration`，探索步数不计入（`loop/run.py:103-106`、`loop/common/session.py:112-124`）。直接复现会比论文口径宽松 |
| LingBot 数据集相机高度 | 1.25 m | 1.5 m（`loop/lingbot/environment.py:26`），原因未知 |
| 轨迹 LoRA 秩 | 32 | 检查点元数据为 128 |
| 推理次数 | TensorRT 版 2–5 次前向 | PyTorch 版逐 token 重算，定位 9 次、坐标 6 次 |
| 真机 | 没有真机实验，只有“硬件上可以用 RGB-D 与机载里程计”的设想 | 无 |

## 12. 实验记录（全部在本机 CPU，合成或随仓库数据，不是真机结果）

脚本与产物在 `/tmp/claude-0/s/952302915169/scratchpad/lingbot-navi-source/`（会话结束可能清除）。机器：4 核 Xeon（amx_bf16），15 GiB 内存，与其他 agent 共用，load 4–13。

1. `scripts/header.py`：HTTP range 取 safetensors 头 168,840 字节，统计 dtype 与大小。
2. `scripts/lidar_memory_path.py`：合成 8×6×2.8 m 房间，仿 MID-360 点云（随机方向，**不是真实 Livox 花样**），倒装，20 万点/s，相机 1.25 m 高。640×480/HFOV90、水平相机时有效 patch 比例，时间窗 0.1/0.5/1/2/5 s：原样投影 2.0/4.7/5.7/10.0/21.3%，按 patch 聚合 60/60/60/61/63%。15 个关键帧后，雷达 0.32 m 体素 618 个（稠密深度 799 个），覆盖稠密体素的 49.4%。D435i 按 URDF 下俯时聚合后 90–100%，但点几乎全在地面。
3. `scripts/direct_batch.py`：`prepare_memory` 返回变换可逆（最大误差 1.8e-7 m）；`MemoryBuilder(max_voxels=500000)` 构造约 9.8 GB、5.6 s；直接构造 `ObservationBatch` 可用；随仓库 `memory.npz` 读取约 0.65 s（3 次取最快）。
4. `scripts/prompt_tokens.py`：用官方处理器计算提示长度与回答 token 数（第 4 节表）。
5. `scripts/micro.py`、`scripts/cpu_bench.py`：CPU 算子与分段计时，**均在高负载下测得**，只用于数量级判断。安排了等待低负载后重测，但机器一直繁忙，没有得到空闲条件下的数字。
6. `scripts/dtype_flow.py`：用官方 `FullSpatialModule` 与 transformers 5.9.0 的 `Qwen3_5RMSNorm` 验证空间块全程以 BF16 计算，FP32 存储与 BF16 存储输出逐元素相同（随机小矩阵）。

## 13. 尚未解决

- 论文未说明 LingBot 数据集代码相机高度为何是 1.5 m。
- frontier 回答的确切文本格式未找到，只确认含一个 `<|3d_center|>`。
- 学习型局部规划器在有俯仰或视野更窄的相机上的表现，论文与源码都没有数据，需要自己做离线评估。
- 单块雷达记忆（位姿来自雷达 SLAM、深度来自雷达）配合公开权重的实际召回率未知，需要一台 24 GB 级 GPU 加真实同步数据来验证。
- G1 相机实际安装角度、MID-360 实际可用仰角：待实机核实。
