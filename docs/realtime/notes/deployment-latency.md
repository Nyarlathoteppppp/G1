# 有限算力与真实延迟下部署 LingBot-Navi 类模型：工程调研

> 完成于 2026-12-23。本次没有真机、没有 GPU、没有下载大权重，**全文没有任何 G1 实测性能数字**。
> 依据标签：**[源码]** 源码确认；**[实验]** 我在本机跑过；**[实测]** 厂商或第三方公开测量；**[论文]** 论文声称；**[文档]** 官方文档；**[仿真]** 只算时序的小程序；**[推算]** 由规格或他人实测换算；**[推断]** 我的判断。
> 源码为 lingbot-navi `3036732`，路径省略前缀 `lingbot_navi/`；其中 `backbone.py`、`joint.py` 分别在 `navigation_transformer/model/ego_blocks/` 与 `navigation_transformer/model/` 下。脚本与复现命令见附录。

## 0. 先看结论

1. **局部规划器能上 G1 自带的 Orin NX，全局模型不能。** 局部规划器做逐图缓存后，每步只有 1 张新图要过视觉塔，640×480 推算约 90–150 ms；不缓存仅视觉塔就要 0.5–0.64 s。全局模型 BF16 峰值 18.07 GiB，超过 16 GB；FP8 版要 14.28 GiB，但 Orin 不支持 FP8 计算。（§1.5、§2）
2. **空间记忆就是一段固定前缀，可以跨指令、跨图像复用，但官方公开的 Python 接口每个请求都重算一次。**（§3）
3. **现成推理框架接不上这个前缀。** TensorRT Edge-LLM 的 KV 复用明确拒绝“视觉双向注意力”，而 LingBot-Navi 正是这种结构，需要自己拆图。我用官方代码加微型随机权重验证过：只要缓存边界不切在图像中间，复用就是精确的。（§3）
4. **记忆改动一点就几乎要全部重算**：Thor 3.0 s、RTX A6000 1.9 s [论文]，Orin NX 约 12–20 s [推算]。空间记忆应按版本在后台重建，完成后原子切换，不能每帧更新。
5. **同一张图只需编码一次。** 局部规划器、全局请求、空间记忆读取的是同一个冻结视觉塔的同一层输出。相机统一到 640×480 后，一次前向可供三处使用。（§1.4）
6. **要看观测年龄，不能只看推理耗时。** 推理 120 ms、相机 30 Hz、只取最新帧时，控制器实际用到的观测年龄 P50 是 197 ms、P95 是 268 ms。改用 FIFO 队列，年龄会一直增长。（§5.1）
7. **官方局部规划器用“步数 × 固定间隔”推算帧龄，丢帧后喂给模型的时间就是错的。** 实时版必须改成真实采集时刻。（§5.1）
8. **旧轨迹的坐标换算、过期作废、到点刹停都已有人做过**，其中一篇（2026-11，仅仿真）还给出了统计保证，这些不能再当创新点。没找到的是针对**学习模型输出的轨迹**的拒绝条件：把模型自身误差随观测年龄的增长、空间记忆与当前地图不一致一起算进去。（§5.3）
9. **推荐方案 D**：机载负责定位、障碍、安全和可选的局部规划器，局域网 GPU 异步负责全局模型；断网自动退化为纯机载。（§6）
10. **安全链路目标 P50 ≤ 60 ms、P95 ≤ 120 ms，不经过神经网络，也不经过网络连接。**（§7）

## 1. 模型结构与计算量

### 1.1 视觉塔（局部规划器与全局模型共用）[源码：HF config.json 的 vision_config]

| 项 | 值 |
| --- | --- |
| 层数 / 隐藏维 / MLP / 头数 | 24 / 1024 / 4096 / 16 |
| patch / 时间 patch / 空间合并 | 16×16 / 2 / 2×2，即每个输出 token 对应 32×32 像素 |
| 输出维度 | 2560 |
| 参数量 | 333,514,240（按公式算与实例化模型一致 [实验]） |
| 体积 | BF16 667 MB，FP32 1.33 GB。**任务背景里“667 MB FP32”应更正为 BF16** |
| 输入分辨率 | 不固定，取 32 的倍数，上限 16,777,216 像素。官方闭环评测用 640×480、水平视场 90°（`close_loop_test/common/session.py:31`） |
| 注意力范围 | 每张图各算各的（`cu_seqlens` 切分），所以逐图缓存是精确的 |

计算量（MAC 解析式 `310.4e6·N + 49152·N²`，N 为 patch 数；1 MAC = 2 FLOP）[推算]：

| 分辨率 | 输出 token | GMAC/图 | GFLOP/图 |
| --- | --- | --- | --- |
| 512×288 | 144 | 195.1 | 390 |
| 640×352 | 220 | 311.2 | 622 |
| 640×480 | 300 | 443.3 | 887 |
| 1280×704 | 880 | 1701.6 | 3403 |

### 1.2 局部轨迹头 [源码：`local_planner/head.py`，权重元数据]

- 4 层 Transformer，宽 384，8 头，FFN 1536；8,568,327 参数，FP32 34.3 MB。
- 输入：最多 6 张图的 token（≤4 张历史 + 1 张参考 + 1 张当前）、16 个路线点、10 个查询。
- 输出：10 步，每步是机体系航点 xyz、左转/右转/前进打分、到达概率。默认每步 0.25 m 或 15°（`local_planner/api.py:20-25`），所以最长覆盖 2.5 m，按 0.5 m/s 走约 5 s。
- 计算量 [推算]：6 张 640×480 图共 1826 个 token，25.2 GMAC；6 张 512×288 图 9.7 GMAC。约为**单张图**视觉塔计算量的 1/20。
- 官方闭环每次只执行第 1 步，然后重新预测（`local_planner/controller.py`）。

### 1.3 全局模型与空间记忆编码器 [源码]

- 语言骨干 Qwen3.5-4B：32 层，每 4 层 = 3 层 Gated DeltaNet（下称 GDN，一种带循环状态的线性注意力）+ 1 层全注意力（第 3、7、…、31 层）；隐藏维 2560，16 头、4 个 KV 头，head_dim 256。
- 空间记忆编码器：8 级 ×（块内注意力 + 跨块全局注意力）= 16 个块，1719.8M 参数，存盘 FP32 6.41 GiB，转 BF16 为 3.2 GiB。体素 0.32 m。
- 轨迹：78 个查询 + 流匹配头（宽 256、4 层、16 步 Euler）。
- 全部权重 15.03 GiB。
- 计算量 [推算]：编码 18,846 个记忆点 63.5 TMAC；一次整段前向（420 token 提示 + 18.8k 记忆）2.05 TMAC；若复用全部缓存，新增 1 个 token 只要 4.87 GMAC。
- 校验：用这套解析式除以论文表 10 三种点数的耗时，Thor 利用率为 16.4% / 18.2% / 18.5%，基本恒定，说明可以用来外推。

### 1.4 每一步里哪些能缓存

| 环节 | 每步计算量 | 能否缓存 | 说明 |
| --- | --- | --- | --- |
| 局部：视觉塔，当前图 | 443 GMAC（640×480） | 否 | 新图，每步固定成本 |
| 局部：视觉塔，历史与参考图 | 最多 5 × 443 GMAC | **能，精确** | 官方代码每步全部重编码（`local_planner/api.py:114`）。本仓库 `fusion/edge_cache.py` 已缓存：62/62 步动作一致，航点最大差 0.0019 mm |
| 局部：视觉投影 2560→384 | 很小 | 能 | 只依赖图像本身 |
| 局部：4 层注意力 | 25 GMAC | **不能** | 帧龄、图像角色、当前机体系路线每步都变，且图像与路线 token 双向互看 |
| 全局：空间记忆 KV | 63.5 TMAC | **能**，直到记忆改变 | 见 §3 |
| 全局：请求图视觉特征 | 443 GMAC/图 | 能 | 同一张图换问题时复用 |
| 全局：提示前向 | 每个生成 token 2.05 TMAC | 能改成增量 | 官方每生成一个 token 都整段重跑 32 层 |
| 全局：流匹配 16 步 | 小 | 查询特征已复用 | 论文 §4.5 |

**一次视觉前向可供三处使用** [源码]：局部规划器（`local_planner/vision.py:168`）、全局请求（`navigation_transformer/prompts.py:152-155`）、空间记忆特征（`spatial_memory/features.py` 的 `Qwen3_5ViTExtractor.extract`，默认画布 640×480）都取 `pooler_output`。局部规划器加载时还会强制核对视觉权重指纹（`local_planner/checkpoint.py:87`）。条件是三处用同一画布和同一精度。两份权重逐位相同这一点没有下载核对，论文写的是“shared frozen vision transformer”。

### 1.5 单图视觉塔的耗时下限（标称算力 100% 利用，[推算]，实际达不到）

| 平台与精度 | 标称稠密算力 | 512×288 | 640×352 | 640×480 | 1280×704 |
| --- | --- | --- | --- | --- | --- |
| Orin NX 918 MHz，FP16 | 15 TFLOPS | 26 ms | 41 ms | 59 ms | 227 ms |
| Orin NX 918 MHz，INT8 | 30 TOPS | 13 ms | 21 ms | 30 ms | 113 ms |
| Orin NX Super 1173 MHz，FP16 | 19 TFLOPS | 21 ms | 33 ms | 47 ms | 179 ms |
| Orin NX Super 1173 MHz，INT8 | 38 TOPS | 10 ms | 16 ms | 23 ms | 90 ms |
| RTX 4060，FP16 / INT8 | 60.5 / 121 | 6.4 / 3.2 ms | 10 / 5.1 ms | 15 / 7.3 ms | 56 / 28 ms |
| RTX 4090，FP16 / INT8 | 330 / 661 | 1.2 / 0.6 ms | 1.9 / 0.9 ms | 2.7 / 1.3 ms | 10 / 5.2 ms |
| x86 单核 2.3 GHz，AMX BF16 | 2.36 TFLOPS | 166 ms | 264 ms | 376 ms | 1.4 s |
| x86 单核 2.3 GHz，AMX INT8 | 4.71 TOPS | 83 ms | 132 ms | 188 ms | 0.7 s |
| x86 单核 2.3 GHz，AVX-512 FP32 | 0.147 TFLOPS | 2.7 s | 4.2 s | 6.0 s | 23 s |

算力来源：Orin NX 见 [NVIDIA 博客](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules)；RTX 4090 见 [Ada 白皮书附录 A](https://images.nvidia.com/aem-dam/Solutions/geforce/ada/nvidia-ada-gpu-architecture.pdf)；RTX 4060 的 121 TOPS 是[官网](https://www.nvidia.com/en-us/geforce/graphics-cards/40-series/rtx-4060-4060ti/)稀疏值 242 的一半，FP16 再减半；AMX 每核每周期 2048 次 INT8 或 1024 次 BF16 运算、无 AMX 时 64 次浮点见 [Intel](https://edc.intel.com/content/www/us/en/products/performance/benchmarks/architecture-day-2021/)。

其他模块的下限（FP16 / BF16，100% 利用率；INT8 标称减半）[推算]：

| 模块 | 计算量 | Orin NX 918 MHz | RTX 4060 | RTX 4090 | x86 单核 AMX BF16 |
| --- | --- | --- | --- | --- | --- |
| 局部轨迹头，6 图 640×480 | 50 GFLOP | 3.4 ms | 0.8 ms | 0.2 ms | 21 ms |
| **局部规划器一步**（1 张新图 640×480 + 轨迹头） | 937 GFLOP | **62 ms** | **15 ms** | **2.8 ms** | **0.40 s** |
| 全局：一次整段前向 | 4.1 TFLOP | 273 ms | 68 ms | 12 ms | 1.7 s |
| 全局：记忆编码，18.8k 点 | 127 TFLOP | 8.5 s | 2.1 s | 0.4 s | 54 s |

全局模型还受显存限制：Orin NX 和 RTX 4060 装不下，表中数字只说明计算量级。

**实际能跑到多少。** 用同一视觉塔的公开实测反推有效算力：

| 平台 | 实测 | 反推有效算力 | 640×480 估计 |
| --- | --- | --- | --- |
| Orin NX 16GB | 73.3 ms（265 token，FP16） | 10.5 TFLOPS | 约 85 ms；若该测试开了 Super 档，折回 G1 资料页写的 918 MHz 约 102–107 ms |
| AGX Orin 64GB | 34.3 ms | 22.4 TFLOPS | 约 40 ms |
| Thor T5000 | 10.9 ms | 70.5 TFLOPS | 约 13 ms |
| 本机 Xeon 单核，AMX BF16 [实验] | 640×480 用时 3.25 s | 0.27 TFLOPS，仅标称 12% | — |
| 本机 Xeon 单核，AVX-512 FP32 [实验] | 640×480 用时 9.18 s | 0.10 TFLOPS | — |

前三行来自 [TensorRT Edge-LLM v0.10.0 基准页](https://nvidia.github.io/TensorRT-Edge-LLM/0.11.1/user_guide/performance/performance-benchmarks.html)，**页面没有写功耗档**。后两行是随机权重、机器与他人共享，只看量级。

**局部规划器一步的估计** [推算]（1 张新图；下界按轨迹头 FP16，上界按论文做法保持 FP32）：

| 平台 | 512×288 | 640×352 | 640×480 | 不缓存、6 图、640×480（仅视觉塔） |
| --- | --- | --- | --- | --- |
| Orin NX，基准页状态 | 39–49 ms | 62–80 ms | 89–116 ms | 507 ms |
| Orin NX，按 918 MHz 折算 | 49–63 ms | 79–102 ms | 113–147 ms | 642 ms |
| AGX Orin 64GB | 18–23 ms | 29–37 ms | 42–54 ms | 237 ms |
| Thor T5000 | 6–9 ms | 9–15 ms | 13–22 ms | 75 ms |

结论：Orin NX 在 640×480 下 5 Hz 可行，要占约一半到四分之三的 GPU 时间；10 Hz 会占满 GPU，不可行。降低画布能换速度，但对精度的影响没有公开数据，必须自己评测。

### 1.6 官方论文实测（arXiv 2611.35914 表 8–10）[论文]

| 项目 | Thor T5000（MAXN） | RTX A6000 |
| --- | --- | --- |
| 记忆编码，18,846 点 / 3 块 | 3.002 s | 1.859 s |
| 单请求 | 378–629 ms | 218–383 ms |
| 其中视觉塔 | 约 24 ms/图 | 约 16 ms/图 |
| 其中语言解码（2–5 次整段前向） | 236–465 ms | 147–312 ms |
| 其中轨迹解码 | 约 117 ms | 约 55 ms |
| 峰值显存 BF16 | 18.07–18.16 GiB | 16.56–16.63 GiB |
| 局部规划器单步 BF16 / FP8 | 94.98 / 66.62 ms，0.93 / 0.66 GiB | 未给出 |

- 记忆增大时 Thor 上编码 / 请求：37,692 点 8.0 s / 730 ms，56,538 点 15.7 s / 874 ms。
- 局部规划器 95 ms 没有说明分辨率和图像数。它明显高于只编码 1 张图所需的时间（同一论文的视觉塔约 24 ms/图），更像每步编码了多张图、没有做逐图缓存 [推断]。若属实，Thor 上还有数倍的提速空间。
- 论文自己指出路线会切过占据栅格，建议执行前用实时深度和机器人足迹再查一遍。

本仓库现有基线（`fusion/results/local_planner.csv`，M1 Pro CPU 离线回放，P50/P95）：不缓存 2534/3505 ms；缓存 671/731 ms；缓存 + BF16 5732/5982 ms。M1 上 BF16 反而慢 8.5 倍；有 AMX 的 Xeon 上 BF16 比 FP32 快约 2.8 倍 [实验]。CPU 精度必须按机器选。

## 2. 推理框架、量化证据与 Jetson 实测

### 2.1 框架对 Qwen3.5 / Qwen3-VL 的支持（2026-12-23 核对）

| 框架（核对版本） | Qwen3.5 | Jetson Orin | 对我们最关键的限制 |
| --- | --- | --- | --- |
| [TensorRT Edge-LLM 0.12.1](https://nvidia.github.io/TensorRT-Edge-LLM/0.12.1/user_guide/getting_started/supported-models.html) | 官方支持 0.8B–27B，含图像 | 支持，要求 **JetPack 7.2** | Orin “does not run FP8 or FP4 model compute”，只有 FP16/INT8/INT4；KV 复用拒绝视觉双向注意力。有 [π0.5](https://nvidia.github.io/TensorRT-Edge-LLM/0.12.1/user_guide/examples/vla/pi05.html) 和 GR00T N1.7 拆图例程，最值得参考 |
| TensorRT-LLM `97fb301` | 预览，只列 Hopper / Blackwell / Rubin（release-notes.md:130） | 未列 | RTX 4060/4090（Ada）也未列 |
| vLLM `c1d9eef` | 支持 | 经 jetson-containers | 单请求场景优势小；GDN 前缀缓存要求块边界有状态检查点 |
| SGLang `f1377cc` | 有配方 | 容器注释只写 Spark 和 Thor | 同上 |
| llama.cpp `532f04b` | 原生 `src/models/qwen35.cpp` | 可用 | GDN 状态不能回退，靠检查点；`--checkpoint-min-step` 默认 8192 token，短前缀必须调小，否则整段重算 |
| ONNX Runtime GenAI `b42221e` | builder 支持，含打包视觉与 INT4 | 未见专门说明 | 视觉与 MTP（多 token 预测，一种投机解码）不能同开 |
| ONNX Runtime（CUDA / TensorRT / CPU EP） | 适合视觉塔和轨迹头这类静态图 | [Jetson AI Lab 索引](https://pypi.jetson-ai-lab.io/jp6/cu126/onnxruntime-gpu/)有 JetPack 6 的 GPU 包（1.23、1.24），**没有 JetPack 5 和 7 的目录** | 语言模型的 KV 和 GDN 状态要自己管 |
| [OpenVINO 2026](https://docs.openvino.ai/2026/about-openvino/release-notes-openvino.html) | 支持 Qwen3.5 与 Qwen3-VL | 用不上其 GPU | 只对 Intel 工作站有意义 |
| NanoLLM `3946278` | 无 | 是 | 2024-10-17 后停更，**不要用** |
| jetson-containers `271f90d` | 打包 vLLM 0.21.0、llama.cpp b9016、Edge-LLM | 是 | 适合当环境来源 |

**所有框架都不认识 LingBot-Navi 的空间记忆编码器**，只能覆盖视觉塔和标准 Qwen3.5 语言部分。

### 2.2 量化对精度的影响（公开证据）

| 对象 | 量化 | 结果 | 来源 |
| --- | --- | --- | --- |
| DINOv2-B/14 | INT8，朴素方法 | ImageNet 83.26 → **19.20** | [2510.04547](https://arxiv.org/abs/2510.04547) 表 2 |
| DINOv2-B/14 | INT8，PTQ4ViT / ERQ | 82.97 / 82.59 | 同上 |
| SigLIP2-B/16 | INT8，朴素 → PTQ4ViT / ERQ | 78.47 → 26.04 → 76.92 / 78.05 | 同上 |
| DINOv3 ViT-B/16 | TensorRT 量化 | kNN 99.75 → 99.26；AGX Orin 2.71 → 2.25 ms，只快 17% | [embedl](https://huggingface.co/spaces/embedl/Edge-Inference-Benchmarks) |
| Qwen3-VL-2B 视觉塔 | INT8 | A6000 上 30.2 → 8.3 ms | 2510.04547 表 6 |
| Qwen3-VL-8B 视觉塔 | FP8 | ChartQA 0.780 → 0.776–0.780（数据中心 Blackwell） | vLLM `docs/features/quantization/fp8_vit_attn.md` |
| Cosmos-Reason2-2B | W4A16 | 总分 52.64 → 51.73 | embedl |
| LingBot-Navi 全局 | BF16，换算子实现 | 路线偏移均值 3.42 cm | 论文 §4.5 |
| LingBot-Navi 全局 | FP8 | 均值 10.86 / P95 28.19 / 最大 32.15 cm；593 → 361 ms | 论文表 9 |
| LingBot-Navi 局部 | FP8 | 均值 1.61 / P95 5.88 / 最大 11.63 cm；95 → 67 ms | 论文表 9 |

由此：
- 默认 FP16/BF16。视觉塔不能直接转 INT8，中间层激活有离群值，必须用专门的 PTQ 方法加行走图像校准。
- INT8 在 Orin 上未必快 2 倍，标称比和实测差很多，先测再决定。
- 验收要看**航点偏移的 P95 和最大值**，不能只看问答准确率。FP8 全局路线最大偏 32 cm，与机器人安全余量同量级，执行前必须再查碰撞。

### 2.3 Jetson 公开实测（Edge-LLM v0.10.0，1 张图，265 个视觉 token、296 个 prefill token）[实测]

| 模型 | 平台 | 视觉塔 | prefill | 首 token ≈ 两者之和 | 解码 tok/s | GPU 内存 |
| --- | --- | --- | --- | --- | --- | --- |
| Qwen3.5-4B INT4 | Orin NX 16GB | 73.3 ms | 371.1 ms | 444 ms | 27.0 | 6433 MB |
| | AGX Orin 64GB | 34.3 ms | 197.5 ms | 232 ms | 47.3 | 6458 MB |
| | Thor（NVFP4） | 10.9 ms | 31.6 ms | 43 ms | 69.5，MTP 126.6 | 口径不同，不可比 |
| Qwen3.5-2B INT4 | Orin NX 16GB | 72.6 ms | 170.6 ms | 243 ms | 48.3 | 4718 MB |
| | Orin Nano 8GB | 133.4 ms | 306.8 ms | 440 ms | 29.6 | 4692 MB |
| Qwen3.5-0.8B INT4 | Orin NX 16GB | 25.1 ms | 121.0 ms | 146 ms | 95.3 | 2744 MB |
| Qwen3-VL-2B INT4 | Orin NX 16GB | 77.1 ms | 93.5 ms | 171 ms | 58.5 | 4533 MB |
| Qwen3-VL-4B INT4 | Orin NX 16GB | 77.4 ms | 217.2 ms | 295 ms | 31.7 | 6023 MB |

- 长提示很贵：Qwen3.5-4B 在 Orin NX 上 prefill 2048 token 要 2776 ms，AGX Orin 1370 ms，Thor NVFP4 95 ms。
- 不量化的 Qwen3.5-4B：AGX Orin 首 token 205 ms（854×480）、51.6 ms/token；Thor 97 ms、36.6 ms/token（embedl）。vLLM 下 Thor 56.1、AGX Orin 27.9 tok/s（[Jetson AI Lab](https://www.jetson-ai-lab.com/models/qwen3-5-4b/)）。

### 2.4 功耗

- 没有找到 Orin NX 上 VLM 推理的瓦数实测，上面的基准页也不写功耗档 → **待实机核实**（`tegrastats` 记录）。
- 模块功耗范围 [文档]：Orin NX 10–25 W（Super 档 40 W），[AGX Orin 15–60 W](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/)，[Thor T5000 40–130 W](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-thor/)；RTX 4060 整卡 115 W，RTX 4090 450 W。
- 降档代价很大：Orin NX 从 MAXN 降到 25 W，Pythia-1.4B 慢 2.1 倍、4-bit Pythia-1B 慢 1.6 倍（[2412.15352](https://arxiv.org/abs/2412.15352) 表 III）。
- AGX Orin 上 GPU 从 1301 降到 800 MHz，功率降约 28%、延迟增约 26%；内存降到 665 MHz，延迟增 370%（[2506.09554](https://arxiv.org/abs/2506.09554) §3.4）。省电先降 GPU 频率，**不要降内存频率**。

### 2.5 建议的导出路线 [推断]

1. 局部规划器导出成两个引擎：固定画布的视觉塔（FP16，批大小 1）和固定 token 上限的轨迹头（先 FP32，再试 FP16）。中间特征留在 GPU，按帧号缓存。
2. 原厂系统若是 JetPack 5.1.1，自带的是 [TensorRT 8.5.2 与 CUDA 11.4](https://developer.nvidia.com/embedded/jetpack-sdk-511)，Edge-LLM 用不了；这种情况先走 ONNX → TensorRT 8.5。能否成功导出**待验证**。
3. 全局模型拆成 5 个引擎：视觉塔、记忆编码、提示 prefill、单 token 增量解码、轨迹查询 + 流匹配。π0.5 例程就是按 visual / prefix / action 拆的。
4. 每个引擎都用同一批输入与 PyTorch 对比，记录航点偏移均值、P95、最大值，再决定精度。

## 3. KV cache 与前缀缓存

**序列顺序** [源码]：空间记忆 → 图像 → 文字问题 → 生成的 token 或轨迹查询。记忆在问题之前，所以可以当前缀。

1. **记忆 KV 只取决于记忆。** 协议名就叫 `memory_only_shared_prefix`（`navigation_transformer/checkpoint.py:33` 强制校验）。`encode_memory()` 只接收记忆 token，输出 8 个全注意力层各一份 `(k, v)`（`backbone.py:291-325`）；提示侧再拼接读取（`backbone.py:246-256`）。记忆 token 不经过那 24 个 GDN 层，也看不到问题。因此同一份记忆 KV 可以给任意图像、任意指令使用。
2. **官方 Python 接口没有用上。** `generate_joint()` 留了 `encoded_scenes` 与 `scene_memory_cache` 两个入口（`navigation_transformer/generation.py:54-55, 107-114`），但 `LingBotNavi.predict()` 没有传（`navigation_transformer/api.py:158, 188`），闭环评测也没有传。每个请求都重新编码记忆。
3. **解码也没有缓存。** `_run_branches()` 每生成一个 token 就把整段提示重跑 32 层（`joint.py:350-380`，GDN 层写死 `cache_params=None`，`backbone.py:375-379`）。Thor 上语言解码因此占请求时间的大头：5 次前向 453 ms。论文第二个 BF16 版本复用更多解码状态后，请求从 593 降到 466 ms。改成完整增量解码，语言部分可望降到 150–240 ms [推算：1 次整段 91 ms，加 4 个 token × 14–36 ms，后者取自 §2.3 的 Thor 解码速度]。
4. **CU-Seq（`cu_seqlens`）不妨碍前缀缓存。** 它只用来把块内注意力限制在各自的记忆块里，不会让记忆看到提示。
5. **联合注意力有两个限制。**
   - 图像 token 之间双向互看（`backbone.py:257-268`），所以缓存边界不能落在图像中间，整张图要一起缓存。
   - 记忆块之间也双向互看（`causal=False`，`backbone.py:318`），所以不能像聊天记录那样往后追加记忆。
6. **现成框架用不了。** Edge-LLM 0.12.1 的 [KV 复用支持矩阵](https://nvidia.github.io/TensorRT-Edge-LLM/0.12.1/user_guide/features/kv-cache-reuse.html)写明 “Vision-bidirectional attention or block diffusion → Rejected”。同表的 Alpamayo 一行支持“只读前缀页 + 动作侧私有 KV”，正是我们需要的形态，可作参考。

**用官方代码做的验证** [实验]：未修改的 `EgoBlockQwen35`，8 层微型随机权重，head_dim 与 RoPE 设置同官方。它只验证结构性质，不代表真实权重的精度或速度。

| 检验 | 结果 | 含义 |
| --- | --- | --- |
| 提示后追加 6 个文字 token，或再加 78 个轨迹查询 | 前缀位置输出差 0 | 提示侧前缀可复用 |
| 对照：改掉图像最后一个 token | 图像第一个 token 变 5.3e-3，图像前文字不变 | 图像必须整体缓存 |
| 自写增量解码（记忆 KV + 提示 KV + GDN 状态）对比官方整段重算 | 最大差 2.4e-7，输出均值量级 0.8 | 等价；差异来自 GDN 内部转 FP32（transformers 5.9.0 `modeling_qwen3_5.py:263, 335`） |
| 只改第 3 个记忆块，看第 1、2 块的 KV | 第 1 级不变，第 2 级起改变 | 记忆一变，最多省下第 1 级的块内层，其余全部重算 |

BF16 下换一种算子实现，路线就会偏几厘米（论文 3.42 cm），所以上真实权重后仍要量偏移。

**缓存体积** [推算]：记忆 KV 每 token 32 KiB（BF16）；18,846 个点加每块 1 个标记（`ego_blocks/model.py:19, 137`）共 18,849 token，为 589 MiB，56.5k token 约 1.77 GiB；提示 KV 同样 32 KiB/token；GDN 状态共 48 MiB（FP32）。

**建议的缓存键与生命周期**：
- 记忆 KV：键 = 记忆版本号。后台编好新版本再切换，至少留一个旧版本给在途请求。
- 提示前缀：键 = 记忆版本 + 图像帧号 + LoRA 路由。
- 结果里带上记忆版本号，供 §5.4 的有效性检查使用。

## 4. 系统层：并发、零拷贝、ROS 2、实时性

### 4.1 GPU 并发

- **所有网络放进同一个进程。** Jetson 的 GPU 同一时刻只执行一个上下文，多进程各开 CUDA 只是轮流占用（[论坛，NVIDIA 员工](https://forums.developer.nvidia.com/t/using-green-context-in-cuda-on-jetson-devices-with-ampere-architecture/330055)）。CPU 任务则相反，按故障隔离拆成多个进程。
- **共用 GPU 的代价很大。** AGX Orin 上 Qwen3-4B 空载 10.0 tok/s，同时跑 30 帧/秒的感知负载时只剩 5.9 tok/s（[2611.26858](https://arxiv.org/abs/2611.26858) §4）[论文]。单独测出的模型耗时不能直接用来做整机预算。
- **每线程一个 ExecutionContext，用非默认流。** TensorRT 对象一般不是线程安全的；同一引擎可创建多个 context；默认流会引入额外同步（[TensorRT 文档](https://docs.nvidia.com/deeplearning/tensorrt/latest/architecture/how-trt-works.html)）。
- **流优先级只是缓解。** `cudaStreamCreateWithPriority` 数字越小越优先，只影响计算核、不影响拷贝（[CUDA API](https://docs.nvidia.com/cuda/cuda-runtime-api/group__CUDART__STREAM.html)）；高优先级任务仍要等正在运行的核让出资源。
- **长任务主动切片。** 记忆编码按 8 级拆开提交，级间让出 GPU [推断]。
- **分区功能看平台。** MIG 只在 Thor 上有；MPS 在 Jetson 上要 JetPack 6.1 以上（[论坛，NVIDIA 员工](https://forums.developer.nvidia.com/t/jetson-orin-with-jetpack6-1-support-mps/317978)）；green context（把 GPU 计算单元静态分给不同任务）[官方博客](https://developer.nvidia.com/blog/whats-new-in-cuda-toolkit-13-0-for-jetson-thor-unified-arm-ecosystem-and-more)只宣布给 Thor，而且[文档](https://docs.nvidia.com/cuda/cuda-programming-guide/04-special-topics/green-contexts.html)写明“concurrent execution of independent GPU work is not guaranteed”。Orin 上不要依赖这些做安全隔离。
- 由此得出一条设计原则：**障碍检测与制动必须能只靠 CPU 完成**，GPU 被大模型占满时仍然工作。

### 4.2 内存与零拷贝

| 场景 | 做法 | 依据 |
| --- | --- | --- |
| Jetson 上 CPU 与 GPU 共享数据 | pinned memory。**安全路径不用 unified memory** | Orin 为 I/O 一致；unified memory 的软件一致性“by nature non-deterministic”（[CUDA for Tegra](https://docs.nvidia.com/cuda/cuda-for-tegra-appnote/index.html)） |
| 同一进程内的 ROS 2 节点 | 组件容器 + `use_intra_process_comms(true)` + `std::unique_ptr` 发布 | 一对一真零拷贝，一对多会拷贝（[文档](https://docs.ros.org/en/humble/Tutorials/Demos/Intra-Process-Communication.html)） |
| 跨进程的图像与点云 | 自建共享内存环形缓冲：定长槽位 + 序号 + 采集时间戳，DDS 只发索引 | [推断]，理由见下一行 |
| ROS 2 loaned messages | **不用** | rmw_cyclonedds 不支持；只支持定长类型，PointCloud2 和 Image 不行；订阅端借用默认关闭且不安全（[文档](https://docs.ros.org/en/humble/How-To-Guides/Configure-ZeroCopy-loaned-messages.html)） |
| iceoryx / Agnocast | 暂不用 | CycloneDDS + iceoryx 要自行编译且只零拷贝定长类型；[Agnocast](https://arxiv.org/abs/2506.16882) 支持变长类型，可作后续选项 |
| NITROS | 换到 JetPack 6 以上再考虑 | 所有 NITROS 节点必须在同一进程（[文档](https://nvidia-isaac-ros.github.io/v/release-3.2/concepts/nitros/index.html)） |
| NvBufSurface / Argus | 只对 CSI/GMSL 相机有用 | 原厂 D435i 走 USB，图像先到 CPU 内存 [推断] |

### 4.3 ROS 2 / DDS 建议 QoS

| 数据 | 可靠性 | 历史深度 | 其他 |
| --- | --- | --- | --- |
| RGB、深度 | BEST_EFFORT | KEEP_LAST 1 | lifespan 200 ms |
| 雷达（给障碍检测） | BEST_EFFORT | KEEP_LAST 1 | deadline 2 倍周期 |
| 雷达（给 LIO） | BEST_EFFORT | KEEP_LAST 5 | LIO 需要连续帧 |
| IMU | BEST_EFFORT | KEEP_LAST 200（1 s） | **不能设成 1**，积分不能缺样 |
| 模型轨迹、局部障碍图 | RELIABLE | KEEP_LAST 1 | 轨迹的 lifespan = 有效期 |
| 全局路线、静态外参 | RELIABLE + TRANSIENT_LOCAL | KEEP_LAST 1 | 晚加入的节点也能拿到 |
| 急停、心跳 | RELIABLE | KEEP_LAST 1 | 另设独立超时，不只靠 DDS |

QoS 语义见 [ROS 2 文档](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)；具体深度和时限是我的建议 [推断]。发布端 BEST_EFFORT 配订阅端 RELIABLE 不会匹配，收不到数据。

网络侧：
- **机器人 DDS 域和对外通信分开。** 机器人侧固定 CycloneDDS 0.10.2（11.x 会让 0.10.2 对端崩溃，见 `g1-interfaces.md`）；跨机走独立的窄通道，只传压缩图像、位姿和结果。
- Wi-Fi 上传大消息会因 IP 分片丢失而卡住，内核默认要等 30 s 才清掉残片。[官方建议](https://docs.ros.org/en/humble/How-To-Guides/DDS-tuning.html)：BEST_EFFORT；`net.ipv4.ipfrag_time=3`；`net.ipv4.ipfrag_high_thresh=134217728`；CycloneDDS 接收缓冲 ≥ 10 MB 并调大 `net.core.rmem_max`。
- 若跨机用 rmw_zenoh：默认只配 TCP，BEST_EFFORT 也走可靠传输；`KEEP_ALL + RELIABLE` 会阻塞发布端（[设计文档](https://raw.githubusercontent.com/ros2/rmw_zenoh/rolling/docs/design.md)）。

### 4.4 CPU 调度与实时内核

- **推理线程数不能超过独占核数。** 本机负载 12 时，2048² FP32 矩阵乘 1 线程 143 ms，4 线程 9867 ms，慢 69 倍（OpenMP 自旋互相抢核）[实验]。
- ONNX Runtime CPU 线程默认自旋，与实时线程同机时设 `session.intra_op.allow_spinning=0`（[文档](https://onnxruntime.ai/docs/performance/tune-performance/threading.html)）。
- 先用 `taskset` / cpuset 和 SCHED_FIFO（优先级不要用 99），再考虑 `isolcpus`、`nohz_full`、`rcu_nocbs`；至少留 1 个核给系统（[Holoscan](https://docs.nvidia.com/holoscan/sdk-user-guide/performance/performance-considerations)）。
- **PREEMPT_RT 先不上。** NVIDIA 标注为 [Developer-Preview](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html)；Orin NX 有[启动失败](https://forums.developer.nvidia.com/t/rt-kernel-boot-failure-on-jetson-orin-nx-jetpack-6-2/354731)、RT 内核下有 [CUDA 801 错误](https://forums.developer.nvidia.com/t/cuda-error-801-with-rt-kernel-nvbuild-sh-r-on-jetpack-6-2-2-expected-behavior/374926)的报告。我们的安全链路预算是几十毫秒，普通内核加隔离应该够用 [推断]，用 `cyclictest` 实测后再定。

可直接试的配置（**没有在真机上试过**，改之前先备份原值）：

```bash
# 仅当跨机走 DDS 时需要（数值来自 ROS 2 DDS 调优文档）
sudo sysctl -w net.ipv4.ipfrag_time=3 net.ipv4.ipfrag_high_thresh=134217728 net.core.rmem_max=2147483647
# CycloneDDS：export CYCLONEDDS_URI=file:///path/cyclonedds.xml，文件内容
#   <CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any"><Internal>
#     <SocketReceiveBufferSize min="10MB"/></Internal></Domain></CycloneDDS>
# 推理进程：线程数等于独占核数，空闲时不自旋
OMP_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE taskset -c 6 <推理进程>
# 安全进程：独占一个核，实时优先级低于 99
taskset -c 2 chrt -f 80 <安全进程>
```

### 4.5 机载进程划分起点（Orin NX 8 核，[推断]，需按实测调整）

| 核 | 进程 | 调度 | 说明 |
| --- | --- | --- | --- |
| 0 | 系统、原厂服务、日志 | 默认 | 不隔离 |
| 1 | 雷达与 IMU 接收、打时间戳 | SCHED_FIFO 中 | 用 C++；Python 回调不适合 ≥ 500 Hz |
| 2 | 障碍检测、安全监督、控制适配 | SCHED_FIFO 高 | 独立进程，不链接 CUDA |
| 3–4 | LIO | 默认，绑核 | 2 线程 |
| 5 | RGB 投影着色、局部地图 | 默认，绑核 | 过载时先丢它 |
| 6 | GPU 推理宿主（局部规划器） | 默认，绑核 | 单槽最新帧 |
| 7 | 跨机通信、可视化 | 低优先级 | 断网不影响其他核 |

## 5. 异步推理与延迟补偿

### 5.1 先分清推理耗时和观测年龄

控制器以 100 Hz 读取最新一条结果时，那条结果对应的图像有多旧 [仿真，纯时序，脚本 `age_sim.py`]：

| 场景（推理 P50/P95） | 只取最新帧：年龄 P50 / P95 / 最大 | FIFO 队列运行 60 s：年龄 P50 / 最大 |
| --- | --- | --- |
| M1 Pro 现状 671/731 ms，200 ms 采样 | 1110 / 1440 / 1640 ms | 23 / 43 s |
| Orin NX 估计 120/150 ms，相机 30 Hz | 197 / 268 / 345 ms | 24 / 44 s |
| 同上，相机 10 Hz | 230 / 310 / 410 ms | 6 / 11 s |
| Thor 95/105 ms，相机 30 Hz | 159 / 207 / 243 ms | 21 / 39 s |
| 局域网 384/450 ms + 25 ms 传输 | 619 / 820 / 976 ms | 30 / 55 s |

近似公式：P50 ≈ 1.5L + T/2，最坏 ≈ 2L + T（L 推理耗时，T 相机周期）。以上不含相机曝光与传输。

- **队列长度必须是 1**，新帧覆盖旧帧。
- **官方接口的时间是假的** [源码]：`timestamp = step * observation_interval_s`（`local_planner/api.py:100`），帧龄由它推出并送进模型（`:109`），参考图也按步数而不是时间刷新（`:101`）。丢帧或步长不均匀时，模型看到的“几秒前”就错了，接口也没有真实时间戳参数。需要一份改过的 `step()`，传入采集时刻。
- 官方闭环用标准输入输出做同步 JSON 通信，超时 900 s（`close_loop_test/common/client.py`），只适合仿真。

### 5.2 已有方法对比

机械臂或固定基座的动作块方法。它们都**不做**几何重锚定，不看地图与障碍，不考虑位姿不确定度，也没有安全保证：

| 方法 | 补偿什么 | 关键假设 | 需重训？ | 数字 [论文] |
| --- | --- | --- | --- | --- |
| [RTC](https://arxiv.org/abs/2506.07339) | 新旧动作块衔接 | 流匹配/扩散模型，旧块前段仍有效 | 否，推理时修补 | π0.5 推理 76 → 97 ms |
| [训练时 RTC](https://arxiv.org/abs/2512.05964) | 同上 | 延迟 ≤ 200 ms | 是 | 端到端 108 ms，推理时 RTC 为 135 ms（远程 H100） |
| [VLASH](https://arxiv.org/abs/2512.01031) | 本体状态滞后 | 已下发动作会准确执行 | 微调 | 最大反应延迟最多降 11.8 倍（随版本不同） |
| [FutureRTC](https://arxiv.org/abs/2607.24008) | 视觉滞后 | 短时视觉变化可预测 | 只训小模块 | 增加 3.04 ms |
| [A2C2](https://arxiv.org/abs/2509.23224) | 块内动作变旧 | 有同分布示教数据 | 只训校正头 | 每个控制步修正 |
| [BID](https://arxiv.org/abs/2408.17355) | 一致性与反应性的矛盾 | 能多次采样 | 否 | 算力约翻倍 |
| [SmolVLA / LeRobot 异步](https://huggingface.co/docs/lerobot/main/async) | 等待停顿 | 重叠动作可加权平均 | 否 | 默认块长 50、阈值 0.7 |
| [FASTER](https://arxiv.org/abs/2603.19199) | 首个动作的延迟 | 近端动作可先去噪 | 微调 | 首动作 1 步采样 |
| [DynamicVLA](https://arxiv.org/abs/2601.22153) | 感知到执行的间隙 | 过期前缀可直接丢 | 是 | A6000 上 226 ms/块 |

移动机器人与导航：

| 方法 | 补偿什么 | 几何重锚定 | 看当前障碍 | 位姿不确定度 | 需重训？ | 安全性 | 数字 [论文] |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [AsyncShield](https://arxiv.org/abs/2604.24086) | 云端推理 + 网络 | **有**，历史位姿插值 + SE(2) | 2D 雷达 | 假设可忽略 | 基座否，边缘策略要 RL | 期望代价约束，非硬保证 | 去掉重锚定，成功率 76.7% → 36.7%（仿真） |
| [X-Nav](https://arxiv.org/abs/2611.17598) | 推理 + 网络 | **有**，目标固定在里程计系 | 独立避障 20 Hz | 无 | 自训模型 | 无保证 | 双足真机，目标 1–2 Hz |
| [Slow Brain, Fast Planner](https://arxiv.org/abs/2606.20458) | VLM 数秒延迟 | **有**，里程计 | 候选由规划器给出 | 无 | 否 | 继承规划器，5 s 硬超时 | 5 s 延迟仍 > 80%（仿真） |
| [DiffWAM](https://arxiv.org/abs/2609.39763) | 1.08 s 流水线 | **有**，重对齐 | 重新验证，否则拒绝 | 无 | 自训 | 承诺轨迹到期前刹停，非保证 | 无人机，Thor |
| [Staleness Deadlines](https://arxiv.org/abs/2611.26858)（2026-11） | 机载大模型思考几十秒期间，旧计划还能跟多久 | 无，仿真中状态已知 | 已跟踪行人 + 墙 | 只含跟踪偏差，不含定位误差 | 否 | **共形预测给出统计保证**（要求与标定数据同分布），到点由时钟触发刹停；**只在仿真中验证** | 8.1 万次仿真任务；机器人停下后仍有 23–32% 被不避让的行人碰到 |
| [NeuroSafeNav](https://arxiv.org/abs/2612.10030)（2026-12） | 旧航点与 VLM 上下文变旧 | **有**，里程计 | 几何清距 + 能否刹停 | 无，作者列为后续工作 | 否，建在 TIC-VLA 上 | 启发式，无误差界；年龄上限随风险缩短 | 仿真：碰撞率 20.2%，作者复跑的 TIC-VLA 为 37.6% |
| [EgoNav](https://arxiv.org/abs/2604.00416) | 推理耗时 | 按时间丢弃已过去的步 | 学习式 | 无 | 自训 | 无 | **G1**：Orin NX + 局域网 Thor，约 2 Hz |
| [TIC-VLA](https://arxiv.org/abs/2602.02459) | VLM 延迟 | 隐式，延迟与自运动作输入 | 学习式 | 无 | 是 | 无 | **Orin NX 25 W**：动作 120 ms、VLM 4.8 s，Go2 真机成功率 0.75 |
| [AsyncVLA](https://arxiv.org/abs/2602.13476) | 工作站大模型延迟 | 隐式 | 学习式 | 无 | 是 | 无 | 真机延迟最高 6 s |
| [AceVLN](https://arxiv.org/abs/2611.27255) | 隐变量失配 | 无，外推隐变量 | 无 | 无 | 否 | 无 | 按漂移熵决定何时请求云端 |
| [LiveVLN](https://arxiv.org/abs/2604.19536) | 走走停停 | 无 | 无 | 无 | 否 | 无 | 等待时间最多降 77.7% |
| [DualVLN](https://arxiv.org/abs/2512.08186) / InternVLA-N1 | 慢系统 2 Hz、快系统 30 Hz | 隐式，旧隐变量配新图 | 学习式 | 无 | 是 | 无 | 7B + 小型 DiT |
| [AlphaAdj](https://arxiv.org/abs/2603.21142) | VLM 信号过期 | 不涉及轨迹 | 几何 CBF（控制屏障函数） | 无 | — | 过期 1.8 s 退回纯几何 | VLM 往返均值 0.158 s |

另有 [SaferPath](https://arxiv.org/abs/2603.01898)：把现成端到端导航模型（ViNT、NoMaD）的轨迹当参考，再由带安全约束的优化器修正，做法与 §5.4 第 4 条相同，但没有处理预测过期的问题。

只提供保证、不处理学习轨迹延迟的：[SEER](https://arxiv.org/abs/2612.09158)（机械臂，共形余量）；[Keep the Geometry](https://arxiv.org/abs/2612.10264)（相对位姿不确定度下的间隙下界，假设静态环境）；Caging VLN（G1 真机，有碰撞定理，但明确排除定位误差与延迟，见 `novelty-search.md` C10）。

TIC-VLA 还有一条值得记住：远程 A6000 比笔记本 RTX 4060 快得多，成功率却是 0.80 对 0.85，作者归因于通信开销。**换更快的远程 GPU 不等于导航更好。**

### 5.3 对我们的问题：哪些解决了，哪些没有

问题是：旧观测上的轨迹 → 用历史位姿和当前位姿重锚定 → 判断还能不能用。

| 子问题 | 状态 | 依据 |
| --- | --- | --- |
| 换算到当前机体系（平面、里程计可信） | **已解决** | AsyncShield、X-Nav、Slow Brain |
| 按年龄衰减、超时作废 | **已解决**，但阈值是经验值 | Slow Brain 5 s、AlphaAdj 1.8 s；NeuroSafeNav 随风险缩短 |
| “重新验证，否则拒绝；到点刹停”的流程 | **已解决（有前提）** | DiffWAM 无形式化界；Staleness Deadlines 有共形保证，前提是计划来自图规划器、机器人与行人状态已知 |
| 由年龄推限速 | **已有公式** | MAVBench / F-1、CORE（`novelty-search.md` C3） |
| 位姿增量协方差进入间隙检查 | **部分**：只用于地图，不用于模型预测。雷达定位正常时也**不是主要误差**：2 s 内位移误差 P95 19–35 mm | Keep the Geometry；误差数字来自 `novelty-search.md` 实验 E-P1（公开四足数据，非 G1） |
| 步态晃动（SE(3)）对重锚定的影响 | 未找到 | — |
| 回环使 map→odom 跳变后，学习得到的旧路线怎么迁移 | 未找到 | — |
| 空间记忆版本与当前地图不一致时，结果还能不能用 | 未找到 | — |
| 学习轨迹自身误差随年龄如何增长（标定曲线） | 未找到 | — |
| 对**学习模型的开环轨迹**，把上面几项合成一个判据并给出漏检率 | **未找到** | 可能的机会；是否成立以 `novelty-search.md` 最终结论为准 |

观测之后新出现的障碍可借用 PASSAVOID、OA-MPC 的最坏情形可达集，不能算原创。

### 5.4 建议的工程做法 [推断，待实验验证，不是安全保证]

每条结果必须携带：`t_capture`、`T_odom_body(t_capture)`、`memory_version`、`map_epoch`（回环一次加 1）、`t_expire`、模型与精度标识。

使用规则（前三条是检查，任一不过就丢弃并交回传统规划器）：
1. 年龄不超过上限；`map_epoch` 一致，或能用已知的回环修正换算。
2. 用里程计位姿缓冲插值，换算到当前机体系；去掉已经走过的部分。
3. 沿机器人足迹扫掠检查**当前**局部障碍图，要求每一点的间隙不小于 `机器人半径 + k·位姿增量标准差 + 模型误差(年龄) + 行人速度上限 × 剩余时间`；停车距离之外的未知区域按障碍处理。
4. 通过后也只作为参考路线交给传统局部规划器，不直接变成速度指令。
5. 停车由时钟触发，不等模型：到 `t_expire` 仍没有通过检查的新轨迹，就交回传统规划器；它也找不到可行轨迹就刹停。

其中“模型误差(年龄)”最关键，要用回放数据标定，目前没有数；位姿那一项在雷达定位正常时只有几厘米。

## 6. 五种部署方案

### 6.1 带宽（按公式计算，[推算]）

| 数据 | 带宽或大小 | 算法 |
| --- | --- | --- |
| MID-360 原始 UDP | 23.0 Mbps，含包头 23.7 | 2083 包/s × 1380 B |
| PointCloud2（22 B/点） | 35.2 Mbps | 200,012 点/s |
| RGB 原始 640×480 | 10 Hz 73.7，30 Hz 221 Mbps | 3 B/像素 |
| RGB 原始 1280×720 | 10 Hz 221，30 Hz 664 Mbps | 同上 |
| 深度原始 640×480，30 Hz | 147 Mbps | 2 B/像素 |
| JPEG 640×480 | 5 Hz 3.1，10 Hz 6.1 Mbps，约 77 KB/张 | 假设 2 bit/像素 |
| JPEG 1280×720，10 Hz | 18.4 Mbps | 同上 |
| H.265 1280×720，30 Hz | 1.4–5.5 Mbps | 假设 0.05–0.2 bit/像素 |
| 视觉塔特征 640×480 | **1.54 MB/张**，5 Hz 61 Mbps | 300 × 2560 × FP16 |
| 投影到 384 维后的特征 | 0.23 MB/张，5 Hz 9.2 Mbps | 300 × 384 × FP16 |
| 记忆 KV，一次性 | 4.9 Gbit；300 Mbps 下 16 s，千兆网 5 s | 18,846 token × 32 KiB |
| 局部轨迹结果，10 Hz | 0.04 Mbps | 10 × 7 × FP32 + 200 B 头 |
| 局部障碍图 10×10 m、5 cm，10 Hz | 12.8 Mbps | 200 × 200 × FP32 |

- **传图不传特征。** 特征比 JPEG 大约 20 倍，投影后仍大 3 倍。
- **不要跨机传 KV**，远端自己编码记忆。
- 压缩影响精度：JPEG 和 H.265 的失真对 LingBot-Navi 的影响没有公开数据，先从高质量 JPEG 开始。

### 6.2 对比

| | A 机载独立 | B 机器人背负边缘计算机 | C 外部 RTX 工作站 | D 机载 + 局域网 GPU 异步 | E 完全离线轻量 |
| --- | --- | --- | --- | --- | --- |
| 硬件 | G1 自带 Orin NX 16GB | 另加 Orin NX / AGX Orin 64GB / Thor | RTX 4090 24GB 起 | 自带 Orin NX + 局域网 RTX 或 Thor | 自带 Orin NX |
| 局部规划器 | 5 Hz 可行 | AGX Orin 10 Hz | 可行 | 机载或远端 | 可选 |
| 全局模型 | **放不下** | AGX Orin 装得下：请求约 1.2–2.0 s、记忆约 9 s [推算]；Thor 见 §1.6；Orin NX 不行 | 4090 装得下：请求约 100–290 ms [推算]；**4060 8GB 装不下** | 同 C 或 Thor | 不用，改检测器 + 小模型 |
| 主要瓶颈 | GPU 时间与 16 GB 共享内存 | 供电、散热、重量 | **断网即失明** | 网络抖动、版本一致性 | 语义能力弱 |
| 上行带宽 | 0 | 机内千兆网线，可传原始图 | 约 30–45 Mbps（雷达 + JPEG） | 3–20 Mbps（JPEG + 位姿） | 0 |
| 内存预算 | 见 §6.3 | BF16 全局 18 GiB + 其他 | 显存 17–18 GiB | 机载约 5–8.5 GB + 远端 18 GiB | 机载约 9–13 GB |
| 计算功耗 | 10–25 W（Super 40 W） | 再加 15–60 W 或 40–130 W | 机载约 10 W；远端 450 W 级，不占机器人电池 | 机载 10–25 W | 10–25 W |
| 难度 | 中 | 中高，有机械和供电改造 | 低，但不能当产品形态 | 中 | 中低 |
| 先例 [论文] | TIC-VLA 在 Orin NX | EgoNav 的 Thor | AsyncVLA | AsyncShield、X-Nav、EgoNav | 2603.07928：G1 上 LIO + 高程图全机载 |

补充：
- **供电** [文档]：G1 对外 24 V/5 A（120 W）和 12 V/5 A（60 W），另有电池直出（[资料页](https://docs.quadruped.de/projects/g1/html/g1_overview.html)）。AGX Orin 可用 24 V 口；Thor 满载 130 W 超出，需限功率或走电池直出。
- **RTX 4090 的估计**由 A6000 换算：下界按 FP16 稠密算力比（154.8 → 330.3 TFLOPS），上界按显存带宽比（768 → 1008 GB/s），A6000 数据见 [NVIDIA 白皮书](https://images.nvidia.com/aem-dam/en-zz/Solutions/technologies/NVIDIA-ADA-GPU-PROVIZ-Architecture-Whitepaper_1.1.pdf)。
- **E 的语义部分**：RT-DETR 在 Orin Nano Super 上 39.5 fps、AGX Orin 87 fps；开放词汇 Grounding DINO 分别为 5.7 和 13.6 fps（[Isaac ROS 性能表](https://nvidia-isaac-ros.github.io/performance/index.html)，表中没有 Orin NX）。语言解析可用 Qwen3.5-2B INT4（Orin NX 48 tok/s、4.7 GB）。小模型空间能力明显更弱：CountBench 4B 0.91、2B 0.80、0.8B 0.63（embedl）。

### 6.3 G1 机载 Orin NX 能给用户用多少

| 项目 | 状态 | 依据 |
| --- | --- | --- |
| 型号 | Orin NX 16 GB | 本仓库实机记录 `docs/early-experiments.md:11` |
| CPU / GPU 频率 | 8 核 A78AE 2 GHz；GPU 最高 918 MHz，即 15 TFLOPS FP16 | 第三方[资料页](https://docs.quadruped.de/projects/g1/html/g1_overview.html)，该页注明出厂模块可能更高 → **待实机核实** |
| 用户可用哪台 | 只有 PC2 开放，运控机 PC1 不开放 | 同上 |
| 系统版本 | 可能是 JetPack 5.1.1（Ubuntu 20.04，CUDA 11.4） | 第三方转载的镜像文件名 → **待实机核实** `cat /etc/nv_tegra_release` |
| 原厂服务占用的 CPU、内存、GPU | **未找到公开数字** | 待实机核实：`tegrastats`、`free -h`、`systemctl list-units` |
| 能否刷新系统 | 社区不建议（定制载板），也有人刷成 JetPack 6 | [MYBOTSHOP 论坛](https://forum.mybotshop.de/t/unitree-g1-ubuntu-22-04-based-unitree-g1-software/1850)、[GR00T-WholeBodyControl](https://nvlabs.github.io/GR00T-WholeBodyControl/getting_started/installation_deploy.html) |

系统版本决定能用什么：Edge-LLM 要 JetPack 7.2；MPS 要 6.1+；Super 档要 6.2+；NITROS 要 6+。

**内存预算**（16 GB 与 CPU 共享）[推算 / 推断]：

| 组件 | 估计 |
| --- | --- |
| 系统 + 原厂服务 | 2–4 GB，待实机核实 |
| LIO、局部地图、着色 | 2–3.5 GB（FAST-LIVO2 实测 2.5 GB，见 `fusion-survey.md`） |
| 局部规划器 | 0.93 GiB（论文 Thor BF16） |
| 小计 | 约 5–8.5 GB |
| 若再加整套全局模型（INT4 语言 + FP16 空间块 + 记忆 KV） | 另需约 9.8 GiB（10.5 GB），合计约 15.5–19 GB，**不可行** |

### 6.4 推荐与退化顺序

采用 D，并保证每一级都能独立工作：
1. **正常**：远端全局路线 + 机载局部规划器 + 传统避障。
2. **断网或全局超时**：沿用最后一条仍通过检查的路线，机载局部规划器继续。
3. **局部规划器超时或 GPU 异常**：传统局部规划沿路线走。
4. **定位失效或障碍数据过期**：停车，等待人工接管。

第 3、4 级只用 CPU。上真机前应依次拔网线、杀 GPU 进程、停雷达，各验证一次。

## 7. 延迟预算表

目标值是设计要求，不是已达到的性能。

| 环节 | P50 | P95 | 依据 | 超限怎么办 |
| --- | --- | --- | --- | --- |
| 雷达攒帧（50 Hz 子帧） | 10 ms | 20 ms | 10 Hz 打包时最早的点已有约 100 ms 年龄（`fusion-survey.md`），驱动可到 100 Hz | — |
| 雷达传输 | 1 ms | 3 ms | 包间隔 P99 1.55 ms、最大 2.35 ms（`fusion-survey.md`，公开数据） | 统计丢包 |
| 去畸变 + 障碍图更新（用 IMU 预测位姿） | 5 ms | 15 ms | 43k 点高程图在 Xavier 上 6.86 ms（`fusion-survey.md`） | 跳过本子帧 |
| 等待安全循环（50 Hz） | 10 ms | 20 ms | 周期 20 ms | — |
| 安全检查与制动决策 | 2 ms | 5 ms | 目标，待测 | — |
| 指令下发 | 2 ms | 10 ms | 本机回环 RTT P50/P95/最大 1.3/3.7/5.8 ms（`g1-interfaces.md`），真机待核实 | 指令自带 0.3–0.5 s 有效期（`g1-interfaces.md`） |
| **安全链路合计** | **≤ 60 ms** | **≤ 120 ms** | 逐项相加 30 / 73 ms，其余留给调度抖动 | 停车 |
| LIO 更新（10–20 Hz，不在安全链路上） | 25 ms | 50 ms | FAST-LIVO2 桌面雷达部分 17 ms、ARM 整帧 78 ms（含图像） | IMU 外推，超过 200 ms 判定位失效 |
| 时间同步残差 | 1 ms | 3 ms | 每 1 ms 约 0.2–0.9 像素；5 ms 内影响小（`fusion-survey.md`） | 暂停着色 |
| 相机曝光中点到帧可用 | 35 ms | 50 ms | 读出约 16.5 ms + USB，[推断]，**待实机核实** | — |
| 图像送到 GPU | 1 ms | 3 ms | 同进程零拷贝或共享内存 | — |
| RGB 着色 | 10 ms | 25 ms | FAST-LIVO2 图像部分 12.9 ms（i7） | 丢帧 |
| 局部规划器推理，Orin NX / AGX Orin / Thor | 120 / 50 / 95 ms | 150 / 70 / 110 ms | §1.5 推算；Thor 为论文 94.98 ms | 丢弃结果 |
| 重锚定 + 有效性检查 | 1 ms | 3 ms | 目标，待测 | 拒绝 |
| 传统局部规划（10–20 Hz） | 10 ms | 30 ms | 目标，待测 | 用上一条已验证轨迹，否则停 |
| **局部学习轨迹被使用时的观测年龄**（Orin NX） | **≤ 250 ms** | **≤ 350 ms** | §5.1 的 197/268 加相机 35/50 | > 500 ms 作废 |
| 局域网往返（JPEG 上行） | 10 ms | 50 ms | 目标；AsyncShield 实测 Wi-Fi 往返约 200 ms，差环境按 200 设计 | 300 ms 无心跳判断网 |
| 全局请求，Thor / A6000 级 | 600 / 400 ms | 1000 / 600 ms | 论文 378–629 / 218–383 ms 加网络 | 沿用旧路线 |
| 记忆重编码（后台），Thor / A6000 | 3.0 / 1.9 s | 4 / 3 s | 论文，18.8k 点 | 继续用旧版本 |

这些数字意味着什么（制动减速度假设 1 m/s²，**真机制动能力待核实**）：

| 速度 | 安全链路 P95 120 ms | 学习轨迹 P95 350 ms | M1 Pro 现状 P95 1440 ms |
| --- | --- | --- | --- |
| 0.5 m/s | 反应 0.06 m，停下共 0.19 m | 走过 0.18 m | 走过 0.72 m |
| 0.8 m/s | 反应 0.10 m，停下共 0.42 m | 走过 0.28 m | 走过 1.15 m |

转弯更敏感：以 1 rad/s 转身，200 ms 旧的轨迹偏约 11°，2 m 外横向差约 0.4 m。所以重锚定必不可少。

**怎样统计**：每条消息记 5 个时刻（采集、到达、出队、算完、发布），统一单调时钟；报告 P50/P95/P99/最大、丢帧率和**使用时的观测年龄**，不只报 FPS；连续跑 30 分钟以上，同时记录温度与频率。

## 8. 没有解决的问题

**待实机核实**
1. PC2 的 JetPack 版本、功耗档、GPU 实际频率、原厂服务占用。
2. D435i 从曝光到可用的真实延迟；运控对速度指令的响应滞后与制动距离；`SetVelocity` 的有效期是否被固件严格执行。
3. 机器人 Wi-Fi 的真实往返、抖动和丢包。
4. Orin NX 上局部规划器的真实耗时与功耗（本文全是推算）。

**需要实验**
5. 降低画布、JPEG 压缩、INT8 对航点偏移和闭环成功率的影响。
6. 用真实权重验证增量解码的路线偏移。
7. 视觉塔能否在 TensorRT 8.5.2（JetPack 5.1.1）上导出。
8. 模型误差随观测年龄的增长曲线（§5.4 第 3 条需要它）。

**未找到**
9. Orin NX 上 VLM 推理的瓦数实测。
10. LingBot-Navi 在 Orin 系列上的任何公开实测。
11. InternVLA-N1 独立技术报告全文（下载失败）。文中只用了 DualVLN 论文；“预览版同步约 2 Hz、正式版异步”来自模型卡的检索摘要。

## 附：复现

临时目录 `/tmp/claude-0/s/952302915169/scratchpad/deployment-latency/scripts/`，会话结束可能被清理。

| 脚本 | 作用 | 命令 |
| --- | --- | --- |
| `flops.py` | 参数量与 MAC 解析式 | `python3 -I flops.py` |
| `bounds.py` | 耗时下限、带宽 | `python3 -I bounds.py` |
| `age_sim.py` | 观测年龄仿真（正态抖动，单线程连续推理） | `python3 -I age_sim.py` |
| `prefix_test.py` | 前缀复用与增量解码验证 | `../venv/bin/python prefix_test.py`（torch 2.8.0+cpu、transformers 5.9.0，需要 lingbot-navi 源码） |
| `bench_vit1.py` | 同构视觉塔单核 CPU 耗时，随机权重 | `../venv/bin/python bench_vit1.py` |

本机为 4 核 Xeon 2.3 GHz（支持 AMX），实验期间负载 8–13，CPU 耗时只看量级。
