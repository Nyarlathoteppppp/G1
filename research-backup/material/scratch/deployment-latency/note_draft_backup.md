# 有限算力与真实延迟下部署 LingBot-Navi 类模型：工程调研

> 状态：写作中（边做边写，2026-12-23）。标签约定：**[源码]** 源码确认；**[实验]** 本机实验确认；**[论文]** 论文/官方声称；**[推算]** 由规格推导，未测；**[推断]** 作者判断。
> 源码 commit：lingbot-navi `3036732`、lingbot-map-v2 `27cf2bd`。

## 0. 先看结论

（最后汇总）

## 1. 模型结构与计算量

（进行中）

## 3. KV cache / 前缀缓存（源码结论，已确认）

1. **空间记忆就是固定前缀，且官方协议名就叫 `memory_only_shared_prefix`** [源码]。`checkpoint.py` 的 `validate_metadata` 强制 `memory_conditioning == "memory_only_shared_prefix"`；`ego_blocks/backbone.py:291-325` 的 `encode_memory()` 只吃记忆 token，输出 8 个 full-attention 层各一份 `(k, v)`；`forward_prompt()`（`backbone.py:327-384`）里图像/文字 token 的 query 去读 `cat(memory_kv, prompt_kv)`（`backbone.py:246-256`）。记忆 token 不读任何问题 token，所以同一份记忆的 KV 可以给任意多条指令、任意多帧图像复用。
2. **官方公开的 Python 推理接口没有用上这个复用** [源码]。`generate_joint()` 有 `encoded_scenes` / `scene_memory_cache` 两个入口（`generation.py:54-55, 107-114`），但 `LingBotNavi.predict()`（`api.py:235-250` 附近）没有传，闭环评测的 `Planner.predict` 也只调 `model.predict`。结果是每个请求（定位、目标检索、路线）都重新编码一次记忆。
3. **自回归解码没有 KV cache** [源码]。`_run_branches()` 每生成一个 token 都把“整段 prompt + 已生成 token”重新跑 32 层（`joint.py:345-378`；`backbone.py:375-379` 的 `linear_attn(..., cache_params=None)`）。也就是说解码 N 个 token = N 次整段前向。论文里 TensorRT 版说明了“第二个 BF16 版本使用原生算子并复用更多解码状态，593→466 ms” [论文 §4.5]。
4. **记忆一旦变化，前缀 KV 必须整体重算，不能增量追加** [源码+论文]。跨块注意力 `dense_attention(..., causal=False)`（`backbone.py:318`）是全体记忆 token 双向互看，新增一个块会改变所有旧 token 从第 2 个 stage 起的 KV。论文 §3.1 原话：“A change to the encoder's memory input requires it to recompute the K/V.”

## （临时记录区，最后整理）

- [论文 §4.5 表 8/9/10] Thor T5000 BF16 TensorRT：记忆编码 18,846 点 3 块一次性 3.002 s；单请求 377.97–629.01 ms；视觉塔 23.71 ms/图；峰值 18.07 GiB。局部规划器单步 BF16 94.98 ms / 0.93 GiB，FP8 66.62 ms / 0.66 GiB。RTX A6000：1.859 s、217.69–383.07 ms、视觉塔 15.97 ms、16.56 GiB。FP8 路线偏差 mean 10.86 / P95 28.19 / max 32.15 cm。
- [官方实测] TensorRT Edge-LLM v0.10.0 benchmark（https://nvidia.github.io/TensorRT-Edge-LLM/0.11.1/user_guide/performance/performance-benchmarks.html）Qwen3.5-4B 视觉塔 FP16、265 merged token：Orin Nano 8GB 133.4 ms（2B 行，视觉塔同构待核）、Orin NX 16GB 73.3 ms、AGX Orin 64GB 34.3 ms、Thor 10.9 ms、DGX Spark 13.3 ms。INT4 AWQ 语言部分 Orin NX 16GB：2048 token prefill 2775.8 ms，decode 26.8–27.0 tok/s，GPU Mem 6433 MB。
- [核实] 视觉塔 333,514,240 参数 × 2 字节 = 667 MB，是 **BF16** 体积，不是 FP32；FP32 是 1.33 GB。规划头 8,568,327 参数 FP32 = 34.3 MB。
- [核实] 完整权重 15.03 GiB，其中 16 个空间编码块（1719.8M 参数）以 FP32 存盘占 6.41 GiB。

- [NVIDIA 官方表] Orin NX 16GB：GPU 918 MHz → FP16 15 TFLOPS、INT8 稠密 30 TOPS；Super 1173 MHz → FP16 19 TFLOPS、INT8 稠密 38 TOPS；DLA 稠密 20/40 TOPS；内存带宽 102 GB/s；功耗档 10/15/25/40 W。ViT-B/16-224 FP16 TensorRT 158.6 → 190.2 fps。https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules
- [实验·本机 Xeon 2.3GHz AMX·随机权重] 同构视觉塔单核 CPU 时间：BF16(AMX) 512×288 1.40 s、640×352 1.90 s、640×480 3.25 s；FP32(AVX-512) 4.63/4.98/9.18 s。脚本 scratchpad/deployment-latency/scripts/bench_vit1.py。
- [实验·本机] 机器被其他进程占用（load 12）时，2048² FP32 矩阵乘：1 线程 143 ms，4 线程 9867 ms（OpenMP 自旋等待 + 超额订阅，慢 69 倍）。结论：推理线程必须独占核，线程数 ≤ 独占核数。
- [推算校验] 解析 MAC 模型对论文表 10 三个点数的 Thor 有效利用率为 16.4% / 18.2% / 18.5%，近似常数，说明模型可用于外推。

- [论文] AsyncShield（arXiv 2604.24086，高德/阿里，2026-04）：已经实现“历史位姿环形缓冲 → 按锚定时间戳插值取位姿 → SE(2) 重投影旧航点到当前机体系”（式 1），再由 PPO-Lagrangian 小策略看 2D LiDAR 避障。不需微调云端 VLA，但边缘适配器需要 RL 训练。Go2 真机、Wi-Fi 往返约 200 ms，抖动实验 500–1500 ms，每模型 20 次。消融：去掉时间重锚定后成功率 76.7% → 36.7%（仿真，600 回合）。安全是期望代价约束（CMDP），不是硬保证。里程计误差被假设“只在一个通信周期内累积、可忽略”，没有位姿协方差、没有 SE(3)/足式晃动、没有地图版本或回环跳变。
- [论文] Slow Brain, Fast Planner（arXiv 2606.20458，2026-06）：旧 VLM 所选轨迹先用里程计做运动补偿，再按弧长对齐，与当前规划器候选做几何相似度打分，权重随时效指数衰减。免训练。仿真 5 s 延迟仍 >80% 成功。安全来自“候选由规划器生成且已避障”。
- [论文] AceVLN（arXiv 2611.27255，北大，2026-11）：云边双系统 VLN 的 latent 失配建模，按“关键子空间漂移熵”决定何时重新请求云端，延迟尖峰时外推 latent。免训练；补偿对象是 latent 而非几何轨迹；没有安全保证。
- [论文] AsyncVLA（arXiv 2602.13476，Berkeley/Toyota，2026-02）：8.27B OmniVLA 在工作站 5 Hz，机载 Edge Adapter 76M 参数；边缘端看当前图 + 延迟图 + 旧动作 token 自行补偿，需要端到端微调 + 轨迹重加权；真机延迟最高 6 s。位姿变化由网络隐式吸收，没有显式重锚定、没有碰撞检查或保证。（另有同名论文 2511.14148，讲异步流匹配，勿混淆。）
- [论文] LiveVLN（arXiv 2604.19536，2026-04）：免训练；把动作序列分为“已执行 / 保护缓冲 / 可修订尾部”，保护缓冲长度 = 近期感知+推理延迟的 EMA + 余量；目标是消除走走停停，等待时间最多降 77.7%。不做几何重锚定，不做避障，无安全保证。
- [论文] VLASH 2512.01031：把机器人状态按已下发动作前滚到执行时刻，视觉仍是旧的；需要在微调阶段加时间偏移增强；最大反应延迟按论文摘要“最多降 11.8×”（v1/不同版本数字不同，引用时按版本核对）。FutureRTC 2607.24008：另加一个 3.04 ms 的观测预测模块，外推执行时刻的视觉特征；需训练适配器、不动 VLA。
- [论文] A2C2 2509.23224：小校正头每个控制步用最新观测输出残差；不重训基座，但校正头要用同一示教数据训练。BID 2408.17355：测试时多采样 + 后向一致/前向对比选块，免训练，算力约翻倍。RTC 2506.07339：flow/diffusion 推理时 inpainting，免训练，会增加推理时间（π0.5：76 → 97 ms）。训练时 RTC 2512.05964：训练时模拟延迟并以动作前缀为条件，最大支持 200 ms 延迟，无推理开销。FASTER 2603.19199：近端动作优先去噪，首动作只需 1 步，需要混合 schedule 微调；在 RTX 4060/4090 上测。以上全部面向机械臂或固定基座：没有地图、障碍、位姿不确定性，也没有安全保证。
- [论文] DynamicVLA 2601.22153：0.4B 模型 + 连续推理 + Latent-aware Action Streaming（丢掉执行时刻已过期的动作前缀），226 ms/块（RTX A6000），m≈6 步 / n=20；机械臂，不重锚定。
- [论文] DualVLN 2512.08186 / InternVLA-N1：System 2（Qwen2.5-VL-7B，2 Hz）输出像素目标 + latent，System 1（DiT，384 宽、12 层，30 Hz，RGB 输入）生成轨迹。异步靠训练时把旧 latent 与当前 RGB 配对；不使用深度/里程计做显式重锚定；避障靠学习，SocialVLN 中成功率明显下降。
- [论文] TIC-VLA（2602.02459，ICML 2026）表 3（真机 Unitree Go2，每任务 5 次，运行时间 = 动作策略 / VLM 推理）：RTX 4060 Laptop 50 W 85.73 / 3430.73 ms，成功率 0.85；**Jetson Orin NX 25 W 120.27 / 4831.73 ms，成功率 0.75**；RTX A6000（远程）32.70 / 1681.66 ms，0.80；DualVLN-7B 在 A6000 上 299.92 / 1534.67 ms，0.50。骨干 InternVL3-1B，动作策略目标 10 Hz、VLM 0.5 Hz。把延迟 Δt 与延迟期间自运动偏移作为显式输入；去掉自运动偏移成功率 47.06 → 41.18（仿真）。需要三阶段训练（IL 注入延迟 + PPO）。作者自己观察到 A6000 更快但成功率不更高，归因于远程通信开销。无地图、无位姿协方差、无硬安全保证（碰撞率仍 34%，仿真）。
- [文档] G1-EDU 机载：PC2 = Jetson Orin NX，8×A78AE 2 GHz，16 GB，GPU 1024 核/32 Tensor，最高 **918 MHz**（即非 Super 档标称 15 FP16 TFLOPS），2 TB；PC1（运控）不开放，用户只能用 PC2；对外供电 24 V/5 A、12 V/5 A，另有 VBAT 直出；2 个千兆 RJ45；USB3.0×3、USB3.2/DP Type-C。同页注明“出厂模块可能更高”。https://docs.quadruped.de/projects/g1/html/g1_overview.html （宇树官方文档中心是前端渲染页，curl/WebFetch 取不到正文；检索摘要里官方中文页有“宇树不在 Jetson Orin 模块上部署服务”一句，未逐字核对 → 待实机核实）。PC2 上原厂驱动/videohub 等实际占用未找到公开数字 → 待实机核实。
- [文档] ROS 2 Humble/Jazzy：loaned messages 只有 rmw_fastrtps 支持，**rmw_cyclonedds 标为不支持**；订阅端借用默认关闭且官方写明“not safe on subscription”；只有定长 POD 类型能借用，PointCloud2 / Image（变长）不行。https://docs.ros.org/en/humble/How-To-Guides/Configure-ZeroCopy-loaned-messages.html
- [文档] 同进程 `use_intra_process_comms(true)` + `std::unique_ptr` 收发是真正零拷贝；一对多订阅时会产生拷贝。https://docs.ros.org/en/humble/Tutorials/Demos/Intra-Process-Communication.html
- [文档] 传感器 QoS：sensor data profile = best effort + 小队列；lifespan 过期消息静默丢弃；deadline / liveliness 可触发事件。https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- [文档] Wi-Fi 上大消息：IP 分片丢一片即整包作废，内核重组缓冲默认 256 KB、超时 30 s，会“假死”30 s；建议 best effort、`net.ipv4.ipfrag_time=3`、`net.ipv4.ipfrag_high_thresh=134217728`、CycloneDDS `rmem_max=2147483647` + `SocketReceiveBufferSize min="10MB"`。https://docs.ros.org/en/humble/How-To-Guides/DDS-tuning.html
- [文档] CycloneDDS + iceoryx 需要自行从源码编译（ENABLE_ICEORYX=On，iceoryx release_2.0）；iceoryx 只能零拷贝定长类型（Agnocast 论文 2506.16882 摘要也这样描述）。Agnocast 支持变长类型。
- [论坛·NVIDIA 员工答复] Jetson 的 CUDA MPS 从 CUDA 12.5 / JetPack 6.1 起可用；`CUDA_MPS_ACTIVE_THREAD_PERCENTAGE`/静态分区有用户报告在 Orin Nano 上无效。https://forums.developer.nvidia.com/t/jetson-orin-with-jetpack6-1-support-mps/317978
- [文档/论坛] PREEMPT_RT：Isaac ROS 文档提供 JetPack 6.1 的 RT 内核且“只推荐给机械臂”；Orin NX + JetPack 6.2 有启动失败报告，JetPack 6.2.2 RT 内核下有 CUDA error 801 报告。https://nvidia-isaac-ros.github.io/v/release-3.3/getting_started/compute/preempt_setup.html ，https://forums.developer.nvidia.com/t/rt-kernel-boot-failure-on-jetson-orin-nx-jetpack-6-2/354731 ，https://forums.developer.nvidia.com/t/cuda-error-801-with-rt-kernel-nvbuild-sh-r-on-jetpack-6-2-2-expected-behavior/374926
- [检索摘要+文档] 框架支持现状（待逐页核对后入表）：OpenVINO 2026.1 起支持 Qwen3-VL，2026.2 起 Qwen3.5/3.6，2026.4 加 MTP 投机解码；社区模型卡称 Qwen3.5 图像输入在 GenAI 2026.3.1 有 shape 问题。vLLM：Qwen3.5 混合模型前缀缓存按 528 token 对齐（issue 40696），LMCache 配方写明图像 KV 缓存未验证。llama.cpp：Qwen3.5 混合记忆导致多轮“forcing full prompt re-processing”（issue 24714 / 20081），视觉走 mtmd+mmproj。ONNX Runtime GenAI：未找到官方 Qwen3.5 / Jetson Orin aarch64 GPU 轮子。
- [文档+源码·已核对] 框架支持 Qwen3.5 的现状：
  - TensorRT Edge-LLM 0.12.1：官方列出 Qwen3.5-0.8B/2B/4B/9B/27B（图像/视频输入），MTP 头、DFlash 草稿、LoRA、KV cache reuse（混合注意力/循环模型“保存循环状态快照 + 末页 KV”，图像前缀按 media identity 复用）。Orin 官方平台 = **JetPack 7.2 / CUDA 13.2**，精度只有 FP16/INT8/INT4（FP8 KV 可用）。另有 π0.5、GR00T N1.7 的 VLA 例程（FP16，visual/prefix/action 分组件导出），可作为 LingBot 轨迹头拆图的参考。https://nvidia.github.io/TensorRT-Edge-LLM/0.12.1/user_guide/getting_started/supported-models.html ，…/getting_started/support-matrix.html ，…/features/kv-cache-reuse.html ，…/examples/vla/pi05.html
  - TensorRT-LLM（97fb301，2026-12-23）：release-notes.md:130 “Added Qwen3.5 support on Hopper, Blackwell and Rubin (preview)”，:136 混合模型前缀缓存。**未列 Ada（RTX 4060/4090）与 Jetson**。
  - vLLM（c1d9eef，2026-12-23）：支持 Qwen3_5ForConditionalGeneration；GDN 前缀缓存需要在块边界存有 Mamba checkpoint；ReplaySSM 单请求反而慢 3–7%（docs/features/automatic_prefix_caching.md:105-117）；支持 prompt_embeds 输入。FP8 ViT 注意力只支持数据中心 Blackwell，且 720p 以下反而更慢（docs/features/quantization/fp8_vit_attn.md）。
  - SGLang（f1377cc）：有 Qwen3.5 配方与 `--mamba-radix-cache-strategy`；jetson-containers 打包 sglang 0.5.11，注释写“CUDA 13 (Spark and Thor)”。
  - ONNX Runtime GenAI（b42221e，2026-12-22）：builder 已支持 Qwen3.5（含打包视觉、INT4 CUDA），硬件列表 CPU/CUDA/DirectML/NvTensorRtRtx/OpenVINO/QNN/WebGPU；未见 Jetson 专门说明，视觉 + MTP 不能同时用（src/python/py/models/README.md:500-520）。
  - llama.cpp（532f04b，2026-12-23）：src/models/qwen35.cpp 原生实现 GDN 混合；视觉用 mtmd 的 qwen3vl 投影器；混合记忆不能回退，靠 `--ctx-checkpoints`（默认 32）与 `--checkpoint-min-step`（默认 8192 token！短前缀场景必须调小），否则打印 “forcing full prompt re-processing”（tools/server/server-context.cpp:4608，tools/server/README.md:168-169）。
  - NanoLLM（3946278）：最后一次提交 2024-10-17，已停更，不要用。jetson-containers（271f90d，2026-10-13）仍在维护：vllm 0.21.0、llama.cpp b9016、tensorrt_edgellm 包。
  - OpenVINO：2026.1 起支持 Qwen3-VL，2026.2 起 Qwen3.5（检索摘要，未逐字核对）；只对 x86/Intel 工作站有意义。
- [文档] FP8 ViT 精度证据（vLLM，Qwen3-VL-8B，ChartQA 500 样本）：relaxed accuracy BF16 0.780 / FP8 动态 0.776 / FP8 静态 0.780。这是数据中心 Blackwell 上的结果，Orin 不适用。
- [文档] 实时内核：Jetson Linux r39.2 与 r36.5.2 都写明 RT kernel 对 AGX Orin / Orin NX / Nano 是 **Developer-Preview 质量**；Holoscan 文档写“not the default kernel and is not intended for production use”，并指出收益主要来自 CPU 隔离 + 实时调度策略。https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html ，https://docs.nvidia.com/holoscan/sdk-user-guide/setup/additional-setup/optimizing-jet-pack
- [文档] NITROS 零拷贝前提：“all NITROS-accelerated nodes must run in the same process”；Isaac ROS 要求 JetPack 6+（Humble）。https://nvidia-isaac-ros.github.io/v/release-3.2/concepts/nitros/index.html
- [检索摘要] G1 PC2 出厂镜像：第三方镜像站转载的宇树 FAQ 里镜像名为 `g1_nx_Jetpack5.1.1_20250930.img`（Ubuntu 20.04，内核 5.10）；社区论坛不建议重刷（定制载板），也有人成功刷 JetPack 6.2（GR00T-WholeBodyControl 部署文档要求 JetPack 6）。→ 待实机核实 `cat /etc/nv_tegra_release`。JetPack 7.2（Ubuntu 24.04、CUDA 13.2.1、TensorRT 10.16.2）自 2026 年起支持 Orin。
- [文档] Isaac ROS 性能表（2026-12）：H.264 编码 1080p 在 AGX Orin 上 11–13 ms，AGX Thor 约 2 ms；解码 1200p AGX Orin 9.3 ms，RTX 5070 1.1 ms。https://nvidia-isaac-ros.github.io/performance/index.html （表中没有 Orin NX 列）
- [白皮书] RTX 4090：FP16 张量稠密 330.3 TFLOPS（FP16 累加）/165.2（FP32 累加），INT8 稠密 660.6 TOPS，1008 GB/s，450 W（NVIDIA Ada 白皮书附录 A 表 2）。https://images.nvidia.com/aem-dam/Solutions/geforce/ada/nvidia-ada-gpu-architecture.pdf ；RTX 4060 按同架构每 tensor core 256 FLOP/clk × 96 × 2.46 GHz 推得约 60.5 TFLOPS FP16、121 TOPS INT8 [推算]。
- [论文] ViT 的 INT8（W8A8）量化不能直接做：RegCache（arXiv 2510.04547）表 2，ImageNet-1k：DINOv2-B/14 FP32 83.26 → 朴素 W8A8 **19.20**，用 PTQ4ViT 82.97、ERQ 82.59；SigLIP2-B/16 78.47 → 朴素 26.04，PTQ4ViT 76.92，ERQ 78.05。原因是中间层激活离群值。同文表 6：Qwen3-VL-2B 视觉塔在 A6000 TensorRT 上 FP 30.21 ms → INT8 8.33 ms（加速约 3.6×），LM 预填充 51.76 → 11.63 ms。
- [论文] 功耗档影响（arXiv 2412.15352 表 III，Orin NX 16GB，生成同样 token 的中位总时长）：Pythia-1.4B 不量化 MAXN 46.2 s → 25 W 98.1 s → 15 W 106.1 s → 10 W 112.4 s；Pythia-1B 4-bit 23.2 → 36.1 → 43.3 → 43.8 s。即从 MAXN 降到 25 W，大模型慢 1.5–2.1 倍。（MAXN 当时是 JetPack 6.0 的非 Super 档。）
- [模型卡·公开数据] Qwen3.5-4B 视觉问答基线：CountBench 0.91、OCRBench 0.85、VLMsAreBlind 0.65；2B 0.80/0.84/0.54；0.8B 0.63/0.775/0.49。来源 https://huggingface.co/spaces/embedl/Edge-Inference-Benchmarks 。换更小的骨干，计数/空间类能力掉得最多。
- [文档] CUDA for Tegra：iGPU 与 CPU 共用同一块 DRAM，可避免复制；Orin（compute capability 8.7 ≥ 7.2）I/O coherent，pinned memory 的 CPU 访问和普通内存一样快；**软件管理一致性的 unified memory“by nature non-deterministic and not recommended in a safe context”**，且一致性维护与其他 GPU 工作同步执行，会带来不可预测延迟 → 传感器/安全路径用 pinned（zero-copy）。https://docs.nvidia.com/cuda/cuda-for-tegra-appnote/index.html
- [文档] CUDA stream 优先级只影响 compute kernel，不影响拷贝；数字越小优先级越高（`cudaStreamCreateWithPriority`）。https://docs.nvidia.com/cuda/cuda-runtime-api/group__CUDART__STREAM.html
- [文档] ONNX Runtime：`do_copy_in_default_stream` 推荐保持 true（false 有竞态）；`user_compute_stream` + I/O Binding 可绑定自定义流；CPU EP 线程默认自旋，与实时线程共核时应设 `session.intra_op.allow_spinning=0`；TensorRT EP 支持 `trt_fp16_enable`、`trt_int8_enable`、`trt_engine_cache_enable`。https://onnxruntime.ai/docs/performance/tune-performance/threading.html ，https://onnxruntime.ai/docs/execution-providers/TensorRT-ExecutionProvider.html
- [文档] CPU 隔离：`isolcpus=1-6 nohz_full=1-6 rcu_nocbs=1-6`，至少留 1 个核给系统（Holoscan performance-considerations）。https://docs.nvidia.com/holoscan/sdk-user-guide/performance/performance-considerations
- [论文] X-Nav（arXiv 2611.17598，AGIBOT，2026-11，灵犀 X2 双足，离机 GPU）：目标 1–2 Hz、避障 20 Hz；目标在采图时刻固定到里程计系，`g^(t1)=T_t1^{-1} T_t0 g^(t0)`，所以推理与网络延迟不会让目标漂移。没有不确定度、没有过期拒绝。
- [论文] DiffWAM/FastDreamer（2609.39763，无人机，Thor 上整条流水线 1.08 s）：区分采集/请求/完成/交接/过期五个时间戳；迟到结果必须重排程并重新验证或拒绝；在已承诺轨迹过期前必须有验证过的续接或刹停。接纳条件基于估计，不是保证。
- [论文] EgoNav（2604.00416）：Unitree G1；机载 Orin NX 跑视觉记忆/VAE/控制器，局域网 Jetson Thor 跑扩散规划，约 2 Hz，输出 5 s@20 Hz 的 6-DoF 轨迹，按实测延迟丢掉已过去的步。
- [论文] SEER（2612.09158，机械臂）split-conformal 余量安全滤波；AlphaAdj（2603.21142）VLM 调 CBF 参数，超过 1.8 s 判过期并退回纯几何；Keep the Geometry, Update the Certificate（2612.10264）相对位姿不确定度（含互协方差）下的间隙下界，假设静态环境、无模型预测与延迟。
- [文档] LeRobot 异步推理：gRPC PolicyServer/RobotClient，`actions_per_chunk`=50、`chunk_size_threshold`=0.7、`weighted_average` 聚合；不重锚定、不看障碍、无安全保证。https://huggingface.co/docs/lerobot/main/async
- [文档·重要] TensorRT Edge-LLM 0.12.1 的 KV 复用支持矩阵里，“**Vision-bidirectional attention or block diffusion → Rejected**：The runtime cannot initialize generalized context reuse for these deployments.” LingBot-Navi 的图像 token 在 full-attention 层是双向可见的（`backbone.py:257-268`），所以**不能直接套用 Edge-LLM 现成的 KV 复用**；同表“Alpamayo paged action”一行有“只读前缀页 + 动作侧私有 KV”的先例。https://nvidia.github.io/TensorRT-Edge-LLM/0.12.1/user_guide/features/kv-cache-reuse.html
- [文档] Edge-LLM LoRA：支持运行时动态选择 adapter（建引擎时给 `--max-lora-rank`）与静态合并；KV 缓存按 adapter 隔离。LingBot 的 3 组 LoRA 路由可用动态 LoRA 或各导出一份 [推断]。…/features/lora.html
- [文档] Edge-LLM 已知问题：0.12.0 在 Thor 上 NVFP4/FP8 prefill 比 0.10.1 慢；0.9.0 部分 FP8 ViT 会输出 NaN，建议 ViT 用 FP16。…/limitations.html
- [官方实测·Edge-LLM v0.10.0，页面未写功耗档] 单图请求（296 prefill token / 265 merged 视觉 token）：Qwen3.5-4B：Orin NX ViT 73.3 + prefill 371.1 ms，27.0 tok/s，6433 MB；AGX Orin 34.3 + 197.5 ms，47.3 tok/s；Thor NVFP4 10.9 + 31.6 ms，69.5 tok/s（MTP 126.6）。Qwen3.5-2B：Orin NX 72.6 + 170.6 ms，48.3 tok/s，4718 MB；Orin Nano 8GB 133.4 + 306.8 ms，29.6 tok/s。Qwen3.5-0.8B：Orin NX 25.1 + 121.0 ms，95.3 tok/s，2744 MB。2048 token 长 prefill：4B 在 Orin NX 2775.8 ms、AGX Orin 1369.8 ms、Thor NVFP4 95.2 ms。
- [官方规格] RTX 4060：3072 CUDA 核、2.46 GHz、242 AI TOPS（稀疏，稠密 = 121）、8 GB GDDR6、整卡 115 W。https://www.nvidia.com/en-us/geforce/graphics-cards/40-series/rtx-4060-4060ti/ ；AGX Orin 15–60 W、204.8 GB/s；Orin NX 16GB 102.4 GB/s；Thor T5000 40–130 W、273 GB/s、支持 MIG。https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/ ，…/jetson-thor/
- [官方规格] Intel AMX：“2048 int8 operations per cycle (vs. 256 without AMX) and 1024 bfloat16 operations per cycle (vs. 64 without AMX)”，每核，100% 利用率的架构峰值。https://edc.intel.com/content/www/us/en/products/performance/benchmarks/architecture-day-2021/
- [文档] TensorRT 线程模型：对象一般不是线程安全的，“different threads operate in different execution contexts”；`createExecutionContext()` 可并发调用；同一引擎可有多个 context；默认流可能触发额外 `cudaDeviceSynchronize()`，应使用非默认流；`setDeviceMemoryV2()` 可让**不并发**的 context 共用激活内存；`setAuxStreams()` 控制辅助流。https://docs.nvidia.com/deeplearning/tensorrt/latest/architecture/how-trt-works.html ，…/_static/c-api/classnvinfer1_1_1_i_execution_context.html
- [推算] 视觉塔在 640×480（886.5 GFLOP）100% 利用率下限：Orin NX 918 MHz FP16 59.1 ms / INT8 29.6 ms；Super 46.7 / 23.3；RTX 4060 14.7 / 7.3；RTX 4090 2.7 / 1.3；AMX BF16 单核 2.3 GHz 376 ms；AVX-512 FP32 单核 6.0 s。按 Edge-LLM 实测反推的有效算力：Orin NX 10.5、AGX Orin 22.4、Thor 70.5 TFLOPS → 640×480 约 85 / 40 / 13 ms。脚本 scratchpad/deployment-latency/scripts/bounds.py。
- [实验·官方代码 + 微型随机权重] 用未修改的 `EgoBlockQwen35`（8 层 = 2 组 3GLA+1full，head_dim 256，float64）验证前缀可复用性，脚本 scratchpad/deployment-latency/scripts/prefix_test.py：
  - A：prompt 后面追加 6 个文字 token 或再加 78 个轨迹 query，前缀位置输出差 = **0**（逐位相同）→ prompt 侧前缀 KV + GDN 状态可复用。
  - A3 对照：改掉最后一个图像 token，第一个图像 token 输出变 5.3e-3，图像前文字不变 → 缓存边界不能落在图像中间，整张图必须一起缓存。
  - B：自写“记忆 KV + prompt KV + GDN 状态”增量解码，与官方整段重算相差最大 2.4e-7（数值量级 0.8）。
  - C：只改第 3 个记忆块，第 1–2 块在第 1 个 stage 的 KV 不变（差 0），第 2 个 stage 起改变（相对 5.9e-3）→ 记忆变化后只能省第 1 个 stage 的块内层，其余必须重算。
- [源码·重要陷阱] 局部规划器用 `timestamp = step * options.observation_interval_s`（`local_planner/api.py:100`）推算帧龄并作为模型输入（`:109`），reference 帧也按步数刷新（`:101`）。**一旦丢帧或步长不等，模型看到的“几秒前”就是错的**，而且接口没有真实时间戳参数。实时版必须改成传入真实采集时刻。
- [源码·架构含义大] **一次视觉塔前向可以同时供三处使用**：局部规划器（`local_planner/vision.py:168` 取 `pooler_output`）、全局请求图（`navigation_transformer/prompts.py:152-155` 取 `pooler_output`）、空间记忆特征（`spatial_memory/features.py` `Qwen3_5ViTExtractor.extract` 取 `pooler_output`，默认画布 640×480、`fixed`）。三者都是 Qwen3.5-4B 冻结视觉塔的 2560 维合并特征；局部规划器加载时强制视觉权重指纹等于 prompt encoder 的指纹（`local_planner/checkpoint.py:87-88`）。条件：相机流统一到同一画布（640×480 本身是 32 的倍数，不触发缩放）和同一精度。权重逐位一致未下载核对 [待核]。
- [仿真·纯时序] 观测年龄 ≠ 推理耗时（脚本 scripts/age_sim.py，latest-frame-only，控制器 100 Hz 取最新结果）：
  - M1 Pro 缓存版（671/731 ms，200 ms 采样）：年龄 P50 1110 / P95 1440 / max 1640 ms。
  - Orin NX 估计（120/150 ms，30 Hz 相机）：197 / 268 / 345 ms；同样推理配 10 Hz 相机：230 / 310 / 410 ms。
  - Thor 论文单步（95 ms）：159 / 207 / 243 ms。局域网请求 384 ms + 25 ms 传输：619 / 820 / 976 ms。
  - 同样条件换 FIFO 队列：年龄随运行时间线性增长，60 s 后已到 10–50 s。
  - 近似公式：P50 ≈ 1.5·L + T_cam/2，最坏 ≈ 2·L + T_cam。
