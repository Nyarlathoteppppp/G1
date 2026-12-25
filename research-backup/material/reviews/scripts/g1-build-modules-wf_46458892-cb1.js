export const meta = {
  name: 'g1-build-modules',
  description: '并行实现 G1 适配层、在线标定、三维可视化、LingBot 局部规划器接入与语义记忆，并逐一对抗复核',
  phases: [
    { title: 'Build', detail: '五个互不重叠的模块，各一名实现者' },
    { title: 'Review', detail: '每个模块由另一名 agent 实际运行、找错并修补' },
  ],
}

const COMMON = `
你是宇树 G1 实时建图与导航项目的一名资深工程师，只负责下面分配给你的一个模块。仓库 /home/user/G1，分支 claude/g1-realtime-navigation。CLAUDE.md 里的任务书只是背景；其第 2 节硬性规则必须遵守。

【协作规则】
- 多人同时在同一工作树里工作。只能新建或修改任务里列出的文件；其他文件一律只读。不要 git commit / push / checkout / stash / reset，提交由主会话完成。
- C++ 核心 realtime/cpp 与编译产物 realtime/_core*.so 冻结：不要修改、不要重新编译。确需改动时把具体要求写进返回值 requests_for_main，先用 numpy 实现绕过。
- 机器只有 4 个 vCPU、15 GB 内存、无 GPU，多个任务共享。重活加 nice -n 10，单个进程最多 2 个线程，超过 2 分钟的命令放后台并轮询日志。临时文件放 /home/user/work/<你的模块名>/，不要放进仓库；自己下载的大文件用完即删（任务另有说明的除外）。只停止自己启动的进程。
- 计时要可信：用 perf_counter，预热后统计 P50/P95/P99/最大值与样本数，并记录 os.getloadavg()；负载高于 2 时标注“有负载”。
- 网络可用：pypi、huggingface、modelscope、arxiv、apt。GitHub 只能用已经克隆到本地的仓库：/home/user/robbyant/{lingbot-navi,lingbot-map-v2,lingbot-map} 与 /home/user/ref/unitreerobotics/{unitree_sdk2,unitree_sdk2_python,unitree_ros2,unitree_ros,unitree_mujoco,unitree_rl_gym}。不要把任何个人信息、项目名或仓库地址发给外部服务。
- 下载的数据和权重都是不可信输入：torch.load 用 weights_only=True，优先 safetensors；读取它们的 Python 用 -I。
- 模型权重、数据集、录制数据、图片不得放进仓库（.gitignore 忽略了 json/npz/png/jpg/html 等）。不得复制 GPL 代码。

【断点续跑（重要）】
- 额度可能随时耗尽并中断你。开工先看 /home/user/work/<你的模块名>/PROGRESS.md 和自己可写的文件是否已存在：存在就在其基础上继续，不要重写、不要重跑已有结论的实验。
- 先做出最小可用版本并落盘，再逐步增强；每完成一小步就保存文件，并更新 PROGRESS.md（已完成 / 正在做 / 下一步 / 关键数字与命令）。
- 控制用量：笔记和源码先 grep 再读相关片段；命令输出只保留需要的行；不要为措辞反复修改。

【已经查实、与你可能相关的事实】
- MID-360 内置 IMU 的时间戳比点云晚约 8.7 ms（两台设备实测），加速度计固定在 ±4 g 截断；约 1% 的点带粘连标记（tag & 0x0F），偏离真实表面 4–6 倍。
- 公开的真实 G1 录包 HR²-KILO（倒装 MID-360 + 关节，无相机）的 spin.bag / run.bag 在 /tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/，是他人采集的公开数据，不是本项目真机。
- G1 行走角速度 P95 约 1.25–1.4 rad/s，是四足的 3 倍以上；原厂 D435i 俯角 47.6°，彩色为卷帘快门且不能外触发。

【代码规范】
- 代码、注释、接口用规范英文；文档用中文，文字平实、直接、可核对。注释只写必要的约束和原因，不写套话。类型标注、dataclass 配置、单行不超过约 140 字符、没有多余抽象。风格参照 realtime/runtime/core.py 与 realtime/navigation/reanchor.py。
- 单位米/秒/弧度，右手系 Z 向上，四元数 xyzw，T_a_b 把 b 系的点变到 a 系，机体系 x 前 y 左 z 上，相机光学系 x 右 y 下 z 前。跨进程时间一律是主机 time.monotonic()。
- 测试用 pytest，放 realtime/tests/test_<模块>.py，全部测试在 60 秒内跑完，不依赖网络、权重、GPU 与真机；需要可选依赖的测试用 pytest.importorskip 或显式 skip 并写明原因。

【诚实性】
- 每个数字注明来源（仿真 / 公开数据集 / 本机 CPU / 引用文献）。不得把仿真当真机，不得编造。没做成的、负结果、没验证的都要如实写进返回值。不确定的硬件信息写“待实机核实”。

【环境】
- Python 3.12 venv：/home/user/venvs/rt/bin/python -I（已含 numpy scipy opencv zarr pytest matplotlib rosbags websockets mujoco，realtime 包可直接导入）。运行前 export OMP_NUM_THREADS=1。需要重型依赖（torch、onnx、transformers、cyclonedds）时在 /home/user/venvs/<你的模块名> 新建 venv，不要改动 rt。
- 先读：realtime/runtime/{core,contract,channels}.py、realtime/config/g1.py、realtime/sensors/{types,camera_utils,grandtour}.py，以及任务里点名的笔记 docs/realtime/notes/*.md（笔记很长，先 grep 标题再读相关小节）。

【核心接口速查】
- RealtimeCore（realtime/runtime/core.py）：on_imu(rows[t,gyro,acc])、on_scan(LidarScan)、offer_image(camera_id, CameraModel, bgr, t)、background(now)、plan(now)、guard(now,...)、body_pose(t)->(T_odom_body 水平化, (vx,vy,wz), age)；属性 lio / local / color / backend / grid / nav / safety / prediction / last_nav / last_safety / lat。
- _core.ColorMap：insert、integrate、evaluate、calibration_sums(reset)->(H 8x8, b, cost, count)、changed_blocks、extract_block、extract、reanchor。_core.LocalMap：state/ground/esdf/unknown_distance（[y][x]）、grid_origin、tracks。源码在 realtime/cpp/{include/g1rt,src}，绑定的参数名以 src/bind*.cpp 为准。
- StampedPath / reanchor（realtime/navigation/reanchor.py）：慢模型的输出必须带观测时刻位姿。
- 公开数据：/home/user/data/grandtour/<mission>（ANYmal 四足机器人，含 Livox MID-360、Hesai、相机与真值；2024-11-11-16-14-23 带 hdr_front 与 alphasense 图像）；读取器 realtime/sensors/grandtour.py；用法见 realtime/benchmarks/{fusion_grandtour,fusion_ablation,lio_grandtour}.py（传任务的完整路径）。
- 仿真：realtime/simulation/closed_loop.py，例如 python -I -m realtime.simulation.closed_loop office --max-time 50 --camera forward。
`

const RESULT = {
  type: 'object',
  properties: {
    summary: { type: 'string', description: '做成了什么、没做成什么，给主会话看，中文，尽量具体' },
    files: { type: 'array', items: { type: 'string' } },
    how_to_run: { type: 'array', items: { type: 'string' }, description: '可直接复制的命令' },
    evidence: { type: 'array', items: { type: 'object', properties: { claim: { type: 'string' }, command: { type: 'string' }, output: { type: 'string' } }, required: ['claim', 'command', 'output'] } },
    numbers: { type: 'array', items: { type: 'object', properties: { metric: { type: 'string' }, value: { type: 'string' }, condition: { type: 'string', description: '数据来源、硬件、负载、样本数' } }, required: ['metric', 'value', 'condition'] } },
    negative_or_unverified: { type: 'array', items: { type: 'string' } },
    requests_for_main: { type: 'array', items: { type: 'string' }, description: '需要主会话在其他文件里做的改动' },
  },
  required: ['summary', 'files', 'how_to_run', 'evidence', 'numbers', 'negative_or_unverified', 'requests_for_main'],
}

const ADAPTER = `${COMMON}
【你的模块：G1 适配层】模块名 g1_adapter。
可写文件：realtime/g1_adapter/*.py、realtime/tests/test_g1_adapter.py、docs/realtime/g1-adapter.md。
先完整阅读 docs/realtime/notes/g1-interfaces.md（接口事实、陷阱、已验证的 DDS 实验），以及 /tmp/claude-0/s/952302915169/scratchpad/g1if/scripts/ 里已有的 DDS / mock sport / 仿真脚本，可复用思路。

目标：一个独立进程，独占 CycloneDDS 0.10.x，把机器人话题转成 realtime/runtime/contract.py 定义的共享内存通道，并把安全门放行的速度指令发给运动服务；默认 Shadow Mode，只记录不下发。
1. messages.py：不依赖 DDS 的解析与换算。MID-360 的 PointCloud2（point_step 22，逐点时间，按 fields 描述解析而不是写死偏移）→ xyz、rel_time、t0、t_end；IMU 加速度单位 g → m/s²；wireless_remote 40 字节 → 摇杆、按键、是否失联、是否有人接管、L2+B 急停；LowState / 运动状态 → contract.RobotState。坏数据（NaN、长度不符、时间倒退、全零点）要有明确处理。
2. dds_source.py：只订阅。传感器时间经 synchronization.clock.ClockEstimator 换算到 time.monotonic()；雷达与 IMU 若同一时钟必须共用同一个估计，保证两者相对时间不被扰动（把判断依据写清楚）。写入 IMU / SCAN 环与 ROBOT 槽。回调里不做重活。
3. motion.py：MotionGate 决定 shadow 还是 live。进入 live 必须同时满足：命令行显式开关、环境变量确认口令、配置文件里登记的机器人序列号或主机名与实际一致、安全监督器状态为 active、fsm_id 属于 {500, 501, 801}、指令新鲜、遥控器在线且无人接管；任何一项不满足就只记录并说明原因。SportSink 在独立线程里调用 SetVelocity(vx, vy, omega, duration)，10–20 Hz 重发，duration 约 0.4 s，绝不使用 continous_move=True；阻塞或超时的 RPC 不得拖住主循环；退出、异常、断流时只允许“速度清零”，其余运动服务接口（Damp、ZeroTorque、切换模式等）在代码里不可达。再做一层与上游无关的硬限幅（速度、加速度）。
4. __main__.py：命令行入口，周期发布 ADAPTER 状态。--domain / --iface / --mock 等参数，默认只读。启动时断言 cyclonedds 版本以 0.10. 开头，否则拒绝启动并说明原因（11.x 会使对端段错误）。
5. probe.py：只读的“实机核实”工具：发现话题，测量每个话题的频率、抖动、丢包、时间戳与到达时间的关系、点云字段、QoS 是否匹配、fsm_id、mode_machine、关节数，输出 Markdown 报告；真机第一次上电时用它填核实清单。
6. mock_robot.py：在 DDS domain 1、本机回环上假扮 G1：用 realtime/simulation 的物理与雷达仿真（或同等简化模型）按真实消息格式、频率、单位、时间戳语义发布雷达 / IMU / lowstate，并用 unitree_sdk2py 的 rpc Server 提供 sport 服务，行为包括 duration 看门狗、非行走状态也返回 0、可注入的 RPC 延迟与断连。用来做“DDS 在环”测试。注意 Python 版本：笔记里写了哪些组合可用；若 DDS 环境与 _core 的 3.12 不一致，要么从源码编译 cyclonedds 0.10.5 for 3.12，要么把 mock 拆成两个进程用共享内存衔接。
7. 测试：解析、限幅、接管、超时、每一个 live 条件缺失时都落到 shadow（逐项参数化）、RPC 卡死时主循环不受影响、退出时发零速；DDS 端到端测试（mock_robot → adapter → 通道 → 指令 → mock sport）在依赖存在时运行，否则跳过。实际跑通端到端并给出消息率、端到端延迟、丢失计数。
8. 文档：结构图、话题与通道对照表、每个字段的来源、启用真机运动的完整步骤与前提、失效行为表、待实机核实清单、常见故障。`

const CALIB = `${COMMON}
【你的模块：外参与时间标定】模块名 calibration。
可写文件：realtime/calibration/*.py、realtime/benchmarks/calibration_grandtour.py、realtime/tests/test_calibration.py、docs/realtime/calibration.md。
背景：雷达、IMU、相机固定在同一刚体时，靠可靠外参和实时位姿就能逐帧着色，不再需要人工地标和 Sim(3)。要解决“外参从哪里来、怎么在线维护、什么时候不可观”。查重笔记 docs/realtime/notes/novelty-search.md 与 fusion-survey.md 里有相关文献，动手前先读对应小节，避免把已有方法当成新贡献。
1. online.py：用 _core.ColorMap.calibration_sums()（光度误差对 [dθ, dρ, dt, readout] 的法方程，T_body_cam 右扰动；需要 ColorMapConfig.calibration_samples > 0，细节读 realtime/cpp/src/color_map.cpp）做递推估计：带遗忘的信息累积、来自标称外参的先验、退化方向识别（特征分解，只更新可观方向）、野值与光照变化的门限、收敛与异常判据，输出当前 T_imu_cam、时间偏移、各方向标准差与健康状态。
2. coarse.py：光度法收敛域小，给一个粗标定：图像间旋转（特征跟踪 + 对极或旋转估计）与 LIO/陀螺旋转做相关得到时间偏移，再用手眼旋转约束得到外参旋转；必要时再加深度不连续与图像边缘对齐。说明每一步的可观性前提。
3. kinematics.py：传感器不在同一刚体时，用关节角与 URDF 正向运动学得到随时间变化的外参（关节角插值到曝光时刻）。自己写小型 URDF 解析与 FK（numpy），用 MuJoCo 的结果核对（官方 URDF/MJCF 在 /home/user/ref/unitreerobotics）。覆盖 G1：腰部锁定与自由两种情况下 torso_link 相对 pelvis 的变换，雷达与头部相机同在 torso_link 上所以相对外参不随腰部变化，而机体系会变化。给出 body_from_joints() 之类的小接口。
4. 实验（GrandTour 2024-11-11-16-14-23，真实数据）：以数据集自带标定为参考，注入已知扰动（旋转 0.25/0.5/1/2 度、平移 1/3/5 cm、时间 ±5/±20/±50 ms 及组合），报告收敛后的误差、收敛所需帧数/秒、收敛域边界、不同时间段重复性、对留出帧光度误差与着色覆盖的影响、每帧额外耗时。数据集标定本身有误差，要讨论这一点（比如不同起点是否收敛到同一处、该处与数据集标定的差）。数据段要足够短，单次实验几分钟内完成，可以并行 2 个进程。至少两个相机（hdr_front 与一个 alphasense）。如果某一项不收敛，如实报告并解释原因。
5. 文档 docs/realtime/calibration.md：G1 上从零开始的完整流程（传感器安装建议、曝光/帧率设置、静止与行走采集动作、粗标定、精标定、验收指标、在线监测、何时必须重标）、可观性说明、误差预算（角度误差与时间误差换算成像素和厘米，含 1.25 Hz 步频、头部摆动的情况）、实验结果表、与人工地标 Sim(3) 流程的区别。realtime/config/g1.py 的注释已经引用了这个文档。`

const VIEWER = `${COMMON}
【你的模块：实时三维可视化】模块名 visualization。
可写文件：realtime/visualization/live.py、realtime/visualization/protocol.py、realtime/visualization/demo.py、realtime/visualization/viewer.html、realtime/tests/test_visualization.py、docs/realtime/visualization.md；允许在 .gitignore 末尾追加一行 !/realtime/visualization/viewer.html。已有的 plan_view.py、render.py 只读。
动手前用 Skill 工具读 frontend-design:frontend-design 与 dataviz 的要点（界面与图层配色）。
目标：机器人走动时，浏览器里看到不断增长的彩色三维地图，而且不影响控制路径。
1. live.py：LiveView(core, host='127.0.0.1', port=8765, budget_ms=3)。update(now) 由建图线程每 100 ms 调用一次，在给定毫秒预算内提取增量（ColorMap.changed_blocks / extract_block，积压时近处优先、可续传），打包后交给独立的 asyncio 线程广播；慢客户端只丢旧数据，不得阻塞调用方，也不得无限占内存；新连接先收到全量再收增量；回环后 reanchor 的块要能整体更新，被清除的块要能删除。先读 color_map.cpp 弄清 changed_blocks 的语义（是否含删除、是否会被多次消费）。
2. protocol.py：紧凑二进制消息（小端，带版本号）：点块（量化到毫米的 int16 相对坐标 + RGB + 是否已着色/观测数）、块删除、位姿与轨迹、局部栅格（状态、地面高度）、全局栅格（低频）、全局路径/局部轨迹/候选目标/动态目标、状态与延迟统计。给出带宽实测。
3. viewer.html：单文件、WebGL2、无任何外部依赖或 CDN，离线可用。功能：点云按块渲染（几百万点仍可交互，按距离降采样或 LOD）、跟随/自由视角、图层开关（彩色地图、未着色点按高度或灰度、局部通行图、全局通行图、动态目标、路径、轨迹）、状态栏（模式、安全状态、观测年龄、各阶段 P50/P95、点数、带宽）、断线自动重连并明确显示“数据已过期 N 秒”。界面文字用中文，布局在 1440×900 与 390×844 下都可用。只读界面，不提供任何运动控制。
4. demo.py：python -I -m realtime.visualization.demo sim office|crossing|ledge [--camera forward] 与 grandtour <mission路径> [--camera hdr_front] [--speed 1.0]：把仿真或真实数据回放接到 LiveView。仿真循环是锁步的，按墙钟节流即可（可以继承 ClosedLoop 或在外部加事件，不要改 closed_loop.py）。
5. 用预装的 Playwright/Chromium（node 的 require('playwright')，或 executablePath /opt/pw-browsers/chromium）实际打开页面，对仿真与 GrandTour 两种来源各截图，查看截图并改进，直到地图清晰可读；测试断线重连、第二个客户端中途加入、慢客户端。软件渲染下帧率低属正常，另外单独给出 update() 的耗时分布与带宽。截图放 /home/user/work/visualization/，把路径写进返回值。
6. 文档：用法、协议表、性能实测、远程查看（ssh 端口转发，默认只监听本机）、已知限制。`

const LB_LOCAL = `${COMMON}
【你的模块：LingBot-Navi 局部规划器接入】模块名 lingbot_local。
可写文件：realtime/vision/lingbot_local.py、realtime/vision/worker.py、realtime/vision/export_onnx.py、realtime/benchmarks/lingbot_local.py、realtime/tests/test_lingbot_local.py、docs/realtime/notes/lingbot-local-bridge.md。
先读 docs/realtime/notes/lingbot-navi-source.md、lingbot-ecosystem.md、deployment-latency.md 的相关小节，再读源码 /home/user/robbyant/lingbot-navi 的 local planner 与 fusion/edge_plan.py、fusion/edge_cache.py、fusion/prepare_local.py（只抽取视觉塔约 667 MB 与规划头 34.3 MB 的方法）。许可证与来源要写清楚。
1. 在 /home/user/work/lingbot_local/ 下载所需权重（只取需要的张量，不要下载 16 GB 全模型），新 venv 装 CPU 版 torch 等。本机 CPU 支持 AVX512-BF16、VNNI 与 AMX。
2. lingbot_local.py：LingBotLocalPlanner，输入 BGR 图像、曝光时刻机体位姿 T_odom_body、机体系或里程计系的参考路线，输出 realtime.navigation.reanchor.StampedPath（机体系 x 前 y 左，米；带 t_obs、goal_id、置信度）以及到达概率等。严格核对坐标、历史帧间隔（官方采样间隔）、图像预处理、内参差异（官方训练用的视场角与 G1 相机不同时怎么办：给出按官方内参重投影/裁剪的函数并说明影响）、路线重采样规则。与官方 LocalPlanner 的输出做逐元素一致性核对。
3. 延迟：本机 CPU（1、2、4 线程；FP32、BF16+AMX、INT8 动态量化；PyTorch 与 ONNX Runtime，条件允许再试 OpenVINO）逐阶段拆分：预处理、视觉塔、规划头。给出 P50/P95/P99 与数值偏差（轨迹点最大/均方根偏差、动作是否一致）。视觉特征缓存已在 fusion/edge_cache.py 做过，沿用其结论并核对官方当前版本是否已内置。
4. export_onnx.py：把视觉塔与规划头导出为 ONNX（固定输入尺寸，可选 FP16），用 ONNX Runtime 核对与 PyTorch 的一致性；说明在 Orin NX 上转 TensorRT 的命令与待实机核实项。导出文件不入库。
5. worker.py：通用异步模型 worker（可用于任何慢模型）：输入输出都用 SharedLatest（只保留最新帧），独立进程，看门狗与自动重启、超时丢弃、每次结果附带 t_obs / 位姿 / 推理耗时；模型卡死或崩溃不影响主进程。用假模型写测试（含卡死、崩溃、超慢）。
6. sim predictor：给 realtime/simulation/closed_loop.py 的 predictor 钩子（需要 .period 与 .tick(sim)）写两个适配类，放在 lingbot_local.py：OraclePredictor（用全局路径加可控噪声/偏置/延迟模拟学习模型输出，供延迟补偿对照实验；延迟从 sim.run_cfg.latency.draw('model', sim.rng) 取，预测必须用观测时刻的位姿和当时的路线生成，送达时写 sim.core.prediction）与 RealPredictor（用仿真前视相机图像真正跑网络，推理时间作为仿真延迟注入）。用 RealPredictor 在 office 场景跑一次，如实报告网络在简化渲染图像上的表现（很可能较差，这是域差异，不要粉饰）。
7. 如果时间允许，用 GrandTour 前视图像做开环评测：以机器人实际走过的后续 2.5 m 轨迹为参考路线与真值，报告轨迹误差，并对路线加横向偏置看模型是否能利用图像避障。
8. 笔记：接口契约、坐标核对结果、延迟表、量化结论、不能直接部署的原因逐条列出（以源码行号为证）。`

const LB_GLOBAL = `${COMMON}
【你的模块：空间记忆与语义目标】模块名 semantic_memory。
可写文件：realtime/semantic_memory/*.py、realtime/vision/lingbot_global.py、realtime/benchmarks/semantic_grandtour.py、realtime/tests/test_semantic_memory.py、docs/realtime/notes/lingbot-global-bridge.md。
先读 docs/realtime/notes/lingbot-navi-source.md 与 lingbot-ecosystem.md，再读源码 /home/user/robbyant/lingbot-navi 的 spatial_memory/、navigation 相关模型与预测接口（predict、prepare_observations、memory.npz 的 memory_xyz / memory_features / block_cu_seqlens、0.32 m 体素、32 px patch、内参与坐标约定 FLU）。
要回答用户的核心问题：能否用激光雷达给 LingBot-Navi 提供米制深度和尺度、用外部 SLAM 位姿、在行走中实时构建空间记忆，并用自然语言得到三维目标？要用真实代码和真实数据证明，而不是推测。
1. depth.py：雷达深度 → 图像 patch 深度。把最近若干秒的点（或 ColorMap/局部图的体素）变到曝光时刻的相机系，z-buffer 去遮挡，按 patch 稳健聚合，给出有效掩码与覆盖率。输入相机模型与位姿都来自 realtime 现有类型，畸变要处理。
2. memory.py：增量空间记忆：按体素保存特征、观测次数、最近观测时间、归属关键帧（与 mapping/backend.py 的关键帧对齐，回环后可重定位）；有界内存；导出为官方 memory.npz 格式；保存/加载以便跨任务复用；与官方 spatial_memory 实现做数值一致性核对（同样输入得到同样体素与特征）。
3. resolve.py：语义目标 → 可站立目标点。输入目标三维点（或带不确定度的点集）与局部/全局栅格，复用 realtime/navigation/navigator.py 的 standoff_poses，输出 (goal_id, position, yaw)。目标在未知区、在墙后、不可达时要有明确结果。
4. lingbot_global.py：官方全局模型的薄封装，异步使用（结果带 t_obs 与记忆版本）。权重 HF robbyant/lingbot-navi 的 navigation_transformer 为 16.13 GB FP32，本机可用磁盘约 25 GB、内存 15 GB：其中 BF16 部分 9.08 GB、FP32 部分 7.06 GB（主要是 16 个空间块，实际以 BF16 计算，存成 BF16 输出相同），全 BF16 约 12.7 GB，15 GB 内存偏紧。用 HTTP range 按张量下载并直接转成 BF16 分片存到 /home/user/work/semantic_memory/，不要落地 FP32 全量；加载用 mmap（页缓存可回收）；语言部分可以再做 INT8 权重量化把常驻内存压到 10 GB 以内（要说明对输出的影响）；加载前确认可用内存足够，防止触发 OOM 影响其他人。笔记估计 CPU 上一次请求要 8–20 分钟：给公开代码加上提示侧 KV 缓存或固定模板填充可以少跑很多次前向，值得先做。给这一步设时间上限：先完成 1–3、7，再尝试 4–5；若两小时内仍跑不通就按第 6 条如实收尾。CPU 支持 AMX BF16，可以用 2–3 个线程跑（nice -n 10）。若某些算子只支持 CUDA，用等价的 PyTorch 实现替换并说明。全部实验完成后删除权重。
5. 实验（GrandTour 2024-11-11-16-14-23 真实数据；位姿来自本项目 LIO，深度来自 MID-360，必要时再用 Hesai 对比）：先看图像里有什么物体，构建记忆，提出 5–10 个自然语言目标（含 1–2 个场景里不存在的），记录模型原始输出、解析出的三维坐标、与点云/图像中人工核对位置的距离（人工核对即你查看图像与点云得到，写明方法与不确定度）、每阶段耗时与峰值内存。负面或含糊的结果如实写。
6. 若全局模型实在无法在本机运行，写明卡在哪一步、已验证到哪一步（例如记忆写入与官方加载器一致），不要编造结果。
7. 测试不依赖权重：用随机特征验证记忆增删、重定位、导出导入、深度投影、遮挡、覆盖率。
8. 笔记：接口契约（逐字段）、单位与坐标核对、耗时与内存表、能与不能的结论，并逐条回答：是否必须 3DGS 场景、是否必须完整 VLM、能否用外部位姿、能否用雷达深度、能否复用已有雷达地图、公开权重缺什么。`

const REVIEW = (name, build, extra) => `${COMMON}
【你的角色：对抗复核】模块：${name}。实现者的自述如下（可能有误或夸大）：
<<<
${JSON.stringify(build).slice(0, 14000)}
>>>
你的任务是证明它哪里不对，然后修好。可写文件与实现者相同（见自述 files），外加对应测试文件。
- 先通读全部代码与文档，再实际运行测试和关键命令；不要只看自述。对每条 evidence 至少抽查关键的几条，能否复现要写明。
- 重点检查：坐标系/单位/时间基准错误，竞态与资源泄漏，边界输入，失效时的行为，文档与代码不一致，数字没有来源或条件缺失，把仿真写成真机，测试只测了顺利路径，以及对主流程接口的误用。
${extra}
- 发现的问题直接修复并补回归测试；不值得修或越权的写进返回值。修完后重新跑全部相关测试。
- 返回值用同一结构：summary 里先列“发现并修复的问题”，再列“仍存在的问题”；numbers 只保留你确认过的。`

phase('Build')
const build = (key, prompt) => agent(prompt, { label: `build:${key}`, phase: 'Build', effort: 'high', schema: RESULT })
const review = (key, name, extra) => (r) => r && agent(REVIEW(name, r, extra), { label: `review:${key}`, phase: 'Review', effort: 'high', schema: RESULT })
  .then(v => ({ key, build: r, review: v }), e => ({ key, build: r, error: String(e) }))

const lingbot = parallel([() => build('lingbot-local', LB_LOCAL), () => build('semantic', LB_GLOBAL)]).then(async ([a, b]) => {
  const v = await agent(REVIEW('LingBot 接入（局部规划器 + 空间记忆与全局模型，两位实现者）', { local: a, global: b },
    '- 特别核对：与官方源码的数值一致性是不是真的在比同一件事；延迟数字是否预热、是否有负载；历史帧间隔与官方是否一致；雷达 patch 深度在遮挡边缘是否取错；语义结果是否被夸大；权重许可证说明是否准确。'), { label: 'review:lingbot', phase: 'Review', effort: 'high', schema: RESULT }).catch(e => ({ error: String(e) }))
  return { key: 'lingbot', build: { local: a, global: b }, review: v }
})

const results = await Promise.all([
  build('g1-adapter', ADAPTER).then(review('g1-adapter', 'G1 适配层', '- 特别核对：想尽办法让它在不满足条件时发出非零速度（指令过期、监督器 latched、fsm 不对、遥控失联、进程重启后残留的共享内存旧指令、时钟倒退、NaN、RPC 线程卡死后恢复时重放旧指令、配置缺失、环境变量残留），每个都写成测试；确认没有任何路径能触达除速度以外的运动接口。')),
  build('calibration', CALIB).then(review('calibration', '外参与时间标定', '- 特别核对：参考标定的变换方向，扰动注入与误差计算是否同一约定，时间偏移符号，是否在同一段数据上既调参又汇报，收敛判据是否偷看真值；FK 用随机关节角与 MuJoCo 交叉验证。')),
  build('visualization', VIEWER).then(review('visualization', '实时三维可视化', '- 特别核对：亲自打开页面截图查看（两种视口、两种数据源），断线、慢客户端、长时间运行的内存，update() 在块积压时是否真的守住预算，回环后旧位置的块是否残留。')),
  lingbot,
])
return results