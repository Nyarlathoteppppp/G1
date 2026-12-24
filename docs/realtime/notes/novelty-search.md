# 候选创新点查重笔记（novelty search）

> 状态：完成。最后更新：2026-12-23。先读 §0；§1 是逐篇证据，按查到的先后排列；§2 是自查实验 E-P3 至 E-P5；§3 是检索记录与局限。
> 范围：C1–C10 + 自提问题。检索渠道：arXiv 搜索页、arXiv API、Semantic Scholar、WebSearch；读到方法部分才写“确切差别”。
> 证据等级：【全文】= 读过论文 HTML/PDF 的方法段；【摘要】= 只读到摘要；【检索摘要】= 只来自搜索引擎摘要，需复核。

## 0. 结论速览

### 0.1 一句话

C1–C10 没有一项能原样宣称原创。C2、C4、C6、C7、C8、C9、C10 已被做完；C1 的部件都有先例，剩余收益约 0.3 px；C5 的原理已有，只剩 Orin 上的争用实测。新增的两个候选中，**(a) 噪声感知退化判据已被 Hatleskog & Alexis（RA-L，2024）完整发表**，不能宣称；**(b) 旧预测有效性证书**的重锚定、过期拒绝、速度公式也都有先例，只剩一条窄缝。唯一有自己真实数据支撑、且没有找到相同工作的，是**细障碍的漏检与误清除概率**（E-P3），但它目前只有一个采集任务、一种障碍物。

证据的性质：所有自查实验用的都是公开的四足数据（GrandTour）或仿真、合成数据，**没有 G1 真机数据**。

### 0.2 判定总表

| 方向 | 最接近的已有工作 | 确切差别 | 结论 |
| --- | --- | --- | --- |
| C1 步态相位感知的雷达-视觉融合 | [Shan et al. 2020, ITSC](https://arxiv.org/abs/2003.03954)（像素协方差传播）；[Gaussian Splatting on the Move, ECCV 2024](https://arxiv.org/abs/2403.13327)（按像素速度选帧）；[Periodic SLAM, ICRA 2022](https://par.nsf.gov/servlets/purl/10335323)（按步态相位分段）；[MIF, RSS 2026](https://arxiv.org/abs/2605.21935)（G1 步态模糊抑制） | 只剩“同一帧所有像素共享的时间/外参误差不能被多视角平均掉”。[SA-LIVO 2026](https://arxiv.org/abs/2606.25699) 已指出，未用于上色。在线标定时间偏移后剩余约 0.3 px（由 E-P2 推算） | **部件已被做完**，只作工程 |
| C2 雷达约束流式视觉重建的尺度漂移 | [SceneVGGT 2026](https://arxiv.org/abs/2602.15899)（在线滑窗，每块用雷达深度定尺度）；[LiDAR-VGGT 2025](https://arxiv.org/abs/2511.01186)；[G-CUT3R 2025](https://arxiv.org/abs/2508.11379) | 无实质差别；换成 LingBot-Map 只是换主干 | **已被做完** |
| C3 延迟补偿 + 有效性证书 + v(τ) | [AsyncShield 2026](https://arxiv.org/abs/2604.24086)（位姿缓冲重锚定）；[Staleness Deadlines 2026](https://arxiv.org/abs/2611.26858)（共形有效期 + 刹停）；[CORE 2026](https://arxiv.org/abs/2602.19983)（VLM 延迟 → 最大速度）；[Caging VLN, Humanoids 2026](https://arxiv.org/abs/2611.04972)（G1，屏障函数保证，但声明不含延迟与位姿误差） | 见 0.3 (b) | **有窄缝**，抢发风险高 |
| C4 自适应关键帧 | [AdaptSLAM, INFOCOM 2023](https://arxiv.org/abs/2301.04620)；[AIM-SLAM 2026](https://arxiv.org/abs/2603.05097)；[LeanGate 2026](https://arxiv.org/abs/2604.08718) | 无；另有本项目负结果（研究日志第 8 条） | **已被做完** |
| C5 按不确定性分配算力 | [RoboRun 2021](https://arxiv.org/abs/2108.13354)；[Good Graph 2020](https://arxiv.org/abs/2008.10123)；[RARRL 2026](https://arxiv.org/abs/2603.16673) | 只差 Orin 上 LIO 与视觉模型争用的实测，没有硬件 | **原理已被做完** |
| C6 雷达子图锚定的空间记忆 | [P-POSEMEM 2026](https://arxiv.org/abs/2609.15475)（MID-360 + FAST-LIO2，761 次回环不重编码）；[FM-RAG Fusion 2026](https://arxiv.org/abs/2612.11304)；[FindAnything 2025](https://arxiv.org/abs/2504.08603) | 无；LingBot-Navi 自己就是分块局部坐标系 | **已被做完** |
| C7 自由空间证伪过期语义 | [DynaMem, ICRA 2025](https://arxiv.org/abs/2411.04999)；[Khronos, RSS 2024](https://arxiv.org/abs/2402.13817)；[SuperMap 2026](https://arxiv.org/abs/2608.22896)（MID-360 雷达深度残差） | 只剩“细物体被误删的概率”，并入 0.4 | **已被做完** |
| C8 在线外参与时间偏移 | [R3LIVE 2021](https://arxiv.org/abs/2109.07982)；[Park et al., RA-L 2020](https://arxiv.org/abs/2001.06175)；[PA-LVIO 2026](https://arxiv.org/abs/2603.16228)；[FREE-LIVO 2026](https://arxiv.org/abs/2611.07463) | 无 | **已被做完** |
| C9 人形无先验地图语义导航 | [X-Nav 2026](https://arxiv.org/abs/2611.17598)（双足，不用地图，雷达测距 + 重锚定）；[SysNav 2026](https://arxiv.org/abs/2603.06914)（三种底盘含 G1，MID-360）；ASENA [2609.39207](https://arxiv.org/abs/2609.39207)（G1 + 倒装 MID-360） | 只有系统实现的差别 | **已被做完** |
| C10 慢模型 + 确定性规划器 | [Caging VLN 2026](https://arxiv.org/abs/2611.04972)（同一机器人）；[Slow Brain, Fast Planner 2026](https://arxiv.org/abs/2606.20458)；[SysNav 2026](https://arxiv.org/abs/2603.06914) | 无 | **已被做完** |
| (a) 噪声感知的退化判据 H/B | [Hatleskog & Alexis, RA-L 2024](https://arxiv.org/abs/2410.10784) | 见 0.3 (a) | **已被做完** |
| (b) 有效性证书与 v(τ) | 同 C3，另有 [Keep the Geometry 2026](https://arxiv.org/abs/2612.10264)、[NeuroSafeNav 2026](https://arxiv.org/abs/2612.10030) | 见 0.3 (b) | **有窄缝** |
| (c) 细障碍漏检与误清除概率（自提，原 P3） | [Lambda-Field 2019/2020](https://arxiv.org/abs/2011.08045)；[Konolige 1997](https://typeset.io/pdf/improved-occupancy-grids-for-map-building-dfo1ffgr9h.pdf)；[Verifiable Obstacle Detection, ISSRE 2022](https://arxiv.org/abs/2208.14403) | 见 0.4 | **可做，窄**；需多任务复现 |
| (d) 里程计协方差的可用性（自提，E-P4） | [You Should Be Properly Scoring Your Odometry 2026](https://arxiv.org/abs/2609.25900)；[Protection Level LIO 2026](https://arxiv.org/abs/2605.09383) | 现象和“给出有界保护级别”都已有 | **已被做完**，工程上必须处理 |

### 0.3 两个新增候选

**(a) 用 H/B 判退化：已被做完。** 审查笔记 `audit-lidar.md` 的 E11 独立推出：法向噪声让信息矩阵多出一项 `B = Σ w A Σ_n Aᵀ`，在无特征方向上 H 几乎全是 B，所以固定阈值失灵。Hatleskog & Alexis 的 §II-D 标题就是 “On Noise-Induced Spurious Information”，式 (15) 写明 `E[Ĥ] = H + Σ`，其中 `Σ = Σ_i cov(v̂_i)` 与 B 是同一个量；式 (20) 用 `P(a_u ≥ s·ξ_u)`、`s = 10` 做无量纲信噪比判据，还给出噪声的方差、软衰减更新和开源代码 [全文]。H/B 是它的均值版本，更弱。

我检查过一个可能的缝隙：他们假设各对应点的法向噪声相互独立（§II-C），而面元地图里同一格的点共用一个法向。合成蒙特卡洛（2600 点，法向噪声 1.5°，本机 CPU）的结果是均值不变，标准差随面元数减少而变大：800 / 200 / 50 / 12 个面元时为独立理论值的 2.1 / 3.7 / 7.2 / 14.7 倍。判据主要看均值，所以只有真实信息恰好在阈值附近时才有差别（真实信息为伪信息的 9 倍时，200 个面元下的概率从 0.001 变成 0.19）。**这个缝隙不值得写论文。**

同类工作还有：[X-ICP](https://arxiv.org/abs/2211.16335)（逐对应点的可定位性分类）、[Informed, Constrained, Aligned](https://arxiv.org/abs/2408.11809)（退化处理方法的实地对比）、[DCReg, IJRR](https://arxiv.org/abs/2509.06285)（Schur 补解耦）、[LiLi 2026](https://arxiv.org/abs/2609.17145)（扰动 + 重新关联）、[Degenerate in Whose Frame? 2026](https://arxiv.org/abs/2608.15532)（广义特征值，对坐标系与尺度不变的无量纲判据）。

**(b) 有效性证书：先指出一个容易犯的错误，再说剩下什么。**

把旧轨迹变换到里程计系之后，它只是一条候选曲线。只要在执行前用**当前**雷达地图逐点检查，雷达看得见的障碍的安全性就只取决于雷达地图的年龄 τ_f，**与模型的年龄 τ_s 无关**；位姿增量误差只影响“还是不是模型想去的地方”，不影响“会不会撞”。所以“模型越旧就必须走得越慢”在一般情况下不成立。模型年龄只在一种情况下约束速度：危险只有慢模型看得见，雷达看不见（玻璃、细绳、语义禁区）。

由此得到两条速度上限（推导见 `RESEARCH_IDEAS.md` §2），取较小者。用本系统参数算出的分界（反应 0.35 s、减速 0.8 m/s²、余量 0.12 m，**推算，参数未经实机核实**）：机器人以 0.5 m/s 行走、慢模型每次确认前方 3 m 时，慢模型的峰值年龄要超过 **5.1 s** 才会成为约束；确认 1.5 m 时是 2.1 s。M1 Pro 现状的最大观测年龄 1.64 s（时序仿真，`deployment-latency.md`）还没到这个分界。

| 组成部分 | 谁已经做了 |
| --- | --- |
| 用位姿历史重锚定 | AsyncShield、Slow Brain、X-Nav、NeuroSafeNav |
| 按年龄衰减、超时拒绝、切换前重新验证 | Slow Brain（指数衰减 + 5 s）、DiffWAM、AlphaAdj（1.8 s）、NeuroSafeNav（随风险缩短） |
| 共形上界 + 有效期 + 刹停兜底 | Staleness Deadlines（仅仿真，机器人和行人状态均为真值） |
| 位姿增量协方差进入清距下界 | Keep the Geometry |
| 延迟 → 最大速度（快层） | Falanga 2019、MAVBench、本项目 `realtime/cpp/include/g1rt/planner.hpp` 的 `safe_speed` |
| 延迟 → 最大速度（慢层，语义障碍） | CORE，`v_max = D/κ*`，按检测次数的概率保证 |
| 观测后新障碍的最坏情形 | OA-MPC、被动安全文献 |
| 定位误差、推理延迟、跟踪误差合进屏障函数 | **Caging VLN 明确写未处理**，并列为未来工作 |

没有找到的有两件事：① 冻结导航模型的路点误差随**观测年龄**的标定曲线（ViNT、NoMaD、LingBot-Navi、CPNav、MetricNet 都没有测）；② 把两层年龄分开、说明慢层年龄何时不起作用的显式条件和对照实验。①是测量，②是对已知公式的组合。数学增量很小，价值主要在实验。

### 0.4 自提候选 (c)：细障碍的漏检与误清除

在 GrandTour 的博物馆任务里（真实数据，四足），离地约 0.55 m 的围栏绳要到中位 **1.95 m** 才有第一次回波，同高度的实体结构在统计窗口上限 3.4 m 就有。更重要的是光束不独立：1 s 内有 12–24 条光束穿过绳所在体素时，独立假设预测漏检率 0.08，实际 **0.73**；贝塔-二项模型预测 0.67。细节见 E-P3。

| 已有工作 | 做了什么 | 差别 |
| --- | --- | --- |
| Konolige 1997 | 指出同一位姿的重复读数几乎不增加信息，用位姿日志去重（声纳） | 没有给出相关系数随距离的标定，也没有连到速度 |
| Lambda-Field [1903.02285](https://arxiv.org/abs/1903.02285)、[2011.08045](https://arxiv.org/abs/2011.08045) | 命中/穿过次数 → 置信界 → 随速度变化的风险 | 假设光束独立；二维 |
| [2208.14403](https://arxiv.org/abs/2208.14403)、[2209.01710](https://arxiv.org/abs/2209.01710) | 由旋转雷达线束几何推导可检测距离 → 停车距离 | 确定性模型，不适用于非重复扫描 |
| [Kong et al. 2021](https://arxiv.org/abs/2103.00406) | Livox 雷达上无人机避细杆 | 没有漏检概率 |
| RI-DVP（[Remote Sens. 2026, 18, 821](https://doi.org/10.3390/rs18050821)）、[DUFOMap](https://arxiv.org/abs/2403.01449)、[FreeDOM](https://arxiv.org/abs/2504.11073) | 防止动态物体清除误伤细结构 | 没有误清除概率 |
| [UniPoint 2026](https://arxiv.org/abs/2609.23666)、[2609.19272](https://arxiv.org/abs/2609.19272) | 人形机器人对细障碍失效的报告（后者为 G1 + MID-360） | 说明问题真实存在，没有概率模型 |

### 0.5 不该作为创新点宣称的内容

位姿历史重锚定；年龄衰减、超时与拒绝；“首个异步大模型有效期证书”；v(τ) 公式及其加入定位误差的版本；像素协方差传播；逆方差颜色融合；按模糊或步态相位选帧；雷达给前馈重建定尺度；记忆挂在子图上回环后不重编码；自由空间删除过期语义；在线外参与时间标定；“首个 G1 + MID-360 无图语义导航”；“模型给先验、确定性层保安全”；自适应关键帧与不确定度驱动的算力分配；事件触发的重新查询；占据的 Beta 后验或置信界；“同一位姿的读数不独立”；噪声感知的退化判据；LIO 协方差过自信这一现象；“道路被挡 → 删边 → 重规划”（[HaltNav](https://arxiv.org/abs/2603.12696) 已做）。

### 0.6 对正在开发的系统有直接影响的发现

1. **`LocalMap` 会忘掉细绳**（真实四足数据重放，E-P3）：0.9–1.5 m 处只有 21% 的帧标成障碍，65% 标成空闲。清除规则在证据降到 0 以下时把最近命中记录一起清零，`obstacle_hold` 因此失效（`realtime/cpp/src/local_map.cpp:231-237`）。改一处条件、保持 2 s 后变为 71% / 14%，见 E-P3 (f)。后来 `c53dd0f` 按“2 次命中确认、保持 2 s”合入：0.9–1.5 m 处标成障碍 68%、空闲 17%；1.5–2 m 处仍有 30% 标成空闲，只是减轻，没有解决。
2. **不要用 LIO 自报的协方差当安全余量**（E-P4）：2 s 位移误差的 95% 分位是它的 3.4–7.9 倍。
3. **`position_sigma` 门限在“弱特征走廊”里不报警**（E-P5，仿真）：9 m 走出 0.23–0.29 m 误差，`position_sigma` 只有 0.022–0.029 m，门限是 0.10 m。
4. 兜底必须会绕行，不能只刹停：独立仿真评测里，给端到端模型加刹停罩后碰撞率从 70.8% 升到 75.8%（[2612.31680](https://arxiv.org/abs/2612.31680)，论文声称）。
5. 低角速度帧上色误差约减半（真实数据，E-P2），但要留一部分高角速度帧，否则时间偏移标定变差。

### 0.7 回答姊妹笔记留给本文的问题

| 问题 | 来源 | 回答 |
| --- | --- | --- |
| 有没有对学习模型开环轨迹、把几项误差合成一个判据并给漏检率的工作 | `deployment-latency.md` §5.3 | 未找到；最近的是 Staleness Deadlines 与 Caging VLN |
| 学习轨迹误差随年龄增长的标定曲线 | 同上 | 未找到。可在 CPU 上离线测 |
| 回环使 map→odom 跳变后旧路线怎么办 | 同上 | P-POSEMEM 处理语义记忆；局部轨迹应只放在 odom 系，不受影响 |
| 雷达约束流式重建是否还有空间 | `lingbot-ecosystem.md` §11 | 没有，SceneVGGT 已在线做 |
| 步态晃动对 RGB 导航模型的影响 | 同上 | [HumanoidVLN](https://arxiv.org/abs/2608.12860) 记录了晃动但没有单独消融；[VLN-PE](https://arxiv.org/abs/2507.13019) 认为相机高度是主因。只适合作一项消融 |
| 把“被拦下”反馈给模型 | 同上 | 图层面已有（HaltNav、[Obstructed VLN](https://arxiv.org/abs/2407.21452)）；对冻结的端到端路点模型未找到，但会绕行的规划器是更强的基线，研究价值低 |

## 1. 逐项查重（原始证据）

### C1 步态相位感知的雷达-视觉融合

已读到的最接近工作（先记录，后面整理）：

- Chang et al. 2019，蛇形机器人单目 ORB-SLAM，<https://arxiv.org/abs/1908.07101>【全文】：每个步态周期只采一帧（2.5 s），“coinciding with gait phase during which velocity of the camera frame is minimal to reduce motion blur”。→ “按步态相位选低模糊帧”这句话本身已有先例。
- da Silva et al. 2020，假肢小腿相机，<https://arxiv.org/abs/2006.15224>【全文】：用 IMU 判断支撑相（脚静止）来触发采集低模糊图像，并称之为 key-frame selection。→ 同上。
- KILVO（TMECH 接收，2026-08），<https://arxiv.org/abs/2608.05647>【全文】：人形机器人腿部运动学+IMU+雷达+视觉紧耦合 ESIKF，输出彩色点云；没有步态相位选帧，也没有投影误差方差模型，只提到“限制最大曝光以避免模糊”。
- **Shan et al. 2020**（ITSC），<https://arxiv.org/abs/2003.03954>【全文】：用无迹变换把“自运动估计不确定度 + 传感器时间抖动（time jitter）+ 外参/内参”逐级传播到每个雷达点的**像素坐标均值与 2×2 协方差**，仿真用 NEES 卡方检验一致性。→ C1 的 σ_px² 模型的主体（ω、v、σ_t、外参项）已被完整发表，且比一阶对角近似更一般。
- Berrio et al. 2020，<https://arxiv.org/abs/2007.05490>【摘要】：把上面的概率投影用于语义体素图的逐体素概率更新（即“按投影不确定度加权融合”）。→ C1 “对观测做不确定度加权”已有语义版。
- **Spectacular AI / Gaussian Splatting on the Move**（ECCV 2024），<https://arxiv.org/abs/2403.13327> 附录 A.5 式 (21)【全文】：模糊分数 M_i = mean_j ||J_i(ω_i×(R_i l_j+p_i)+v_i)||，由 VIO 的角速度/线速度算路标像素速度，丢弃邻域内分数最高的候选关键帧。→ C1 “用 f|ω|、f|v|/d 选关键帧”已被做过，并且他们自己的消融显示该步骤对结果影响很小。
- **SA-LIVO**（2026-06），<https://arxiv.org/abs/2606.25699>【全文·部分】：指出外参误差、时间偏移误差、卷帘残差是“一帧内所有观测共享的误差”，不会随点数平均掉；在线估计该帧公共误差并给视觉信息量加方向性上限。→ 直接打击“逐点独立方差”的假设，C1 若继续做必须处理帧内相关性。
- FAST-LIVO-RS（2026-11），<https://arxiv.org/abs/2611.40722>【摘要】：卷帘感知的直接法 LIVO，按行时间投影并着色；在 GrandTour 上评测。→ 卷帘项的“建模并纠正”已有，且用的就是 GrandTour。
- R3LIVE / R3LIVE++，<https://arxiv.org/abs/2109.07982>、<https://arxiv.org/abs/2209.03666>【检索摘要】：地图点颜色/辐射度的贝叶斯更新（按协方差加权）。→ “逆方差颜色融合”是既有做法。
- OmniColor（ICRA 2024），<https://arxiv.org/abs/2404.04693>【摘要】：按无参考模糊度在每个时间段选最清晰帧，再全局优化相机位姿。
- Periodic SLAM（ICRA 2022, CMU），<https://par.nsf.gov/servlets/purl/10335323>【检索摘要，待读全文】：把步态周期切成若干段，每段当作独立的视觉 SLAM session，再用 IMU 因子连接。→ “步态相位用于视觉 SLAM”的直接先例。

### C2 雷达几何约束抑制流式视觉重建的尺度漂移（原始证据）

- **LiDAR-VGGT**（2025-11），<https://arxiv.org/abs/2511.01186>【全文】：自称首个把 LIO 与 VGGT 融合得到米制、全局一致彩色点云的系统；LIO 位姿做 Sim(3)+尺度 RANSAC（按轨迹线性度挑内点）→ 与雷达点云做带包围盒正则的 Sim(3) 配准 → 会话级 PGO。离线、按 session 处理，不是流式。
- **SceneVGGT**（2026-02），<https://arxiv.org/abs/2602.15899>【全文】：滑窗**在线**，每个 block 用“预测深度 vs 雷达深度”的 L2 最优尺度取中位数，乘到平移与深度上；原文结论：“By integrating LiDAR-derived scale at each step, we effectively mitigate the long-term drift that typically affects monocular-based systems”。→ 与 C2 的核心主张一致（室内、消费级雷达）。
- **G-CUT3R**（2025-08），<https://arxiv.org/abs/2508.11379>【摘要】：给流式 CUT3R 加深度/内参/位姿先验编码器（零卷积融合），任意组合。Pow3R <https://arxiv.org/abs/2503.17316>、MapAnything <https://arxiv.org/abs/2509.13414> 同样支持深度/位姿输入。→ “把米制深度/位姿作为条件喂给前馈重建网络”已被做过。
- MASt3R-Fusion（2025-09），<https://arxiv.org/abs/2509.20757>【检索摘要】：前馈点图 + IMU + GNSS 紧耦合因子图。
- LingBot-Map 2.0（2026-11），<https://arxiv.org/abs/2611.36099>【检索摘要】：作者自己把“接入 IMU/测距以锚定米制尺度”列为 future work。→ 官方团队或跟随者很可能马上做，时间窗口很短。
- SCALE（AAAI 2027），<https://arxiv.org/abs/2612.14392>【摘要】：对几何基础模型 SLAM 的尺度漂移做闭式校正（回环候选，不用雷达）。

### C3 异步导航模型的延迟感知补偿 + 有效性证书 + v(τ)（原始证据）

- **AsyncShield**（2026-04），<https://arxiv.org/abs/2604.24086>【全文】：提出 “Latency is Geometry”。边缘端维护里程计位姿环形缓冲 B={(t_k, T_W^O(t_k))}，按 VLA 包的锚定时间戳插值取历史位姿，再用解析 SE(2) 变换把旧自我系航点重投影到当前系；明确写道漂移被限制在单个通信周期内。避障交给 PPO-Lagrangian 适配器。Unitree Go2 实机。→ C3 的“位姿历史重锚定”已被完整做过；**没有**位姿增量不确定度、没有有效性判据/拒绝机制、没有年龄→速度约束。
- **DiffWAM / FastDreamer**（2026-09），<https://arxiv.org/abs/2609.39763> §4.3【全文】：区分捕获、请求、完成、切换、旧计划过期五个时间戳；切换前“must be realigned and revalidated or rejected; changing its timestamp alone is insufficient”。→ “过期则重对齐/重验证/拒绝”的流程已有（无人机，未给出形式化界）。
- **CORE**（2026-02），<https://arxiv.org/abs/2602.19983> 定理 1 与附录 B-D2【全文】：用非负上鞅/Ville 不等式给出语义障碍的概率安全保证，并把“VLM 延迟 + 最大速度”无量纲化为“走完感知距离 D 期间能拿到的观测次数 κ*”，从而得到最大安全速度 D/κ*（例：D=4 m、0.35 m/s、延迟约 3 s、κ*=3）。→ “大模型延迟 → 允许速度”的概率证书已有。
- **MAVBench / Role of Compute / F-1**，<https://arxiv.org/abs/1905.06388> 式 (2)、<https://arxiv.org/abs/1906.10513>、<https://arxiv.org/abs/2111.03792>【检索摘要】：v_max = a_max(√(δt² + 2d/a_max) − δt)。→ 确定性的 v(τ) 公式早已存在，不能宣称。
- Falanga, Kim, Scaramuzza, RA-L 2019 “How Fast is Too Fast?”：感知延迟、感知距离、最大加速度与可容忍速度的关系。→ 同上。
- AsyncVLA（2602.13476）、TIC-VLA（ICML 2026，2602.02459）、AceVLN（2611.27255）、RTNav（2608.26496）、DualVLN（2512.08186）、ABot-N1（2607.10383）【摘要】：分别用边缘适配器微调、把延迟元数据/累计位移作为条件、潜变量外推、异步模块化、慢-快双系统、像素目标持续跟踪来处理异步。都没有给“何时必须拒绝”的可验证条件。
- **Slow Brain, Fast Planner**（2026-06），<https://arxiv.org/abs/2606.20458> §3.3、附录 C.3/D.2【全文】：把 VLM 1–3 s 前选中的轨迹“motion-compensate … into the current robot frame using odometry”，与规划器当前候选做几何相似度，再乘 exp(−Δt/τ_decay)，并设 5 s 硬超时（超时停车或只用规划器）。→ C3 的重锚定 + 年龄衰减 + 过期拒绝，以及 C10 的“模型只给先验、规划器说了算”，都已出现；但衰减常数是手调的，没有不确定度来源与保证，作者自己说衰减只是 “robustness insurance”。
- **SEER**（2026-12），<https://arxiv.org/abs/2612.09158>【全文·部分】：卡尔曼估计 + 事件触发重规划 + 动作块安全过滤，裕度用 split-conformal 分位数标定，给出价值损失界、FDR 界、约束满足命题。面向机械臂。→ “共形分位数 + 动作块校验”已有，缺的是移动底座/观测年龄/里程计协方差。
- AlphaAdj（2026-03），<https://arxiv.org/abs/2603.21142>【摘要+检索摘要】：异步 VLM 调 CBF 参数，超过 T_stale=1.8 s 丢弃语义信号、退回几何上限。
- AEGIS（preprints.org 202608.1220，2026-08）【检索摘要，正文被 Akamai 拦截】：机械臂安全投影，“hold radius is an explicit function of a semantic belief and of the age of the verdict that produced it”。→ “裕度是观测年龄的显式函数”这一思想已出现在操作领域，需要拿到全文再比对。
- When Delay Meets Drift（2026-11），<https://arxiv.org/abs/2611.02101>【全文·部分】：定义 action age A_t = t_exec − t_obs；π0.5/LIBERO 4000 对照集，400 ms 延迟在视角偏移 60° 时使安全违规率多升 33.5 个百分点（交互项）。→ 好的动机引用；是立场/测量论文，没有给界。
- DualVLN on Jetson Thor（NeurIPS 2026 workshop），<https://neurips.cc/virtual/2026/170076>【摘要】：H1 人形仿真，观测年龄 P95 从 2.91 s 降到 0.99 s；结论“inference speed alone determines neither observation freshness nor navigation quality”。
- LiveVLN（2026-04），<https://arxiv.org/abs/2604.19536>【全文·部分】：guard buffer + revisable tail，G1 上等待占比 30.5%；PPC（2605.11459）给动作块的闭式时/空修正；EasyNav（2611.19894）把 validity timestamp 做成导航栈的架构契约。
- PASSAVOID（Bouraine/Fraichard/Salhi 2012）、OA-MPC（2211.09156）、OcclusionCBF（2609.06342）【检索摘要/摘要】：对“视野外/观测后可能出现的障碍”取最坏情形的被动安全保证。→ “观测后新障碍”那一项可直接借用其最坏情形可达集，不能当作原创。

### C4 自适应关键帧选择（原始证据）

- **AdaptSLAM**（INFOCOM 2023），<https://arxiv.org/abs/2301.04620>【检索摘要】：在算力与带宽约束下，用局部/全局地图不确定度模型选关键帧子集，低复杂度算法带最优性分析。→ C4 与 C5 的核心命题已被做过。
- Thorne et al.，Submodular Optimization for Keyframe Selection & Usage in SLAM，<https://arxiv.org/abs/2410.05576>【检索摘要】：在线子模关键帧选择（雷达）。
- Carlone & Karaman，Attention and Anticipation（T-RO 2019），<https://arxiv.org/abs/1610.03344>【检索摘要】：有限算力下按未来不确定度选特征，贪心 + 子模界。
- Zhao, Smith, Vela，Good Graph to Optimize（2020），<https://arxiv.org/abs/2008.10123>【检索摘要】：预测可用优化时间 → 设预算 → 选条件数最好的子图。即“信息增益/单位算力”。
- Jha et al. 2025，<https://arxiv.org/abs/2510.23928>；Keyframe-Based Feed-Forward VO（RL 选帧，VGGT 主干），<https://arxiv.org/abs/2601.16020>【检索摘要】：前馈重建前端的自适应选帧。

### C5 按地图不确定性动态分配算力（原始证据）

- **RoboRun**（2021），<https://arxiv.org/abs/2108.13354>【检索摘要】：按空间精度/体积/速度/可见度动态调节感知-建图-规划算力，任务时间 4.5×、能耗 4×。
- AdaptSLAM 同上（不确定度驱动）。
- When Should a Robot Think?（2026-03），<https://arxiv.org/abs/2603.16673>【检索摘要】：RL 决定是否调用昂贵推理及分配多少算力。VOILA（2602.03007）：按信息价值选保真度。

### C6 雷达子图锚定的视觉空间记忆（原始证据）

- **P-POSEMEM**（2026-09），<https://arxiv.org/abs/2609.15475>【全文·部分】：每个语义观测存成“出生关键帧局部系里的不可变事件”，回环/边缘化后按图优化结果重投影，语义不重编码；实机用 **Livox MID-360 + FAST-LIO2 + Jetson AGX Thor**，761 次回环、最大改写 47 m、目标翻转 0/288。并给出 D_proj（图改写一致性）度量。→ C6 的“回环后只做刚体变换而不重新编码”已被更严格地做过，连传感器都一样。
- **FM-RAG Fusion**（2026-12），<https://arxiv.org/abs/2612.11304> §IV-B、§V-C【全文】：“submap-anchored TSDF blocks that deform rigidly with pose-graph updates”，明确“without historical TSDF re-integration”；OpenCLIP/Qwen 特征随实例锚点走。
- **FindAnything**（2025-04），<https://arxiv.org/abs/2504.08603>【全文·部分】：开放词汇特征写进体素子图，跟踪子图间刚体变换并在回环后更新；底座 OKVIS2-X 可配雷达。
- **OVO**（RA-L，2024-11），<https://arxiv.org/abs/2411.15043> §III-C【全文·部分】：回环后 P_n := T'_n T_n^{-1} P_n，CLIP 描述子不重算，只做实例合并。
- LEXIS（ICRA 2024，2309.15065）、Embedding Pose Graph（2403.13777）【摘要】：把基础模型特征挂在位姿图节点上。
- LingBot-Navi 自身：README 第 146 行写明 “Each block retains its own local coordinate frame”（commit 3036732）。→ “分块局部系 + 刚体变换”是被适配对象的原生设计。

### C7 动态环境语义地图更新，用雷达自由空间证伪（原始证据）

- **DynaMem**（ICRA 2025），<https://arxiv.org/abs/2411.04999>【全文·部分】：“We use ray-casting to find the outdated voxels”，落在当前深度之前的旧体素连同 VLM 特征一起删除。→ “自由空间射线证伪过期语义”已被做过（RGB-D，2 m 内）。
- **DREAM**（2026-05），<https://arxiv.org/abs/2606.00576>【全文·部分】：MID-360 + FAST-LIO2 + RTAB-Map 位姿图 + DynaMem 式射线删除（3 m 内，用 RGB-D 深度）+ 位姿图修正后的重积分。→ 平台、传感器、机制都几乎重合。
- **Khronos**（RSS 2024），<https://arxiv.org/abs/2402.13817> §V【全文·部分】：用“library of rays”保存自由空间证据，区分 presence / absence / occlusion，且射线端点随位姿图形变。→ 回环一致的自由空间证伪已被做过。
- **OmniNav**（2026-09），<https://arxiv.org/abs/2609.08159> §IV-A【全文·部分】：实例级二状态马尔可夫 + support/empty/occluded 计数似然的贝叶斯持久性后验，防止过期实例进入语义查询。
- Belief Consistency…（2026-05），<https://arxiv.org/abs/2606.00318>【摘要】：几何通道对基础模型语义声明做“冲突即拒绝提交”。
- SuperMap（2026-08），<https://arxiv.org/abs/2608.22896>【全文·部分】：MID-360 + 全景相机，深度残差 log-odds 判 Observable/Unobservable/Disappeared，再与检测混淆矩阵的语义贝叶斯融合。
- HiPer（2611.07662）、Predictive Scene Graphs/Perpetua*（2605.00121，RA-L）、Memory Is Not Ground Truth（2611.34915）【摘要】：持久性滤波与相关漏检。
- （此条已被后文更正：SuperMap 用的就是雷达深度。）剩余缝隙：都用相机深度（窄视场、2–3 m），没看到“360° 雷达在相机视场外证伪 + 相机负责新增语义”的非对称模型；但这是增量，不是新原理。

### C8 重投影误差在线外参/时间偏移修正（原始证据）

- **R3LIVE**（2021），<https://arxiv.org/abs/2109.07982> 式 (5) 与状态定义【全文·部分】：滤波状态里同时含 IMU-相机外参、相机内参与时间偏移 ᴵt_C，并在重投影式中带“online-temporal correction factor”；颜色与颜色协方差做贝叶斯更新。
- **LIC-Fusion**（IROS 2019），<https://arxiv.org/abs/1909.04102>【摘要】：“online spatial and temporal sensor calibration between all three asynchronous sensors”。
- **Park 等**（RA-L 2020），<https://arxiv.org/abs/2001.06175>【全文·部分】：最小化重投影误差，联合求雷达-相机外参与时间差；实验平台含**足式机器人**；指出静止关键帧可使外参不受时间差影响。
- **Moravec & Šára**（T-RO 2023，OCAMO/LTO）【检索摘要】：在线监测给出“标定参数仍有效”的证书，并跟踪漂移。Cal or No Cal（2504.01040）、2210.10537【检索摘要】：在线失配检测。
- Qin & Shen（IROS 2018，在线时间标定）是 R3LIVE 引用的源头方法。

### C9 人形机器人无先验地图语义导航（原始证据）

- **SysNav**（2026-03，CMU），<https://arxiv.org/abs/2603.06914>【全文·部分】：未知环境 ObjectNav；轮式 + Go2 + **Unitree G1**，每台都装 **Livox Mid-360** + 全景相机，190 次真机实验是三种平台合计，G1 上只有 14 次定性运行；VLM 只做房间级决策，中层经典探索，底层“waypoint-following, collision avoidance and terrain traversability”。算力为 i9-14900HX + RTX 4090 笔记本。→ C9 与 C10 的组合在 G1 + MID-360 上已有真机结果。
- **X-Nav**（2026-11，AGIBOT），<https://arxiv.org/abs/2611.17598>【全文·部分】：Lingxi X2 双足，“X-Navarch uses no map of the site”，RGB 模型出目标点，雷达沿像素射线测距，目标锚定到 odometry，“a goal adapter with latency compensation”，独立避障层；约 100 m 室内到室外。→ C3 的重锚定 + C6 的雷达测距 + C9 + C10 被一个系统覆盖（但无误差证书）。
- **TANGO**（2609.09158）、**RANGER**（2512.24212，ICRA 2026）、FSR-VLN（2509.13733）、MapDream（2602.00222）、EgoActor（2602.04515）【摘要/检索摘要】：均有 G1 真机部署。
- 评测侧：**VLN-PE**（2507.13019，ICCV 2025）、**HumanoidVLN**（2608.12860）【检索摘要】：物理真实的人形 VLN 平台与基准。
- X-Nav 式 (7)（§6 Goal adapter，【全文】）：g^(t1) = T_t1^{-1} T_t0 g^(t0)，"The inference time and the network delay therefore do not displace the goal while the robot moves"。→ 双足人形 + 雷达测距 + odometry 重锚定已被公开。它**没有**不确定度、没有过期拒绝条件、没有年龄→速度约束（附录 B 只有目标数与 180 s 超时）。
- HumanoidVLN（2608.12860，【摘要+部分全文】）：Isaac Sim，G1/H1 等四种人形，步态致相机抖动是卖点，内置 NaVILA/DualVLN/StreamVLN/JanusVLN；G1 真机 20 回合小样本。

### C10 异步视觉模型 + 确定性局部规划器（原始证据）

- **CORAL**（2603.14786，投 IROS 2026，水下监测机器人）【摘要】：VLM 选航点，动力学规划器（DDP）避碰执行，几何校验模块验证航点并触发重规划，“enabling asynchronous operation”。
- **Agentic Fast-Slow Planning**（2604.01681，ICRA 2026）【摘要】：语言软代价嵌入 A*，MPC 实时跟踪，云端大模型异步。
- **SysNav**（2603.06914，G1 真机）、**X-Nav**（2611.17598，Lingxi X2 真机）、Slow Brain Fast Planner（2606.20458）【全文·部分】：同一职责划分。
- Fallback-Safe MPC（2309.08603）【检索摘要】：对不可信 ML 组件用共形预测给端到端保证并切换回退策略。
- AlphaAdj（2603.21142，见 C3）：VLM 风险标量调 CBF 参数，过期 1.8 s 作废。
- G2-Nav（2607.16956）、VLM-Social-Nav（2404.00210）、LISN（2512.09920）、Vi-LAD（2503.09820）【检索摘要】：VLM 输出作代价图/代价项，规划器执行。
- Runtime action authorization（2606.00090）【检索摘要】：黑盒模型输出与执行之间的授权层。
- **Caging VLN**（2611.04972，标注 “Accepted to IEEE-RAS Humanoids 2026”）【全文·部分】：VLA/VLM 只当“提案”，下层用 FAST-LIVO2 定位 + SDF + Bézier-MPPI + 离散指数屏障函数，定理 1 给碰撞规避保证；**Unitree G1** 与 Vision 60 真机，G1 每种规划器 75 次试验。→ C10 几乎逐字被做过，且在同一机器人上。它的假设：状态精确（A1）、SDF 有效（A2），**没有**处理提案年龄/定位误差/推理延迟；作者自己承认盲区几何会破坏保证（§VI）。
- VeSTA（2610.25687）【摘要】：把 VLN 策略对齐到物理可执行轨迹（训练侧）。

### C4 / C5 / C6 补充检索
- AIM-SLAM（2603.05097）【摘要】：对 VGGT 关键帧用体素重叠 + 信息增益自适应决定数量，提供 ROS 集成。LeanGate（2604.08718）【摘要】：重计算之前预测“几何效用分数”，跳过 90% 以上冗余帧，5 倍吞吐。→ C4 用在几何基础模型上也已有两篇。
- LVI-GS（2411.02703）【检索摘要】：雷达着色 + 无运动模糊关键帧筛选。
- KTH ECC 2025（自适应通信率定位）【检索摘要】：按不确定度调节传感数据发送频率。C5 的“不确定度 → 资源”在通信侧也有。
- C6 相关的“位姿漂移/回环对空间记忆型导航模型的影响”：检索只得到 Dual-Anchoring（2604.17473，记忆漂移，非几何）、CROSS（2605.02227，依赖相对位姿）、SpaceVLN（2606.08992）；**未找到**系统的位姿改写扰动实验。

### C3 补充（决定性证据：直接竞争者自己写明的缺口）
- **Caging VLN**（2611.04972）§VI-G 原文：“Certification uses the current SDF and cannot account for unobserved geometry. The planar body-twist and multi-point models also **exclude state-estimation error, latency, and tracking error**.” 未来工作写的是“incorporate uncertainty in state estimation and mapping, as well as moving obstacles, into the safety analysis”。→ 同一机器人、同一职责划分的最强对手，恰好把 C3 要补的三项排除在外；同时意味着**抢发风险高**。
- **Keep the Geometry, Update the Certificate**（2612.10264，2026-12-07）【全文·部分】：保留每帧自由空间，用“当前帧↔来源帧”的相对位姿不确定度（含互协方差）给出清距下界，回环后重新认证。假设“valid observations in a static environment”；对象是地图，不是模型预测；无延迟、无速度律。→ C3 的“位姿增量不确定度”那一项已有更严格的现成做法，应直接引用，不能宣称。
- ELLIPSE（2603.04585）【摘要】：航点 + 校准后的预测集合（证据回归 + 保序回归再校准），与观测年龄无关。
- K-AoI（2610.26201）【摘要】：年龄 × 速度 = 空间陈旧度。冗余消除综述（2612.04953，2026-12-03）【检索摘要】把“按速度和障碍距离限定动作可复用时长”列为未来工作。CERT-FLOW（engrXiv 7306）【检索摘要】：按年龄加权的非可交换共形预测，用于路径代价，不用于感知延迟。
- Localization matters too（2403.01428）【摘要】：把定位误差加进 v_max 模型，仿真误差 <20%。→ v(τ) 里加位姿不确定度这一步也已有。

### C1 补充：Periodic SLAM（全文已读）
- ICRA 2022，<https://par.nsf.gov/servlets/purl/10335323>【全文】：假设“Images taken at similar gait phases contain mutually visible features”，把步态周期分段各自当成一个 SLAM session，用 IMU 因子相连，针对四足 bounding。→ “按步态相位组织图像”已被做过；但它不讨论颜色、模糊、时间偏移，也没有指出同相位选帧带来的相干偏差。

### C1 / C7 补充：G1 上已有的“步态模糊抑制 + 语义更新”系统
- **MIF**（RSS 2026，2605.21935），<https://arxiv.org/abs/2605.21935>【全文·部分】：Unitree G1 + 头部 D435i，“uncertainty-aware 3DGS Appearance Field that suppresses gait-induced blur”，每个高斯带可靠度门控；差异分数区分“步态造成的假变化”和“持久变化”，只做局部更新；规划器按角跟踪误差缩放速度以减小步态抖动。感知/建图在外部 RTX 4090，机载 Orin NX 只做底层接口。→ “人形步态模糊抑制”与“人形动态语义更新”两个卖点都已被 RSS 论文占住。区别：它用 3DGS 优化梯度/不透明度作可靠度，不用 IMU 预测、不给像素方差、不用雷达、不谈时间偏移。
- 人形急停：Safe-Stop（2609.02358）【摘要】学习“可停性”；功能安全可行性研究（2608.02809，**G1 EDU**）【检索摘要】指出单支撑相给出停止时间下界，ISO 13855 距离要按最坏步态相位取。→ v(τ) 里的 a_brake 不是常数，这一点已有人指出，应引用。
- 事件触发推理：2609.22587（操作 VLA）、2606.31497（云推理“请求-响应窗口”）【摘要】。→ “何时重新查询大模型”本身不能宣称首创。

### 自查实验 E-P2：步态相位锁定是否让时间偏移误差相干（用来检验我自己提的 P2）

脚本：`/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/{p2_sim.py,p2_dist.py,p2_gt.py}`；命令 `uv run --python 3.12 --with numpy [--with numcodecs] python -I <脚本>`。设定：f=600 px（示例值）、中心像素、δt=20 ms、每帧配准噪声 1 px、外参旋转未知。指标：RMS 投影误差、相干占比（均值/RMS，1 表示完全不会被多视角平均掉）、时间偏移的 CRLB 标准差。
- **仿真**（MuJoCo G1 + unitree_rl_gym 策略，0.8 s 固定步态时钟；轨迹由 audit-lidar 调查员生成，非真机），v=0.5 m/s：
  - 30 Hz 全用：RMS 1.82 px，相干 0.08，CRLB 0.48 ms；
  - 每 0.8 s 固定取一帧：相干 **1.00**，CRLB **175 ms**（时间偏移实际不可观）；
  - 每 0.4 s 取最低角速度帧（即 C1 的做法）：RMS 降到 **0.45 px**，但相干 0.70，CRLB 10 ms；
  - 按距离触发关键帧一般不锁相（相干 0.13–0.28），只有间距恰好等于一个步态周期的位移时才锁相（0.8 m/s、0.64 m：相干 0.94）。
- **公开真实数据**（GrandTour 任务 2024-11-11-16-14-23，ANYmal 四足，MID-360 内置 IMU，仅旋转项，26 个 10 s 行走窗口）：
  - 每 0.8 s 随机一帧：RMS 3.24 px，相干 0.35，CRLB 2.0 ms；最低角速度帧：RMS **1.86 px**，相干 0.34，CRLB 3.5 ms；
  - 0.4–1.4 s 任何固定间隔都**没有**锁相（相干 0.23–0.48）。
- 结论：**“相位锁定造成相干偏差”在仿真里很强，在真实四足上不成立**。它来自仿真策略的严格周期性。真 G1 的步态周期抖动待实机核实。C1 的“低角速度选帧”作为工程手段有效（真实数据误差约减半），代价是时间偏移可观性约减半。

### C3 补充（最接近的一篇，2026-11 才出现，必须当主对照）
- **Staleness Deadlines for Motion Plans during Onboard Reasoning**（2611.26858，2026-11-19），<https://arxiv.org/abs/2611.26858>【全文】：大模型推理期间机器人继续跟旧计划，由“机器人的时钟”在截止时刻 T_safe（式 (2)）强制刹车；T_safe 由**分裂共形**得到的行人预测圆盘 + 机器人偏离管算出；新计划必须在限定时间内通过同一清距检查才能替换旧计划；另用精确二项检验选推理预算。
  - 与 C3 重合：过期即拒绝、共形上界、限时复核、刹停兜底。**“给异步大模型的预测一个有效期证书”不再能宣称首创。**
  - 仍不同：(a) 全仿真，机器人状态与行人状态都是真值（“whose motion states are observed by the robot”），没有定位误差、没有观测→计划的坐标重锚定；(b) 旧计划来自图规划器，不是学习模型输出的开环轨迹，因此没有“模型自身预测误差随年龄增长”这一项；(c) 只约束已跟踪的行人，不处理遮挡后新出现的障碍；(d) 没有年龄→速度的约束，只有刹停时刻；(e) 非足式。
- SafeRoute-MoE（2612.03080）【检索摘要】：s_stop(v,τ)=v(τ+τ_lag)+v²/(2a_max)，驾驶场景。SaferPath（2603.01898，ICRA 2026）【摘要】：用现成端到端导航模型（ViNT/NoMaD）的输出作引导，再经安全约束优化。

### 自查实验 E-P1：用雷达惯性定位重锚定时，位姿增量误差有多大（决定 C3 该把力气花在哪一项）

数据：GrandTour 公开真实数据（ANYmal 四足，倒装 MID-360 + 内置 IMU，**非 G1**）；定位结果取 scratchpad 下 `lio_full.npz`、`lio_2024-*.npz`（主会话/其他调查员的实时 LIO 输出）；位置真值为徕卡全站仪棱镜；旋转只有另一套 LIO（DLIO+Hesai）可比，**不是真值**。脚本 `exp/p1_pose.py`、`exp/p1_rot.py`。
- 相对位移误差（机器人在走动时）：τ=2 s 的 p95 为 19 / 26 / 27 / 35 mm（4 个任务），τ=5 s 的 p95 为 20 / 31 / 28 / 62 mm，τ=10 s 的 p95 为 21 / 47 / 31 / 113 mm。
- 相对旋转差（两套 LIO 之间，任务 2024-11-11）：p95 ≈0.27–0.29°，且 0.5–10 s 基本不随 τ 增长；折算到前方 3 m 约 15 mm。
- 结论：在 τ≤5 s、LIO 正常时，重锚定误差是**几厘米**，相对机器人体宽和模型航点误差（0.25 m 间距的航点）不是主要矛盾。→ C3 若以“位姿增量不确定度”为卖点，既不新（2612.10264、2403.01428），也不重要。应把重点放在**模型自身误差**和**观测后新出现的障碍**。定位退化时（长走廊、玻璃）除外，本实验没有覆盖。

### C8 补充
- **PA-LVIO**（2603.16228，2026-03）【摘要】：IMU 为中心的在线时空标定，目的就是“pixel-wise LiDAR-camera alignment”，并建 RGB 点云图，ARM 板实时，开源。→ C8 的目标与用途被整条做完。
- **FREE-LIVO**（2611.07463，2026-11）【全文·部分】：重投影因子直接约束不同时刻的雷达/相机位姿，不要求刚性外参，时间偏移到 0.5 s 仍稳定；明确说明 R3LIVE 也估计外参与时间偏移。
- Ultra-Fusion（2606.21223）【摘要】：激励足够时才在线修正雷达-IMU 时空参数，在 GrandTour 等数据上评测 60 多个系统。iKalibr（2407.11420）【检索摘要】：离线统一标定。
### C7 补充
- DovSG（2410.11989，RA-L 2025）【摘要】：开放词汇场景图局部更新。Semantic Exploration…（2505.22880，RA-L）【摘要】：未知环境 + 全景雷达-相机语义探索（C9/C10 相关）。
### C10/C3 补充
- Perceive with Confidence（2403.08185）【检索摘要】：对冻结感知模型做共形校准保证导航安全。2403.18222【检索摘要】：对冻结的语言条件策略做事后校准。未找到针对 ViNT/NoMaD/NavDP/LingBot 这类**冻结导航模型的航点误差随观测年龄**做共形校准的工作。

### C3 / C7 / C2 / C1 核对后的补充与更正
- **NeuroSafeNav**（2612.10030，2026-12-06）§III-B【全文·部分】：里程计把缓存的旧航点变到当前机体系（“odometry re-expresses each waypoint”），锚点年龄上限 T_cap 随风险和转向自动缩短，按预计 VLM 时延提前刷新，反射层检查清距与能否刹停。→ C3 的重锚定、自适应过期、刹停可行性三件套已有启发式版本；没有校准误差界，没有给出年龄→速度的显式约束。
- **更正（C7）**：SuperMap 的深度残差用的是**雷达**深度（MID-360，方法段写 “depth(LiDAR) frames”），配全景相机。→ “雷达证伪过期语义”已有实机工作；前面“都用相机深度”的说法不成立。剩下的只有“相机窄视场、雷达全视场”这一非对称情形没有被单独建模。
- C2 另有：LongStream（2602.13172，正交尺度学习）、SURE-Map（2609.15795，自校正 + 跨视角不确定度）、Drive3R（2610.15112）、DriveMVS（2603.03765，稀疏雷达作硬先验 + 软引导）【摘要】。Map2SLAM（2611.11169）【摘要】：冻结 LingBot-Map，把预测当成可修正的外部状态观测，后端异步重观测。
- C1 另有：Sensor Configuration Matters（2606.19067）【摘要】：GrandTour 上系统比较相机/快门/IMU 配置对四足 SLAM 的影响，已把“足式剧烈运动 → 视觉退化”做成了评测。

### 自查实验 E-P1b：旧预测的走廊会不会被“新证据”否掉（原解读已推翻，以本版为准）

数据：GrandTour 公开真实任务 2024-11-11-16-14-23（ANYmal 四足，倒装 MID-360，汽车博物馆室内，**非 G1**），位姿用 `lio_full.npz`。脚本都在 `/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/`：`p1_hazard.py`、`p1_hazard2.py`、`p1_hazard3.py`、`p1_world.py`、`p1_thin.py`。

- 做法：t0 时刻在行进方向取 13 条 3 m 长、半宽 0.4 m 的走廊，只留“过去 10 s 雷达记忆里没有障碍”的；统计之后 τ 秒内新出现的障碍命中是否落进走廊。
- 原始结果（10 s 记忆、行走）：τ=1/2/3/5 s 时 1.5% / 6.3% / 11.9% / 19.1% 的走廊被否掉；要求障碍有 ≥0.2 m 竖直支撑后降到 1.4% / 3.5% / 4.8% / 9.4%；静止对照 3 s 内为 0。被否掉的格子 99%–100% 之前都被观测为“地面，空闲”。
- **我先后给过两个错误解释**：先以为是动态行人，后以为是机器人自带的伪影。把点累积到世界系后（`world.png`）它们是固定的长直线，相机图像确认是**博物馆的细围栏绳（离地约 0.55 m）**，是真实的静态障碍。
- （以下两个探测距离已被 E-P3 取代，去畸变后为 1.95 m 与 3.4 m。）细绳的可探测性（10 cm 格子，单帧 0.1 s）：1–1.75 m 命中率约 20%，2 m 约 8%，2.25 m 以外约 3%；首次累计 ≥2 次命中的距离中位数 **1.37 m**（75% 分位 1.61 m）。同一统计下普通立体结构的中位数为 **3.18 m**（统计窗口上限 6 m）。
- 结论：① 该任务里没有可用的动态行人，**不能**用来支持“新出现的动态障碍是主项”；② “地面被看到 = 该列空闲”这条常用规则会把细绳判成空闲；③ 证书里的“未观测障碍”一项应包含**漏检概率**，不只是遮挡和动态物体。
- 局限：单个任务；命中率按格子算，沿绳子方向聚合会更早发现；未剔除遮挡，只能与对照组比较；点云未去畸变。

### P4 / C1 补充检索（位姿与深度噪声下的 3D-VLM；语义融合过自信）
- Qwen-3D（2608.02980）、UniVLG（2503.10745）、N3D-VLM（2512.16561）、SD-VLM（2509.17664）、LISA-3D（2512.01008）【检索摘要】：都自带“深度噪声 / 位姿噪声”消融，任务是静态场景问答与定位，不是导航闭环。→ “给 3D 位置编码加噪声看性能”本身不新。
- NavTrust（2603.19229）【检索摘要】：RGB 与深度传感器损坏下的导航鲁棒性基准（7 个方法、4 种缓解策略）；摘要未提位姿/里程计误差。
- 语义融合过自信：Robust Fusion for Bayesian Semantic Mapping（2303.07836，IROS 2023）、On the Overconfidence Problem in Semantic 3D Mapping（2311.10018）【检索摘要】：已指出独立性假设导致过自信，用认知不确定度加权或学习式融合校准；没有建模“同一帧所有像素共享的时间/外参误差”。

### C4 / C5 证据升级（读到方法段）
- AdaptSLAM（2301.04620）【全文·部分】：在计算与通信预算下，用位姿图不确定度选关键帧子集，近似子模贪心，论文称受限带宽下跟踪误差降 62%。RoboRun（2108.13354）【全文·部分】：调度器按空间特征设时间预算、精度、体积。Good Graph（2008.10123）【全文·部分】：预测优化时间预算，再选条件数最好的子图。Carlone & Karaman（1610.03344）【全文·部分】：带子模保证的特征选择。AIM-SLAM（2603.05097）、LeanGate（2604.08718）、RARRL（2603.16673）【全文·部分】见 §0.2。
- 仅摘要：ConfigBot（2501.10513，真机运行时剖析与自动配置）、2502.16495（边缘 SLAM 卸载）、UrgenGo（2509.12207，GPU 任务优先级）、Nova（2509.21301）、KerColle（2609.22335，VLA 的 GPU 并发）、2304.13110（Jetson Nano 资源争用使轨迹偏离）、VOILA（2602.03007）。

### 其他补充
- C2：VIStream（2612.04142）、RIGOR（2609.13504）、HyVGGT-VO（2604.02107）【摘要】。C6：HoloAgent-0（2606.23565，G1 + 雷达几何记忆）【摘要】。C7：LingBot-Navi 论文把“看到椅子原位是空地板就重新考虑记忆”列为未来工作【全文·部分】。C9/C10：LoopVLN（2612.08956）、ATHENA（2612.27944）、OpenBelief-Nav（2608.13923）、OmniVLN（2603.17351）、EgoNav（2604.00416）【摘要】。
- C3/(b)：[Barrier-Constrained Guidance](https://arxiv.org/abs/2610.14997)（CoRL 2026）的“屏障”约束相邻动作块的连续性，不是状态安全【摘要】。[VLALagBench](https://arxiv.org/abs/2611.03103) 给出不同执行方式下平均观测陈旧度的闭式【检索摘要】。[CoCoNav](https://arxiv.org/abs/2608.07751) 在线共形调整行人预测界，规划后再验证，有四足实验，不涉及观测年龄【摘要】。[FORTRESS](https://arxiv.org/abs/2505.10547)（CoRL 2025）用大模型离线给回退目标，快层执行【摘要】。CORE 附录 B-D2【全文】：障碍在距离 D 处以最大速度直线靠近，按伯努利检测序列求所需观测次数 κ*，得 `v ≤ D/κ*`，这就是慢层年龄约束的概率版本。
- P4（位姿改写对空间记忆模型的影响）：LingBot-Navi 表 6【全文·部分】已给出参考位姿公共坐标系与分块局部坐标系的对照：HM3D 定位误差 0.259 对 0.377 m，召回 53.57 对 53.92；训练时已随机化分块坐标。NavTrust（2603.19229）明确不测位姿噪声【检索摘要】。提升空间小，且需要 18–24 GB 显存。→ 撤回。
- (c) 另有：闭式地图后验（1910.10493）、衰减率模型（1910.10469）【全文·部分】，均假设条件独立；带 e 值的共形占据图（2607.14906）【摘要】；负障碍可检测距离 → 速度（Sensors 2021, 21, 3211）【检索摘要】。Livox MID-360 规格页脚注称 0.1–1 m 内的细小物体“不保证”能检测到。

## 2. 自查实验（续）

以下脚本和产物在 `/home/user/work/novelty/exp/` 与会话 scratchpad，未入库。E-P4、E-P5 用的是提交 b58e570 时的 `_core`；此后 `lio.cpp` 若有改动需重跑。

### E-P1 更新（六个任务，修正外参后重算）

公开真实数据，四足。行走时相对位移误差 p95，单位 mm：

| 任务 | τ=1 s | 2 s | 5 s | 10 s |
| --- | --- | --- | --- | --- |
| 2024-11-11（HAUS-1） | 28 | 27 | 28 | 31 |
| 2024-10-01（ETH-2，标签含行人） | 25 | 26 | 29 | 33 |
| 2024-11-02（ICE-1） | 26 | 25 | 39 | 58 |
| 2024-12-09（CON-2） | 31 | 35 | 63 | 114 |
| 2024-11-18（ARC-6） | 19 | 20 | 21 | 22 |
| 2024-11-14（HEAP-1） | 33 | 46 | 68 | 123 |

结论不变：定位正常时，2 s 内的重锚定误差是 2–5 cm，不是主要矛盾。

### E-P3：细障碍的漏检、误清除与光束相关性（公开真实数据，四足，单任务）

数据：GrandTour 2024-11-11-16-14-23，倒装 MID-360，逐点去畸变，外参已修正。绳点 328 个，对照为同高度实体结构 294 个。取样要求至少命中过 4 次，所以漏检率偏乐观。**本节取代 E-P1b 里“首次探测 1.37 m / 3.18 m”两个数**（那次没有去畸变，且按 10 cm 格子统计）。

(a) 停留 1 s 没有任何回波的概率（回波落在 15 cm 内算命中）：

| 距离 m | 1.0–1.5 | 1.5–2.0 | 2.0–2.5 | 2.5–3.0 | 3.0–3.5 | 3.5–4.0 |
| --- | --- | --- | --- | --- | --- | --- |
| 绳 | 0.02 | 0.07 | 0.35 | 0.57 | 0.70 | 0.76 |
| 实体 | 0.04 | 0.02 | 0.03 | 0.06 | 0.03 | 0.03 |

(b) 接近过程（绳 304 次，接近速度中位 0.5 m/s）：第一次回波的距离 10/50/90% 分位为 1.54 / 1.95 / 3.41 m；累计 3 次回波为 1.38 / 1.66 / 3.35 m。走到 2.0 m 仍没有回波的比例：绳 54%，实体 8%。

(c) 光束独立性（10 cm 体素，1 s 窗口，在偶数时间块拟合、奇数时间块检验）：

| 穿过体素的光束数 | 窗口数 | 实测 P(无命中) | 独立假设 | 贝塔-二项 |
| --- | --- | --- | --- | --- |
| 6–11 | 173 | 0.55 | 0.27 | 0.71 |
| 12–24 | 609 | 0.73 | 0.08 | 0.67 |
| 25–49 | 527 | 0.53 | 0.002 | 0.46 |
| ≥50 | 666 | 0.11 | 0.000 | 0.21 |

窗口内相关系数 ρ 从 1.0–1.5 m 的 0.56 升到 3.5–4 m 的 0.88。相关的可能来源是几何：绳固定不动，机器人 1 s 内只移动约 0.5 m [推断]。3–5 条光束那一档只有 42 个窗口，贝塔-二项预测 0.70、实测 0.05，对不上，原因未查。

(d) 窗口之间也不独立：若 1 s 窗口独立，走到 2.0 m 仍无回波应为 22%，实测 54%。模型需要再加一层“每次接近”的随机效应。

(e) 按 OctoMap 默认参数（+0.85 / −0.40）模拟：98% 的绳体素被命中过，95% 曾被标为占据，任务结束时只剩 43% 仍是占据。

(f) 用本项目当前的 `LocalMap`（5 cm 格）重放：

绳点或对照点周围 ±10 cm 内有障碍格的帧占比，以及所在格被标成空闲的占比（`rope_map.py`，2026-12-23 工作区源码的私有构建）：

| 配置 | 绳：障碍，0.9–1.5 / 1.5–2 / 2–2.5 m | 绳：空闲，0.9–1.5 m | 实体：障碍，0.9–1.5 m | 2 m 内障碍格均值 |
| --- | --- | --- | --- | --- |
| 当前默认 | 0.21 / 0.13 / 0.14 | **0.65** | 0.83 | 114 |
| 只把 `obstacle_hold` 改成 2 s | 0.21 / 0.13 / 0.14 | 0.65 | 0.83 | 114 |
| 保持期内不清除已确认的格，1 s | 0.65 / 0.34 / 0.18 | 0.21 | 0.84 | 126 |
| 同上，2 s | **0.71 / 0.45 / 0.30** | **0.14** | 0.83 | 134 |
| 同上，5 s | 0.73 / 0.48 / 0.39 | 0.13 | 0.83 | 140 |

修法是在 `local_map.cpp:232`（`if (odds[z] >= 0.f) continue;`）之后加一条：`recent_[k] >= min_recent_hits` 且距上次命中不超过 `obstacle_hold` 时跳过清零。补丁在 `/home/user/work/novelty/keep_confirmed.patch`，**没有合入仓库**。代价是障碍格多 18%（2 s），其中有多少是真绳、多少是残影没有分开统计；行人残影要用 `crossing` 场景回归。2 s 以上收益很小。

局限：一个任务、一种绳、四足传感器高度 0.92 m；同一根绳上的点高度相关。G1 头部雷达更高，入射几何不同，待实机核实。

### E-P4：LIO 自报协方差能不能当误差界（公开真实数据，四足，本机 CPU）

用 `realtime` 的 `_core.Lio`（`pose_cov`）对徕卡棱镜真值，脚本 `cov_check.py`。

| 任务 | ATE | 自报三维 σ 中位 | 2 s 位移误差 p95 | 误差/自报 σ 的 p95（2 s） | 绝对误差落在名义 95% 球内的比例 |
| --- | --- | --- | --- | --- | --- |
| 2024-11-11 | 1.72 cm | 3.3 mm | 27 mm | 5.8 | 0.8% |
| 2024-11-18 | 1.20 cm | 3.6 mm | 19 mm | 3.8 | 15.5% |
| 2024-11-02 | 2.79 cm | 5.4 mm | 25 mm | 3.4 | 3.5% |
| 2024-12-09 | 9.37 cm | 3.2 mm | 36 mm | 7.9 | 0.1% |

位移的自报 σ 取两端 σ 的平方和开根，忽略了互相关；若误差是各向同性高斯，第五列应为 1.61。所以自报 σ 约小 2–5 倍（2 s 尺度）。棱镜测量误差和杆臂估计误差也算在内，实际倍数略小。这与 2609.25900 对四种 LIO 的结论一致（它报告的倍数大得多）。

### E-P5：退化信号会不会触发（**仿真**，解析轨迹加步态式晃动）

走廊宽 2.4 m、高 2.7 m，端墙在雷达量程外；静止 4 s 后以 0.5 m/s 走 9.2 m；每格两个随机种子。脚本 `corridor.py`。

| 场景 | 测距噪声 | 沿走廊最大误差 | `position_sigma` 中位（门限 0.10 m） | 持续超限 1 s 时已有的误差 | 匹配率最低（门限 0.35） |
| --- | --- | --- | --- | --- | --- |
| 无特征 | 2 cm | 2.10 / 2.83 m | 0.133 / 0.114 | 2.00 / 1.04 m | 0.92 / 0.92 |
| 无特征 | 0.8 cm | 3.49 / 8.89 m | 0.152 / 0.160 | 2.94 / 0.16 m | 0.93 / 0.92 |
| 每 6 m 一个 12 cm 深门洞 | 2 cm | 0.29 / 0.27 m | 0.029 / 0.023 | 从不超限 | 0.91 / 0.90 |
| 同上 | 0.8 cm | 0.23 / 0.29 m | 0.022 / 0.028 | 从不超限 | 0.91 / 0.92 |

- 无特征走廊里报警会触发，但 2 cm 噪声时中位数只比门限高 14%–33%，锁定前已经漂了 1–2 m。真实信息为 0，`position_sigma` 仍有限，这就是伪信息。
- 有弱特征时完全不报警，误差却是 `position_sigma` 的约 10 倍。
- 匹配率在所有情况下都在 0.90 以上，对退化没有指示作用。
- 做法：直接移植 2410.10784 的判据，并接入腿部里程计作为独立速度来源（`audit-lidar.md` E13：只有门控、没有独立速度时，弱特征走廊反而更差，合成数据）。

## 3. 检索记录与局限

- 第一轮 143 次 WebSearch（含同题不同措辞）：C1 15、C2 10、C3 36、C4 7、C5 7、C6 8、C7 10、C8 6、C9 6、C10 7、细障碍 20，其余为位姿扰动、退化、数据集与截止日期。本轮补了 14 次，集中在 (a)(b)(c)。
- arXiv 接口和 Semantic Scholar 多次限流，未能系统遍历引用关系。
- 约 125 篇的标题和日期核对过 arXiv 摘要页；不少次要条目只读到摘要或检索摘要，已逐条标明。
- 没拿到全文：AEGIS（preprints 202608.1220）、一篇 Springer 论文。AEGIS 的“裕度是年龄的显式函数”与 (b) 相关，投稿前必须读。
- “未找到”只代表以上检索范围。2026-11-03 至 12-07 之间出现了 6 篇与 (b) 相邻的工作，投稿前需重查。
