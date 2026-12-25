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

1. **`LocalMap` 会忘掉细绳**（真实四足数据重放，E-P3）。清除规则在证据降到 0 以下时把最近命中记录一起清零，`obstacle_hold` 因此失效（`realtime/cpp/src/local_map.cpp:231-237`）。修法和重放结果见 E-P3 (f)。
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

