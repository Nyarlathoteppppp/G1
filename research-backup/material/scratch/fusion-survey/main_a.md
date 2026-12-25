# 实时雷达-惯性-视觉融合建图方法对比

> 对象：Unitree G1（头部倒装 Livox MID-360 及其内置 IMU，RealSense D435i 彩色相机，Jetson Orin NX 16GB）。
> 状态：完成，2026-12-23。正文给结论、对比和可实现的公式；附录 P1–P27 是逐条依据（文件:行号、commit、URL、脚本名）。
> 证据标注：**[源码]** 读源码确认；**[实验]** 本次用公开数据集在本机 CPU 上算出；**[论文]** 论文或官方文档声称，未复现；**[推断]**；**[未找到]**；**[待实机核实]**。
> 没有任何本项目的真机实验。[实验] 用的是别人公开的数据：HR²-KILO（G1 真机，MID-360 + IMU + 关节，无相机）和 GrandTour（ANYmal D 四足，MID-360）。也没有编译运行任何一套 SLAM，精度数字全部来自论文。

## 1. 结论

1. **推荐路线**：主链路用“雷达惯性定位 + 已知外参直接投影着色”（路线 A），语义和视觉记忆异步挂在旁边（路线 D）。相机不进定位回路（不选 B），LingBot-Map 不进实时链路（C 只作可选的外部 GPU 分支）。
   依据：KILVO 论文的 15 段 G1 真机数据上，雷达+IMU+概率平面地图的平均端到端误差为 0.032 m，再加相机 0.019 m，改加腿部运动学 0.018 m，说明相机不是定位所必需 [论文，P12]；而 FAST-LIVO2 在相机断流时会停止全部位姿更新 [源码，P3]。
2. **定位前端用概率体素平面地图，不照搬 FAST-LIO2 的默认结构**。同一批数据上 FAST-LIO2 平均 0.204 m，误差集中在两段频繁触地冲击的长序列（1.45 m、1.20 m）；同样只用雷达+IMU 的 KILVO(LI) 在这两段是 0.24 m、0.014 m [论文，P12]。两者的 IMU 噪声参数也不同，差距不能全部归给地图结构。
3. **MID-360 有三个问题，所有开源默认配置都没有处理：**
   - 内置加速度计在 **±4 g** 截断。G1 行走和跑步时每秒饱和 0.6~1.2 次，多在触地瞬间，持续 5~10 ms [实验，P13]。
   - 内置 IMU 的时间戳比点云**晚约 8.7 ms** [实验，P20]。角速度 1 rad/s 时相当于 0.5°，在 5 m 处是 4.4 cm。
   - 固件标记为“粘连点”的点约占有效点 1%，离局部平面的距离是正常点的 4~6 倍。FAST-LIO2 的过滤规则一个都没剔除 [实验 + 源码，P13]。
4. **时间戳要在驱动层修**。没有 PTP/GPS 同步源时，livox_ros_driver2 用主机收包时刻打时间戳，丢掉雷达自己的时钟 [源码，P5]。默认 10 Hz 打包又让每帧最早的点到达时已有约 100 ms 观测年龄 [实验，P13]。应启用 PTP，并把 `publish_freq` 提到 20~50 Hz。
5. **原厂 D435i 不足以单独完成彩色建图**：
   - 它下俯 47.6°，雷达采样立体角只有 9~12% 落在画面里；离地 1.25 m 时只看到前方 0.5~2.5 m 的地面 [源码 + 计算，P6]。
   - 彩色传感器是卷帘快门，手册写明 D435i 的彩色流**不能外触发**，ROS 图像时间戳也不是曝光中点 [手册 + 源码，P14、P27]。
   - 建议加装一台前视 **RealSense D455**（彩色为全局快门，可外触发，90°×65°）。下俯 15~22° 时可覆盖雷达立体角的 22~23% [手册 + 计算]。KILVO 和 GeoFlow-SLAM 的 G1 都改装了前视相机 [论文 + 照片，P12、P25]。
6. **着色放独立线程，只取最新帧**。这样相机慢、糊、断流都只影响颜色。R3LIVE 的贝叶斯着色在 1280×720 下平均 137 ms/帧（i5-13490F），并且与 LIO 共用一把锁，不能直接照搬 [论文 + 源码，P7、P12]。
7. **许可证决定了核心要自己写**。FAST-LIO2、FAST-LIVO2、R3LIVE、VoxelMap、Faster-LIO、KILVO 都是 GPL-2.0，只能参考和当外部程序对照。可以直接复用的有：nvblox（Apache-2.0），MapClosures、small_gicp、GLIM、DLIO、FreeDOM、elevation_mapping_cupy（MIT），Dynablox、DUFOMap、voxblox、RTAB-Map（BSD-3）。清单见 2.5。
8. **回环和旧地图复用用 MapClosures + 子图锚定**。它把累积后的局部地图投影成俯视密度图再匹配，与扫描方式无关，自带跨会话接口，MIT 许可证 [论文 + 源码，P22]。回环后只移动子图位姿，子图内的几何与颜色不重算。
9. **动态物体用“曾经空闲”规则**（Dynablox，BSD-3），算力不够时换 DUFOMap 或 FreeDOM。FreeDOM 论文在 MID-360 上报告 15.7 ms/帧，但硬件是桌面 i9 [论文，P16]。
10. **G1 机载 Orin NX 上“雷达惯性定位 + 5 cm 局部高程图”已有多篇论文跑通**，更新 10 Hz、重投影 50 Hz [论文，P23]。这一层没有可行性风险，但论文没有给出单独耗时。
11. **没有找到同时具备“人形 + MID-360 + RGB + 全程真值”的公开数据**。可用组合：GrandTour 最小任务（约 430 MB，四足，有全站仪真值）测融合精度；HR²-KILO（250~388 MB，G1，无相机）测冲击与去畸变；KILVO（G1 + D455，只有首尾真值）测彩色融合，但要在浏览器手动下载 [核实记录见 P19]。
12. **机载不做高斯溅射**。唯一报告过 Orin NX 的 GS-LIVO 是把图像降到 256×216、滑窗限制在 2 万个高斯才做到 48 ms/帧，还会占满本应留给语义模型的 GPU [论文，P9]。

## 2. 系统逐项对比

读表说明：“Hilti”列的平均 ATE 来自 arXiv 2501.13876 的同机复测；“G1 15 段”是 KILVO 论文（arXiv 2608.05647）表 V 的平均首尾误差；“KILVO 机”指该论文表 VI 的 i5-13490F 平均耗时。各论文硬件不同，不同来源的毫秒数不能直接相比。

### 2.1 雷达惯性里程计（不带颜色）

| 系统（commit） | 传感器与同步 | 状态与观测 | 地图与内存 | 回环 | 精度与运行时 | ARM / Jetson | 许可证 | 对双足的适应性 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **FAST-LIO2** (7cc4175) | 雷达+6 轴 IMU，需硬同步；自带的 `time_sync_en` 只在相差 >1 s 时粗对齐 | 23 维（位姿、外参、速度、零偏、重力）；迭代 ESKF；5 近邻拟合平面，点到平面方差固定 0.001 | ikd-Tree，按边长 1000 m 的立方体删点，室内等于只增不减 | 无 | Hilti 0.138 m；G1 15 段 0.204 m；i7-8550U 11.5~31.6 ms/帧；KILVO 机 10.5 ms | Khadas VIM3（A73）44~100 ms/帧；G1 的 Orin NX 上有多篇论文在用，未给耗时 | GPL-2.0（package.xml 写 BSD，按 GPL） | 平地行走可用；长时冲击序列退化到 1.2~1.45 m |
| **Point-LIO** (4b86a46) | 同上，逐点时间必须准 | 30 维，把角速度和加速度也当状态，IMU 只当观测；同一时间戳的点更新一次；饱和通道自动跳过 | iVox（grid-map 分支）或 ikd-Tree（master） | 无 | README 声称 4~8 kHz 输出、75 rad/s、抗饱和；论文正文未取得 | 未找到 | 本体 BSD，但内含 GPL-2.0 的 IKFoM/iVox，按 GPL | 思路最适合冲击和饱和；`satu_acc` 要改成 4.0（单位 g） |
| **HR²-KILO** (bb97dcb) | 雷达+IMU+腿部关节 | Point-LIO 式输出模型 + 足端速度/位置观测 | iVox（2 m） | 未见 | G1 15 段 0.153 m；KILVO 机 27.4 ms | 未找到 | GPL-2.0 | 专为 G1 设计；但配置 `satu_acc: 30`，在 ±4 g 设备上永不触发 |
| **VoxelMap** (d787ee8) | 雷达（可加 IMU） | 点与平面都带协方差，3σ 门限，方差随距离和入射角变 | 自适应八叉体素平面，哈希表无淘汰 | 无 | Avia 手持 0.01~0.03 m；i7-10700 7.7~8.3 ms | 未找到 | GPL-2.0（README） | 结构好；KILVO 沿用它并在 G1 上验证 |
| **VoxelMap++** (fe73d5c) | 同上 | 平面合并 | 126~196 MB（论文） | 无 | 4.9~13.8 ms（论文未写硬件） | 未找到 | 无 LICENSE 文件 | 论文自述动态场景明显变差 |
| **Faster-LIO** (8038fba) | 同 FAST-LIO2 | 同 FAST-LIO2 | iVox 哈希 + LRU，上限 100 万体素，**有界** | 无 | README：固态雷达 1000~2000 Hz（R7 5800X 等） | 未找到 | GPL-2.0 | 地图有界值得借鉴；对冲击无专门处理 |
| **iG-LIO** (2d79259) | 同上 | GICP 类，体素表面协方差 | 哈希 + LRU，上限 500 万，有界 | 无 | README 称比 Faster-LIO 快 | 未找到 | GPL-2.0 | 无 MID-360 配置 |
| **DLIO** (fc8d183) | 雷达+IMU，README 要求硬同步 | GICP + 几何观测器，连续时间去畸变 | 关键帧，随里程增长 | 无 | i7-11800H 8.4~11.0 ms（UCLA 数据） | **G1 机载 Orin NX 输出 100 Hz 里程计**（arXiv 2603.07928） | **MIT** | 已有 G1 部署先例，可作对照 |
| **KISS-ICP** (1ffa7d7) | 只要雷达 | 点到点 ICP，匀速去畸变 | 哈希，按距离删，有界 | 无 | KITTI 38 Hz（论文未写硬件） | 未找到 | **MIT** | 匀速假设不适合双足；可作独立校验 |
| **GLIM** (1a197c9) | 雷达+IMU（可加相机） | GPU GICP 因子图，局部建图 + 全局子图配准 | 子图随里程增长 | 有（子图间直接配准） | i7-8700K+GPU：里程计 15.1 ms，局部建图 29.3 ms | README 写明支持 MID-360 且在 Jetson Orin（JetPack 6.1）测过 | **MIT** | 适合离线生成参考轨迹；机载会占 GPU |

### 2.2 带相机的里程计 / SLAM

| 系统（commit） | 传感器与同步 | 状态与观测 | 地图与内存 | 着色方式 | 回环 | 精度与运行时 | ARM / Jetson | 许可证 | 对双足的适应性 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **FAST-LIVO2** (0d2c034) | 雷达+IMU+全局快门相机，**硬同步** | 19 维（含逆曝光 1 维）；先 LIO 后光度误差的顺序更新 | 体素平面 + 视觉点；视觉点和整幅图像**只增不减**；平面满 50 点后冻结 | 当前扫描投到当前图像取色，无遮挡检查、无多帧融合 | 无 | Hilti 0.034 m；25 段平均 0.044 m；G1 15 段 0.024 m；i7-10700K 30 ms | RB5 78.4 ms；RK3588 75.9 ms；内存均值 2.5 GB | GPL-2.0 | 精度最好，但相机断流时**整个里程计停止**；无 MID-360 官方配置 |
| **FAST-LIVO2 资源受限版**（arXiv 2501.13876） | MID-360 + 鱼眼黑白相机，硬同步 | 退化时才启用视觉更新 | 视觉地图有界化，均值 1.7 GB | 同上 | 无 | Hilti 0.063 m | RK3588 57.8 ms | 代码未找到 | “只在雷达退化时用相机”的策略值得借鉴 |
| **KILVO** (6bfae2d) | MID-360 + D455 或海康 + 关节 1 kHz | 雷达、相机、足端运动学顺序更新，各传感器可独立缺失 | 体素平面，`map_sliding_en: false`，无界 | 同 FAST-LIVO 系 | 无 | G1 15 段 **0.015 m**；KILVO 机 14.0 ms | 只在 Orin NX 上录数据，未给机载耗时 | GPL-2.0 | **与本项目硬件最接近，首要基准** |
| **R3LIVE / R3LIVE++** (6143a38) | 雷达+IMU+相机，时间偏移在线估计 | 29 维，在线估计相机外参、时间偏移、内参；++ 加逆曝光和渐晕 | RGB 点云只增不减，点间距 1 cm | **逐点贝叶斯融合**，无遮挡检查；++ 融合辐射度 | 无 | Hilti 0.391 m；G1 15 段 0.480 m；KILVO 机 **137 ms** | i7-8550U：LIO 39.6 + VIO 42.3 ms；ARM 未找到 | GPL-2.0，限学术 | 跑步段退化到 0.12~0.80 m；颜色模型可借鉴 |
| **R2LIVE** (e719ca2) | 同上 | ESIKF + 滑窗因子图 | ikd-Tree | 无彩色地图 | 无 | i7-8550U：LIO 16~31、VIO 14~20、因子图 45~65 ms | 未找到 | GPL-2.0 | 已被 R3LIVE 取代 |
| **LVI-SAM** (0d822f6) | 雷达+**9 轴** IMU+相机 | VINS-Mono 前端 + LIO-SAM 因子图 | 关键帧，随里程增长 | 无 | DBoW2 + 距离回环 | Hilti 4.50 m，9 段失败 | 未找到 | **BSD-3** | 需要线束结构和航向，MID-360 用不了；同源 LIO-SAM 在 G1 上 15 段失败 8 段 |
| **RTAB-Map** (d9af94e) | RGB-D / 双目 / 雷达 / 外部里程计 | 图优化 | **工作内存/长期内存分层，回环和优化耗时有上界** | 相机点云自带颜色 | 有（词袋 + ICP） | i7-3770，论文无统一平均值 | 未找到 | **BSD-3** | 不作前端；可作异步全局后端对照 |

### 2.3 稠密融合后端（位姿由外部提供）

| 系统 | 做什么 | 内存 | 运行时 | 许可证 | 对 G1 的判断 |
| --- | --- | --- | --- | --- | --- |
| **nvblox** (5bd2d73, v0.0.10) | GPU TSDF + 颜色 + ESDF + 动态检测；v0.0.9 起支持雷达点云输入 | 官方写明无界时“会耗尽内存并崩溃”，必须自己裁剪滚动窗口 | 5 cm、Replica：AGX Orin TSDF 0.8 / 颜色 1.1 / ESDF 1.7 ms；Orin Nano 2.1 / 3.6 / 6.2 ms | **Apache-2.0** | 可选的局部网格与 ESDF 后端。MID-360 非重复扫描每帧只填满深度图一小部分，需自选分辨率 |
| voxblox (c8066b0) | CPU TSDF/ESDF | 稀疏块 | 未收集 | BSD-3 | 2021 年后停更，不选 |
| VDBFusion (1b22ae8) | CPU 稀疏 TSDF | 稀疏 | 64 线单核约 20 fps（论文） | MIT | 无 GPU 时的后备 |
| Open3D 0.20 | 张量体素块 TSDF、点云工具 | 稀疏 | 未找到 Orin NX 数字 | MIT | 有 aarch64 wheel（glibc ≥2.35），适合离线与可视化 |
| GS-LIVO | 高斯地图 + FAST-LIVO 系定位，硬同步 | 滑窗；RTX 4090 上 2.2 GB | **Orin NX 48.3 ms/帧，图像 256×216，2 万高斯**，PSNR 23.5 dB | 未核实 | 机载能跑但代价过高 |
| Gaussian-LIC2 | 雷达+IMU+相机高斯 SLAM，自采数据含 MID-360 + D455 | GPU | 150 s 序列用时 90 s（RTX 4090）/128 s（RTX 3090） | 未核实 | 只适合外部工作站 |
| LVI-GS / LIV-GaussMap | 同类 | GPU | RTX 4070 Ti / 4090；后者“实时”指渲染 | 未核实 | 离线精修 |
| **LingBot-Map 2.0** (27cf2bd) | 单目 RGB 流式重建：位姿、内参、深度、置信度 | 关键帧上下文**随帧数线性增长**，默认 320 关键帧 | KITTI 07 上 27.5 帧/s（论文未写 GPU 型号）；输入 512×288 | CC BY-NC 4.0 | **尺度任意**，需 BF16 的 CUDA GPU；第三方自述 RTX 4090 显存峰值 12~14 GB，Orin NX 16GB 共享内存放不下 [推断]。细节见 `lingbot-ecosystem.md` |

### 2.4 MID-360 的官方与第三方配置

外参统一为“雷达原点在 IMU 系中的位置”`[-0.011, -0.02329, 0.04412] m`，旋转为单位阵，与 Livox 手册一致 [官方文档，P5]。Point-LIO `avia.yaml` 行尾注释里的 MID-360 数值符号相反，照抄会产生约 0.10 m 杠杆臂误差。

| 配置文件 | blind (m) | point_filter_num | 帧降采样 (m) | 地图分辨率 | acc / gyr 噪声 | 其它 |
| --- | --- | --- | --- | --- | --- | --- |
| FAST-LIO2 `config/mid360.yaml` | 0.5 | 3 | 0.5 | 0.5 m | 0.1 / 0.1 | 外参不在线估计；默认把所有帧存在内存里等着写 PCD |
| Faster-LIO `config/mid360.yaml` | 0.5 | 1 | 0.1 | iVox 0.1 m，18 邻域 | 0.1 / 0.1 | |
| Voxel-SLAM `config/mid360.yaml` | 0.5 | 3 | 0.1 | 1 m | 1 / 0.1 | 测距误差 0.02 m，角误差 0.05° |
| KILVO `config/mid360_d455.yaml` | 0.5 | 1 | 0.5 | 0.5 m，2 层，每平面 50 点 | **0.8 / 0.5** | 四个 `time_offset` 全为 0，没有补偿 8.7 ms |
| HR²-KILO `config/mid360.yaml` | 0.5 | 1 | 0.3 | iVox 2.0 m | 0.8 / 0.5（作观测噪声） | |
| LI-Init `config/mid360.yaml` | 1 | – | 0.05 | 0.15 m | 2 / 2 | 每帧切成 5 段（50 Hz） |
| Point-LIO、FAST-LIVO2 | 没有 MID-360 官方配置 | | | | | |
| **本项目建议起点** | **0.25** | 1 | 室内 0.1~0.2 | 根体素 0.5 m | 0.8 / 0.5 | IMU 时间戳减 8.7 ms；剔除 `tag & 0x0F != 0`；20~50 Hz 子扫描 |

扫描频率不在这些文件里设置，而由驱动 `publish_freq` 决定：默认 10 Hz，上限 100 Hz（`livox_ros_driver2` `launch_ROS2/msg_MID360_launch.py:11`，`src/livox_ros_driver2.cpp:74`）。

### 2.5 许可证清单

| 可直接复用 | 只能参考或作外部程序运行 | 不能用 |
| --- | --- | --- |
| Apache-2.0：nvblox、Cartographer | GPL-2.0：FAST-LIO2、Point-LIO（含 GPL 部件）、FAST-LIVO2、R2LIVE、R3LIVE、VoxelMap、Faster-LIO、iG-LIO、ikd-Tree、LI-Init、livox_camera_calib、FAST-Calib、Voxel-SLAM、KILVO、HR²-KILO | 非商用：Scan Context 与 Removert 官方实现（CC BY-NC-SA 4.0）、LingBot-Map 2.0（CC BY-NC 4.0） |
| MIT：livox_ros_driver2、DLIO、KISS-ICP、KISS-SLAM、KISS-Matcher、MapClosures、small_gicp、GLIM、direct_visual_lidar_calibration、VDBFusion、Open3D、FreeDOM、elevation_mapping_cupy | GPL-2.0 且声明仅限学术：STD、M-detector、R3LIVE | 仓库无许可证声明，默认保留全部权利：BTC、CalibAnything、VoxelMap++（只有 package.xml 写 BSD） |
| BSD-3：LVI-SAM、RTAB-Map、Dynablox、DUFOMap、voxblox | GPL-3.0：ERASOR、GeoFlow-SLAM | |

多个 HKU-MARS 仓库的 `package.xml` 写 BSD、`LICENSE` 却是 GPL-2.0，一律按 GPL 处理。算法本身（公式）不受许可证限制，可按论文独立实现。

### 2.6 读源码发现的实时性问题（自研时要避开）

1. FAST-LIO2 的订阅队列长度是 200000，处理慢于输入时**延迟无限累积、不丢帧**（`src/laserMapping.cpp`）。
2. FAST-LIO2 只在帧尾发布里程计，10 Hz，没有 IMU 频率的前推输出。
3. FAST-LIVO2 用 `ros::Time::now()` 作里程计时间戳，把观测年龄藏掉了；下游无法判断位姿是否过期。
4. FAST-LIVO2 `src/LIVMapper.cpp:887`：`if (img_buffer.empty() && img_en) return false;`，没有图像就不更新。
5. R3LIVE 的 LIO 与 VIO 共用 `m_mutex_lio_process`，视觉慢会阻塞定位；图像队列超限丢帧后仍对丢掉的帧跑光流。
6. FAST-LIO2、FAST-LIVO2、KILVO、R3LIVE 的地图在 MID-360 默认配置下都没有内存上限。
