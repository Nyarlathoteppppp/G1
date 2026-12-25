# 实时雷达-惯性-视觉融合建图方法对比（G1：MID-360 + IMU + D435i，Jetson Orin NX 16GB）

> 状态：撰写中（边查边写，未完成的小节标“待补”）。
> 证据等级标注：**[源码]** 源码确认；**[实验]** 本机实验确认；**[论文]** 论文/官方文档声称；**[推断]** 本笔记推断；**[未找到]**；**[待实机核实]**。
> 本笔记没有任何真机实验。


## 过程记录（写完后会整理进正文）

### P1. FAST-LIO2 源码要点（hku-mars/FAST_LIO main 7cc4175，2024-07-23）[源码]

- MID-360 官方配置 `config/mid360.yaml` + `launch/mapping_mid360.launch`：`blind=0.5 m`、`scan_line=4`、`acc_cov=gyr_cov=0.1`、`b_acc_cov=b_gyr_cov=1e-4`、`fov_degree=360`、`det_range=100`、`extrinsic_est_en=false`、`extrinsic_T=[-0.011,-0.02329,0.04412]`（雷达在 IMU 系中的位置，R=I）、`point_filter_num=3`、`filter_size_surf=0.5`、`filter_size_map=0.5`、`max_iteration=3`、`cube_side_length=1000`、`pcd_save_en=true`（默认会把所有帧攒在内存里）。
- 状态 23 维（pos, rot, 外参 R/T, vel, bg, ba, S2 重力），`include/use-ikfom.hpp:12-21`。
- 观测：5 近邻拟合平面，平面阈值 0.1 m；残差门限 `s=1-0.9|d|/sqrt(range)>0.9`；观测方差常数 `LASER_POINT_COV=0.001`（σ≈3.2 cm，不随距离/入射角变）。
- 地图：ikd-Tree，体素内只留离体素中心最近的点；只按立方体边界删点，没有时间衰减，也没有动态物体清除。
- 去畸变到帧尾；里程计只在帧尾发布（10 Hz），官方版没有 IMU 频率前推输出。
- 订阅队列长度 200000（`laserMapping.cpp` main 中 `nh.subscribe(lid_topic, 200000, ...)`）：处理慢于输入时延迟无限累积，不丢帧。
- 许可证：`LICENSE` 为 GPL-2.0，但 `package.xml` 写 BSD，两者矛盾，按 GPL-2.0 处理。

### P2. Point-LIO 源码要点（point-lio-with-grid-map 分支 4b86a46，2026-06-13）[源码]

- 仓库里没有 MID-360 专用配置，只有 avia/horizon/ouster64/velody16；`config/avia.yaml` 外参行尾注释给了 MID-360 数值 `[0.011, 0.02329, -0.04412]`，与 FAST-LIO2 的符号相反（待用 Livox 手册核对）。
- `satu_acc=3.0`（单位与 IMU 原始数据相同，此处为 g）、`satu_gyro=35 rad/s`；饱和通道把残差置零并跳过（`src/Estimator.cpp` `h_model_IMU_output`，阈值 0.99×量程）。
- 输出模型：把角速度、加速度当作状态（30 维），过程噪声 `acc_cov_output=500, gyr_cov_output=1000`，IMU 当观测 `imu_meas_acc_cov=imu_meas_omg_cov=0.1`，`lidar_meas_cov=0.01`；每个时间戳的点做一次更新，无帧内畸变。
- 许可证：LOAM 系 BSD（LICENSE 与 package.xml 一致）。

### P3. FAST-LIVO2 源码要点（main 0d2c034，2026-03-08）[源码]

- 许可证 GPL-2.0（README 第 5 节明确，商用需另谈）；`package.xml` 写 BSD，按 GPL 处理。仓库没有 MID-360 配置。
- `LIVMapper.cpp:887` `if (img_buffer.empty() && img_en) return false;`：LIVO 模式下没有图像就不做任何更新，相机断流会让整个里程计停摆。
- 扫描重组：按图像时刻切雷达点（`LIVMapper.cpp` sync_packages LIVO 分支），LIO 更新与图像同一时刻，然后再做 VIO 更新。
- 着色 `publish_frame_world`（`LIVMapper.cpp:1155-1175`）：只把当前扫描点投到当前一张图做双线性取色；没有遮挡检查，没有多帧融合，逆曝光校正被注释掉。
- 视觉地图 `feat_map` 只增不减（`vio.cpp` 中没有任何 erase），`mapSliding` 只清雷达体素；每个视觉点的 `Feature.img_` 引用整张灰度图（`vio.cpp:881,960`），图像内存随时间增长。
- 平面收到 50 点后冻结（`max_points_num: 50`，`voxel_map.cpp` UpdateOctoTree），移走的物体会留下永久平面。
- `map_sliding_en` 默认 false。
- CMake 有 aarch64 分支，注释点名 RK3588 与 Jetson Orin NX。

### P4. FAST-LIVO2 运行时与内存（论文）[论文]

- 台式机 i7-10700K：平均 30.03 ms/帧（雷达 17.13 + 图像 12.90）；ARM（Qualcomm Kryo585, RB5, 8GB）平均 78.44 ms。https://arxiv.org/abs/2408.14035 第 IX-E 节、Table III。
- 资源受限版（MID-360 + 鱼眼黑白相机硬同步 + RK3588 4×A76+4×A55）：Hilti 平均 57.82 ms，对照 FAST-LIVO2 75.87 ms；内存 1.7 GB 对 2.5 GB；自采实时测试 37 ms/帧；RMSE 0.063 m 对 0.034 m。https://arxiv.org/abs/2501.13876 Table I-III。该版本代码未公开（待核实）。

### P5. MID-360 官方参数（手册与通信协议）[论文/官方文档]

- IMU 芯片在点云坐标系中的位置 `(11.0, 23.29, -44.12) mm`，轴向与点云坐标系相同，因此雷达原点在 IMU 系中为 `(-0.011, -0.02329, 0.04412)`：FAST-LIO2 的配置正确，Point-LIO `avia.yaml` 注释里的 MID-360 数值符号反了，照抄会带来约 0.10 m 的杠杆臂误差。来源：Livox Mid-360 用户手册（2024 中文版，“IMU 数据”一节）https://wiki.amovlab.com/static/pdf/Livox_Mid-360_User_Manual_CHS%281%29.pdf 。
- 规格：200,000 点/秒，典型 10 Hz；FOV 水平 360°、竖直 -7°~52°；测距随机误差 1σ ≤2 cm @10 m（80% 反射率）、≤3 cm @0.2 m；角度 1σ ≤0.15°；盲区 0.1 m；IMU 型号 ICM40609，默认 200 Hz。
- tag 位含义：bit0-1 为“相近物体间的粘连点”，bit2-3 为雨雾灰尘，bit4-5 为其它；0 为正常，1 中，2 差。FAST-LIO2 只检查 bit4-5（`preprocess.cpp` avia_handler 中 `(tag & 0x30)==0x10 || ==0x00`），不会剔除粘连点；做彩色地图应加 `(tag & 0x0F)==0`。
- 协议键 0x002B `imu_sensor_cfg`：输出率 200/500/100/50 Hz，加速度量程 ±4/±8/±16/±32 g，角速度 ±2000…±15.6 dps。Livox-SDK2 头文件注明 `SetLivoxLidarImuRange` 只支持 Mid-360L / Mid-360S（`livox_lidar_api.h:397-411`，c0796f0，2026-09-21）。普通 Mid-360 的出厂量程手册未写明 → 待实机核实。
- livox_ros_driver2（2144554，2026-09-21）在没有 PTP/GPS 同步源时，用主机收包时刻 `high_resolution_clock::now()` 给点云包和 IMU 打时间戳（`src/comm/pub_handler.cpp` `GetEthPacketTimestamp`），丢掉了雷达自己的上电计时。网络与调度抖动因此直接进入帧内去畸变和 LiDAR-IMU 同步。[源码]

### P6. G1 官方外参（URDF）与由此推出的视场重叠 [源码 + 计算]

来源：`unitreerobotics/unitree_ros` 743b282（2026-12-21）`robots/g1_description/g1_29dof_rev_1_0.urdf:562-576`。`g1_29dof_mode_11/13/15/18`、`g1_23dof_mode_10`、`g1_23dof_rev_1_0`、`g1_comp` 数值相同。

| 变换（父 `torso_link`） | xyz / m | rpy / rad |
| --- | --- | --- |
| `mid360_link` | `0.0002835, 0.00003, 0.428434` | `π, 0.05112069, 0`（倒装，俯仰 2.93°） |
| `d435_link` | `0.0576235, 0.01753, 0.42987` | `0, 0.83077672, 0`（下俯 47.6°） |
| `imu_in_torso` | `-0.03959, -0.00224, 0.14792` | `0, 0, 0` |

- **旧版 URDF 是另一组值**：`unitree_rl_gym`（276801e，2025-07-25）与已弃用的 `g1_29dof.urdf` 写的是 `mid360_link` 正装（`rpy = 0, 0.0401426, 0`）、z = 0.40618 或 0.41618。抄错文件会把雷达上下颠倒。
- `d435_link` 的 y = 0.01753 等于 realsense-ros 里左红外相机到机身中心的 0.0175（`realsense2_description/urdf/_d435.urdf.xacro:55`，9603068）；G1+ 的 URDF 也把同一个框架叫 `camera_left_reference_link`。所以它是**左红外/深度坐标系，不是彩色相机**。彩色相机在此基础上再沿 +y 平移名义值 0.015 m（同文件 :36），准确值用 `rs2_get_extrinsics` 从相机 EEPROM 读。
- 由上得到名义 `T_coloropt_lidar`（p_cam = T·p_lidar，光学系 z 向前）：平移 `(0.0325, 0.0433, -0.0376)` m，基线 6.6 cm；旋转见下方公式节。两者都固定在 `torso_link`，腰部和颈部关节不影响雷达-相机外参（G1+ 例外：雷达和相机都装在带 2 自由度颈部的 `head_link`，彼此仍是刚体，但相对躯干会动）。
- **视场后果**：D435 彩色标称 FOV 69°×42°，下俯 47.6° 时只覆盖俯角 26.6°~68.6°。相机离地约 1.25 m（推断，站立高度待实机核实）时，对应前方地面 0.5~2.5 m。雷达采样立体角只有约 **11%** 落在彩色画面内（脚本 `g1_ext.py`，按均匀立体角计算）。机载相机单独工作时，远处墙面和 1 m 以上的物体基本得不到颜色。

### P7. R3LIVE / R3LIVE++ 源码与论文 [源码 6143a38 + 论文]

- 状态 29 维（`include/common_lib.h:35,323-329`）：在 LIO 的 18 维之外，在线估计相机-IMU 外参 6 维、时间偏移 `td_ext_i2c` 1 维、内参 fx fy cx cy 4 维。这是所调研系统里在线标定最全的一个。许可证 GPL-2.0，且 README 限“个人与学术使用”。
- **颜色贝叶斯更新**（`r3live/src/rgb_map/pointcloud_rgbd.cpp:103-146`），逐通道标量卡尔曼：
  `σ⁻ = σ + 0.1·Δt`；`σ⁺ = (σ⁻⁻² + σ_obs⁻²)^(-1/2)`；`c⁺ = σ⁺²·(c·σ⁻⁻² + c_obs·σ_obs⁻²)`；`σ_obs = 15`（灰度级）。
  唯一的观测门限是距离：当前距离 > 1.2 × 历史最近距离就不更新。
- **没有遮挡检查**：`thread_render_pts_in_voxel`（同文件 ~400 行）把最近命中体素里的全部点投到当前图像，凡在视野内就取色。靠“只处理本次扫描命中的体素”间接减轻穿透，前景后面的点仍会被染成前景色。
- 每帧图像先做 CLAHE 局部直方图均衡（`r3live_vio.cpp:419` → `image_frame.cpp:272`），因此同一点在不同视角下的颜色并不守恒；R3LIVE++ 才改成物理模型 `I = f(τ·V(ρ)·γ)`，更新的是辐射度 `γ = f⁻¹(I)/(τV)`，并把逆曝光 `ε = 1/τ` 放进状态。
- 全局 RGB 点云 `m_rgb_pts_vec` 只增不减（预留 1e9 个指针），默认点间距 0.01 m。
- 图像队列超过上限会丢旧帧，但仍对丢弃帧跑光流（`r3live_vio.cpp:1118-1125`）；LIO 与 VIO 共用 `m_mutex_lio_process`，视觉慢会阻塞 LIO。
- 运行时（论文表 IV，https://arxiv.org/pdf/2109.07982 ）：i7-9700K 上 LIO 18.40 ms/帧、VIO 640×512@0.05 m 14.68 ms/帧；机载 i7-8550U 上 LIO 39.56 ms、VIO 42.32 ms。R3LIVE++（https://arxiv.org/pdf/2209.03666 ）i7-9700K：LiDAR 22.7~34.3 ms、图像约 16.4 ms。

### P8. 其它 LIO 与许可证核对 [源码 + 论文]

| 系统 | commit | 许可证（以仓库 LICENSE/README 为准） | 地图与有界性 | 与 MID-360 / Jetson 有关的事实 |
| --- | --- | --- | --- | --- |
| Faster-LIO | 8038fba (2026-09-04) | LICENSE 为 GPL-2.0，`package.xml` 写 BSD → 按 GPL 处理 | iVox 稀疏哈希 + LRU，上限 `capacity_=1e6` 体素（`include/ivox3d/ivox3d.h:57,271-273`），**有界** | 自带 `config/mid360.yaml`：blind 0.5、scan_line 4、fov 360、det_range 100、外参 `[-0.011,-0.02329,0.04412]`、point_filter_num 1、filter_size_surf 0.1、ivox 分辨率 0.1、邻域 18 |
| iG-LIO | 2d79259 (2025-10-14) | GPL-2.0 | 体素哈希 + LRU，上限 5e6（`src/voxel_map.cpp:145-147`），有界 | 只有 Avia 等配置，无 MID-360 |
| DLIO | fc8d183 (2024-11-08) | **MIT** | 关键帧点云 + 子图，关键帧数随里程增长，无上限 | README：雷达与 IMU 必须硬同步；ROS1；`computeTimeOffset: true` 只做起始时刻对齐 |
| KISS-ICP | 1ffa7d7 (2026-05-04) | **MIT** | 单一体素哈希，按 `max_range` 删远处体素，有界 | 纯雷达，匀速模型去畸变，不适合作双足主定位，可作独立校验 |
| GLIM | 1a197c9 (2026-10-08) | **MIT** | 子图 + 因子图，子图数随里程增长 | README 明确支持 MID-360，并在 Jetson Orin（JetPack 6.1）测试过；论文 i7-8700K + GPU：里程计 15.1 ms/帧、局部建图 29.3 ms/帧、全局每子图 55.8 ms（https://arxiv.org/pdf/2407.10344 §VI-E） |
| VoxelMap | d787ee8 (2022-07-10) | README：GPL-2.0 | 自适应八叉体素平面，哈希表无淘汰 | Avia 手持三段：0.01~0.03 m 端到端误差、7.7~8.3 ms/帧（i7-10700） |
| VoxelMap++ | fe73d5c (2023-10-16) | 无 LICENSE 文件，`package.xml` 写 BSD | 平面合并；论文内存 126~196 MB | 论文自述“电梯门关闭等动态场景鲁棒性明显下降” |
| R2LIVE | e719ca2 | GPL-2.0 | ikd-Tree + 滑窗因子图 | i7-8550U 上因子图 45~65 ms/次 |
| LVI-SAM | 0d822f6 | **BSD-3** | 关键帧无上限；含 DBoW2 视觉回环 + 距离回环 | 需 9 轴 IMU（LIO-SAM 前端）；MID-360/G1 只有 6 轴 |
| STD / BTC | 6e5903c / 742af15 | STD：GPL-2.0；BTC：仓库内无许可证声明 → 视为保留全部权利 | 描述子库随关键帧增长 | 见专项 6 |
| direct_visual_lidar_calibration | 02a0dc0 (2026-01-02) | **MIT** | 离线工具 | 见专项 1 |
| livox_camera_calib / FAST-Calib / LI-Init / ikd-Tree / Voxel-SLAM | — | 均 GPL-2.0 | — | 只作外部工具运行，不复制代码 |
| CalibAnything | 4122ea1 | 仓库内无许可证声明 | 离线 | 只作参考 |

DLIO 论文（https://arxiv.org/pdf/2203.03749 ，i7-11800H）UCLA 数据集：DLIO 8.4~11.0 ms/帧，FAST-LIO2 12.3~15.4 ms，LIO-SAM 29~49 ms，CT-ICP 334~370 ms。
- LVI-SAM 补充：前端按线束 `N_SCAN × Horizon_SCAN` 组织点云、且 `useImuHeadingInitialization: true` 需要带航向的 IMU（`config/params_lidar.yaml`），官方传感器是 VLP-16 + 3DM-GX5-25。MID-360 没有线束结构，直接用不了。
- 论文 §V-A/§V-E（nvblox，https://arxiv.org/pdf/2311.00626 ）给出的 Jetson 数据是 **Xavier AGX**，不是 Orin NX：5 cm 体素，TSDF+颜色 5.8 ms（Replica）/2.9 ms（Redwood），ESDF 8.4/4.2 ms，网格 12.3/2.7 ms；64 线雷达 25 m 量程 10 cm 体素 <20 ms/帧。

### P9. 高斯溅射类 LIV-SLAM [论文]

| 系统 | 平台与数字（论文声称） | 对 G1 的判断 |
| --- | --- | --- |
| GS-LIVO（arXiv 2501.08672，代码 `HKUST-Aerial-Robotics/GS-LIVO`） | 唯一报告 **Orin NX 16GB** 的：图像降到 **256×216**、滑窗 **2 万**高斯、体素 0.5 m，优化 15.3 ms + 地图维护 18.9 ms，整条流水线 48.3 ms，PSNR 23.52 dB。桌面 RTX 4090：显存 2.2 GB，室外 71~93 ms/帧。硬同步。里程计沿用 FAST-LIVO 系 IESKF | 能跑，但靠降分辨率换来；PSNR 低于彩色点云投影的直观质量要求，且会占用本应给语义模型的 GPU |
| Gaussian-LIC2（arXiv 2507.04004） | i9-13900KF；150 s 序列处理 90 s（RTX 4090）/128 s（RTX 3090）；自采数据含 **Mid-360 + D455**（640×480@30 Hz）；前端 42/55 ms 每 0.1 s | 适合路线 C/D 的外部 GPU 工作站，不适合机载 |
| LVI-GS（arXiv 2411.02703） | RTX 4070 Ti；Livox Avia | 同上 |
| LIV-GaussMap（arXiv 2401.14857） | RTX 4090；硬同步；“实时”指渲染，建图优化是后处理 | 离线精修可用 |

### P10. nvblox / RTAB-Map 核对 [官方文档 + 源码]

- nvblox 5bd2d73（2026-10-23，v0.0.10，**Apache-2.0**）。官方耗时表（https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html ，Replica 5 cm 体素，2026-12 读取）：

  | 组件 | AGX Orin | Orin Nano |
  | --- | --- | --- |
  | TSDF | 0.8 ms | 2.1 ms |
  | 颜色 | 1.1 ms | 3.6 ms |
  | 网格 | 2.3 ms | 13 ms |
  | ESDF | 1.7 ms | 6.2 ms |
  | 动态检测 | 2.0 ms | 不支持 |

  Orin NX 不在表里，介于两者之间（推断）。
- v0.0.9（2026-01-27）起雷达成为一等传感器：点云直接输入 `integrateDepth`、雷达运动补偿、雷达动态检测、颜色积分改为**指数滤波**（`release-notes.md:23-38`）。雷达模型仍是方位×俯仰的球面深度图（`docs/pages/core_library_sensors.rst:55-112`），MID-360 非重复扫描每帧只填满其中一小部分像素，需要自行选分辨率（见推荐方案）。
- 官方限制（`docs/pages/limitations.rst`）：显存随建图体积和分辨率三次方增长，**“会直接耗尽内存并崩溃”**，必须自己裁剪滚动窗口。
- RTAB-Map d9af94e（2026-12-21，**BSD-3**）：唯一自带“工作内存/长期内存”机制的系统，用时间阈值把旧节点移出工作内存，使回环检测和图优化耗时有上界（论文 §3，https://arxiv.org/pdf/2403.06341 ）。可接收外部里程计（例如 LIO 输出），适合作异步全局后端或对照。论文中 i7-3770 上测试，没有 Jetson 数字。

### P11. LiDAR-IMU 时间与旋转外参初始化（LI-Init）[论文 2202.11006 + 源码 66b157a，GPL-2.0]

1. 用纯雷达里程计得到 ω_L(t_k)，IMU 线性插值到同样时刻得到 ω_I。
2. 互相关粗偏移：`d* = argmax_d Σ ‖ω_I(k+d)‖·‖ω_L(k)‖`（式 13，用角速度**模长**，因此不需要知道旋转外参）。
3. 亚采样精化：`argmin_{R_IL, b_ω, δt} Σ ‖R_IL ω_L,k + b_ω − ω_I,k' − δt·Ω_I,k'‖²`（式 18），总偏移 `t_IL = d*Δt + δt`。
4. 分辨率关键在里程计频率：官方建议把 Livox 一帧切成 5 个子帧（50 Hz）；`config/mid360.yaml` 即 `cut_frame_num: 5`。
5. 激励要求：需绕三轴旋转；初始化数据长度 `data_accum_length: 500`。


### P12. KILVO：与本项目硬件最接近的已发表系统和数据 [论文 arXiv 2608.05647（TMECH 2026）+ 源码 6bfae2d，GPL-2.0]

**这是目前找到的唯一“G1 + 倒装 MID-360 + RGB + 公开数据 + 公开代码”的工作，应作为首要基准。**

- 平台：Unitree G1，头部内置 MID-360（内置 IMU ICM40609，200 Hz），外加前视 RealSense D455（1280×720@10 Hz，90°×65°）或 Hikvision MV-CA013（54.3°×44.6°@10 Hz，全局快门），腿部编码器 1 kHz。数据在机载 Orin NX 上录制，**算法耗时在桌面 i5-13490F 上测**，没有 Orin NX 上的运行时。
- 数据集：15 段 rosbag，合计约 50 分钟，OneDrive 链接见 README。话题 `/livox/lidar`、`/livox/imu`、`/camera/color/image_raw`、`/camera/image`、`/g1/joint_state`（**已换算成雷达系中的左右脚位置与速度**，不是原始关节角）。外参与内参在 `dataset_info.md`；雷达 z 轴朝下，与 G1 实机倒装一致。
- 真值：**只有首尾距离**（机械装置测量），没有完整轨迹真值。
- 端到端平移误差平均值（15 段，论文表 V）：

  | FAST-LIO2 | R3LIVE | FAST-LIVO2 | LIKO* | HR²-KILO | KILVO(LI) | KILVO(LIV) | KILVO(KIL) | KILVO |
  | --- | --- | --- | --- | --- | --- | --- | --- | --- |
  | 0.204 m | 0.480 m | 0.024 m | 0.227 m | 0.153 m | 0.032 m | 0.019 m | 0.018 m | 0.015 m |

  FAST-LIO2 的平均误差几乎全部来自两段长时、多地形、频繁触地冲击的 `robust_h01/h02`（1.45 m、1.20 m）；同样只用雷达+IMU、但地图换成概率体素平面的 KILVO(LI) 是 0.24 m、0.014 m。LIO-SAM 在 15 段中失败 8 段（论文：触地冲击破坏特征关联）。R3LIVE 在 `run` 段退化到 0.12~0.80 m。
- 对设计的启示：(1) 前端优先用**概率体素平面地图**，而不是 FAST-LIO2 式确定性平面 + ikd-Tree；(2) 腿部运动学对抗冲击和雷达中断有效，且 KIL（无相机）与 LIV 精度相当，说明**相机不是定位所必需**；(3) 论文 §VI-C 明确写“即便使用全局快门，图像也常因触地冲击变模糊，必须限制最大曝光时间”。
- 相关配置（`config/mid360_d455.yaml`）：blind 0.5、point_filter_num 1、filter_size_surf 0.5、voxel_size 0.5、max_layer 2、max_points_num 50、dept_err 0.02、beam_err 0.05、acc_cov 0.8、gyr_cov 0.5（比 FAST-LIO2 默认的 0.1 大 5~8 倍，用来吸收冲击），`map_sliding_en: false`（与 FAST-LIVO2 相同的无界问题）。
- 同组前作 HR²-KILO（RA-L 2025，DOI 10.1109/LRA.2025.3623002；源码 bb97dcb，GPL-2.0）：G1 + MID-360 + 腿部运动学，公开 4 段 rosbag（Google Drive），含跑步 2.0 m/s、18 分钟长走廊；无相机。`config/mid360.yaml` 中 `satu_acc: 30`（单位 g）、`satu_gyro: 35`。
- KILVO 论文表 VI（桌面 i5-13490F，15 段平均）：FAST-LIO2 10.5 ms、FAST-LIVO2 10.0 ms、KILVO 14.0 ms（含 1 kHz 运动学更新）、HR²-KILO 27.4 ms、**R3LIVE 137.3 ms**。R3LIVE 的贝叶斯着色在 1280×720 下是主要开销。
- HR²-KILO 数据可直接用 `curl` 下载（已实测，支持断点）：Google Drive 文件夹 `1O8Mm1s-iD1Jlqc9AnVehYloeVd2RvJ_5`，大小 `spin.bag` 250 MB、`run.bag` 388 MB、`short_corridor.bag` 1.35 GB、`long_corridor.bag` 4.66 GB。数据本身未写许可证。KILVO 数据在 OneDrive，本机 `curl` 得到 403，需在浏览器下载。

### P13. 真实 G1 行走/跑步数据的统计 [实验：公开数据集 HR²-KILO，本机 CPU 离线分析]

数据：HR²-KILO `spin.bag`（58.2 s，原地旋转+行走）、`run.bag`（90.4 s，折返跑），Unitree G1 头部倒装 MID-360 及其内置 IMU。脚本 `scratchpad/fusion-survey/scripts/hr2_stats.py`（`uv run --with numpy --with lz4 python hr2_stats.py <bag>`）。这是他人采集的公开数据，不是本项目真机数据。

| 量 | spin | run |
| --- | --- | --- |
| ‖ω‖ 中位 / P95 / P99 / 最大 (rad/s) | 0.76 / 1.40 / 1.93 / 2.76 | 0.32 / 1.25 / 1.73 / 3.43 |
| ‖a‖ P95 / P99 / 最大 (g) | 2.34 / 3.98 / 4.99 | 2.09 / 3.58 / 6.16 |
| **单轴加速度被截断在 ±4.000 g 的样本数** | y 轴 71、z 轴 6 | x 9、y 55、z 10 |
| 步频谱峰 | 2.76~2.96 Hz | 2.77~3.16 Hz |
| 0.1 s 扫描内净旋转 P50 / P95 / 最大 | 3.9° / 5.1° / 5.9° | 1.1° / 5.3° / 6.0° |
| 每 1 ms 相机时间误差的像素误差（fx=615，640×480）P50 / P95 | 0.47 / 0.86 px | 0.20 / 0.77 px |
| 无回波点占比 / 0.05~0.5 m 近距点占比 | 21.4% / 1.2% | 21.8% / 1.2% |
| tag 粘连位非零占比（全部点） | 0.83% | 0.81% |

**结论：MID-360 内置加速度计在 G1 上的实际量程是 ±4 g，正常行走和跑步都会饱和。** 样本反复停在 ±3.9998/±3.9942 g，正是 ±4 g 截断的特征。这回答了手册没有写明的问题。HR²-KILO 的 `satu_acc: 30` 因此永远不会触发饱和检测，正确值应为 4.0（以 g 为单位）。

**时间戳抖动（同一数据）**：IMU 平均周期 5.0001 ms，但单个时间戳相对线性时钟的抖动 RMS 0.43 ms、最大 0.89 ms；点云包起始间隔理论值 480 µs（96 点 ÷ 200 kHz），实测 P1 9 µs、P99 1550 µs、最大 2.35 ms。这与 P5 中“未同步时驱动用主机收包时刻打时间戳”的源码结论一致：公开 G1 数据没有启用 PTP。
**采集延迟**：10 Hz 打包时，整帧比首点时间晚 101~105 ms 到达（记录时刻 − 帧头时刻，P1~P99）；IMU 只晚 0.2 ms。仅“攒帧”一项就给最早的点带来约 100 ms 观测年龄。驱动允许 `publish_freq` 到 100 Hz（`src/livox_ros_driver2.cpp:74`），应按 20~50 Hz 子扫描处理。
**自身点**：近距点（0.05~0.5 m）全部落在 0.12~0.21 m、雷达系仰角 25°~47°、方位 ±60°~±120° 两侧，占全部点 1.2%；0.3~1.0 m 之间行走时几乎没有点（≤0.3%）。这是头部外壳一类的固定遮挡，半径 0.25 m 的盲区即可剔除，不必用 0.5 m。手臂抬起时的情况该数据没有覆盖。
**饱和事件**：spin 段 69 次（1.2 次/秒），run 段 57 次（0.6 次/秒），绝大多数只持续 1~2 个采样（5~10 ms），发生在触地瞬间。

**粘连点过滤是否有用（同一数据，机器人静止前 7~8 s，15 帧累积）**：对每点拟合 20 邻域平面，比较点到平面距离。

| tag | spin 中位 / P90 | run 中位 / P90 |
| --- | --- | --- |
| 0（正常） | 2.7 / 7.9 mm | 2.5 / 7.9 mm |
| 粘连位=1 | 13.5 / 49.7 mm | 9.5 / 34.8 mm |
| 粘连位=2 | 15.8 / 75.8 mm | 14.5 / 51.0 mm |
| 雨雾位≠0 | 12.4 / 43.9 mm | 10.1 / 46.4 mm |

带粘连标记的点偏离局部平面的距离是正常点的 4~6 倍，占有效点约 1%。剔除 `tag & 0x0F != 0` 的代价很小，对着色地图（边缘串色）收益明确。FAST-LIO2 的规则在这份数据上保留了 100.0% 的点，等于没有过滤。[实验]

### P14. D435i 彩色相机的快门与时间戳 [源码/手册确认]

- 彩色传感器 OmniVision **OV2740，卷帘快门**，1920×1080，H69.4°×V42.5°；D435/D435i 的左右红外是全局快门。来源：RealSense D400 Series Datasheet（文档号 337029-017，本次读取 2025-08 版 `https://realsenseai.com/wp-content/uploads/2025/08/Intel-RealSense-D400-Series-Datasheet-August-2025.pdf`）表 3-18 与 Table 3-x「Color Sensor OV2740」。
- **手册没有给出读出时间**。推算依据：Linux 内核 `drivers/media/i2c/ov2740.c`，`OV2740_SCLK 72 MHz`；1932×1092 模式 `hts=2160`，默认 `vts=2186`（30 fps），双通道 360 MHz。
- librealsense（50d06ec，`include/librealsense2/h/rs_frame.h:32-34`）：`SENSOR_TIMESTAMP` 是**设备计算的曝光中点**；`FRAME_TIMESTAMP` 是读出/传输开始时刻；`ACTUAL_EXPOSURE` 是曝光时长。
- UVC 元数据 `Capture Timing` 块含 `Readout time`（微秒）字段（`https://docs.kernel.org/6.11/userspace-api/media/v4l/metafmt-d4xx.html`），真机上可直接读出实际读出时间，无需标定。是否对彩色流有效：待实机核实。
- **彩色相机读出时间推算**：上游内核默认模式 30 fps、2186 行/帧 → 每行 15.25 µs，1080 行约 **16.5 ms** [推断，RealSense 固件的寄存器配置未公开，须用元数据核实]。按 P13 的实测角速度，640×480（fx≈615）从首行到末行的像素错位：中位 7.7 px（spin）、P95 14 px。以中间行为基准则为 ±7 px。

### P15. 雷达-相机外参标定方法 [论文+源码确认]

| 方法 | 靶标 | 需要初值 | 论文精度 | 耗时 | MID-360 | 许可证 |
| --- | --- | --- | --- | --- | --- | --- |
| direct_visual_lidar_calibration（arXiv 2302.05094，02a0dc0） | 不需要 | 手动点选或 SuperGlue | Livox Avia+针孔：单组 0.069 m / 0.724°；**多组联合 0.010~0.034 m / 0.13~0.41°**；livox_camera_calib 同数据 0.323 m / 3.497° | 15 组 74.4 s（离线） | 未直接测试；非重复雷达静止累积 10~15 s（`docs/collection.md:12`） | MIT（SuperGlue 部分非商用，可改用手动初值） |
| livox_camera_calib（arXiv 2103.01627，061fdaa） | 不需要，用自然边缘 | ±5°、±10 cm 内收敛 | “像素级”；在上表对比中较差 | 秒级 | 边缘提取依赖稠密点云，MID-360 角分辨率低，未见官方验证 | GPL-2.0 |
| CalibAnything（arXiv 2306.02656，4122ea1） | 不需要，用 SAM 掩膜 | 约 5° 内 | 论文只给定性结果 | 需 GPU 跑 SAM | 未见验证 | 见仓库 |
| **FAST-Calib**（arXiv 2507.17210，1018ecf） | 四圆孔+4 个 ArUco 板 | **不需要** | **MID-360 残差 0.10~0.23 cm**；其他 0.15~0.65 cm | <0.7 s（i7-10700K） | **官方支持并给出 MID-360 样例数据** | GPL-2.0（可作外部工具运行） |

FAST-Calib 需要靶标，但只在出厂/改装后做一次，精度比无靶标高一个量级；残差是圆心配准残差，不是真值误差。

误差换算（fx≈615，640×480）：外参旋转 0.1° ≈ 1.07 px，与距离无关；平移 1 cm 在 2 m 处 ≈ 3.1 px，在 5 m 处 ≈ 1.2 px。所以近距着色对平移误差敏感，旋转误差对所有距离同样敏感。

### P16. 动态物体：在线性与算力 [论文声称，Dynablox 配置为源码确认]

| 方法 | 在线 | 原理 | 论文速度与硬件 | 论文效果 | 许可证 |
| --- | --- | --- | --- | --- | --- |
| Dynablox（arXiv 2304.10049，44a1537） | 是 | TSDF 高置信“曾空闲”体素被占 → 动态 | 58.1 ms/帧（17 FPS），AMD 4800U，量程 20 m，体素 0.2 m；若已有 TSDF，只额外增加 38.8% | DOALS IoU 86% | BSD-3 |
| DUFOMap（arXiv 2403.01449） | 离线/在线两种模式 | 单帧观测到“完全空”的体素（26 邻域都被穿过或命中）→ 之后落入的点为动态 | i9-12900KF：64 线 62 ms、16 线 19 ms；**4 核 i7-8559U NUC、20 m 量程：20 Hz**，同条件 Dynablox <10 Hz | 含 MID-360 定性实验 | BSD-3 类（见仓库） |
| FreeDOM（arXiv 2504.11073） | 是 | 扫描去除+地图去除，射线增强 | i9-13900HX：**MID-360 15.7 ms（63.7 Hz）**、Avia 17.9 ms、OS2-128 90.3 ms | HeLiMOS Livox F1 95.3 | 见仓库 |
| ERASOR / Removert | 否，需先有完整地图 | 伪占据比 / 多分辨率距离图 | 单次 64~718 ms / 134~515 ms（i9-12900KF，DUFOMap 论文复测） | 后处理用 | GPL-3 / 非商用（以仓库为准） |

Dynablox 可直接移植的公式：体素 v 在 τ_w=5 帧内未被占据、且 26 邻域都已观测并同样空闲 → 记为 ever-free；`tsdf < 1.5ν` 或有点落入 → 占据；连续占据超过 τ_r（默认 150 帧）→ 取消 ever-free，用来吸收位姿漂移，`τ_r = ν·h / r_max`；点落入 ever-free 或其邻居 → 动态种子，连通域少于 20 体素的丢弃。消融显示去掉时间窗或空间邻域后 IoU 从 86.0 跌到 11.6 / 38.1，这两项不能省。
局限（论文 VI-F）：玻璃等反射面会误检；缓慢移动且速度低于 r_max 的物体检不出；一直静止、后来才移动的人不会被提前剔除。

### P17. 地形高程图耗时（elevation_mapping_cupy，arXiv 2204.12876）[论文声称]

Jetson **Xavier**（具体型号论文未写），10×10 m、4 cm 分辨率：43,017 点总耗时 **6.86 ms**，其中可通行性卷积 4.10 ms、坐标变换与误差统计 1.19 ms、漂移补偿 0.74 ms、更新与射线清除 0.65 ms。D435 类原始点云 407,040 点时更新率 16 Hz；下采样到 6,276 点时 49.4 Hz。结论：MID-360 每 0.1 s 约 1.5 万有效点，GPU 端 <10 ms，10~20 Hz 可行。未找到 Orin NX 的官方数字。

### P18. 回环描述子对非重复扫描的适用性 [论文声称]

- STD（arXiv 2209.12435）：在 Livox Avia 上可用，但需**每 20 帧累积成一个关键帧**，室内体素 0.5 m；论文明确承认多层相似走廊的室内场景精度与召回都低。论文以“与 Livox 固态雷达不兼容”为由没有比较 Scan Context，这个理由针对窄视场雷达，不适用于水平 360° 的 MID-360。
- **P16 补充 · M-detector**（Nature Communications 2024，doi 10.1038/s41467-023-44554-8，正文经 Europe PMC 全文接口读取；代码 0645dab）：逐点检测，利用三种遮挡关系（穿越视线、沿视线远离、沿视线靠近），不需要体素自由空间，不受“先观测到空”限制。i7-10700 单帧 KITTI 87.3 ms、**Livox Avia 室内 16.1 ms**。仓库自带 `config/mid360/mid360.yaml`（`frame_dur 0.02`、`max_depth_map_num 5`、`blind_dis 0.3`），即官方支持 MID-360。GPLv2 且声明“仅限学术用途”，不能复制代码。
- **许可证核实（P16）**：DUFOMap BSD-3；**FreeDOM MIT**；ERASOR GPL-3；Removert CC BY-NC-SA 4.0。DUFOMap 默认参数（`assets/config.toml`）：分辨率 0.1 m，`inflate_unknown=1`，`inflate_hits_dist=0.2`，`min_range=0.2`。
- **许可证核实（P18）**：**Scan Context 官方实现是 CC BY-NC-SA 4.0**（`gisbi-kim/scancontext` README:93-97），不能复制；算法可自行实现。STD 与 BTC 仓库没有 LICENSE 文件，按“未授权”处理。Voxel-SLAM GPL-2.0，但自带 MID-360 配置（`VoxelSLAM/config/mid360.yaml`）。
- **voxgraph**（arXiv 2004.13154）：SDF 子图+子图间配准约束+里程计约束，4 条轨迹 RMSE 0.52~0.94 m（同数据 LOAM 1.29~6.43 m）；全局优化占单核 44%，单次最长约 4 s，i7-8650U 上总计 230~305%（<3 线程）。
- **STD 实现要点**：平面检测（体素最小特征值 <0.01）→ 边界体素点投影到平面，取 5×5 邻域最大值为关键点 → 每点取 20 近邻组三角形 → 以三边长 l12≤l23≤l13 与三个法向点积为哈希键投票 → 前 10 候选，SVD 求相对位姿，再用平面重合率 N_c>σ_pc 验证（σ_n=0.2，σ_d=0.3 m）。
- **Scan Context 参数**（`Scancontext.h:77-91`）：20 环×60 扇区、最大半径 80 m、排除最近 50 关键帧、KD 树取 10 候选、距离阈值 0.13。MID-360 室内应改为最大半径约 20~30 m [推断]。

### P19. 数据集核实记录（进行中）

- **RTK-SLAM Dataset**（手持 MID-360 + 200 万像素**全局快门**彩色相机 20 Hz + IMU 200 Hz + UM980 GNSS；全站仪检查点真值，亚厘米）：`https://huggingface.co/datasets/Willyzw/rtk-slam-dataset`，**CC BY 4.0，无需登录**。大小（HF API 实测）：EuRoC zip 6.09 / 7.52 / 9.70 / 17.38 GB；ros1 bag 10.5 / 13.0 / 16.6 / 29.9 GB；ros2 db3 同量级。话题：`/livox/lidar`（livox_ros_driver/CustomMsg）、`/livox/points`、`/livox/imu`、`/camera/image_raw/compressed`、`/gnss/fix`。4 段：公园 2 段、施工大厅 2 段（含 400 s 以上室内）。相机硬触发相对 IMU 有 −20.6 ms 延迟（Kalibr 估计，已补偿）。论文 arXiv 2604.07151。
- **HR²-KILO**：G1 实机、MID-360+IMU+关节，**无相机**，见 P12/P13。
- **KILVO**：G1 实机、MID-360+D455 彩色+关节+VICON，是**唯一找到的“人形+MID-360+RGB+真值”公开数据**，但放在 OneDrive，本环境 403，未能核实大小。
- **GrandTour**（ANYmal D 四足 + Boxi 传感器盒：**Livox MID-360**、Hesai XT-32、5 个全局快门彩色/灰度 CoreResearch 相机 1440×1080@10 Hz、3 个 TierIV C1 HDR 卷帘相机 1920×1280、ZED2i；Leica 全站仪棱镜真值；关节数据）：`https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset`，**MIT，无需登录，按传感器分 tar，可单独下载**。论文 arXiv 2602.18164，传感器盒论文 arXiv 2504.18500。
  - HF API 实测：48 个含 MID-360 的任务。**最小任务 `2024-11-02-21-12-51`**：`livox_points.tar` 222 MB + `livox_imu.tar` 8.6 MB + `images/alphasense_front_center.tar` 191 MB + `prism_position.tar` 3 MB + `tf.tar` ≈ **430 MB 即可做“足式+MID-360+全局快门彩色+真值”融合评测**；加前视 HDR 再加 289 MB，加关节再加 307 MB。
  - 格式：tar 内为 zarr v2（已下载 `livox_imu.tar`、`prism_position.tar`、`tf.tar` 验证可读）；外参在 `metadata/<sensor>.yaml`，内参在 `*_caminfo.yaml`（alphasense 为 equidistant 鱼眼模型）。
- **M3DGR**（轮式，**MID-360 + D435i RGB-D 640×480@15 Hz**，与 G1 传感器组合完全相同；室内动捕/室外 RTK）：`https://github.com/sjtuyinjie/M3DGR`，MIT。单段 1.2~36 GB，最小 `Sha-turn02` 1.22 GB、`Occlusion01` 1.46 GB。话题 `/livox/mid360/lidar`、`/livox/mid360/imu`、`/camera/color/image_raw/compressed`、`/camera/aligned_depth_to_color/image_raw/compressedDepth`、`/camera/imu`。外参、内参在 `calibration.md`。下载只有 OneDrive（本环境 403）和阿里云盘。
- **TIERS Lidar Variability**（Unitree **B1** 四足，MID-360+Avia+OS0-128+RealSense L515，PTP 同步，室内动捕/室外 GNSS-RTK；arXiv 2507.04321）：论文未给出下载地址，检索也未找到，状态“未找到”。
- **P13 独立复核**：GrandTour 任务 2024-11-02-21-12-51（ANYmal D，另一台 MID-360，264.6 s、52,911 个 IMU 样本）单轴极值为 −4.0023~+4.0059 g，46 个样本停在 ±4 g。两台不同的 MID-360、两种机器人都在 ±4 g 截断，因此 **±4 g 是 MID-360 固件的固定量程**，不是个体差异。Boxi 论文表 II 写的“±32 g”是 ICM40609 芯片的最大量程，不是 MID-360 实际输出量程。[实验：公开数据集，脚本 `gt_imu.py`]
- 同一任务里 ANYmal 的 ‖ω‖ P95 为 0.40 rad/s、P99 0.75 rad/s；G1（HR²-KILO spin/run）P95 为 1.25~1.40 rad/s，是四足的 3 倍以上。用四足数据评测会低估 G1 的去畸变与时间同步难度。

### P20. 去畸变收益与 LiDAR-IMU 时间偏移（G1 公开数据实测）[实验：HR²-KILO，本机 CPU]

方法：取平均 ‖ω‖>0.9 rad/s 的扫描，只用陀螺积分做旋转去畸变（不补平移），再对每帧随机 2500 点拟合同帧 20 邻域平面，统计点到平面距离。把“点时刻 + δ”代入 IMU 时间轴，扫描 δ。脚本 `scripts/deskew_offset.py`。

| δ | spin（85 帧，平均 1.02 rad/s）中位 | run（74 帧，1.11 rad/s）中位 |
| --- | --- | --- |
| 不去畸变 | 8.41 mm | 8.95 mm |
| 0 ms | 4.79 mm | 5.62 mm |
| +5 ms | 4.20 mm | 4.87 mm |
| **+10 ms** | **4.01 mm** | **4.61 mm** |
| +15 ms | 4.48 mm | 5.31 mm |
| −10 ms | 5.76 mm | 6.75 mm |

两段独立数据的最优值都在 +10 ms 附近：同一物理时刻，MID-360 的 IMU 时间戳比点云时间戳**晚约 10 ms**（细化与归因见下）。

### P21. 相机-IMU 时间偏移（VINS-Mono 在线 td，arXiv 1808.00692）[论文]

- 定义：`t_IMU = t_cam + t_d`。假设短时间内特征在像面匀速：`V_l^k = (u_l^{k+1} − u_l^k)/(t_{k+1} − t_k)`（式 2）；残差改为 `e = z_l^k + t_d·V_l^k − π(R_{ck}^{wT}(P_l − p_{ck}^w))`（式 3-4），`t_d` 加入状态一起优化；每次优化后把后续图像时间戳平移 `t_cam' = t_cam + t_d`，迭代收敛到 0（III-E 节）。
- 精度：仿真 5/15/30 ms 偏移，RMSE 0.36/0.61/0.68 ms；RealSense ZR300 实测与 Kalibr 一致，且**偏移随曝光时间以斜率约 0.5 线性变化**，即时间戳应取曝光中点，偏移 = 固定触发/传输延迟 + 半个曝光时间。D435i 的 `SENSOR_TIMESTAMP` 已定义为曝光中点（P14），可直接规避自动曝光带来的时变偏移。

### P22. 可用的宽松许可证回环方案：MapClosures [论文 ICRA 2024 + 源码 52736fa，**MIT**]

- 方法：把里程计局部地图投影成俯视密度图（默认 0.5 m/像素）→ ORB + 汉明距离树（阈值 50）→ RANSAC 求 2D 位姿（内点阈值 5）。因为用的是**累积后的局部地图**，与扫描方式无关。
- 论文在 Livox Horizon（HeLiPR Town01）上 F1 0.554，是对比中唯一能跑通的；同表 Scan Context、Cartographer 式、STD 在该序列均失败。
- 自带跨会话接口 `MapClosuresInterSession.hpp`，可直接承担“已有地图重定位/复用”。室内应把分辨率降到约 0.1~0.2 m [推断，未测]。
- 配套：KISS-SLAM、KISS-Matcher、small_gicp 均为 MIT，可用于全局粗配准与精配准。
- **P20 细化**（1 ms 步长，抛物线内插，按帧自助法 95% 区间；脚本 `scripts/offset_fine.py`）：spin 最优 **+8.75 ms [8.32, 9.13]**，run **+8.63 ms [7.90, 9.53]**；残差中位 4.80→3.96 mm、5.26→4.39 mm。换一台经 **PTP 同步**的 MID-360（GrandTour，ANYmal，室外，灵敏度低）得到 +9.0 ms [4.9, 11.8]。两台设备、有无 PTP 都接近 9 ms，说明这个偏移来自 MID-360 内部的 IMU 通路延迟（例如数字滤波群延迟），不是主机打时间戳造成的 [归因为推断]。
- 量级：1 rad/s 时 8.7 ms ≈ 0.50°，5 m 处约 4.4 cm，和一个体素同量级。FAST-LIO2、FAST-LIVO2、KILVO 的 MID-360 配置都没有补偿这个量。**实时系统应在 IMU 时间戳上减去约 8.7 ms（可配置），并在真机上用同一方法复测。**
- **旁证**：Boxi 论文表 VI（arXiv 2504.18500）用角速度对齐工具测得 MID-360 内置 IMU（表中 “TDK”）相对基准 IMU HG4930 偏移 **−3.97 ± 1.16 ms**，是所有 IMU 中最大的；论文归因于触发时间与内部延迟。该值是 IMU 对 IMU，不能直接等同于上面的 IMU 对点云 8.7 ms，且论文未写明符号约定。
- Boxi 时间误差实验（DLIO，图 7）：时间偏移 <5 ms 时影响可忽略；外参平移 <5 mm 时影响很小。该实验是四足 + 100 Hz IMU，G1 角速度更高，应更严格 [推断]。

### P23. G1 上已有的在线地形图部署 [论文]

- arXiv 2603.07928（G1，头部 MID-360，**全部在机载 Orin NX 上**）：DLIO 里程计 100 Hz；点云地图 10 Hz 更新，用高频位姿把累积点重投影、裁剪、栅格化到 **50 Hz**，5 cm 分辨率、28×20 格局部图；网络推理 2 ms（ONNX Runtime GPU）。
- BeamDojo（arXiv 2502.10363，G1 + Orin NX + MID-360）：FAST-LIO + 机器人中心高程图，**10 Hz** 发布；策略 50 Hz。arXiv 2601.17440（G1）同样是 FAST-LIO + 概率高程图 10 Hz。
- 含义：G1 机载 Orin NX 上“LIO + 5 cm 局部高程图”已有多篇论文跑通，10 Hz 更新加 50 Hz 重投影是可借鉴的结构。论文没有给出高程图本身的耗时。

### P24. 玻璃检测（TOPGN，arXiv 2408.05608）[论文]

- 原理：激光打到玻璃，强度在近垂直入射处呈高斯峰，向两侧迅速衰减。把点云按高度分 3 层做成强度栅格，三层同一位置都出现该模式则判为玻璃邻域，再沿直线外推成障碍。
- 移动 CPU（i7 笔记本）约 50 Hz；VLP-16 与 OS1-32 上验证，未测 MID-360。论文自述：安装高度过低、层内点太少时失效。

### P25. 两份新的 G1 真机公开资料（2026-12-23 查到）

- **GeoFlow-SLAM（HorizonRobotics/GeoFlowSlam 40c89ab，GPL-3.0；数据 README 标 MIT）**：G1 上的 D435i **不是原厂头部朝下安装，而是装在胸口领口处朝前**（仓库 `pics/G1.png` 照片可见）。公开了真机标定文件（Google Drive 文件夹 112ynmzKfDfqIze5Fj5eD70TfxVnSj35t）：
  - `g1_lidar2camera.txt`：Rcl=[0.009299 0.999946 0.004554; −0.145305 −0.003154 0.989382; 0.989343 −0.009862 0.145268]，Pcl=[0.029657, −0.089670, −0.154479] m → 光轴相对雷达水平面只下俯 8.4°。
  - `g1_mid360_imu2lidar.txt`：extrinsicTrans [0.011, 0.02329, −0.04412]（LIO-SAM 约定），与手册一致。
  - 内参 640×480：fx 606.986 fy 607.011 cx 311.519 cy 247.260。
  - README 列出 4 个 G1 序列（Seq5–8，2025-07），但公开文件夹里**只有 Go2 的 4 个包**（955 MB–2.19 GB），G1 包未找到。论文写明 G1 的“真值”是增强版 LIO-SAM，不是动捕。
- **Humanoid Everyday（github.com/ausbxuse/Humanoid-Everyday 7c427fd，数据 MIT）**：G1/H1 遥操作操作数据，30 Hz 记录，含 D435 RGB 480×640、深度 uint16、LiDAR PCD（每步约 6 千点，只有 xyz，**无逐点时间戳**）、IMU、关节角、足端/里程计；总量约 500 GB / 250 个任务，按任务 zip 下载。无位姿真值，且多数任务原地操作。适合测自身点过滤、着色投影、手臂遮挡，不适合测 LIO 去畸变。

### P26. 其余系统的耗时与若干实现细节（补遗）

- VoxelMap++ 论文表 IV（平均耗时 ms / 内存 MB，小场景 | 大场景）：FAST-LIO2 11.6/202 | 35.5/228；Faster-LIO 7.3/135 | 15.3/200；VoxelMap 5.7/158 | 14.6/201；VoxelMap++ 4.9/126 | 13.8/196。体素平面类地图又快又省内存。
- R2LIVE 论文表 I（i7-9700K / i7-8550U）：LIO 8.8~14.9 / 16.0~30.6 ms，VIO 7.8~9.6 / 13.9~20.2 ms，因子图 26~30 / 45~65 ms。
- FAST-LIO2 论文表 VI/VII（arXiv 2107.06829）：i7-8550U 11.5~31.6 ms/帧；**ARM Khadas VIM3（4×A73 2.2 GHz，2 线程）44.3~100.0 ms/帧**；100 Hz Avia 小帧（756 点）1.82 ms（Intel）/5.23 ms（ARM）。
- FAST-LIO2 自带时间同步（`src/laserMapping.cpp:319-323,342`）：`time_sync_en` 只在两者相差 >1 s 时做一次性粗对齐（`t_lidar+0.1−t_imu`），不是标定；`time_offset_lidar_to_imu` 是固定参数，从 IMU 时间戳里减去。按 P20，MID-360 应填 **+0.0087**。
- FAST-LIVO2 逆曝光残差（`src/vio.cpp:1621`）：`r = ε·I_cur(u) − ε_ref·P_ref`，对 ε 的导数是 `I_cur(u)`（:1628），过程噪声 `cov_inv_expo·dt²`（`IMU_Processing.cpp:395`）。
- VoxelMap 单点协方差（`include/voxel_map_util.hpp:1222-1240`）、平面协方差（:160-184）、残差方差与 3σ 门限（:644-650）见正文“可直接实现的公式”。
- Cartographer 877157a（Apache-2.0，2024-01 后停更）：2D 子图 90 帧、5 cm；每 90 节点全局优化一次；回环用分支定界（深度 7），`min_score 0.55`、最大约束距离 15 m。
- KISS-SLAM 3d4d1fa（MIT）：每走 100 m 切一个局部地图（`config.py:55`），闭环重叠阈值 0.4（:50）。室内应改为约 10~15 m [推断]。
- TSDF 库：VDBFusion（1b22ae8，MIT，CPU）论文声称 64 线雷达单核约 20 fps，https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/vizzo2022sensors.pdf ；voxblox（c8066b0，BSD-3，2021 年后停更）；Open3D 0.20.0（MIT，PyPI 有 aarch64 wheel，要求 glibc ≥2.35；未找到 Orin NX 耗时）。
- FAST-LIVO2 资源受限版（arXiv 2501.13876）论文称“将开源”，本次未找到代码。

### P27. D435i 彩色相机的同步与时间戳语义（重要修正）[源码 + 手册]

- D400 手册 §3.7.4（第 59 页）原文：D415/D455/D455f/D456 的深度与 RGB 都能外触发；**“For D435, D435i, D435f and D435if, only the depth sensor can be synced by an external trigger.”** → G1 原厂 D435i 的彩色流**无法硬件触发**，FAST-LIVO2 式硬同步在原厂相机上做不到。
- librealsense 50d06ec：`src/metadata-parser.h:474-482` 注释与代码：`SENSOR_TIMESTAMP = FRAME_TIMESTAMP − ACTUAL_EXPOSURE/2`；`frame.get_timestamp()` 返回的是 `header.timestamp`（即 FRAME_TIMESTAMP，读出/传输开始时刻，`src/ds/ds-timestamp.cpp:65`）。
- realsense-ros 9603068：图像 `header.stamp` 来自 `frame.get_timestamp()`（`base_realsense_node.cpp:725-745`），**不是曝光中点**。直接用 ROS 时间戳会带来半个曝光时间、且随自动曝光变化的误差；需另外订阅 `/camera/.../color/metadata` 取 `actual_exposure` 修正。
- 卷帘读出从首行开始，因此 `SENSOR_TIMESTAMP` 对应**首行**曝光中点，画面中间行还要再加约半个读出时间（≈8 ms）[推断]。
