# 从手机像素到 G1 雷达地图

两次采集可以分开做。先用 G1 的激光雷达和 IMU 建立米制坐标系，再让每段手机视频分别对齐这张底图。两次采集之间靠固定地标建立对应，手机和雷达无需同时录制。画面里物体的**表面坐标**用于解释场景，供机器人停留的**地面站位**另行实测。

已有两份模型时，先按[跨场地指南](../fusion/docs/跨场地融合.md)选择输入方式。[fieldkit.py](../fusion/fieldkit.py)使用同一版雷达图分别求每段的变换。只剩点云时，[cloud_pair.py](../fusion/cloud_pair.py)用两份点云的顶点序号或三维坐标计算变换与留出误差。

[操作手册](../fusion/docs/现场手册.md)列出从原始数据开始的命令。要先读代码，可从 [`pipeline.fit_job`](../fusion/pipeline.py#L137) 进入，沿 [`run`](../fusion/alignment/align.py#L411) → [`fit_clip`](../fusion/alignment/align.py#L256) 查看原始观测如何变成米制相机位姿。

## 1　从双流录制估计雷达轨迹

[`Flight`](../fusion/lidar/capture.py#L109) 读取倒装 MID-360 的 `cloud.cdrbin` 和 `imu.cdrbin`。开头的静止段给出陀螺零偏和初始重力方向。每帧以消息头后 50 ms 为参考时刻，按每个回波的纳秒偏移查询 IMU 插值，通过 [`compensate`](../fusion/lidar/capture.py#L186) 和帧内速度补偿扫描期间的运动。传感器高度、静止时长和 IMU 时差需按本次采集填写。

[`solve`](../fusion/lidar/estimate.py#L71) 先用 IMU 预积分预测位姿，再在 18 cm 体素构成的局部地图中找邻近平面。[C++ 求解器](../fusion/lidar/surfel.cpp#L55) 对平面中心 $\mu$、单位法向 $n$ 和变换后的回波 $p$ 计算有符号残差 $e=n^\top(p-\mu)$，降低大残差权重并迭代修正旋转和平移。

[`combine`](../fusion/lidar/estimate.py#L146) 按同一扫描序号对齐正向和反向轨迹，取平移均值与相对旋转的半角。两条轨迹来自同一录制，差异只能衡量内部一致性。导出时[重新聚合回波](../fusion/lidar/estimate.py#L167)，默认以 2.5 cm 体素保留至少 4 个不同扫描帧看到的位置。`mobile.npy` 每行保存 XYZ 米制坐标与平均强度，`support.npy` 同行保存观测统计。[默认地面坐标系](../fusion/lidar/map.py#L58)以首帧雷达正下方为原点，Z 向上，X 沿雷达局部 +X 的水平投影。这个方向可能与机身朝向不同。

## 2　从手机观测恢复共同地标

[`prepare`](../fusion/pipeline.py#L25) 对一段连续 16:9 横屏视频默认每 6 帧取一帧，记录原视频帧号和时间戳。[`infer`](../fusion/pipeline.py#L106) 调用 [Map2 CPU 适配](../map2/port/cpu_infer.py#L14)，用 PyTorch SDPA 处理流式注意力。推理分辨率为 512 × 288。配准使用每帧的 `poses_c2w`、`intrinsics`、`depth`、`depth_conf` 和 `raw_indices`。只有彩色点云时缺少像素与相机的对应关系。

手工选取同一个固定细节，例如门框与地面的交点。在 `alignment.json` 中，`lidar_xyz` 是雷达图上的米制坐标，`views` 存抽样照片编号（从 1 起）和归一化图像坐标 $(u,v)$。[`Clip.landmark`](../fusion/alignment/align.py#L100) 提供两种算法。

- **深度反投影**。设预测图宽高为 $W,H$，相机内参为 $K$，相机到视觉世界的旋转和相机中心为 $R_c,C$。以 5 × 5 邻域有效正深度中位数 $z$ 计算 $X=C+zR_c K^{-1}[Wu,Hv,1]^\top$。多次观测取三维坐标各分量中位数。这里用相机 Z 轴深度，射线不做单位化。
- **多视角三角化**。将各条射线单位化为 $d_i$，令 $M_i=I-d_i d_i^\top$，解 $(\sum_i M_i)X=\sum_i M_i C_i$。只在原地转动可能缺乏视差，需移动机位再拍。

## 3　用 Sim(3) 恢复尺度并检查可用区间

对于视觉地标 $X_i$ 和米制雷达地标 $Y_i$，[`solve`](../fusion/alignment/align.py#L38) 用加权中心化和 SVD 求正尺度 $s$、旋转 $R$ 和平移 $t$，最小化 $\sum_i w_i\lVert sRX_i+t-Y_i\rVert^2$，约束 $\det R=1$。相机中心变为 $sRC+t$，朝向变为 $RR_c$，深度变为 $sz$。**只缩放位置和深度**，旋转矩阵始终保持正交。

[三点 RANSAC](../fusion/alignment/align.py#L57) 只用 `fit` 地标，最多尝试 1,000 组，默认 12 cm 内计为内点，要求至少 3 点且超过拟合点的一半。共线点会使旋转退化。可选的[表面微调](../fusion/alignment/align.py#L229)默认关闭，开启时跳过核验帧及核验视觉点周围 0.5 m 的样本。

当实际仅能标一排立边的落地点时，可明确选择[水平地面约束](../fusion/alignment/README.md)。通过视觉估计地面法向、用已知雷达地面高度约束倾斜和高度后，地标决定平面内的尺度、偏航与平移。此时地标误差只衡量落地点。

先检查 `quality.json` 中的独立 `check` 点。至少留一个，任一点误差超过默认 12 cm 则整段不通过。再看 `frames.csv`，只有在内点的观测时段内且满足以下两项的帧才进入着色和标注。

1. 每隔 6 像素采样，保留正深度、置信度至少 3.5、距离小于 8 m、视线与法线绝对余弦大于 0.2、法线竖直分量绝对值小于 0.75 的样本，至少 60 个。
2. 至少 55% 的样本在 10 cm 内能找到雷达近邻。主要靠地面重合无法证明墙体和家具对齐。

## 4　给雷达点附加颜色与名称

[`paint`](../fusion/sitefusion/paint.py#L44) 将 7.5 m 范围内的雷达点投到合格帧上。[可见性检查](../fusion/sitefusion/paint.py#L12)要求投影深度与预测深度相差至多 6 cm，3 × 3 邻域深度跨度小于 12 cm，且不比邻域最近回波深超过 8 cm。第一遍选深度差最小的颜色，第二遍要求帧号相差至少 2 的另一张图逐通道色差均不超过 36。`photo_points.ply` 保留原雷达 XYZ，`photo_source.npz` 保存雷达行号、像素和见证帧。

[全图合并](../fusion/sitefusion/merge.py)以雷达原始行号为索引。先核对各段的 `map_id`、XYZ 和行序，同一点有多个来源时保留光轴深度差最小的一个，平局按清单先后排序。所有点都进入 `fused.ply`。`has_rgb=0` 只说明没有通过多视角复核的颜色。`clip_id` 按 `fusion.json` 从 1 编号，`image_id` 与 `witness_frame` 从该片段第 1 张配准照片起算。

[`geometry.fit`](../fusion/sitefusion/geometry.py#L42) 在人工反投影结果中位数周围 20 cm 搜索雷达点。多视角时，按重投影像素误差中位数和三维偏差中位数分别除以 4 px、0.06 m 后的平方和选最优点。[复核](../fusion/sitefusion/geometry.py#L165)要求至少两帧独立人工选点或修正，并清完待定建议。直接接受自动投影或模型候选不能增加独立观测。[导出](../fusion/sitefusion/poi.py#L28)的 `poi.json` 保存已复核的表面参考点。

## 5　由站位生成候选路线

[`grid_from_points`](../fusion/edge_plan.py#L15) 在单层平面上划分 5 cm 网格。每格需至少 3 个离地 ±3 cm 内的点，且不能出现高于 3 cm、低于或等于 1.9 m 的点。未知格也阻挡。按名称检索到唯一地标后，从同一 `map_id` 的 `stands.json` 读取独立站位。[四邻域 A*](../fusion/planner.py#L21) 排除净空小于假设半径的格子，优先最短路径，同长度优先提高全程最小净空。

[局部回放](../fusion/edge_replay.py#L63)只处理候选路线，用[录制的相机位姿](../fusion/prepare_replay.py#L15)近似机体位姿。下一帧按录制顺序到来，预测不改变机器人状态。无路时跳过模型。

## 怎样核验实现

[端到端测试](../fusion/tests/test_pipeline.py#L95)用已知几何的墙面替代模型推理和传感器采集，检验帧号、尺度、地标与路线。安装 uv、FFmpeg 和 ffprobe 后，从仓库根目录执行。

```bash
cd fusion
bash run.sh setup
bash run.sh -m unittest discover -s tests -p test_pipeline.py -v
bash run.sh -m unittest discover -s tests -p test_fieldkit.py -v
```

[公开单站样例](../examples/METHOD.md)另用地面约束处理近共线的隔断地标。[移动底图实测](../fusion/results/README.md)中，短片 02 走上述通用单段配准，长片组 03 另做了场地专用分段优化。后者的[多片求解器](../fusion/multiclip/solve.py)利用跨帧约束做逐帧修正，另用[留出帧评估](../fusion/multiclip/evaluate.py)计算表面距离。用[应用与复测](../fusion/multiclip/apply.py)重新检查原内点和核验点，只有通过复测的段才能更新颜色。一次 Sim(3) 无法消除片内逐渐累积的漂移。核验点误差、表面近邻距离和机器人定位误差需要分开评估。
