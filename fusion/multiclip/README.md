# 多段视频的逐帧位姿和尺度优化

多段视频完成初配准后，通常可以直接用 [site fuse](../fieldkit.py) 的合并结果。若局部表面还在漂移，可以运行这里的可选优化。它保持雷达图不变，只调整每帧的相机位姿与深度尺度。通过复核的片段可以再次合并。全程使用本地文件，不需要浏览器、GPU、模型权重或机器人。

适用情况是各片段已经落在同一米制坐标系中，但转弯或长距离移动后有局部漂移。若走廊重复、两段没有可靠对应、初配准跨过了整排工位，先重新选点或分段。求解器可能收敛到错误表面。

## 从命令行开始

下列命令在 `fusion/` 中执行。初次用 `bash run.sh setup` 准备依赖。[求解测试](test_multiclip.py)覆盖 5 cm 的初始偏差、跨片边界与留出评估。[应用测试](test_apply.py)用两段合成墙面、深度和相机数据验证重新核验、上色、全图合并与错配拒绝。

```bash
bash run.sh -m unittest discover -s multiclip -t . -v
```

已有 `site fuse` 输出时，直接把命令中的 `field/clips.json` 换成该输出目录里的 `clips.json`。如果各段由 [pipeline.py align](../alignment/README.md) 单独生成，手工建立下面的清单。两段各有 6 帧，使用同一份米制雷达图及相同的 `map_id`，各有唯一的 `site` 名称。将示例路径与帧号换成自己的数据，保存为 `field/clips.json`。

```json
{
  "clips": [
    {"site":"a/site.json", "alignment":"job-a/alignment.json", "exclude":[3]},
    {"site":"b/site.json", "alignment":"job-b/alignment.json", "exclude":[2]}
  ],
  "matches":[[1,12,32]]
}
```

- `site` 和 `alignment` 均相对于 `clips.json`。前者指向该段初配准档案，后者指向当时用于配准的原始地标观测。准备程序载入每段的米制深度、内参、位姿、置信度和第一段的雷达图。只处理 Z 向上、地面接近 0 米的场地。
- `exclude` 是额外留出的段内帧号，从 1 开始。程序从初配准合格帧中扣除这些帧及 `check` 地标出现的源帧，余下帧参与点面拟合。每段应给拟合留足有雷达覆盖的画面。留出帧仍可能受到时序、锚点和匹配边的间接约束。
- 段内连续帧自动相连，前一段末帧不会自动连到下一段首帧。可选 `matches` 的每一行是两个**全局**帧号和几何内点数，按片段顺序从 1 累计。示例表示第一段第 1 帧和第二段第 6 帧已有 32 个几何内点。只对帧号相差大于 7 且内点数至少为 12 的边添加弱约束。未计算对应时省略此项，各段将只通过共用雷达底图进行比较。
- 每段可选 `anchors`，每行 `[段内帧号, X, Y, Z]` 是已对齐的米制固定点，作为保持该点不动的软约束。可选 `knots` 的每行 `[段内帧号, dx米, dy米, 偏航角度, 尺度]` 提供初始修正值，按帧线性插值，两端之外延用最近值。没有初值时从零平移、零偏航和单位尺度开始。

```bash
bash run.sh -m multiclip.prepare field/clips.json --out field/problem.npz
bash run.sh -m multiclip.solve field/problem.npz --out field/refined.npz
bash run.sh -m multiclip.evaluate field/problem.npz field/refined.npz field/lidar/mobile.npy \
  --out field/registration.csv
```

将最后一个输入换成建图时使用的完整雷达图，保持坐标系不变。输出路径使用新文件。默认统计全部未参与直接几何拟合的帧，包含初配准时不可用的帧。若只比较上例中主动留出的两帧，在最后一条命令中加 `--selection field/eval.json`，文件内容如下。

```json
{"frames":[3,8],"groups":{"clip_a":[1,6],"clip_b":[7,12]}}
```

`frames` 和 `groups` 均为全局帧号，分组范围含两端。按初始点的高度 0.2–2.4 m、距离小于 8 m、置信度大于 3.5、法向竖直分量绝对值小于 0.75 选样。对同一批点比较优化前后到 3.8 cm 雷达体素质心的最近距离。结果衡量表面一致性，不能直接推导重定位精度。`views_after_p50_gt20cm` 统计优化后中位距仍超过 20 cm 的视角数。

## 重新核验并合并

先按区域查看 [evaluate](evaluate.py) 导出的 `registration.csv`，若留出帧误差变大，保留原结果并排查对应关系。确认要试用修正时，在新的目录执行 [apply](apply.py) 和 [merge](../sitefusion/merge.py)。

```bash
bash run.sh -m multiclip.apply field/clips.json field/refined.npz --out field/refined
bash run.sh site merge field/refined/clips.json --out field/new-merged
```

1. **核对来源。** 同长度的两段即使调换顺序，数组尺寸依然相同。程序核对片段顺序、站点、地图版本、源帧区间、地标观测和初始位姿，并核对各段雷达坐标及行序。旧版无 `clip_records` 的解算文件仍可用于数值评估。要生成新档案，请补齐 `alignment` 后重新运行 [prepare](prepare.py) 和 [solve](solve.py)。
2. **逐段复测。** 使用原始 `views` 在修正后的深度与相机位姿上重新反投影或三角化。原配准内点与独立核验点的最大三维误差分别不得超过原 `quality.json` 的 `fit_tol_m` 与 `check_tol_m`。任一超差或无法求交，整段仅保留供排查。不会重新选择内点或重新拟合一个全局变换。
3. **逐帧复测。** 只在初配准合格的帧和原内点观测区间内放行。以原置信度阈值重采非水平表面，按 `neighbor_m` 查询完整雷达图，样本数和命中率都要达到原 `min_samples` 与 `min_ratio`。求解时留出的帧通过复测后仍可用于着色。未参与拟合和未通过复核是两种不同的状态。
4. **检查覆盖。** `field/refined/report.json` 记录所有段，`field/refined/clips.json` 只列出存在合格帧的段。全部未通过时，`apply` 写出报告并退出，状态码为 3。合并后查看 `field/new-merged/fusion.json` 的分段贡献和 `fused.ply` 的 `has_rgb`。能复测通过的帧也需要多视角颜色一致才会给雷达点上色。

每个 `field/refined/clip-001/` 这样的目录保留新版 `site.json`、`poses.npz`、`depth.npy`、`quality.json` 和 `frames.csv`。照片、置信度、雷达图和可选的观测次数文件通过相对路径复用，移动场地数据时需保留这些依赖。原标注和审核记录留在原目录。新位姿会改变物体表面落点，请在合格片段的新档案中重新复核语义，例如 `bash run.sh workbench.py field/refined/clip-001/site.json serve --open`。

## 数据接口与求解过程

可直接导入 `multiclip.solve.refine(**problem)`。`problem.npz` 的数组与函数参数一一对应。NPZ 内部索引全部从 0 开始。

| 键 | 形状 | 内容 |
| --- | --- | --- |
| `poses_c2w` | N×4×4 | 初始相机到米制地图的刚体变换 |
| `scan` | M×3 | 训练雷达 XYZ。准备程序按 25 cm 水平网格预留部分格子 |
| `samples` | K×12 | 按帧连续排列的初始 XYZ、法向 XYZ、置信度、距离、半分辨率 u 和 v、入射余弦、帧索引 |
| `fit_frames` | N | 参与直接点面拟合的布尔掩码 |
| `temporal`、`matches` | E×2、L×3 | 时序索引对与带内点数的匹配边 |
| `seams` | S | 需要把边权降至 45% 的目标帧索引。独立片段默认不连接，故为空 |
| `anchors` | A×4 | 帧索引和保持不动的米制 XYZ |
| `initial` | N×4 | 每帧初始 dx、dy、偏航角度及尺度 |
| `clip_records` | 段数 | 准备阶段保存的片段顺序和观测记录，随求解结果保留 |

每帧以初始光心 `c` 为中心，将米制视觉点 `p` 修正为 `c + dp + exp(ls) R (p - c)`。每轮在雷达体素中搜索近邻，按平面质量、表面法向一致性及距离降权。点到面残差之外加入权重 0.04 的点到点项。边约束比较两端修正后同一中点的位置、相对旋转和对数尺度。每次迭代组装稀疏的 7N 维正规方程，使用 SciPy 求解。

| 阶段 | 体素边长 | 鲁棒尺度 | 迭代次数 | 每帧最多样本 |
| --- | ---: | ---: | ---: | ---: |
| 粗 | 8.5 cm | 18 → 10.5 cm | 14 | 80 |
| 细 | 4.8 cm | 10 → 5.2 cm | 15 | 120 |

`refined.npz` 中的 `poses_c2w` 已更新，另保留平移 `dp`、修正旋转矩阵 `R`、对数尺度 `ls` 和拟合掩码。`apply` 将初配准后的米制轴向深度乘以逐帧 `depth_scale` 一次。新 `poses.npz` 的 `applied_depth_scale` 仅用于追溯，后续直接读取新 `depth.npy` 和新相机位姿。新 `quality.json` 中的 `scale_m_per_unit` 仍表示初配准尺度，逐帧乘数范围见 `depth_scale_range`。如需再试其他初值，始终从原始 `clips.json` 开始。

## 与历史长片组 03 的关系

历史 03 先通过独立视觉匹配与图优化得到相机初值，再人工指定分支、局部初值、锚点和排除区域。这里公开后段解算器、评估算法及面向新场地的输入构建方式。前端提取图片特征、人工选择对应点和历史原始数据不包含在这组命令里。

使用本地留存的同一批 1,169 帧预处理输入、742 个直接拟合帧、1,803,856 个训练雷达点和 8 项软锚约束复测，输出的 `dp`、`R` 和 `ls` 与原解逐元素一致。用原留出帧和分区配置重新计算，生成的 CSV 与[公开的分区统计](../results/registration.csv)逐字节一致。这项验证限于同一批输入和测试环境。您自己的素材需要重新配准与选择留出点。
