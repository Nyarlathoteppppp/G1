# 用真实办公室点云复算一次配准

本例在一份单站静态雷达图上对齐一段横屏手机视频。用 [example.py](../fusion/example.py) 运行完整计算，[floor.py](../fusion/alignment/floor.py) 提供地面估计、立边提取和相似变换。程序只读取数值和人工选点。

## 运行与检查

在仓库根目录运行。首次需要 uv 联网准备依赖，后续均可离线执行。

```bash
cd fusion
bash run.sh setup
bash run.sh example
cat field/example/transform.json
cat field/example/residuals.csv
```

| 数值输出 | 如何使用 |
| --- | --- |
| `transform.json` | `matrix_4x4` 将样例的视觉坐标变到静态雷达米制坐标。上方的 3×3 块包含尺度，不能直接当纯旋转矩阵。`stats` 分别记录拟合与核验误差 |
| `residuals.csv` | 每个地标的用途、雷达立边支撑数、两侧 XYZ 和偏差。取 `role=check` 的 `error_cm` 计算均方根 |
| `clouds.npz` | `lidar_xyz_m`、`visual_xyz_m`、`visual_rgb`、`camera_centres_m`、`camera_forward`。两套点的数量和顺序各自独立，RGB 与视觉点逐行对应 |
| `visual_in_lidar.ply` | 已转换到雷达坐标系的 145,000 个视觉点及 RGB。若要给雷达回波本身着色，需要单段配准后的照片、深度与位姿，见 [paint.py](../fusion/sitefusion/paint.py) |

从输出矩阵独立核对全部视觉点和留出误差，在 `fusion/` 下执行下面的 Python 代码。

```python
from pathlib import Path
import csv
import json
import numpy as np

out = Path("field/example")
report = json.loads((out / "transform.json").read_text())
T = np.array(report["matrix_4x4"])
with np.load("../examples/office.npz") as raw, np.load(out / "clouds.npz") as result:
    xyz = raw["visual_xyz"] @ T[:3, :3].T + T[:3, 3]
    np.testing.assert_allclose(xyz, result["visual_xyz_m"], atol=1e-12)
with (out / "residuals.csv").open(encoding="utf-8") as f:
    check = [float(row["error_cm"]) for row in csv.DictReader(f) if row["role"] == "check"]
print(np.sqrt(np.mean(np.square(check))))  # 约 8.54 cm
```

## 输入数据怎样生成

[office.npz](office.npz) 直接由静态采集文件和视频深度预测生成。复用此前已经公开的抽样范围和点序，包含以下四个数组。原始采集与模型权重留在本地。

| 数组 | 形状 | 来源与单位 |
| --- | --- | --- |
| `lidar_xyz_mm` | 339454 × 3 | [pack.py](../pack.py) 导出的静态 XYZI 每 12 行保留一行，前三列为 int16 毫米，计算时除以 1000 |
| `visual_xyz` | 145000 × 3 | [reconstruct 和 sample_cloud](../map2/show_map.py) 每帧横纵步长 2 反投影，在置信度不低于中位数的点中按随机种子 1 抽样，再旋转、居中。尺度待求 |
| `visual_rgb` | 145000 × 3 | 与上述视觉点同序的 RGB 字节 |
| `cameras` | 68 × 4 × 3 | 每帧的相机中心、前向、右向和上向。方向只旋转，不平移或缩放 |

[landmarks.json](landmarks.json) 给出地面种子与人工标出的立边点对，使用对应数组从 0 起的行号。它们只适用于这次固定抽样。用自己的静态扫描和已完整推理的手机片段准备相同格式时，从仓库根目录执行下列命令，将文件换成自有采集路径。`job/` 内应有 `frames.csv`、`frames/` 和 `map2/` 预测。更换数据后请重新指定地标。日常移动建图场景优先按[现场手册](../fusion/docs/现场手册.md)处理。

```bash
uv run --python 3.12 --with-requirements fusion/requirements.txt python -m examples.make_sample \
  cloud.dat fusion/field/job --out fusion/field/site.npz
```

[样本生成源代码](make_sample.py)与[复算测试](../fusion/tests/test_example.py)均可单独检查。用 `bash run.sh example --clouds field/site.npz --landmarks field/site-marks.json --out field/site-check` 在 `fusion/` 下计算其他同格式场地。

## 地面约束和留出核验

这次单站雷达在隔断一侧采到较多回波，另一侧书柜没有足够支撑。能稳定对应的隔断立边几乎位于同一直线上，单凭这排点不能确定绕该直线的三维旋转。如果只有新场地的地标而没有可靠地面，应优先补拍另一侧、不同高度的固定角点，使用[通用配准工具](../fusion/alignment/README.md)。

1. **标明公开点的行号。** 从之前人工在视频上标注的隔断脚和雷达立边出发，将视觉标注还原到展示坐标，在公开抽样里选择邻近的视觉点和雷达立边种子。配置中只保留这些点的零基行号。它们是给定对应关系，不涉及自动识别。重新抽样、重排点序或更换场地后需要重选。
2. **分别估计地面。** 视觉图中取 4 个走道地面种子附近 0.04 展示单位内的点，雷达取 5 个地面种子附近 0.25 米内的点。各自合并去重得 4,066 与 3,842 个样本。对每组协方差求最小特征值对应的法向，朝上定向，分别旋转到水平坐标并将地面中心移到原点。两边地面种子无需配对。
3. **估计立边脚。** 保留各雷达种子水平半径 8 cm 内、静态图 Z 为 0.10–1.50 m 的回波。取 XY 中位数，沿竖直方向与估计地面相交。这里的落脚点是从回波推算的几何参考，未用卷尺测量。视觉侧直接取给定的抽样点，保留其高度误差。
4. **拟合。** 只用下表前三个黑边。把两组水平面中的 XY 写成复数 `a` 和 `b`，最小二乘求 `b ≈ c·a + t`。对 a、b 分别去均值后，c 取两者共轭内积除以 a 的模平方和。c 的模为统一尺度，辐角是绕竖轴的旋转角。再还原到静态雷达坐标系，对彩色点和相机中心应用同一变换。方向只旋转。尺度约为 **6.0434 米/展示单位**，只适用于此片段。
5. **核验。** 保留三个未用于求解上述水平变换的立边。比较视觉点和估计雷达脚点的三维欧氏距离。测试还故意替换一个核验对应点，确认拟合轨迹和全体彩色点不随之变化。

| 立边 | 用途 | 立边回波数 | 三维残差 |
| --- | --- | ---: | ---: |
| 隔断 1 黑边 | 拟合 | 538 | 1.58 cm |
| 隔断 2 黑边 | 拟合 | 61 | 1.26 cm |
| 隔断 3 黑边 | 拟合 | 9 | 2.02 cm |
| 隔断 1 白框 | 核验 | 714 | 2.28 cm |
| 隔断 2 白框 | 核验 | 300 | 1.86 cm |
| 隔断 4 黑边 | 核验 | 6 | 14.49 cm |

拟合 3 点三维 RMSE 为 **1.65 cm**，核验 3 点三维 RMSE 为 **8.54 cm**，按未取整残差计算。最远黑边已超出前三个黑边覆盖范围，该处只有 6 个立边回波。近处重合不能保证远处重合。

这些点来自同排立边、共用地面估计和同一组历史标注。核验只反映这次公开抽样在这些近地面位置上的一致性。重建漂移、取样、选点和地面估计均可能影响数值。没有独立测量真值，不能据此推断整间办公室的绝对精度、机器人的定位误差或路径可通行性。
