# 横屏手机视频实验 · LingBot-Map 2.0

[CPU 推理源码](port/cpu_infer.py) · [深度反投影与点云导出](show_map.py) · [缓存核验](port/verify_cache.py) · [与雷达对齐的方法](../docs/method.md)

## 结果和限制

输入为一段约 13.43 秒的 1920×1080 横屏视频，共 403 帧，每 6 帧选 1 帧。两种方法使用相同的 68 张图，推理分辨率和输出定义不同。

| 项目 | COLMAP 稀疏重建 | LingBot-Map 2.0 Base Streaming |
| --- | ---: | ---: |
| 结果 | 56 帧完成注册 | 68 帧得到预测 |
| 三维点 | 8,621 个多视图稀疏点 | 2,506,752 个按像素反投影的样本 |
| 坐标尺度 | 未标定 | 未标定 |

Map 在 Apple M1 Pro 16 GB 上采用本项目适配的 CPU FP32 推理，6 个 PyTorch 线程，512×288 输入。一次运行耗时 458.61 秒，进程峰值常驻内存 8,168,407,040 字节（约 7.61 GiB）。这只说明该短片可以离线处理，未测实时部署。使用官方基础权重，不含 GCR，未与官方 GPU 实现逐点比较。

每帧按横纵步长 2 采样，重复观察同一表面也会保留多个点。抽样程序从置信度不低于全局中位数的样本中取 145,000 点，并旋转、平移到展示坐标系。原始预测坐标见 [trajectory.csv](results/trajectory.csv)，模型参数和权重摘要见[脱敏运行清单](results/manifest.json)。

## 可复核的几何检查

- [跨帧重投影](results/reprojection.csv) 使用 COLMAP 两视图匹配内点、Map 预测深度及相机位姿。先求每对图像的中位数，再对有匹配的图像对取中位数。间隔 1、4、8 帧分别为 0.81、1.34、1.53 像素，覆盖 67/67、53/64、44/60 对。像素以 512×288 计算。
- [黑箱贴纸](results/box_check.csv) 人工标记通道中设备箱顶部白贴纸，在第 1、25、31、37 帧使用 5×5 邻域的深度中位数。12 个有向跨帧误差的中位数为 2.71 像素，最大 13.68 像素。每行是目标帧，err_from 列指定来源帧。复算时去掉自投影。这个实验使用人工对应点，未验证自动识别。
- [全局轨迹差异](results/check.csv) 以首 53 帧的相机中心拟合相似变换。两组中心距离的中位数占 COLMAP 拟合段最大跨度的 13.68%，末尾可比较的 3 帧升至 65.05%。没有外部真值，不能据此判断哪条轨迹更准，也不能用局部像素误差推算米制定位精度。

## 使用自己的横屏短片

在仓库根目录进入 map2，按 [CPU 适配说明](port/README.md) 准备上游代码、PYTHONPATH、权重和配置。安装 FFmpeg 和 uv。以下命令在 map2 下执行，prepare.sh 将抽取图片和时间戳，优先使用新的工作目录副本，避免与旧帧混用。

```bash
bash prepare.sh /path/to/landscape.mp4
uv run --python 3.12 port/cpu_infer.py \
  --checkpoint Map2/weights/model_weights.pt --config Map2/weights/config.json \
  --images frames --output Map2/cpu_result \
  --width 512 --height 288 --keyframe-interval 5 --max-frames 40
uv run --python 3.12 --with numpy --with pillow python show_map.py --geometry-only
```

这些参数针对本次短片。几何模式输出 `Map2/cpu_result/scene.ply` 和 `trajectory.csv`。省略 `--geometry-only` 可另生成一个本地查看器。若输入来自 `fusion/pipeline.py`，用 `python show_map.py ../fusion/field/job/map2 --source ../fusion/field/job --geometry-only` 指定预测与源帧目录。生成文件包含场地信息。

### 可选对照

在 map2 下使用同一批图片。以下评估脚本中的分段、分辨率和帧数按本次实验设置，换片后应修改。check_box.py 的四个人工像素坐标只适用于原视频。

```bash
uv run --python 3.12 --with pycolmap==4.2.1 python ../phone_sfm.py
uv run --python 3.12 --with numpy python compare.py
uv run --python 3.12 --with numpy python verify_projection.py
uv run --python 3.12 --with numpy python check_box.py
```

公开材料包含抽样场景、汇总与逐帧数值、适配及后处理代码。原始影像、预测深度文件和权重未上传。这里保留初次重建的相对尺度。后续分别做了[公开静态样例的局部配准](../examples/METHOD.md)和[移动雷达底图与手机片段的融合实验](../fusion/results/README.md)。两次核验的参照物和覆盖范围不同，都未测机器人重定位精度。
