# LingBot-Map 2.0 的 Mac CPU 离线推理实验

这里仅提供实验适配程序和缓存测试。上游代码请从 [Robbyant/lingbot-map-v2](https://github.com/Robbyant/lingbot-map-v2/tree/27cf2bde062058c0dda854016b9b57322b8237d8) 获取，使用前查看其 CC BY-NC 4.0 与第三方组件条款。上游公开的是不含 GCR 的 Base Streaming 模型。

## 准备

以下命令在本仓库的 `map2` 目录运行，需要 Git、uv 和 curl。把按时间排序的横屏 16:9 图像放入 `frames/`，至少 8 张。以下参数用于本次 68 帧实验。

```bash
git clone https://github.com/Robbyant/lingbot-map-v2.git ../upstream-lingbot-map-v2
git -C ../upstream-lingbot-map-v2 checkout 27cf2bde062058c0dda854016b9b57322b8237d8
export PYTHONPATH="$PWD/../upstream-lingbot-map-v2"
uv run --python 3.12 port/verify_cache.py
uv run --python 3.12 port/cpu_infer.py --help
```

从 [ModelScope 模型库](https://www.modelscope.cn/models/Robbyant/lingbot-map-v2) 取得模型和配置。下载地址指向当前版本，本次实验权重的 SHA256 见下方。若版本变化，需找回匹配的配置和权重才能复现。

```bash
mkdir -p Map2/weights
for name in config.json model_weights.pt; do
  curl -fsSL "https://www.modelscope.cn/models/Robbyant/lingbot-map-v2/resolve/master/$name" -o "Map2/weights/$name"
done
echo 'd3ae62a09d3caaeb0947c4372f6fb23a4c0e85304867fa9702948ba030310e27  Map2/weights/model_weights.pt' | shasum -a 256 -c -
```

## 推理

在同一个终端运行。输出目录需使用新路径。保留全部图像预测，前 8 帧联合处理，关键帧间隔和缓存容量可与输入帧数不同。

```bash
/usr/bin/time -l uv run --python 3.12 port/cpu_infer.py \
  --checkpoint Map2/weights/model_weights.pt --config Map2/weights/config.json \
  --images frames --output Map2/cpu_result \
  --width 512 --height 288 --keyframe-interval 5 --max-frames 40
```

适配程序在当前 Python 进程中替换上游的流式缓存与设备初始化，用 PyTorch SDPA、FP32 和 6 个 CPU 线程处理，深度头逐帧解码。不会修改上游文件。输出目录中的 NPZ 包含相机位姿、内参、预测深度、置信度、位姿编码和帧索引。坐标为相对尺度，manifest 可能记录本机路径。

缓存测试对照显式可见 token 集，覆盖初始前缀、滑窗淘汰与回滚共 36 次比较。尚未对照同一输入在官方 GPU 实现下的几何输出，也未测试机器人实时推理。
