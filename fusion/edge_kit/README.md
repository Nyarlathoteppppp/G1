# LingBot-Navi 局部规划器 · 离线回放

仓库中的 `edge_kit/` 仅提供测试模板。先按现场手册第 6 节用 `bundle_edge.py` 生成独立包。生成的包包含场地实景、估计位姿、测试路线和模型权重，限内部测试。脚本只读取本地文件，不连接机器人或发送画面。可在独立电脑或合适机载环境复测。仅检查已有环境，不安装软件。

## 怎么测试

在生成的测试包根目录执行。用 `export PYTHON_BIN=/绝对路径/python` 选择已有环境。先看系统、L4T、PyTorch 和可用显存。

```bash
bash benchmark.sh check
```

已配好 CUDA 环境的 Jetson 执行以下命令。程序顺序运行基准和缓存两个独立进程，均使用同一份回放清单。每次新建结果目录。没有 CUDA 时会在推理前结束。

```bash
bash benchmark.sh cuda
```

在 Mac 上复测用 `bash benchmark.sh cpu`。Mac 分支在通过官方权重和预处理核验后将视觉层转换为 FP32。CUDA 分支保留发布权重的 BF16 视觉塔与 FP32 局部头。两者应分开计时。首次导入和编译算子可能偏慢。

Mac 参考依赖为 Python 3.12、PyTorch 2.8.0、torchvision 0.23.0、transformers 5.9.0、qwen-vl-utils 0.0.14、safetensors 0.8.0、NumPy 2.3.5、Pillow 10.4.0、SciPy 1.18.1。Jetson 需按其 [JetPack 版本选配 PyTorch](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html)。未包含 Python 环境。官方核验还会检查图像处理器及代码版本，不能只看 CUDA 是否可用。

## 怎么读结果

- `platform.json` 记录软件与 CUDA 信息。`baseline/summary.json` 和 `cached/summary.json` 给出每条路线的首步、P50、P95、动作数、图像历史长度、进程峰值 RSS。CUDA 结果另有 PyTorch 的峰值分配与保留量。Linux 在加载前和每步后采样系统可用内存。统一内存下不要把 RSS、分配量和保留量相加。
- `audit.json` 检查同帧输出差异。包含对应模拟场景时，还统计进入模拟矩形外扩区的预测点和无路时的跳过记录。报告描述离散点。未检测两点之间的扫掠体、脚步、摆臂、转向或制动。
- `study/replay.json` 记录了姿态代理假设。每帧图像与位姿来自同一段手持手机历史，下一帧与本步动作无关。录制间隔见清单 interval_s，回放按计算速度连续运行。P95 超过帧间隔时，此配置跟不上这段素材的逐帧输入。通过也只说明这部分推理的吞吐可用。没有测 ROS、实时定位、在线雷达与图像联动或机器人响应。

## 来源

[官方代码](https://github.com/Robbyant/lingbot-navi/tree/303673236642d44c9786ad8b924b6d9b9fe56c69)的局部接口和视觉编码器子集放在 `source`，保留 NOTICE 和许可证。模型来自 [Robbyant 的 ModelScope 发布](https://www.modelscope.cn/models/Robbyant/lingbot-navi)。仅保留原 `model.visual.*` 张量，重排 safetensors 头和偏移，未改视觉张量、配置、规划头或源码。缓存逻辑由本实验在运行时单独安装。
