# realtime · G1 实时建图与导航

机器人边走边建彩色三维地图，在没有先验地图的环境里导航。原理与取舍见 [ARCHITECTURE.md](../ARCHITECTURE.md)，数字见 [BENCHMARKS.md](../BENCHMARKS.md)。

**现状**：在仿真、公开真实数据和本机 CPU 上验证过，没有上过真机。真机接口默认只读加 Shadow Mode，只检查指令、不下发。

## 快速开始（仿真，不需要机器人）

需要 Linux、git、[uv](https://docs.astral.sh/uv/)、CMake、make、C++17 编译器、Eigen 3.3+、OpenMP（Ubuntu：`apt install git cmake make g++ libeigen3-dev`）。

```bash
bash realtime/run.sh setup         # Python 3.12 环境，装在 realtime/.venv
bash realtime/run.sh build         # C++ 核心
bash realtime/run.sh sim-assets    # 官方公开的 G1 模型与行走策略，仅仿真用
bash realtime/run.sh sim office    # 打开 http://127.0.0.1:8765 看三维地图
```

`sim` 会启动模拟机器人、控制、建图三个进程，机器人自己走到隔壁房间。场景：`office`（窄门）、`crossing`（行人横穿）、`ledge`（落差）、`corridor`（空白长走廊）。

加 `--no-mission` 后由命令行给目标：

```bash
bash realtime/run.sh sim office --no-mission &
bash realtime/run.sh status  --prefix sim_
bash realtime/run.sh arm     --prefix sim_          # 打开安全门；仿真通道与真机通道互相隔离
bash realtime/run.sh goto 3.0 1.5 --prefix sim_     # 地图坐标，米
bash realtime/run.sh explore --prefix sim_          # 没有目标，自主探索
bash realtime/run.sh find extinguisher --prefix sim_    # 按名字找东西，启动时要加 --detector，见下
bash realtime/run.sh forbid "glass wall" 2.0 -1.5 2.0 1.5 --prefix sim_   # 不许越过的线；三个以上的点是一片区域
bash realtime/run.sh allow "glass wall" --prefix sim_                     # 取消
bash realtime/run.sh save maps/office --prefix sim_
```

在网页上点一下地面，就能取得那里的地图坐标。玻璃墙的对照实验：`run.sh bench closed_loop_batch glass --runs 4`，加上 `--forbid` 再跑一次。

按名字找东西需要一个检测器进程。仿真里可以用 `--detector color`（按颜色识别仿真物体，不需要权重），真实图像用 OWLv2：`--detector <权重目录> --detector-python <装有 PyTorch 与 Transformers 的解释器>`。`sim office --detector color --find extinguisher` 会直接执行整个找物任务。

LingBot 局部规划器用 `--path-model <图文件目录>` 接入，仿真里可以用不需要权重的 `--path-model route`。它建议的路径默认只显示、不影响行走，`--follow-model` 才作为低权重参考。两种模型都能放到另一台 GPU 机上，写 `tcp://<地址>:<端口>`，见 [deployment.md](../docs/realtime/deployment.md) 第 8 节。

故障注入：`--inject stop:mapping:12:9` 让建图进程在第 12 秒卡死 9 秒，`--inject kill:control:15` 杀掉控制进程。全部故障逐项核对用 `run.sh bench fault_matrix --log faults.jsonl`（锁步仿真，可续跑）。

## 录制与回放

```bash
bash realtime/run.sh run --viewer --record logs/walk1          # 真机传感器由适配进程提供
bash realtime/run.sh info logs/walk1                           # 频率、间断、延迟
bash realtime/run.sh run --replay logs/walk1 --viewer          # 同样的代码重新处理
bash realtime/run.sh run --map maps/office --save maps/office --viewer   # 接着旧地图用；认出后自动合并，之前也能工作
```

公开数据集（下载方法见 [datasets.md](../docs/realtime/datasets.md)）：`run.sh bench lio_grandtour`、`lio_bag`、`long_run`、`fusion_ablation` 等，`run.sh bench` 列出全部。

## 接真机

先读 [deployment.md](../docs/realtime/deployment.md) 和 [g1-adapter.md](../docs/realtime/g1-adapter.md)。适配进程有自己的 Python 环境（CycloneDDS 必须是 0.10.x）：

```bash
export G1_DDS_PYTHON=~/venvs/g1_adapter/bin/python
bash realtime/run.sh probe --iface eth0 --seconds 30 --out probe.md     # 只读，第一次上电先跑它
bash realtime/run.sh adapter --iface eth0                               # Shadow Mode
bash realtime/run.sh camera front.toml --create                         # 读出 RealSense 的内参，写出相机描述文件
bash realtime/run.sh run --viewer --camera front.toml                   # 有相机文件时自动启动相机进程
```

运行中会自动检查相机有没有被碰歪，默认只报警（`--camera-monitor watch|adopt|off`，见 [calibration.md](../docs/realtime/calibration.md) 第 5.4 节）。相机描述文件的格式见 `sensors/camera_file.py`；普通 USB 相机把 `[source]` 的 `driver` 写成 `v4l2`。没有相机也能定位、避障，只是地图没有颜色，而且看不到脚前约 0.8 m 以内的矮物；原厂 D435i 的深度可以补上，见 [deployment.md](../docs/realtime/deployment.md) 第 4 节，仿真里加 `--depth`。

## 目录

| 目录 | 内容 |
| --- | --- |
| `cpp/` | C++ 核心：里程计 `lio.cpp`、局部地图 `local_map.cpp`、彩色地图 `color_map.cpp`、子图配准与位姿图 `pose_graph.cpp`、规划 `planner.cpp`、仿真光线投射 |
| `runtime/` | 进程、共享内存通道、消息、录制、主程序；`camera_monitor.py` 相机外参监测；`stored.py` 旧地图识别与合并，`map_files.py` 地图目录的格式，`search.py` 找物任务；`core.py` 是同一套逻辑的单进程同步版，供测试和回放 |
| `localization/`、`mapping/` | 腿部里程计；关键帧、回环、重定位、反证、全局可通行图；`near_field.py` 深度相机与雷达地面的在线对齐 |
| `navigation/`、`safety/` | 全局与局部规划、过期预测重锚定；安全门 |
| `calibration/`、`synchronization/` | 相机外参与时间在线标定、关节运动学；时钟换算 |
| `g1_adapter/` | 唯一接触机器人的代码：DDS 收发、运动许可、只读探测、模拟机器人 |
| `vision/`、`semantic_memory/` | LingBot-Navi 局部规划器与全局模型、开放词表检测器，`worker.py` 同机子进程、`remote.py` 另一台机器；空间记忆、物体地图、相机覆盖、目标定位 |
| `visualization/` | 浏览器三维界面，见 [visualization.md](../docs/realtime/visualization.md) |
| `simulation/` | MuJoCo G1、雷达与相机模型、行人、故障、会断开的无线链路 |
| `benchmarks/`、`tests/` | 基准与单元测试 |
| `config/g1.py` | G1 的几何参数与默认配置，**改参数从这里开始** |

## 在自己的程序里使用

```python
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.sensors.types import LidarScan

core = RealtimeCore(g1.core_config())
core.on_imu(rows)                       # (N, 7)：时间、角速度 rad/s、比力 m/s²，MID-360 IMU 系
core.on_scan(LidarScan(t0, t_end, xyz, rel_time))      # rel_time：每个点相对 t0 的秒数
core.offer_image(0, camera_model, bgr, t)              # 可选
core.background(now)                    # 每 0.2 s 一次：回环、全局规划
core.nav.go_to([3.0, 1.5])              # 或 core.map.look_with(detector) 之后 core.map.find("fire extinguisher", now)
core.plan(now); out = core.guard(now)   # 局部规划、安全门；out.command = vx, vy, wz
points = core.color.extract()           # xyz、颜色、观测次数
```

## 测试

```bash
bash realtime/run.sh test                              # 全部；缺少可选环境的测试会跳过
bash realtime/run.sh test -k "safety or people"
```

- 有几组测试需要另外的东西，没有就跳过，用环境变量指给它们：`G1_DDS_PYTHON`，装了 CycloneDDS 的 Python（适配层，见 [g1-adapter.md](../docs/realtime/g1-adapter.md) 第 2 节）；`LINGBOT_NAVI_SOURCE` 与 `LINGBOT_NAVI_WEIGHTS`，LingBot-Navi 的源码目录与权重；`G1_DESCRIPTION`，宇树公开的 `unitree_ros/robots/g1_description` 目录（关节运动学对照）。
- 改动规划、地图或安全层后，还要跑多个种子的闭环：`run.sh bench closed_loop_batch office --runs 12`。单个种子通过不算通过。
- 改动与行人有关的规则，先用平面试验台比较：`run.sh bench encounters crossing|crowd|passage|conflict|returns --runs 24`。它用真实的规划器和安全门，跟踪器和机器人响应是模仿的，约比全身仿真快 15 倍。最后仍要跑 `closed_loop_batch crossing`。
