# STATUS · 当前状态

更新：2026-12-23（会话 1，额度恢复后续跑）

## 一句话

因果雷达惯性里程计、彩色融合、局部/全局地图、回环重定位、规划、安全门已实现并串成同一个同步核心；在仿真中无先验地图到达隔壁房间目标。G1 适配层、在线标定、三维可视化、LingBot 真实接入、多进程运行时与正式基准尚未完成。**没有任何真机实验。**

## 阶段进度

| 阶段 | 状态 | 产物 |
| --- | --- | --- |
| 1 现有系统审查与性能基线 | 证据已齐，待汇总 | `docs/realtime/notes/audit-*.md` → `SYSTEM_AUDIT.md` |
| 2 传感器接口与数据回放 | 部分 | `realtime/sensors/`、`synchronization/`、`runtime/channels.py`、`runtime/contract.py`；缺 DDS 适配与录包回放 |
| 3 在线雷达惯性定位与增量建图 | 完成首版 | `_core.Lio`、`mapping/backend.py`；真实数据 ATE 1.2–9.3 cm |
| 4 RGB 与雷达实时融合 | 完成首版 | `_core.ColorMap`；缺在线外参/时间标定 |
| 5 实时三维可视化 | 未完成 | 仅有平面图与离线渲染 |
| 6 LingBot 异步接入 | 部分 | 过期预测重锚定 `navigation/reanchor.py`；缺真实模型封装与对照实验 |
| 7 规划与局部避障 | 完成首版 | `_core.LocalMap`、`navigation/navigator.py` |
| 8 G1 接口适配 | 未完成 | `config/g1.py`、`safety/supervisor.py`；缺 DDS 适配进程 |
| 9 仿真与闭环 | 部分 | `realtime/simulation/`；三场景可达，缺多种子统计与故障注入 |
| 10 部署准备与总结 | 未开始 | |

## 可信结论（数字见 `research-log.md`，来源均已注明）

- 真实数据（GrandTour，四足、倒装 MID-360）：里程计 ATE 1.15–2.79 cm（49–139 m），9.32 cm（219 m，主要是高度）；单帧 P50 不到 2 ms（x86 单线程）。
- 真实数据：全局重定位 42 次查询接受 26 次，全部正确，误接受 0。
- 仿真：office / ledge / crossing 均可到达且无碰撞。
- 负结果：按运动加权或挑选关键帧，对颜色质量没有可测收益。

## 已知缺陷

- 大场景高度漂移（219 m 序列）。
- G1 原厂头部相机俯角 47.6°，只能给约 11% 的雷达点着色（官方 URDF 几何计算），必须加装前视相机或改装角度。
- 仿真里程计误差远小于真实数据，说明仿真的雷达/IMU 噪声与震动偏理想。
- 所有耗时都在 x86 上测得，Orin NX 待实机核实。

## 开发环境

- 云容器：4 核 Intel Xeon 2.3 GHz（AVX-512、AMX-BF16），15 GiB 内存，无 GPU、无 ROS2、无 G1。
- venv `/home/user/venvs/rt`（Python 3.12）；构建目录 `/home/user/build/g1rt`；公开数据 `/home/user/data/grandtour`；官方仓库 `/home/user/robbyant`、`/home/user/ref/unitreerobotics`。容器回收后需重建。
