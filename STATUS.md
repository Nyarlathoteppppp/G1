# STATUS · 当前状态

更新：2026-12-23（会话 3）

## 一句话

实时系统的各部分都已实现并在仿真里闭环：雷达惯性里程计、彩色融合、局部/全局地图、回环与重定位、规划避障、安全门、G1 适配层（Shadow）、在线标定、三维可视化、LingBot 局部与全局模型接入、多进程运行时。里程计已在真实 G1 录包（公开数据，18 分钟走廊）上验证。**没有任何真机实验。**

## 阶段进度

| 阶段 | 状态 | 产物 |
| --- | --- | --- |
| 1 现有系统审查与性能基线 | 完成 | `SYSTEM_AUDIT.md`、`docs/realtime/notes/audit-*.md` |
| 2 传感器接口与数据回放 | 完成 | `realtime/sensors/`、`runtime/recorder.py`（录制与回放）；缺真实相机驱动 |
| 3 在线里程计与增量建图 | 完成 | `_core.Lio`、`mapping/backend.py`；退化环境整改见日志 34 |
| 4 RGB 与雷达实时融合 | 完成 | `_core.ColorMap`、`calibration/`；在线标定尚未接入运行时 |
| 5 实时三维可视化 | 完成 | `realtime/visualization/` |
| 6 LingBot 异步接入 | 模块完成 | `vision/`、`semantic_memory/`；尚未接入主循环，缺延迟对照实验 |
| 7 规划与局部避障 | 完成 | `_core.LocalMap`、`navigation/` |
| 8 G1 接口适配 | 完成（仿真机器人） | `realtime/g1_adapter/`；真机待实机核实 |
| 9 仿真与闭环 | 大部分 | `realtime/simulation/`、`benchmarks/closed_loop_batch.py`；缺故障注入矩阵、无先验找目标 |
| 10 部署准备与总结 | 未开始 | 缺 ARCHITECTURE、BENCHMARKS、部署手册、硬件选型、实机清单 |

## 可信结论（数字与来源见 `research-log.md`）

- 真实数据，里程计：GrandTour 六段 ATE 1.1–9.1 cm（49–219 m）；真实 G1 长走廊约 480 m 闭合误差 1.34 m（0.28%）；四个 G1 录包 1.5 万帧无误报。
- 真实数据：全局重定位 42 次查询接受 26 次，误接受 0；在线标定与官方外参相差约 0.1°、1 cm。
- 仿真闭环：crossing 23/23，新起点 22/24（另两次是行人撞上静止机器人）；office 12/12；ledge 8/8。
- 仿真墙钟：雷达帧末到指令的观测年龄 P50/P95/P99 为 99/157/159 ms（本机 4 核 x86）。
- LingBot-Navi 局部规划器主要照抄给定路线：路线被堵时 56% 仍撞过去，只能作低权重参考。
- 负结果：按运动加权或挑选关键帧，对颜色质量没有可测收益；植被环境的单次 ATE 不可信。

## 已知缺陷

- 真实 G1 腿部里程计 10 s 窗口比例误差 −26%～+8%，没有几何结构的地方漂移大。
- 多人同行又没有其它结构时，位置无法纠正，只能停下并如实上报。
- 大场景高度漂移；走廊闭合误差 1.34 m 要靠回环修正。
- G1 原厂头部相机俯角 47.6°，只能给约 11% 的雷达点着色，必须加装前视相机。
- 仿真的雷达/IMU 噪声偏理想。所有耗时都在 x86 上测得，Orin NX 待实机核实。

## 开发环境

- 云容器：4 核 Intel Xeon 2.3 GHz，15 GiB 内存，无 GPU、无 ROS2、无 G1。
- venv `/home/user/venvs/{rt,g1_adapter,lingbot_local,semantic_memory}`；构建目录 `/home/user/build/g1rt`；公开数据 `/home/user/data/{grandtour,hr2kilo}`；官方仓库 `/home/user/robbyant`、`/home/user/ref/unitreerobotics`。容器回收后需重建。
