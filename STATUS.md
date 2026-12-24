# STATUS · 当前状态

更新：2026-12-24（会话 6）

## 一句话

实时系统可以端到端运行：雷达惯性里程计、彩色融合、局部/全局地图、回环与重定位、规划避障、安全门、G1 适配层（Shadow）、相机采集、三维可视化、多进程运行时、按名字找东西。仿真闭环与 DDS 整链路都能到达目标；里程计、断流恢复、长时间建图在真实 G1 公开录包上验证过。**没有任何真机实验。** 下一步是把前视深度相机接进局部地图、把在线外参监测接进运行时，并查清找物任务偶发的长时间停留。

## 阶段进度

| 阶段 | 状态 | 产物 |
| --- | --- | --- |
| 1 现有系统审查与性能基线 | 完成 | `SYSTEM_AUDIT.md`、`docs/realtime/notes/audit-*.md` |
| 2 传感器接口与数据回放 | 完成 | `realtime/sensors/`、`runtime/recorder.py`、`runtime/camera.py`；相机驱动没接过真实相机 |
| 3 在线里程计与增量建图 | 完成 | `_core.Lio`、`mapping/backend.py`；断流 ≤ 2 s 自动恢复 |
| 4 RGB 与雷达实时融合 | 完成 | `_core.ColorMap`、`calibration/`；在线标定监测尚未接入运行时 |
| 5 实时三维可视化 | 完成 | `realtime/visualization/` |
| 6 LingBot 异步接入 | 大部分 | `vision/`、`semantic_memory/`、`benchmarks/model_delay.py`；局部规划器只作参考接入；全局模型只做过离线问答 |
| 7 规划与局部避障 | 完成 | `_core.LocalMap`、`navigation/` |
| 8 G1 接口适配 | 完成（仿真机器人） | `realtime/g1_adapter/`；真机待实机核实 |
| 9 仿真与闭环 | 大部分 | `realtime/simulation/`、`benchmarks/closed_loop_batch.py`、`dds_loop.py`；`find_object.py`（无先验找目标） |
| 10 部署准备与总结 | 大部分 | `ARCHITECTURE.md`、`BENCHMARKS.md`、`docs/realtime/{hardware,deployment,calibration,g1-adapter}.md`；缺科研总结 |

## 可信结论（数字与来源见 `BENCHMARKS.md`、`research-log.md`）

- 真实数据，里程计：GrandTour 六段 ATE 1.1–9.1 cm（49–219 m）；真实 G1 长走廊 18 分钟、426 m，纯里程计闭合 1.33 m，回环后 0.9 cm；整套系统峰值内存约 1 GB。
- 真实 G1 录包，传感器断流 0.2–2.0 s：68/68 恢复（修复前 0.6 s 时只有 11/68）。
- 重定位：在走过的地方，真实数据 42 次查询接受 39 次，误接受 0。在旧地图没覆盖的地方，旧方法会认错（仿真 480 次里错 70 次）；加双向反证并边走边累积后，960 次（一半有人和关门）认错 0。
- 真实数据，在线标定与官方外参相差约 0.1°、1 cm。
- 仿真，模型延迟 0.2–1.2 s：只作参考的用法 30/30 到达、零接触；直接跟踪在 1.2 s 时最多 8/10。有行人时（40 个起点），不用模型 38 次无接触，只作参考 36 次，差别不显著；接触都是行人走进站住的机器人。
- 仿真，按名字找东西：38 次找到 35 次，误差 ≤0.16 m，零碰撞；其余 3 次是 240 s 时间用完。
- 仿真闭环，随机起点：crossing 23/23、office 24/24、ledge 8/8，无碰撞。
- 仿真墙钟：雷达帧末到指令放行 P50/P95/P99/最大 90/138/150/190 ms（本机 4 核 x86）。控制进程 0.5 核、140 MB。
- 经 DDS 整链路，依次注入六种故障仍到达目标。
- LingBot-Navi 局部规划器主要照抄给定路线：路线被堵时 56% 仍撞过去，只能作低权重参考。
- 原厂俯视相机只能给 18% 的体素着色，前视 15°/87° 为 41%（仿真）。
- 负结果：按运动加权或挑选关键帧，对颜色质量没有可测收益；植被环境的单次 ATE 不可信。

## 已知缺陷

- 真实 G1 腿部里程计 10 s 窗口比例误差 −26%～+8%，没有几何结构的地方漂移大。
- 多人同行又没有其它结构时，位置无法纠正，只能停下并如实上报。
- 大场景有高度漂移；彩色地图每米新走廊约占 1 MB，更长的任务需要把远处写到磁盘。
- 5 mm 级细绳、约 0.9 m 以内的矮小物体雷达看不可靠，需要前视深度相机或禁行区。真实 RealSense 与雷达地面的对比已量过（研究记录第 50 条），接入中。
- 找物任务偶尔在一个观察站位停留过久（38 次里 3 次因此超时），根因待查。
- 仿真的雷达/IMU 噪声偏理想。所有耗时都在 x86 上测得，Orin NX 待实机核实（正确性已在模拟的 ARM 上验证）。

## 开发环境

- 云容器：4 核 Intel Xeon 2.3 GHz，15 GiB 内存，无 GPU、无 ROS2、无 G1。
- venv `/home/user/venvs/{rt,g1_adapter,lingbot_local,semantic_memory}`；构建目录 `/home/user/build/g1rt`；公开数据 `/home/user/data/{grandtour,hr2kilo}`；官方仓库 `/home/user/robbyant`、`/home/user/ref/unitreerobotics`。容器回收后需重建。
