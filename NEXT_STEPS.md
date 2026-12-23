# NEXT_STEPS · 待办与恢复入口

按优先级排列，完成后划掉并把结论写进 `research-log.md`。

1. **延迟对照实验**（第三个核心问题）：LingBot 局部规划器延迟 0.7 s 时，在闭环里比较四种用法：直接执行、只做重锚定、重锚定加有效性检查、只作低权重参考。
2. **语义导航接入主循环**（第二个核心问题）：`SemanticMapper` 与 `resolve()` 接到建图进程；无先验地图探索并找到目标物；第二次任务复用地图与记忆；回环后记忆随关键帧搬动。
3. **在线外参监测接入运行时**：`CameraTracker` 放低优先级线程；仿真里故意给错 1°、2 cm、15 ms 验证。
4. **前视深度相机进局部地图**：补雷达近处盲区与细小障碍。
5. **故障注入矩阵**补齐 `model_loss`、`lost_map`。
6. **长时间运行**：远处彩色地图块写到磁盘（`evict`）；零偏存盘；大场景高度漂移。
7. **方案 D 的跨机通道**与断网故障注入。
8. **科研总结**：`RESEARCH_IDEAS.md` 收敛到 2–3 个主推方向，写清实验方案与投稿判断；`SYSTEM_AUDIT.md` 标注已修复项。
9. 可选研究：修正得分配准（须先查重）；腿速比例在线估计；直接读雷达 UDP 以降低观测年龄。

真机到位后按 [docs/realtime/deployment.md](docs/realtime/deployment.md) 第 3 节开始。

## 恢复方法

- 环境：`bash realtime/run.sh setup && bash realtime/run.sh build && bash realtime/run.sh sim-assets`；本机已有环境时 `export G1RT_VENV=/home/user/venvs/rt G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python`，重编译用 `cd /home/user/build/g1rt && ninja`。
- 测试：`bash realtime/run.sh test`（约 140 s，294 项）；LingBot 与语义测试另有自己的 venv，见 `realtime/README.md`。
- 闭环：`python -I -m realtime.simulation.closed_loop office|crossing|ledge|corridor --seed N`；批量 `run.sh bench closed_loop_batch`；墙钟多进程 `run.sh sim office`；经 DDS `run.sh bench dds_loop`。
- 里程计：`run.sh bench lio_grandtour <mission>`、`lio_bag <bag> --offset 0.0087`、`dropout`、`degeneracy`。比较两个版本时对 `huber` 做 1e-6 级扰动，至少 12 次取中位数和最大值。
- 全部复现命令见 `BENCHMARKS.md` 第 11 节。
