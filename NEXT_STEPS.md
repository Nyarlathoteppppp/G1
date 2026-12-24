# NEXT_STEPS · 待办与恢复入口

按优先级排列，完成后划掉并把结论写进 `research-log.md`。

1. **收尾本轮实验**：crossing 场景的延迟对照；找物四种任务的多起点批量；重定位完整评估（`bench relocalisation`）；真实 LingBot 权重与真实 OWLv2 各跑一小批闭环；机器空闲时跑墙钟多进程的 `sim office --detector color --find extinguisher`，含建图进程被杀后接着找。
2. **查重**：双向反证的重定位、“雷达已知但相机没看过”的覆盖探索，写进 `RESEARCH_IDEAS.md` 之前先查文献。
3. **在线外参监测接入运行时**：`CameraTracker` 放低优先级线程；仿真里故意给错 1°、2 cm、15 ms 验证。
4. **前视深度相机进局部地图**：补雷达近处盲区与细小障碍。
5. **故障注入矩阵**补齐 `model_loss`、`lost_map`、`detector_loss`。
6. **长时间运行**：远处彩色地图块写到磁盘（`evict`）；零偏存盘；大场景高度漂移。
7. **方案 D 的跨机通道**与断网故障注入。
8. **科研总结**：`RESEARCH_IDEAS.md` 收敛到 2–3 个主推方向，写清实验方案与投稿判断；`SYSTEM_AUDIT.md` 标注已修复项。
9. 可选研究：修正得分配准（须先查重）；腿速比例在线估计；直接读雷达 UDP 以降低观测年龄。

真机到位后按 [docs/realtime/deployment.md](docs/realtime/deployment.md) 第 3 节开始。

## 恢复方法

- 环境：`bash realtime/run.sh setup && bash realtime/run.sh build && bash realtime/run.sh sim-assets`；本机已有环境时 `export G1RT_VENV=/home/user/venvs/rt G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python`，重编译用 `cd /home/user/build/g1rt && ninja`。
- 测试：`bash realtime/run.sh test`（约 140 s，约 330 项）；LingBot 与语义测试另有自己的 venv，见 `realtime/README.md`。
- 找物：`run.sh bench find_object --runs 4`（四种任务）；模型延迟：`run.sh bench model_delay office --tuned`（可续跑）；重定位：`run.sh bench relocalisation make DIR` 与 `score DIR`。
- 闭环：`python -I -m realtime.simulation.closed_loop office|crossing|ledge|corridor --seed N`；批量 `run.sh bench closed_loop_batch`；墙钟多进程 `run.sh sim office`；经 DDS `run.sh bench dds_loop`。
- 里程计：`run.sh bench lio_grandtour <mission>`、`lio_bag <bag> --offset 0.0087`、`dropout`、`degeneracy`。比较两个版本时对 `huber` 做 1e-6 级扰动，至少 12 次取中位数和最大值。
- 全部复现命令见 `BENCHMARKS.md` 第 11 节。
