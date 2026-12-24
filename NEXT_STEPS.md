# NEXT_STEPS · 待办与恢复入口

按优先级排列，完成后划掉并把结论写进 `research-log.md`。

1. **行人**（最高优先级，进行中）：写进 `research-log.md` 第 60 条之前以本段为准。
   - 已改并提交（`acefcf3`）：走动的人自己的影子不再当死角限速；局部规划多一问“承诺约 1 s 后还躲得开吗”；推演里带上安全门的放行状态与 G1 真实的侧移、后退响应；规划提速。平面试验台 `bench encounters conflict|crossing|passage|crowd`（不是全身仿真）。
   - **全身仿真，crossing 种子 1000–1039（其中 2 个起点换过）：40 次里 1 次接触（1031，34.4 s，摔倒），39 次到达，用时 P50/最大 26.4/81.9 s，离行人最近 P50 0.75 m。** 只修影子、不改规划器时是 9 次接触 3 次摔倒。这批种子已经用来调试过，正式数字要用 2000 起的新种子。
   - 平面台 `conflict`（每 8 s 一个从不让路的人算好来撞）：旧规划器 411 次相遇碰到 7 次，新规则 445 次 0 次。
   - 残影障碍已修（`9f2a43d`）。同一批起点全身仿真 40/40 到达、0 接触、0 摔倒，用时 P50/最大 28.2/60.4 s。
   - 已提交（本条所在的提交）：人转身要 1 s，规划器按“已经减掉多少速度”推算转身进行到哪、有多大可能；改主意要付代价，1.5 s 内淡出；人停下、转身、站在柱子影子边缘时，跟踪不再丢人、不再偏向一侧、不再把站着的人当成在走。63 种“走过去又回头”的平面试验：接触 27 → 5 种，都是 0.13 m 以内的擦碰。
   - 平面试验中间结果（人转身 1 s）：默认参数 `p_turn .05, w_change 3` 在 `crossing` 只慢 0.1 s，`returns` 接触 7 → 2 次；`w_change 6` 更慢也没有更安全。
   - 还差：这一版的全身仿真（crossing 1000–1039 复核，再用 2000 起的新种子出正式数字）；office、ledge、找物不能退步；ARM 与 GCC 9 编译；安静机器上重测规划耗时。
   - 更正：第 59 条的 7 次接触里，种子 1029（含一次摔倒）与 1031 的第一次发生在安全门放行之前，机器人还不准动，是起点选得不对；起点已修正，这种接触现在单独计数。
1. ~~独立审查 `99f93ec..f74d335`~~ 完成（第 59 条）。还差：小规模复核这批修复；安全门用新代码重放整段 G1 走廊录包；ARM 与 GCC 9 重新编译。
1. **操作员标注的禁行区**：软件里没有，是玻璃和细绳唯一可靠的兜底。
2. **收尾实验**：真实 LingBot 权重与真实 OWLv2 各跑一小批闭环；墙钟多进程的 `sim office --detector color --find extinguisher`，含建图进程被杀后接着找；带深度相机、带相机监测各跑一次真实进程。~~找物停顿根因、在线外参监测~~ 完成（第 57 条）。
3. ~~前视深度相机进局部地图~~ 完成（第 51 条）。剩下的都要真机：最短量程、腿脚自滤除、反光地面、曝光上限。
4. **用从没用过的起点重做正式评测**（第 52 条）：审查意见改完、代码冻结后，闭环批量、带深度相机、模型延迟、找物（随机起点，另加走近也会认错的检测器 `--lookalike`）、重定位（`make --seed`）、故障矩阵各跑一遍，替换 `BENCHMARKS.md` 里与调试共用起点的数字。第一轮（起点编号从 100 起）在 `f74d335` 上跑，用来暴露问题。第二轮（从 1000 起，提交 `777308d`）的闭环、重定位、脚前矮物已写入，找物、故障矩阵、带深度相机、模型延迟在跑。更新 `main` 需要用户再次同意。
5. ~~故障注入矩阵~~ 完成（第 57 条），第 59 条后的代码还差一次完整运行，结果写进 `BENCHMARKS.md`。相机监测与照片压缩质量的结果也还没写进去。
6. **长时间运行**：远处彩色地图块写到磁盘（`evict`）；零偏存盘；大场景高度漂移。
7. ~~方案 D 的跨机通道与断网故障注入~~ 完成（第 58 条）。剩下的要真实 Wi-Fi 和 GPU。
8. **科研总结**：`RESEARCH_IDEAS.md` 收敛到 2–3 个主推方向，写清实验方案与投稿判断；`SYSTEM_AUDIT.md` 标注已修复项。
9. 可选研究：修正得分配准（须先查重）；腿速比例在线估计；直接读雷达 UDP 以降低观测年龄。

真机到位后按 [docs/realtime/deployment.md](docs/realtime/deployment.md) 第 3 节开始。

## 恢复方法

- 环境：`bash realtime/run.sh setup && bash realtime/run.sh build && bash realtime/run.sh sim-assets`；本机已有环境时 `export G1RT_VENV=/home/user/venvs/rt G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python`，重编译用 `cd /home/user/build/g1rt && ninja`。
- 测试：`bash realtime/run.sh test`（约 575 项；跳过的几组要设 `G1_DDS_PYTHON`、`LINGBOT_NAVI_SOURCE`、`G1_DESCRIPTION`；4 核空闲时分三路并行约 75 s，串行约 4 分钟）；LingBot 与语义测试另有自己的 venv，见 `realtime/README.md`。
- 找物：`run.sh bench find_object --runs 4`（四种任务）；模型延迟：`run.sh bench model_delay office --tuned --runs 10 --log F`（可续跑）；重定位：`run.sh bench relocalisation make DIR --seed N` 与 `score DIR`；故障：`run.sh bench fault_matrix --log F`（可续跑）；相机监测：`run.sh bench camera_monitor office --error 1:2:15`。
- 闭环：`python -I -m realtime.simulation.closed_loop office|crossing|ledge|corridor --seed N`；批量 `run.sh bench closed_loop_batch`；墙钟多进程 `run.sh sim office`；经 DDS `run.sh bench dds_loop`。
- 里程计：`run.sh bench lio_grandtour <mission>`、`lio_bag <bag> --offset 0.0087`、`dropout`、`degeneracy`。比较两个版本时对 `huber` 做 1e-6 级扰动，至少 12 次取中位数和最大值。
- 全部复现命令见 `BENCHMARKS.md` 第 11 节。
