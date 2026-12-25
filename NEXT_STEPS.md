# NEXT_STEPS · 待办与恢复入口

> **研究已暂停（2026-12-25）。** 只有用户明确下达恢复指令后才往下做，见 [STATUS.md](STATUS.md) 开头。环境怎么重建见 [RESUME.md](RESUME.md)。

按优先级排列。完成后划掉，并把结论写进 `research-log.md`。

## 1. 行人规划（最高优先级）

背景：日志第 60、61 条。每条的数字和脚本见 [people-review-interrupted.md](docs/realtime/notes/people-review-interrupted.md)。**审查结论没有第二人复核，先自己复现，再写失败测试，再改。** 按这个顺序：

1. **步速记忆**：`realtime/navigation/navigator.py` 的 `Gaits.update` 改成记住最近 1.5 s 内最快的速度。写法已经给出；修好后去掉 `tests/test_people.py` 里的 `known_defect` 标记（4 项）。
2. **有人跟在后面走**：`w_trapped = 40` 太重。先把“1.1–1.6 m 后跟随”加进平面台 `benchmarks/encounters.py`，再试降到 10 左右，或对一直在后方、不比机器人快的人单独处理。
3. **墙从人身边露出来时轨迹被拉走**：`cpp/src/local_map.cpp` 里“紧挨走动者的回波都算他的”那条规则要限制范围。同时保住已修好的“站在影子边缘不丢人”。
4. **门口有人站过之后残留**、**目标被挡住时不结束**。
5. 重新定 `p_turn`（现在 0.05，倾向 0.02），连同密集单向人流一起看。
6. 在新情形上跑全身仿真：跟随、人流、并排，不能只换起点。然后用种子 2000–2099 比较版本；**正式数字从 3000 起**。
7. office、ledge、找物不能退步；2.0 m 过道迎面和三人并排复测；安静机器上重测规划耗时。
8. 用 ARM 工具链和 GCC 9 重新编译（`777308d` 之后的 C++ 没编译过）。

## 2. 用从没用过的起点做正式评测（r3）

第 1 项完成、代码冻结后做。闭环批量（office、crossing、ledge、corridor、glass）、带深度相机、模型延迟、找物（另加走近也会认错的检测器 `--lookalike`）、重定位（`make --seed`）、故障矩阵各跑一遍，种子从 3000 起，约 2.5–3 小时（4 核）。替换 `BENCHMARKS.md` 里的旧数字。

以前的 r2（`777308d`，种子 1000 起）前半已写进 `BENCHMARKS.md`，找物 44 次的结果在 [checkpoint-2026-12-25.md](docs/realtime/notes/checkpoint-2026-12-25.md) 第 2 节，其余没跑，不续跑。

## 3. 与 `main` 对齐

`main` 在 12 月 25 日由仓库所有者更新过：`README.md`、`README.en.md`、`docs/offline-fusion*.md` 加了办公室实测内容，新增 `docs/images/office-fusion*.webp`；其中一个旧提交被改写，所以两边的共同祖先是 `23a9099`。

- 恢复时先看 `git diff 23a9099 origin/main -- README.md`，把所有者的内容合进研究分支，**不要用研究分支的 README 覆盖它**。
- **更新 `main` 需要用户再次同意。** 上一次的同意只对那一次有效。

## 4. 禁行区

代码、测试、网页和使用说明都有了（日志第 62 条）。还差：独立审查；在带回环的长任务里试一次。

## 5. 收尾实验

- 真实 LingBot 权重与真实 OWLv2 各跑一小批闭环。
- 墙钟多进程的 `sim office --detector color --find extinguisher`，含建图进程被杀后接着找。
- 带深度相机（`run --sim office --depth --viewer`）、带相机监测（`calibration` 里换用新标定）各跑一次真实进程。
- 整段 short_corridor、long_corridor 用新安全门重放，确认正常走路不再误触发倾倒闭锁。
- 找物途中安全门关 120 s 再放行，任务应能接着做。
- 真实 DDS 链路上确认适配进程重启会报告。

## 6. 长时间运行

远处彩色地图块写到磁盘（`evict`）；地图批量导出改成 C++ 并释放 GIL（现在会让建图偶尔慢）；IMU 零偏存盘；大场景高度漂移；`run --replay` 与机身点云自滤除在真实进程里验证。

## 7. 相机监测的自身遮罩

机器人自己的手臂入画会误报。补丁写好了，没合入：备份分支的 `research-backup/material/scratch/review2/cam/own_body_mask.patch`。等真机相机位置定下来再定遮罩形状。

## 8. 科研总结

`RESEARCH_IDEAS.md` 收敛到 2–3 个主推方向，写清实验方案与投稿判断。最先做两件事，都有明确的否决条件，不需要真机：细障碍漏检概率在多个任务上复现（第 3 节）；冻结导航模型的误差-年龄曲线（第 2 节）。`SYSTEM_AUDIT.md` 标注已修复项。

## 9. 可选研究

修正得分配准（须先查重）；腿速比例在线估计；直接读雷达 UDP 以降低观测年龄。

## 真机到位后

按 [docs/realtime/deployment.md](docs/realtime/deployment.md) 第 3 节开始，先只读核实。要在真机上测的清单在第 11 节；其中直接影响行人规划的是侧移、后退响应（`gain_side`、`gain_back`）和放行加速度（`release_v`、`release_w`）。

## 已完成（保留供查）

- 独立审查 `99f93ec..f74d335`：日志第 59 条。
- 前视深度相机进局部地图：第 51 条。找物停顿根因、在线相机监测、故障矩阵的实现：第 57 条。跨机模型通道：第 58 条。
- 操作员标注的禁行区：第 62 条。

## 常用命令

- 测试：`bash realtime/run.sh test`（约 660 项；跳过的几组要设 `G1_DDS_PYTHON`、`LINGBOT_NAVI_SOURCE`、`G1_DESCRIPTION`，见 [realtime/README.md](realtime/README.md)）。原离线流程：`cd fusion && bash run.sh test`。
- 行人平面台：`run.sh bench encounters crossing|crowd|passage|conflict|returns --runs 24`。
- 闭环：`run.sh bench closed_loop_batch office --runs 12 --first 2000`；单次 `python -I -m realtime.simulation.closed_loop office --seed N`；墙钟多进程 `run.sh sim office`；经 DDS `run.sh bench dds_loop`。
- 找物：`run.sh bench find_object --runs 4`；模型延迟：`run.sh bench model_delay office --tuned --runs 10 --log F`（可续跑）；重定位：`run.sh bench relocalisation make DIR --seed N` 与 `score DIR`；故障：`run.sh bench fault_matrix --log F`（可续跑）；相机监测：`run.sh bench camera_monitor office --error 1:2:15`。
- 里程计：`run.sh bench lio_grandtour <mission>`、`lio_bag <bag> --offset 0.0087`、`dropout`、`degeneracy`。比较两个版本时对 `huber` 做 1e-6 级扰动，至少 12 次取中位数和最大值。
- 全部复现命令见 `BENCHMARKS.md` 第 11 节。
