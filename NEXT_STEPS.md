# NEXT_STEPS · 待办与恢复入口

按优先级排列，完成后划掉并把结论写进 `research-log.md`。

1. **里程计收尾**：闭环仿真确认 `conflict` 不误报；漂移累计上报到目标处（R1）；雷达逐点时间单位检查（R4）；回环检查扣除法向噪声信息（R6）。
2. **闭环回归**（最终代码）：固定 11 组、corridor、office 随机批；多进程墙钟（含杀控制进程）；`--replay`。
3. **各模块留下的接线工作**：真机配置设 `lidar_time_offset = 0.0087`；COMMAND 槽未解锁也按 ≥10 Hz 写；共享内存用 `posix_fallocate`；`reanchor` 拒绝非有限输入；相机时间偏移与读出时间接入；在线标定接后台进程；语义解析接入主循环。
4. **对照实验**：0.7 s 模型延迟下四种用法；故障注入矩阵；无先验找目标；二次任务复用地图。
5. **文档**：`ARCHITECTURE.md`、`BENCHMARKS.md`、`realtime/README.md`、`realtime/run.sh`、部署手册、硬件选型、实机验证清单、科研总结。
6. 可选研究：修正得分配准（代替弱方向硬忽略，须先查重）；腿速比例在线估计；子扫描降低观测年龄。

## 恢复方法

- 构建：`realtime/cpp/CMakeLists.txt`（依赖 numpy scipy opencv pybind11 eigen）；`cd /home/user/build/g1rt && ninja`。
- 单元测试：`cd realtime && OMP_NUM_THREADS=1 python -m pytest -q tests/test_lio.py tests/test_safety_and_planner.py tests/test_people.py tests/test_runtime.py`；`test_g1_adapter.py`、`test_lingbot_local.py`、`test_semantic_memory.py` 用各自的 venv。
- 仿真闭环：`python -I -m realtime.simulation.closed_loop office|crossing|ledge|corridor --seed N`；批量：`realtime.benchmarks.closed_loop_batch`。
- 里程计：`realtime.benchmarks.lio_grandtour <mission>`；`realtime.benchmarks.lio_bag <bag> --offset 0.0087`；退化：`realtime.benchmarks.degeneracy blank|hall|niche|doors|follow|crowd`。比较两个版本时对 `huber` 做 1e-6 级扰动，至少 12 次。
