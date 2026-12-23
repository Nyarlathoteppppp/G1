# NEXT_STEPS · 待办与恢复入口

按优先级排列，完成后划掉并把结论写进 `research-log.md`。

1. 并行实现五个独立模块（各自的进度写在 `/home/user/work/<模块>/PROGRESS.md`，代码直接落在仓库里）：
   - G1 适配层 `realtime/g1_adapter/`（独立进程、Shadow 默认、DDS 在环测试）
   - LingBot 局部规划器 `realtime/vision/lingbot_local.py`（真实权重、延迟、ONNX）
   - 空间记忆与语义目标 `realtime/semantic_memory/`（雷达米制深度 → 官方记忆格式 → 全局模型）
   - 在线外参与时间标定 `realtime/calibration/`
   - 三维可视化 `realtime/visualization/{live,protocol,demo}.py`、`viewer.html`
2. 仿真对照实验：多种子回归；学习模型 0.7 s 延迟下的四种用法（直接用旧路径 / 重锚定 / 重锚定 + 有效性检查 / 不用模型）；故障注入；无先验找目标；二次任务复用地图。
3. 多进程运行时 `realtime/runtime/app.py`、单元测试、`realtime/run.sh`、`realtime/README.md`。
4. 汇总文档：`SYSTEM_AUDIT.md`、`docs/realtime/lingbot-analysis.md`、`ARCHITECTURE.md`、`BENCHMARKS.md`、`RESEARCH_IDEAS.md`、部署手册、硬件选型、实机验证清单。

## 恢复方法

- 环境丢失时：按 `realtime/README.md` 重建 venv 与 `_core`（写好之前参见 `realtime/cpp/CMakeLists.txt`；依赖 numpy scipy opencv pybind11 eigen）。
- 仿真回归：`python -I -m realtime.simulation.closed_loop office|crossing|ledge --seed N --max-time 60`。
- 里程计回归：`python -I -m realtime.benchmarks.lio_grandtour <mission 完整路径>`。
