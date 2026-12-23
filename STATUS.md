# STATUS · 当前状态

更新：2026-12-23（会话 1）

## 一句话

研究分支已建立，任务书已入库；正在并行进行仓库审查、LingBot 源码调研与文献调研，随后进入 `realtime/` 实现。

## 阶段进度

| 阶段 | 状态 | 产物 |
| --- | --- | --- |
| Phase 1 现有系统审查与性能基线 | 进行中 | `SYSTEM_AUDIT.md` |
| Phase 2 传感器接口与数据回放 | 未开始 | |
| Phase 3 在线雷达惯性定位与增量建图 | 未开始 | |
| Phase 4 RGB 与雷达实时融合 | 未开始 | |
| Phase 5 实时三维地图可视化 | 未开始 | |
| Phase 6 LingBot 模型异步接入 | 未开始 | |
| Phase 7 在线路径规划与局部避障 | 未开始 | |
| Phase 8 G1 导航接口适配 | 未开始 | |
| Phase 9 仿真与闭环验证 | 未开始 | |
| Phase 10 部署准备及科研总结 | 未开始 | |

## 开发环境（本会话实测）

- 云容器：4 核 Intel Xeon（支持 AVX-512、AMX-BF16），15 GiB 内存，无 GPU，无 ROS2，无 G1。
- 可访问：GitHub 公开仓库（只读克隆）、PyPI、conda-forge、HuggingFace、ModelScope、Zenodo、arXiv。
- 不可访问：`packages.ros.org`。ROS2 相关代码只能写到“可导入、可单测”的程度，需在真机环境验证。
