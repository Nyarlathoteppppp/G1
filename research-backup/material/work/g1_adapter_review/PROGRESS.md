# g1_adapter 对抗复核
- 已通读全部代码；基线 68 passed in 41.65s（负载约 21，复现成功）
- 待修（按优先级）：drive() 后 _zeros==3 导致 SportSink 不限速狂发；hold / 过期 header 解除接管闭锁；now 早于 snapshot 造成误报 stale；
  重启后监督器仍 active 直接走；未来时间戳指令；CommandInput stat/open 竞态；单实例锁；冻结 tick 时忽略 L2+B；scan 倒退 >0.5 s；probe 坏消息后统计消失；rpc-timeout 无上限
- 修复已写入代码（edit.py，不要重复执行）；下一步：补测试、重跑、文档
- 测试 97 passed（g1_adapter venv 两次），正在跑 e2e A/B/C（run.sh）
- 完成：修复、文档、全部测试与 e2e（A/B/C/D/S/cpp，数据在 run/）；仅剩返回值
