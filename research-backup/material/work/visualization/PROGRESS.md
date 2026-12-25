# visualization 进度
- 设计已定：每客户端“脏块集合 + 最新值槽位 + 确认窗口”；删除由 len(已知) > color.blocks 触发全量比对。
- 正在做：protocol.py / live.py
- live.py/protocol.py/demo.py 可用（sim 端到端已跑通，客户端脚本 client.py）；正在写 viewer.html
- viewer.html 可用；office 与 GrandTour 截图可读（s1/s2/g1/g2.png）。脚本 shot.js：node shot.js url out 秒 宽x高 js
- 待做：四足外形、手机布局、通行图图层、断线/多客户端/慢客户端测试、update 耗时（区分 CPU 时间）、pytest、文档、.gitignore
- 测试 realtime/tests/test_visualization.py 已写；.gitignore 已加；待做：基准 bench.py、断线截图、文档
- 大地图选择开销已修（WINDOW）；正在跑 bench.py big/replay，结果写 bench.log；之后 reconnect.js、文档
- 基准完成（bench.log，负载约 17）：office 60 s：update CPU P50/P95/P99/max 1.59/2.91/3.26/3.56 ms，墙钟 5.32/13.03/16.17/29.82；带宽约 250 kB/s；GrandTour 60 s：CPU 2.54/3.25/3.48/4.91。
- 剩：reconnect.js、最终截图、文档
- 改了老化上限与回放预读；最后一次基准 b_gt.log/b_of.log，截图 final_*.png；随后写 docs/realtime/visualization.md
- 文档完成；全部任务完成，剩返回结果
# 复核（第二人）
- 原版备份在 review/orig；复现脚本 review/repro.py；疑点：状态 NaN 丢块、异常丢删除、删除检查未到期后残留、卡死核心的新客户端显示新鲜、长轨迹超预算、慢链路位姿延迟未计入、close 5 s、俯视拖动变旋转
- 已改 live/protocol/viewer/demo/测试（patch1-3），剩：浏览器复验、慢链路复测、基准重跑、文档
- 浏览器复验完成（review/sim_*.png gt_*.png），慢链路复测完成；剩 soak、bench、文档
- 加 MIN_BLOCKS=48；soak 15000 次 RSS 稳定 366–373 MB；正在跑 bench_*.log，随后改文档
- 文档已更新；全部完成，剩最后测试
- 复核完成，剩返回结果
