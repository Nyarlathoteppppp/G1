W='/home/user/work/audit/'
h=open(W+'head.md').read(); t=open(W+'tail.md').read()
def rep(s,a,b):
    assert s.count(a)==1,(s.count(a),a[:70]); return s.replace(a,b)
H=[("分两版：**旧版**（commit `b58e570`）和**新版**（当天工作区，未提交，主会话正在改，快照时间 16:13 UTC）。`realtime/` 行号指旧版。","分两版：**旧版**（`b58e570`）和**新版**（`37803c5`，主会话针对 L2、L3 等问题改过）。`realtime/` 行号指新版。"),
("E1–E34","E1–E37"),
("| 旧版未解决；**新版部分解决**，见第 5 节 |","| 旧版未解决；**新版能可靠报警**，仍有副作用，见第 5 节 |"),
("| 旧版 `match_ratio`、`localizability` 都不可靠；新版改用滤波器位置不确定度，**重新看到结构后会清零** |","| **已解决**：改用 5 s 内的漂移量（`core.py` 的 `drift_sigma`）；累计漂移不上报，见 5.4 |"),
("**已解决**：`lio.cpp:374-381` 有完整先验残差","**已解决**：`lio.cpp` 每次迭代都带完整先验残差"),
("动态起步也能初始化（`lio.cpp:48-86`），精度未单独测","动态起步也能初始化，精度未单独测"),
("**适配层在做**：`g1_adapter/messages.py:125-128` 有单位检查（未提交）；`Lio::process` 本身仍会静默截断（`lio.cpp:194`）","**部分**：`core.py` 的 `scan_problem` 只查上限，时间偏小 1000 倍以上照样通过（E37）；`g1_adapter/messages.py:127` 能拦，但对“µs 当 ns 读”只有极小余量"),
("雷达与 IMU 的固定偏移仍是手填（`lidar_time_offset`）","雷达与 IMU 的固定偏移已由公开 G1 录包定为 8.7 ms（`CoreConfig.imu_delay`，研究日志第 17 条），换设备要重测"),
("**部分**：饱和时放大噪声（`lio.cpp:129-134`）；缺数据时保持末值，不增大噪声也不报告（`lio.cpp:105-107`）","**已解决**：饱和时放大噪声；IMU 断流超过 0.1 s 时判为定位不可用（`core.py` 的 `max_imu_gap`）"),
("成熟的非平面格仍不更新（`surfel_map.hpp:238`）","成熟的非平面格仍不更新（`surfel_map.hpp` 的 `insert_point`）"),
("新版还可按时间遗忘（`max_age`，默认关）","新版还可按时间遗忘（`max_age`，默认关；打开后公开 G1 录包 141 m 首尾差从 0.9 cm 变成 31 cm，研究日志第 18 条）"),
("仓库里的 +5 ms 可能就包含这部分延迟 [推断]。","仓库里手填的 +5 ms、GrandTour 上的 9.8 ms（E8）、公开 G1 录包的 8.7 ms（研究日志第 17 条）同号同量级，说明这个滞后来自 MID-360 或其驱动 [推断]。")]
for a,b in H: h=rep(h,a,b)
i=h.index("5. **`realtime/` 旧版有同样"); j=h.index("6. **室内特征充足时")
h=h[:i]+"""5. **`realtime/` 旧版有同样的静默发散，新版已能可靠报警。** 旧版在看不到端墙的走廊里漂 18–37 m，在只看得到地面的大厅里漂 532 m，匹配率都正常。新版没有腿部速度时，9 次测试都在误差 0.05–0.23 m 时触发停车。还剩三个问题：重新看到结构后，累计的 0.5–1 m 误差没有指标记着；大厅里航向会漂 31–43°；有凹槽的走廊里，真实的弱特征被当成噪声扔掉（第 5 节，全部为合成数据）。
"""+h[j:]
a=t.index("## 5. 对 realtime/"); b=t.index("## 6. 复现")
t=t[:a]+open(W+'sec5.md').read().rstrip()+'\n\n'+t[b:]
T=[("| 新版快照与检查 | `/home/user/work/audit/wt/`，`wt_gate.py`、`wt_safe.py`、`wt_real.py` |","| 中间版快照与检查（E33、E34） | `/home/user/work/audit/wt/`，`wt_gate.py`、`wt_safe.py`、`wt_real.py` |\n| 新版（`37803c5`）检查（E35–E37） | `/home/user/work/audit/wt3/`，`v3.py`、`floor.py`、`rule.py`；`/home/user/work/audit/unit_probe.py` |"),
("./py.sh /home/user/work/audit/wt/wt_gate.py          # E33\n/home/user/venvs/rt/bin/python /home/user/work/audit/wt/wt_real.py <GrandTour 任务名>","./py.sh /home/user/work/audit/wt3/v3.py               # E35\n./py.sh /home/user/work/audit/wt3/rule.py             # E36\n/home/user/venvs/rt/bin/python -B /home/user/work/audit/unit_probe.py   # E37"),
("2. 凹槽走廊里 0.5 m 误差的根因没有查清。","2. 第 5.5 节的建议都没有实现；5.4 B 的航向漂移原因是推断。"),
("7. 固件里程计和腿部运动学的真实误差未知；5.2 的“腿速”是按假设的 2% + 5 cm/s 生成的。","7. 5.2 的“腿速”是按假设的 2% + 5 cm/s 生成的。主会话用公开 G1 录包标定过腿部速度噪声（研究日志第 21 条），本项目自己的机器人待核实。")]
for x,y in T: t=rep(t,x,y)
log=open(W+'audit-lidar.orig.md').read(); log=log[log.index("- E1（"):].rstrip()
n=open(W+'new_log.md').read().rstrip()
N=[("旧版指 commit `b58e570` 的 `realtime/_core`，新版指 2026-12-23 16:13 UTC 的工作区快照。","旧版指 `b58e570`；中间版指 2026-12-23 16:13 UTC 的工作区快照（未提交，已被取代，只作过程记录）；新版指 `37803c5`。"),
("- E33（新版，","- E33（中间版，"),("- E34（新版的锁停时机","- E34（中间版的锁停时机"),("（权重同新版）","（权重同中间版）"),
("。真实数据见正文 5.5。","。真实数据 GrandTour 四个任务（1114 / 1118 / 1102 / 1209）ATE 1.72 / 1.20 / 2.89 / 9.33 cm，忽略方向的帧为 0；信息比最小值 23.8 / 11.1 / 15.1 / 32.6；`position_sigma` 最大 0.7 cm，而最大误差 4.7–33.7 cm，所以它不能当误差界。"),
("锁停统计见正文 5.4。","锁停统计（σ>0.6 m 持续 1 s）漏算了“定位无效”的帧，已被 E36 取代。")]
for x,y in N: n=rep(n,x,y)
n+='\n'+open(W+'log2.md').read().rstrip()
t=rep(t,"@@LOG@@",log+n); assert '@@' not in t
open('/home/user/G1/docs/realtime/notes/audit-lidar.md','w').write(h.rstrip()+'\n\n'+t.rstrip()+'\n')
