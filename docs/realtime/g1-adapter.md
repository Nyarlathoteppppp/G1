# G1 适配层

代码在 `realtime/g1_adapter/`，测试在 `realtime/tests/test_g1_adapter.py`。接口事实的出处见 [notes/g1-interfaces.md](https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation/blob/claude/g1-realtime-navigation/docs/realtime/notes/g1-interfaces.md)。

**状态：没有接触过真机。** 本文的运行数字都来自本机回环上的模拟机器人（仿真），固件行为一律按“待实机核实”处理。

## 1. 结构

适配层是一个独立进程，也是整个系统里唯一使用 DDS 的进程。它与感知进程只通过共享内存交换数据（`realtime/runtime/contract.py`）。

```
机器人 DDS 域                        适配进程                                   感知进程
雷达 IMU  ──┐               ┌ 每话题一个读线程（原始 CDR）┐
雷达点云  ──┤  只订阅       │  解析、单位换算、时钟换算   ├─ imu / scan 环 ──►  RealtimeCore
lf/lowstate ┤ ────────────► │  遥控器、FSM、电量          ├─ robot 槽 ───────►  安全监督器
sportmodestate              └─────────────────────────────┘
bmsstate                      主循环 100 Hz：MotionGate  ◄── command 槽 ◄────  安全门放行的速度
                                   │ 允许        │ 不允许
sport 服务 ◄── SetVelocity ── SportSink 线程    只记录 ──── adapter 槽 ─────►  状态与原因
```

| 文件 | 作用 |
| --- | --- |
| `messages.py` | 解析与单位换算，不依赖 DDS |
| `dds.py`、`idl_types.py` | 版本检查、DDS 域、原始读写；补上 Python SDK 缺的 `Imu_` 与 hg 版 `SportModeState_` |
| `dds_source.py` | 话题 → 共享内存，时钟换算，丢失计数 |
| `motion.py` | 运动许可、硬限幅、发送线程、只含两个调用的 RPC 端口 |
| `__main__.py` | 命令行入口 |
| `probe.py` | 只读核实工具，输出 Markdown 报告 |
| `mock_robot.py` | 模拟机器人，拒绝加入 domain 0 |

## 2. 安装

机器人用 CycloneDDS 0.10.2。**11.x 的端点会让同话题的 0.10.x 对端段错误**（本机用官方 C++ 库复现过），所以程序启动时检查版本，不是 `0.10.` 开头就退出。直接 `pip install cyclonedds` 在 Python 3.12 上装到的正是 11.x，要从源码编译 0.10.5：

```bash
V=~/venvs/g1_adapter; uv venv --python 3.12 $V
git clone -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds cdds
cmake -S cdds -B cdds/build -DCMAKE_INSTALL_PREFIX=$V/cyclonedds-c -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DENABLE_SSL=OFF
cmake --build cdds/build --target install
export CYCLONEDDS_HOME=$V/cyclonedds-c
uv pip install --python $V/bin/python --no-binary cyclonedds "cyclonedds==0.10.5" numpy pytest
uv pip install --python $V/bin/python --no-deps <unitree_sdk2_python 目录>      # 它写死 ==0.10.2，所以加 --no-deps
echo <本仓库根目录> > $V/lib/python3.12/site-packages/g1.pth
```

要求 Python 3.11 以上（用到 `tomllib`）。适配进程不需要 `_core`；`mock_robot --body sim` 另外需要 `_core`、mujoco、scipy。aarch64（Orin）上步骤相同，但没有试过。

## 3. 使用

```bash
PY="$V/bin/python -I"
$PY -m realtime.g1_adapter.probe --iface eth0 --seconds 30 --out probe.md     # 真机第一次上电先跑这个，只读
$PY -m realtime.g1_adapter --iface eth0 --log commands.jsonl                  # 真机，Shadow Mode
$PY -m realtime.g1_adapter.mock_robot --body sim --scene office --seconds 60  # 模拟机器人，domain 1，lo
$PY -m realtime.g1_adapter --mock                                             # 连接模拟机器人
$PY -m pytest realtime/tests/test_g1_adapter.py                               # 或在别的环境里设 G1_DDS_PYTHON=$V/bin/python
```

`mock_robot` 可以注入故障：`--fault 种类:开始秒:持续秒[:值]`，种类有 `rpc_delay`、`rpc_drop`、`sensor_loss`、`low_state_loss`、`takeover`、`estop`、`remote_off`、`fsm`。

## 4. 话题与通道

| DDS 话题 | 类型 | 通道 | 处理 |
| --- | --- | --- | --- |
| `rt/utlidar/imu_livox_mid360` | sensor_msgs Imu_ | `imu` 环 | 加速度 g → m/s²；每条消息写一行 |
| `rt/utlidar/cloud_livox_mid360` | sensor_msgs PointCloud2_ | `scan` 环 | 按 `fields` 找偏移；`time` 为帧内 ns；剔除零点、NaN、时间越界的点 |
| `rt/lf/lowstate`（可选 `rt/lowstate`） | unitree_hg LowState_ | `robot` 槽 | 关节、骨盆 IMU、遥控器；最多 100 Hz |
| `rt/sportmodestate` | unitree_hg SportModeState_ | `robot` 槽 | fsm_id、fsm_mode；超过 1 s 没更新就置为未知 |
| `rt/lf/bmsstate` | unitree_hg BmsState_ | `robot` 槽 | 电量 |
| `rt/api/sport/request`、`response` | unitree_api | 来自 `command` 槽 | 只在具备启动许可时才创建 |

`RobotState` 各字段的来源：

| 字段 | 来源 |
| --- | --- |
| `t` | lowstate 到达时刻。`tick` 非零且不变的重复消息不刷新它，但其中的按键和 L2+B 仍然生效 |
| `fsm_id`、`fsm_mode` | `rt/sportmodestate`；该话题不存在且具备启动许可时，改用只读 RPC 7001 每 0.4 s 查询，此时没有 `fsm_mode` |
| `mode_machine`、`gyro`、数组 q[0:29] | lowstate 对应字段，电机顺序为官方编号 |
| `quat_xyzw` | lowstate `imu_state.quaternion`，由 wxyz 换序 |
| `remote_t` | 最近一次 40 字节不全为零的遥控帧 |
| `remote_active` | 任一摇杆超过 0.1 或任一按键按下，保持 0.5 s，避免短按被“只留最新”的槽漏掉 |
| `estop` | L2+B 同时按下，保持 0.5 s |
| `battery` | bmsstate `soc` |

坏消息（长度不符、截断、非有限值、全零点、点时间与单位不符、四元数模长不对）整条丢弃并计数，退出时打印计数和最后一次错误。原厂点云**没有 tag 字段**，粘连点（约 1%）在这里剔除不了；带 tag 的 Livox 驱动格式会按 `tag & 0x0F` 剔除。

### 时钟

- 雷达点云与内置 IMU 由同一设备打时间戳，因此共用一个偏移。估计只用 IMU（消息小、频率高、不等整帧），点云用同一个估计换算。各自估计会吸收不同的传输延迟，使扫描与 IMU 错开几毫秒。
- 偏移的修正速度限制为 0.5 ms/s，避免估计跳变破坏一帧之内的相对时间。启动后前 1 s 只学习，不输出。
- 消息被网络拖住时保留它真实的旧时间，由下游按年龄判断；估计突变超过 50 ms 视为设备时钟被改动，重新学习。
- 原厂驱动转发后是否保留设备时钟还没有核实。运行时比较两路的最短滞后，差超过 150 ms 就报 `lidar_imu_clock_mismatch` 并禁止运动。小于这个值的错位检查不出来，要用 probe 和标定确认。
- **固定偏移不在这里补偿**：MID-360 内置 IMU 的时间戳比点云晚约 8.7 ms（在公开的真实 G1 录包上标定），由 `CoreConfig.imu_delay` 统一扣除，`realtime/config/g1.py` 已设为 0.0087。适配层或 `lio.lidar_time_offset` 再补一次就会错。

## 5. 运动许可

主循环每个周期检查全部条件，任何一项不满足就是 Shadow，所有不满足的原因都写进 `adapter` 槽。

| 条件 | 不满足时的原因 |
| --- | --- |
| 命令行 `--live` | `no_live_flag` |
| 环境变量 `G1_ADAPTER_LIVE` 等于确认口令（见 `motion.py` 的 `CONFIRM_PHRASE`） | `no_confirmation` |
| `--robots` 登记表里有与本机主机名 / Jetson 序列号一致的条目 | `robot_not_registered` |
| 条目写了 `mode_machine` 时，与 lowstate 一致 | `wrong_robot_variant` |
| 安全监督器状态为 `active` | `supervisor_not_active` |
| 指令年龄 ≤ 0.25 s、数值有限 | `command_stale`、`command_invalid`、`no_command` |
| lowstate 年龄 ≤ 0.30 s | `robot_state_stale` |
| fsm_id ∈ {500, 501, 801} | `not_walking`、`fsm_unknown` |
| 遥控器 0.5 s 内有有效帧，且无人操作、未急停 | `remote_offline`、`remote_active`、`estop` |
| 适配进程启动、接管、急停之后，监督器在事件结束后写出过 `init`、`ready` 或 `latched` | `start_latched`、`takeover_latched`、`estop_latched` |
| 雷达与 IMU 同一时钟、加速度单位正确 | `lidar_imu_clock_mismatch`、`imu_unit` |

最后这类闭锁不接受 `hold`：监督器会从 `hold` 自动回到 `active`，它可能根本没看到接管。因此感知进程在**未解锁时也要持续写 `command` 槽**（带当前 `state`），并且先写出一次未解锁状态，适配进程重启后也要重新解锁。时间戳在未来的指令永久作废，不会等到那个时刻再生效。

前三项在启动时固定；不满足时 RPC 端点根本不创建，机器人域里看不到任何来自本进程的发布端。

许可之后还有与上游无关的硬限幅：前进 0.60、后退 0.30、侧移 0.30 m/s，转向 0.70 rad/s；加速 0.8 m/s²、2.0 rad/s²，减速不延迟，反向从零开始。

发送线程以 15 Hz（可调 10–20）重发，`duration` = 0.4 s，超过 0.5 s 的值直接报错。减速超过 0.05 或反向时不等周期，立即发送。速度算出后超过 0.1 s 才轮到发送（进程被挂起过）就改发零速。RPC 端口只实现 7105 `SetVelocity` 和 7001 `GetFsmId`；阻尼、零力矩、模式切换在代码里不存在，由人用遥控器完成。

### 启用真机运动的步骤

前提：第 7 节的只读项已完成；用户明确授权；机器人在吊架上或空旷地面；一人手持遥控器并已在吊架上试过 L2+B。

1. 跑 `probe`，确认话题、频率、时钟、fsm_id、mode_machine。
2. 用 Shadow Mode 跑完整系统，检查 `commands.jsonl` 里的速度是否合理。此时原因列表应只剩 `no_live_flag`、`no_confirmation`、`robot_not_registered`。
3. 写登记表（不入库）。`hostname` 与 `serial` 至少写一个，写了的都必须一致；`--live` 时程序会打印本机的值：

   ```toml
   [[robot]]
   name = "g1-lab"
   hostname = "<hostname>"
   serial = "<Jetson 模块序列号，/sys/firmware/devicetree/base/serial-number>"
   mode_machine = 5
   ```

4. 操作员用遥控器让机器人站起并进入走路状态。程序不负责起立。
5. 设置环境变量，加 `--live --robots <登记表>` 启动。此时仍是 Shadow，直到监督器被显式解锁为 `active`。
6. 先原地零速，再 0.2 m/s 前进 1 m，对比里程计；返回码 0 不代表机器人在走。
7. 停止：松开解锁、碰一下遥控器，或 Ctrl-C，三者都会发速度清零。

同一前缀只能运行一个适配进程，同一 DDS 域只能有一个具备启动许可的适配进程，第二个会拒绝启动（文件锁，进程退出即释放；只在同一台计算机内有效）。

登记表认的是**运行适配进程的那台计算机**。如果在外接电脑上运行，它区分不了连的是哪台机器人，应写上 `mode_machine`，并保证网络里只有一台。

## 6. 失效行为

“验证”一列：D = DDS 在环（模拟机器人），U = 单元测试。都不是真机。

| 情况 | 行为 | 验证 |
| --- | --- | --- |
| 有人动遥控器 / L2+B | 发 3 次零速后静默，闭锁到监督器写出未解锁状态 | D、U |
| 遥控器离线、lowstate 断流、fsm 改变、指令过期 | 发 3 次零速后静默；条件恢复且监督器仍为 `active` 时自动继续，从零加速 | D（断流、指令过期）、U |
| 主循环卡死 | 0.25 s 后发送线程自己发零速 | U |
| RPC 变慢或无应答 | 主循环不受影响。连续 2 次失败后只发零速，得到应答才恢复 | D、U |
| RPC 永久阻塞 | 报 `rpc_stuck`；退出时另起线程再发一次零速 | U |
| Ctrl-C、SIGTERM、异常 | 先发零速，再关闭其余部分 | D、U |
| kill -9、断电、断网 | 来不及发零速，靠 `duration` 到期。**固件是否真的会停待实机核实** | D |
| 适配进程崩溃后立即重启，监督器仍为 `active` | 保持 `start_latched`，一条速度都不发；监督器从适配进程的状态里看到后闭锁，报 `adapter_restarted` | D、U |
| 适配进程被挂起后恢复（SIGSTOP 1.5 s） | 先发零速，条件恢复后从零加速；真实监督器在 lowstate 中断 1 s 后会闭锁 | D |
| 感知进程崩溃 | 指令过期，发 3 次零速后静默；残留在共享内存里的旧指令不会生效 | D、U |
| 感知进程或模拟机器人重启 | 自动重新连接 / 重新学习时钟 | U（时钟） |

之后静默而不是持续发零速，是因为运动服务没有控制权仲裁，持续发送会和遥控器争抢。

RPC 失败仍有残余风险：服务端若排队处理请求，超时的指令可能迟到执行。模拟服务每条处理 0.6 s 时，门限为 3 次的版本里移动指令断续执行到故障开始后约 2.3 s；门限改成 2 次后缩短到约 1.7 s。真机如何排队待实机核实。

## 7. 待实机核实

只读项由 `probe` 直接回答：

- [ ] 话题清单、类型、QoS；`rt/sportmodestate` 是否存在；`rt/lf/lowstate` 频率
- [ ] 点云与 IMU 的时间戳是否同一时钟、是否与系统时间同源、漂移、传输抖动、丢失
- [ ] 点云字段与 `point_step`；IMU 单位是否为 g；静止时方向是否约为 (−0.051, 0, −0.999) g
- [ ] fsm_id、mode_machine、有效关节数、motorstate、遥控器在线标志
- [ ] 遥控器关机后 40 字节是全零，还是停在最后一帧。**若停在最后一帧，`remote_offline` 不会触发**（人工：关掉遥控器再看报告里的在线比例）
- [ ] `lowstate.tick` 是否递增；若恒定不变，适配层会一直报 `robot_state_stale`

以下会让机器人动或失去支撑，每次都要授权：

- [ ] duration 到期后停不停、停多远；kill -9 与拔网线
- [ ] 遥控器与 SDK 同时下发时谁优先
- [ ] 走路时 L2+B 是否要按住 5 s
- [ ] 500 / 501 / 801 / 802 下 `SetVelocity` 是否真的执行（802 有“返回 0 但不动”的用户报告，默认不允许）
- [ ] 请求超时后是否仍会执行；服务端排不排队
- [ ] 最小有效速度、停车距离，用来重新设定限幅

## 8. 测试结果（仿真，本机 CPU）

4 个 vCPU，同时有其他任务，负载约 16，**以下延迟全部“有负载”**，只能当上界参考。Python 3.12，cyclonedds 0.10.5，lo 回环，40 s，默认优先级，模拟机器人为 `--body kinematic`，指令 20 Hz。复核后的版本，1 次运行。

| 量 | 样本 | P50 | P95 | P99 | 最大 |
| --- | --- | --- | --- | --- | --- |
| IMU 发布 → 感知进程读到 (ms) | 7834 | 1.0 | 8.3 | 14.4 | 34.4 |
| 点云发布 → 感知进程读到 (ms) | 392 | 8.0 | 26.0 | 37.9 | 59.1 |
| 指令放行 → 模拟 sport 服务收到 (ms) | 544 | 35.8 | 60.4 | 68.1 | 87.4 |
| 模拟服务处的指令间隔 (ms) | 561 | 66.7 | 78.9 | 89.8 | 115.4 |
| 扫描与 IMU 的相对时间误差 (µs) | 392 | 2.6 | 15.2 | 57.2 | 64.4 |

- 速率：IMU 200.0 Hz，点云 10.0 Hz；IMU、点云、共享内存环的丢失都是 0。指令延迟主要来自 15 Hz 重发的等待；减速指令不等周期。
- 适配进程约占 0.1 个核（24 s 用 2.4 s CPU，Shadow Mode）。
- `--body sim`（MuJoCo 行走 + 办公室场景）两次运行：IMU 无丢失，点云分别缺 31 和 13 帧，因为负载过高时模拟端自己没能按时发布（最多落后 0.99 s 和 1.66 s）；相对时间误差最大 0.25 ms 和 0.10 ms。第一次运行里点云滞后超过门限，`lidar_imu_clock_mismatch` 有两段时间关闭了运动许可（20 Hz 指令中 226 条），**这是模拟端跟不上造成的误报，不是时钟问题**；第二次没有出现。
- 接管：遥控器动作后约 20 ms 模拟服务收到零速（1 次）。lowstate 断流后约 0.3 s 收到零速（1 次）。
- kill -9：最后一条指令 0.39 m/s，之后又执行 0.38 s、走了 0.26 m（1 次，简化运动模型）。
- 与官方 C++ SDK（0.10.2 预编译库）互通：C++ 端发布雷达、IMU、lowstate、hg SportModeState 并提供 sport 服务，11 s 内收到 IMU 2214、点云 112、lowstate 556 条，无解析错误，97 次 `SetVelocity` 全部返回 0，C++ 端正常退出。

### 整条链路（仿真机器人）

`benchmarks/dds_loop.py` 把模拟机器人、适配进程、控制进程、建图进程全部经 DDS 连起来，与真机只差网卡和机器人本体：

```bash
bash realtime/run.sh bench dds_loop office --dds-python "$G1_DDS_PYTHON" --log DIR             # 走到目标
bash realtime/run.sh bench dds_loop office --dds-python "$G1_DDS_PYTHON" --shadow --log DIR    # 只记录
bash realtime/run.sh bench dds_loop office --dds-python "$G1_DDS_PYTHON" --rearm --fault takeover:12:1.5 --fault estop:30:1 --log DIR
```

结果见 [BENCHMARKS.md](../../BENCHMARKS.md) 第 7 节。Shadow 下机器人不动是正常的，适配进程用 `executed = false` 告诉安全监督器，它就不做“是否跟随指令”的检查；其余检查照常，所以 Shadow 能完整演练状态变化。网页会写明“指令只记录，不下发”和原因。

## 9. 常见故障

| 现象 | 原因与处理 |
| --- | --- |
| `cyclonedds 11.x refused` | 装错版本，按第 2 节重装。不要绕过检查 |
| 一直 `robot_state_stale`，计数里没有 `low_state` | 网卡名不对，或固件不发 `rt/lf/lowstate`；先跑 probe，必要时 `--low-state rt/lowstate` |
| 收到 lowstate 但没有 `scan`、`imu` | 原厂 `lidar_driver` 服务没开，或有程序用 Livox SDK 直连抢走了数据 |
| `scan_bad`：point times … check the unit | 固件改了时间字段单位，看 probe 的字段表，改 `CloudConfig.time_scale` |
| `sport_state_bad`：is it the unitree_go type? | 该固件的同名话题是 Go2 类型；fsm_id 只能靠 RPC 7001 |
| `lidar_imu_clock_mismatch` | 两路时间戳不同源，或点云传输很慢。不要直接放宽门限，先看 probe 第 3 节 |
| `rpc_failing`，返回码 3102 | 没有匹配到 sport 服务：调试模式、旧固件服务名为 `loco`、网卡不对 |
| `rpc_failing`，返回码 3104 | 超时。低于 0.15 s 应答不了时先查网络，再考虑 `--rpc-timeout`（0.02–0.3 s） |
| 返回码 0 但机器人不动 | 见第 7 节 802 一项；监督器的速度跟踪检查会闭锁 |
| 一直 `start_latched` | 感知进程没有写过未解锁状态，例如还没有启动 |
| 监督器闭锁，原因 `adapter_restarted` | 适配进程在解锁之后重新启动过。查明原因，重新解锁一次，两边就都放行 |
| 监督器闭锁，原因 `commands_refused` | 适配进程有运动许可，却连续 1.5 s 没有放行指令。原因写在网页的适配进程一行里，例如遥控器离线、`rpc_failing`；排除后重新解锁 |
| `another adapter is running` | 已有适配进程；先结束它 |
| `imu_not_forwarded` 约 200 | 正常，启动后学习时钟的 1 s |
