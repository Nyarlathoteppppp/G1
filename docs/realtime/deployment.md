# 真机部署手册

**整套流程还没有在真实 G1 上执行过。** 软件已在仿真、公开的真实 G1 录包和 DDS 在环（模拟机器人）里跑通；涉及机器人本体的结论都标了“待实机核实”。

- 硬件与采购：[hardware.md](hardware.md)
- 标定：[calibration.md](calibration.md) 第 5 节
- 运动许可、失效行为、故障表：[g1-adapter.md](g1-adapter.md) 第 5、6、9 节
- 机器人接口依据：[notes/g1-interfaces.md](https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/docs/realtime/notes/g1-interfaces.md)

## 0. 先读这几条

1. 默认只读、只记录。**没有机器人负责人的书面同意，不要加 `--live`。** 程序不会自动启用真机运动，重启后也不会自动解锁。
2. 任何时候都由一人手持遥控器，且只做这一件事。急停是 **L2+B**（走路时可能要按住约 5 s，待实机核实）。碰一下摇杆或按键即人工接管，程序立刻让出控制并闭锁。
3. 急停会让机器人失去支撑倒下。第一次运动必须在吊架上。
4. 程序的自动保护只会“速度清零”，不会调用阻尼、零力矩、起立、切换模式；这些由人用遥控器做。
5. 不要在有台阶、坡道、玻璃墙、反光地面、未封闭落差的地方做首次测试；**5 mm 级的细绳和约 0.9 m 以内的矮小物体雷达看不可靠**。没有接深度相机时，解锁前由人确认脚前 1 m 没有东西。必须在玻璃或细绳附近走时，先用 `forbid` 把它们标成禁行区（第 8 节）。

## 1. 进程与机器

```
G1（PC1 运动控制，不开放）── DDS, eth0 ── PC2（Orin NX，机载）
                                        ├─ 适配进程   DDS ↔ 共享内存，运动许可       （Python 3.11+，CycloneDDS 0.10.5）
                                        ├─ 控制进程   里程计、局部地图、局部规划、安全门（Python 3.12，C++ 扩展）
                                        ├─ 建图进程   彩色地图、回环、全局规划、网页可视化
                                        └─ 相机进程   每台相机一个
```

| 地址（默认，待实机核实） | |
| --- | --- |
| PC1 | 192.168.123.161 |
| PC2（Orin NX） | 192.168.123.164 |
| MID-360 | 192.168.123.120 |
| 外接电脑 | 自设 192.168.123.99/24 |

域 0，网卡 `eth0`。**不要让 CycloneDDS 11.x 或默认 RMW 的 ROS 2 新版本进入机器人所在的网络**：它会让 0.10.x 的对端崩溃（本机用官方 C++ 库复现过）。

## 2. 安装（约 1 小时，机器人不需要上电）

```bash
git clone https://github.com/Nyarlathoteppppp/G1 && cd G1
sudo apt install git cmake make g++ libeigen3-dev
bash realtime/run.sh setup && bash realtime/run.sh build
uv pip install --python realtime/.venv/bin/python pyrealsense2       # 用 RealSense 时
bash realtime/run.sh test
```

再按 [g1-adapter.md](g1-adapter.md) 第 2 节建适配进程自己的环境，并设置 `export G1_DDS_PYTHON=<该环境>/bin/python`。

- 机载 Ubuntu 可能是 20.04（GCC 9、Python 3.8）。`uv` 会自带 Python 3.12。C++ 部分已用 GCC 9 交叉编译到 aarch64，里程计、规划、安全、行人共 61 项测试在 QEMU 模拟的 Cortex-A76 上全部通过；**在真实 Orin 上的速度没有测过**。
- 不要把编译产物从 x86 拷到 Orin。
- RealSense 在 Jetson 上要带逐帧元数据才有准确的曝光时刻，pip 包不一定支持；见第 4 步的检查，必要时按官方说明用 RSUSB 方式自行编译 librealsense。

## 3. 只读核实（机器人站在吊架上，电机可以不使能）

```bash
bash realtime/run.sh probe --iface eth0 --seconds 30 --out probe.md
```

逐项看报告，全部通过才继续：

| 检查 | 通过条件 |
| --- | --- |
| 雷达、雷达 IMU、lowstate 三个话题都在 | 频率约 10、200、≥ 20 Hz |
| 点云与 IMU 时间戳同源，抖动、丢失 | 同源；丢失 0 |
| 雷达 IMU 静止读数 | 模长 ≈ 1（单位 g），方向 ≈ (−0.051, 0, −0.999)，即倒装 |
| `mode_machine` | 5：29 自由度；4、6、23 等为锁腰或其他型号，见 [notes/g1-interfaces.md](https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/docs/realtime/notes/g1-interfaces.md) |
| 遥控器：关机再开机各看一次 | 在线比例随之变化。**若关机后仍显示在线，`remote_offline` 保护无效，不得进入第 7 步** |

把 `probe.md` 存档；它含设备信息，不要提交到公开仓库。

## 4. 相机

```bash
bash realtime/run.sh camera front.toml --create --size 1280 720      # 读出厂内参，写出描述文件
```

然后量出支架的实际位置与俯角，改 `front.toml` 的 `[pose]`（字段说明见 `realtime/sensors/camera_file.py`）。单独运行并查看状态：

```bash
bash realtime/run.sh camera front.toml &
bash realtime/run.sh status            # 控制、建图未启动时会报没有应答；先启动第 5 步更方便
```

| 状态字段 | 正常 |
| --- | --- |
| `stamps` | `device`。若为 `arrival`，说明没有逐帧元数据，时间戳会有几毫秒抖动，先解决再标定 |
| `exposure_ms`、`gain` | 曝光 ≤ 5；增益长期顶到上限说明太暗，补光或放宽曝光 |
| `lost_frames`、`frame_gap` | 几乎为 0；帧间隔 P99 小于两个周期 |
| `opened` | 1；不断增加说明线缆或供电有问题 |

**看脚前的深度相机（建议）。** 头部雷达看不到正前方约 0.86 m 以内的地面，开机时脚前若有矮物会直接踢上去（仿真 10 次里 8 次，其中 7 次摔倒）。原厂 D435i 朝下，正好补这一块：

```bash
bash realtime/run.sh camera head.toml --create --mount factory       # 文件里会带上 [source.depth]
```

- 只要深度、不要它的彩色时，在 `[source]` 里写 `color = false`，省下彩色流的 USB 带宽（1280×720、30 Hz 约 55 MB/s，按 YUYV 推算）。
- 两台相机一起用：`run --camera front.toml --camera head.toml`。只有一台可以带 `[source.depth]`，两台都带时程序会拒绝启动。
- 安装误差不用标定到位：程序用雷达看得见的地面在线扣除，走动几秒后 `status` 里 `near_field.state` 应为 `aligned`，`tilt_deg` 一般在 2 以内。

| `near_field.state` | 含义 | 处理 |
| --- | --- | --- |
| `silent` | 没有新的深度图，按只有雷达工作 | 查相机进程、线缆 |
| `waiting` | 两边还没有足够的共同地面 | 前方 1–2 m 留出空地，等几秒 |
| `aligned` | 正在使用 | – |
| `misaligned` | 与雷达地面差超过 4° 或 6 cm，没有使用 | 查支架是否松动、`--mount` 是否选错 |

## 5. Shadow Mode：推着或遥控着走，程序只看不动

```bash
# 终端 1：适配进程（只读 + 只记录）
bash realtime/run.sh adapter --iface eth0 --log commands.jsonl
# 终端 2：其余全部进程；网页在 http://<PC2>:8765
bash realtime/run.sh run --camera front.toml --viewer --host 0.0.0.0 --record logs/$(date +%m%d_%H%M) --autosave maps/live
```

网页没有登录，`--host 0.0.0.0` 只在隔离的机器人网络里用；否则用 SSH 端口转发。

启动后静止 3 s 让里程计定平，再由人遥控行走，依次确认：

1. `status` 里 `localised` 为真，网页上墙面笔直、不重影。
2. 走一圈回到起点（出发点贴胶带），地图里的位置误差：≤ 10 cm。真实 G1 公开录包上回环后约 1 cm。
3. 人从前面走过，出现动态障碍，走开后消失。
4. 机器人自己的手臂、身体不出现在障碍图里。出现时改 `config/g1.py` 的 `self_filter()`。
5. **站在落差或楼梯口前 2 m，网页上应显示不可通行。** 不通过就不要在有落差的场地继续。
6. 给一个 3 m 外的目标并解锁：`goto X Y`、`arm`。网页会写“指令只记录，不下发：原因…”。原因应只剩三条：`no_live_flag`、`no_confirmation`、`robot_not_registered`。检查 `commands.jsonl` 里的速度方向和大小是否合理。
7. 遥控器急停、推杆，各试一次，看 `reasons` 是否立即出现 `estop`、`remote_active`。

同时记录延迟：Ctrl-C 结束时 `--log DIR` 会写出各环节的 P50/P95/P99/最大值。要求：

| 量 | 门限 |
| --- | --- |
| 里程计 P95 | < 30 ms |
| 雷达帧结束 → 局部地图 P95 | < 100 ms |
| 总观测年龄 P95 | < 200 ms（仿真、x86 上为 138 ms） |
| 安全门抖动 P99 | < 10 ms |
| 连续 20 分钟丢帧 | < 0.1% |

## 6. 标定（每次拆装头部或摔倒后重做）

1. 量骨盆站立高度，填入 `config/g1.py` 的 `STANDING_PELVIS_HEIGHT`。
2. 腿部里程计比例：遥控直行 5 m，用卷尺量，与程序的腿部里程计比较。公开录包里比例不是 1；它只作“证人”使用，差 10% 以内可用。
3. 相机外参与时间：按 [calibration.md](calibration.md) 第 5 节，90 s 动作，写回 `front.toml`。
4. 验收：投影叠加图里墙角、门框、桌沿对齐，近处和远处都看。

运行中程序会持续检查相机有没有被碰歪，结果在 `status` 的 `cameras` 里，字段含义见 [calibration.md](calibration.md) 第 5.4 节。默认只报警：看到 `mounting or clock differ…` 或 `the images do not fit…` 时，地图颜色已经不可信，避障不受影响。停机检查支架，再重做上面第 3、4 步。

## 7. 第一次由程序驱动（需要授权）

前提：第 3–6 步全部通过；机器人负责人同意；吊架或 6 m × 6 m 平整空地；两人在场。

1. 写登记表、设确认变量、加 `--live`，步骤见 [g1-adapter.md](g1-adapter.md) 第 5 节。
2. 首次限速：`run` 加 `--max-speed 0.3 --max-turn 0.4`，规划和安全门同时生效（仿真 office 中指令最大值确为 0.3 m/s、0.4 rad/s，仍能到达）。
3. 按顺序做，每步都要通过：

| 顺序 | 动作 | 通过条件 |
| --- | --- | --- |
| a | 吊架上解锁、零速 10 s | 原地踏步或站立，不漂移；适配状态 `shadow: false` |
| b | 吊架上前进 0.2 m/s，2 s 后停 | 迈步方向正确。低于约 0.2 m/s 可能不迈步（待核实） |
| c | 吊架上运行中**拔网线**、kill -9 适配进程，各一次 | 0.5 s 内停止迈步。**不停就到此为止**：固件不执行 `duration`，不能用这条链路 |
| d | 吊架上 L2+B、推杆 | 立即让出，状态闭锁，需要重新解锁 |
| e | 空地前进 1 m、后退 0.5 m、左右转 90° | 与里程计相差 < 10% |
| f | 空地去 3 m 外的目标 | 到达 0.3 m 内 |
| g | 目标前放纸箱 | 绕开，离箱 ≥ 0.2 m |
| h | 人从侧面走近并站住 | 减速、停下，人走开后继续 |
| i | 测停车距离：0.3 和 0.5 m/s 各三次 | 填回 `SafetyConfig`；公开资料推算 0.5 m/s 约需 0.24 m 加反应距离 |

4. 全部通过后再去掉限速参数；默认规划 0.5 m/s、安全门 0.6 m/s。0.8 m 宽的门洞必须对中通过（机身连手臂约 0.55 m 宽）。

## 8. 日常使用

```bash
bash realtime/run.sh adapter --iface eth0 --live --robots robots.toml --log commands.jsonl     # 授权后
bash realtime/run.sh run --camera front.toml --viewer --map maps/office --autosave maps/live --record logs/today
bash realtime/run.sh goto 3.0 1.5        # 地图坐标，m
bash realtime/run.sh explore             # 没有地图时探索
bash realtime/run.sh arm                 # 解锁；disarm 上锁
bash realtime/run.sh save maps/office    # 存图，下次用 --map 继续
```

带旧地图启动时，机器人立即可用：运行中的地图从空白开始，旧地图放在一边；走动中认出自己在旧图里后，两张图自动合并。

- 认出之前（`status` 里 `localised` 为假），机器人不知道旧地图的坐标在哪，`goto` 会被拒绝。要按网页上当前显示的地图走，写 `goto X Y --here`。
- 合并后，已经给出的目标仍指向同一个实际地点，不会跳。
- 周围和旧地图差别太大（家具全搬了、门都关了）时会一直认不出，机器人照常建新图。这时存回同一目录，新旧两张图并排留在里面，以后认出来再合并。
- **两个一模一样的房间分不出来。** 只给其中一间建过图，却在另一间开机，会很快认错，之后存盘就把旧图弄坏了。建图时把门外的走廊也走进去；在这种楼里开机后先看网页上的位置对不对，再存回原目录。
- 要留底就把整个目录复制一份；目录里的子目录和 `maps.json` 是一套，不要单独挪动。
- 自动存盘的目录里若有上一次运行留下的图，启动时会改名为 `<目录>_before`，只留最近一次。电池耗尽后想接着用，就把它写进 `--map`。

**禁行区**：玻璃、细绳这类雷达看不可靠的东西，由人标出来。规划和安全门都不会让机器人进去；它随地图存盘，下次带旧地图启动、认出位置后自动生效。

```bash
bash realtime/run.sh forbid "glass wall" 2.0 -1.5 2.0 1.5            # 两个点是一条线，地图坐标，m
bash realtime/run.sh forbid pit 4 0 5 0 5 1 4 1                      # 三个以上的点是一片区域，按顺序写角点
bash realtime/run.sh allow pit                                       # 取消
```

- 坐标可以在网页上取：点一下地面，页面给出地图坐标；连点几处再复制成一行。
- 线的两侧各留 0.10 m，加上机身半宽。标完后在网页的“禁行区”图层里核对位置，再解锁。
- 机器人发现自己站在禁行区里时会停住，要用遥控器带出来。
- 还没认出旧地图时，旧地图里的禁行区**不生效**。这时要按当前地图标注，加 `--here`。
- 只在仿真里试过，没有上过真机；它不能代替现场看护。

命令的答复：

- 命令行最多等 2 s（`save` 60 s）。报了超时的 `goto`、`explore`、`find`、`arm` 就不会再执行，要重发；`cancel` 和 `disarm` 多晚都执行。
- `goto` 只收有限的坐标，且要在地图上或离机器人不超过 100 m；`save` 要写完整路径。
- 建图进程刚重启、还没收到第一帧雷达时，`goto`、`explore`、`find` 会被拒绝，等一秒重发；`cancel` 仍然有效，重启前的任务也一起取消。

### 按名字找东西（可选）

```bash
bash realtime/run.sh run --camera front.toml --viewer --detector ~/models/owlv2-base-patch16-ensemble --detector-python ~/venvs/torch/bin/python
bash realtime/run.sh find "fire extinguisher"      # 简短的英文名词短语
```

- 检测器是独立进程，权重（OWLv2，Apache-2.0）自行下载，不随仓库提供。每张图的耗时在 Orin NX 上没有测过，越慢找得越久，但不影响避障。
- 机器人先查记忆，再边探索边找；走到近处、至少两张图确认才算找到（`found`）。只有真能拍到那个位置的图才能用来否定它；被人挡住、或不在画面里时，机器人先去找别处，最后换个位置再看一次。
- 得分在 0.12 与 0.25 之间、两次都看不清、或走不到的候选，不会被说成“没有”：任务以 `unconfirmed` 结束，`status` 给出其中得分最高的位置和得分，由人判断。看遍了也没有任何候选才是 `not_found`；看过的表面不到 85% 时（例如过道太窄，转不了身）同样以 `unconfirmed` 结束，`status` 的 `looked_at` 是看过的比例。
- 只用第一个 `--camera` 找东西。挂得高的东西（钟、出口标志）只有相机视野上沿够得着才能确认；相机装得越朝下，能确认的高度越低。
- 与坐标目标一样需要先 `arm`。

### 学习规划器与另一台 GPU 机（可选）

检测器和 LingBot 局部规划器都可以放到局域网里的另一台机器上。那台机器只要 Python 3.12、NumPy、OpenCV 和模型自己的依赖，不用编译：

```bash
# GPU 机，在仓库根目录。图文件由 realtime/vision/export_onnx.py 导出
python -m realtime.vision.remote realtime.vision.lingbot_local:PlannerModel --host 0.0.0.0 --port 7802 \
    --args '{"backend": {"kind": "exported", "directory": "/data/lingbot_onnx"}}'
python -m realtime.vision.remote realtime.vision.open_vocabulary:DetectorModel --host 0.0.0.0 --port 7801 \
    --args '{"weights": "/data/owlv2-base-patch16-ensemble"}'
# 机器人
bash realtime/run.sh run --camera front.toml --viewer --path-model tcp://192.168.1.50:7802 --detector tcp://192.168.1.50:7801
```

- 装在同一台机器上时写目录：`--path-model /data/lingbot_onnx --path-model-python <装有 ONNX Runtime 或 OpenVINO 的解释器>`。没有权重时用 `--path-model route` 检查整条通路。
- **建议的路径默认只显示、只比较，不影响行走。** 网页用虚线画出，状态栏写明“可用”还是“过期、偏离、被挡”。加 `--follow-model` 才作为低权重参考。先看一段时间，确认建议大多可用、没有往障碍上指，再考虑打开。
- 从拍图到有答案超过 1.6 s 就作废。推理要在 0.8 s 以内才跟得上行走，本机 CPU 做不到。
- 链路没有加密，也没有口令：只在自己的局域网里用，不要把端口开到外网。默认只监听本机，`--host 0.0.0.0` 才接受别的机器。
- 两边的代码版本要一致，不一致时 `status` 里会写明。`status` 的 `path_model` 和检测器一项给出链路往返、每张图的大小、推理耗时、断线次数。

停机：`disarm` → 遥控器接管让机器人站定 → Ctrl-C 结束 `run`（带 `--save` 时等它写完；216 万个体素在开发机上约 5 s，Orin NX 未测）→ Ctrl-C 结束适配进程 → 遥控器让机器人坐下或挂上吊架 → 断电。

## 9. 出问题时程序会怎么做

| 情况 | 行为 | 人要做什么 |
| --- | --- | --- |
| 传感器断流 ≤ 2 s | 停下，恢复后自动继续 | 不用管；反复出现就查网线 |
| IMU 消息一直在来，状态却停在 `imu_timeout` | 停着，不会自己恢复：传输变慢了，或传感器时钟在断流时被往回拨 | 查网线和负载；重启适配进程 |
| 断流 > 2 s | 停下，里程计重新开始；原地图放到一边，认出后合并；目标取消 | 等 `localised` 变为真，确认网页上位置正确，重新 `arm` 并给目标 |
| 定位不确定（长走廊、空旷处） | 减速到 0.3 m/s，再差就停 | 遥控到有特征的地方 |
| 急停、人工接管、指令不被执行、倾斜过大 | 闭锁 | 查明原因，重新 `arm` |
| `run` 主程序被杀，或终端、SSH 断开 | 所有子进程随之正常退出，指令归零（仿真整机：强杀主程序后 0.04 s） | 重新启动；想让它在断线后继续跑，用 `nohup` 或 `tmux` |
| `run` 被启动第二次 | 第二个立即报错退出，不碰第一个的通道和自动存盘 | 先结束第一个 |
| 建图进程崩溃 | 沿当前路线再走最多 5 s 后停；进程自动重启，读回自动存盘和任务 | 不用管；若出现 `<自动存盘目录>_failed_…`，说明那份存盘读不了，请留着供查 |
| 控制进程崩溃 | 指令过期，适配进程发零速；进程自动重启，其余同“断流 > 2 s” | 同上 |
| 适配进程崩溃或断电 | 靠固件的 `duration` 停下（第 7 步 c 必须验证过） | 遥控器接管，重启适配进程，重新 `arm` |
| 相机断开 | 地图不再上色，行走不受影响，自动重连 | 查线缆 |
| 相机被碰歪、时钟跳变 | 走动中约半分钟到一分钟后报警，颜色错位；行走不受影响 | 停机查支架，重标；`--camera-monitor adopt` 可自动换用估计值 |
| 深度相机断开或装歪 | 停用并在网页上提示；已看见的矮物仍留在局部地图里，新的只能靠雷达 | 重新起步前确认脚前没有东西 |
| 目标到不了 | 停下，状态 `failed`，网页显示原因 | 换目标 |
| GPU 机关机、无线断开 | 定位、避障、已有的目标照常；没有新的建议路径和检测结果。约 1 s 后发现并开始重连，恢复后约 0.5 s 有新答案 | 不用管；反复出现就查 `status` 里的 `link_ms_p50_p95` |
| 检测器崩溃或卡住 | 自动重启；找物任务从最后一张图起最多等 90 s，然后报告 `unconfirmed`；其余功能不变 | 查 `status` 里检测器的状态 |
| 运行变慢 | 观测年龄超限时减速或停 | 关掉可视化、录制，查 `tegrastats` |

## 10. 出事故后保留什么

`--record` 的目录（传感器与全部决策，满 512 MB 分段）、`commands.jsonl`、`--log` 目录、`probe.md`、当时的 git 提交号。`bash realtime/run.sh info <目录>` 查看频率与延迟，`run --replay <目录> --viewer` 重放。录制内容含真实场地的点云与图像，不要上传。

## 11. 实机核实清单

按风险从低到高做。前一组没有全部完成，不做后一组。每完成一项就记下结果。

**只读**

- [ ] 第 3 节全部
- [ ] 计算机：JetPack、内存与 CPU 余量、`bench lio_bag` 的单帧耗时
- [ ] 雷达 IMU 与点云的时间差是否仍为 8.7 ms（`probe` 报告；录包 `bench lio_bag --offset` 扫描）
- [ ] 腰部型号与零位：腰转 30° 时地图不转
- [ ] 机身、手臂、支架在点云里的位置，自滤除是否干净；加装相机后雷达视场有没有被挡
- [ ] 行走时加速度峰值是否超过雷达 IMU 的 ±4 g 量程（公开录包里有截断）
- [ ] 前视相机元数据、丢帧、与雷达的时间差是否稳定（断电重启三次，每次 < 2 ms）
- [ ] 玻璃门、镜面、黑色家具、细绳在局部地图里的样子
- [ ] 深度相机：`near_field.state` 为 `aligned`，`tilt_deg` 与重启前后一致；脚前 0.5 m 放 10 cm 高的纸盒，网页上应显示障碍，拿走后几秒内消失；走动时自己的脚和手不出现；在反光地面上看有没有凭空的落差或障碍
- [ ] 连续运行 1 小时：内存、温度、丢帧

**吊架上（会动）**

- [ ] 第 7 节 a–d
- [ ] `SetVelocity` 在 500、501、801 下是否都执行；超时的请求会不会迟到执行
- [ ] 遥控器与程序同时下发时谁优先；L2+B 是否要按住

**地面上（会动）**

- [ ] 第 7 节 e–i
- [ ] 最小有效速度、最大稳定转速、停车距离
- [ ] 10 个以上随机目标的到达率、离障碍最近距离；与仿真结果并列写入 [../../BENCHMARKS.md](../../BENCHMARKS.md)
