# 宇树 G1 传感器与控制接口核查笔记

> 核查日期 2026-12-23。只记录能给出来源的事实；没有接触真机，**所有实验都是本机仿真或本机回环**。证据标记：
> **[源码]** 官方源码可见；**[实验]** 本机实际运行；**[仓库实测]** 本仓库以前在真机上测到并已入库；**[论文]** 论文声称；
> **[官方文档·二手]** `support.unitree.com` 页面的搜索引擎摘要（该站从本机打不开，没看到原文）；**[文档镜像·二手]** 第三方文档镜像 `unidocs.2vzdtw8.duckdns.org` 的搜索摘要（同样打不开）；**[二手]** 其他第三方转述或用户报告；**[推断]** 由前几类推出；**待实机核实** 查不到。

## 0. 结论速览

**控制**
1. 高层走路只需要一个接口：DDS RPC 服务 `sport` 的 `SetVelocity(vx, vy, wz, duration)`（API 7105，m/s、m/s、rad/s、s）。`duration` 是源码里唯一能看到的看门狗，默认 1 s；`Move(..., continous_move=True)` 会把它设成 10 天，**必须禁用**。端到端仿真：客户端崩溃后，0.5 m/s 下 0.4 s 有效期多走 0.33–0.37 m，1 s 多走 0.59 m，continous 不停（2.3、8.5 节）。
2. **返回 0 不等于在走**：有用户报告新固件 FSM 802 下指令被接受但不执行。必须把 FSM 白名单做成配置，并用里程计核对（2.4 节）。请求可能静默丢失，要周期重发（7.2 节）。
3. 遥控器 **L2+B = 阻尼 = 急停，机器人会倒**；官方 PDF 写运控状态下要长按 5 s，反应时间待实机核实（5.1 节）。软件自动保护只应“速度清零”，不应自动 Damp。

**传感器**
4. 雷达、D435i、躯干 IMU 都固定在 `torso_link` 上，外参是常量，不受腰、腿影响。名义 `T_mid360_d435` 见 3.3 节；雷达倒装体现为 URDF 的 roll = π。例外是 2026-09 的 G1+（头可动）。
5. **原厂头部相机俯角 47.6°（官方 URDF），看不到水平方向**：地面只覆盖前方 0.5–2.5 m，大厅里只有约 11% 的雷达点能着色，而且全是地面（3.4 节）。要做彩色建图和 RGB 语义导航，**必须加装或重装一台接近平视的相机**。这是目前最重要的硬件结论。
6. 雷达数据应订阅原厂 DDS 话题 `rt/utlidar/cloud_livox_mid360` / `imu_livox_mid360`；用 Livox SDK 直连会抢走原厂服务的数据（雷达只有一个单播目的地址）。雷达 IP 192.168.123.120，PC2 是 192.168.123.164（4.3、7.3 节）。
7. 三个容易错的约定：Unitree 四元数是 **wxyz**；躯干/骨盆 IMU 加速度 m/s² 而 MID-360 IMU 是 **g**；Unitree IMU 消息**没有时间戳**，所以激光惯性里程计应以 MID-360 内置 IMU 为主（4.2、4.4 节）。

**软件环境**
8. **禁止 CycloneDDS 11.x 进入机器人 DDS 域**：本机实测它会让 0.10.2 的对端（含官方 C++ 库）段错误。在 Python 3.12 上直接 `pip install cyclonedds` 得到的就是 11.x；ROS 2 Lyrical/Rolling 也是 11.x，Humble/Jazzy/Kilted 是 0.10.x（7.1、8.2 节）。安全做法：独立的 Python 3.10 + 0.10.2 适配进程，或在 3.12 里源码编译 0.10.5（8.4 节）。
9. 只有 **EDU** 开放二次开发；本项目机器是 EDU + Orin NX 16 GB。

**没有真机时**
10. 官方预训练策略在 MuJoCo 里 40–100 倍实时、不跌倒（vx 0.5 → 0.476 m/s，wz 0.5 → 0.468 rad/s），附录 A 给出不依赖 torch 的完整代码。
11. 用官方 `Server` 类做假 `sport` 服务 + 该策略，**未改动的官方 `LocoClient` 可以闭环驱动仿真机器人**（8.5 节）。`unitree_mujoco` 只支持低层控制，测不了高层接口（8.6 节）。

**查不到、不要编造**：`SetVelocity` 上限、`SetSpeedMode` 档位、坡度/台阶能力、duration 到期后的真实动作、遥控器与 SDK 的优先级。宣传册只写“移动速度 2 m/s”。核实办法见第 9 节。

## 1. 本仓库里已经实测过的 G1 事实

| 事实 | 数值 | 来源 | 备注 |
| --- | --- | --- | --- |
| 机型与机载计算 | G1 **EDU**，Jetson **Orin NX 16 GB** | `docs/early-experiments.md:11` | 系统可见约 15 GiB 共享内存（同文件第 47 行附近“当时的后续验证计划”第 4 条） |
| DDS 网卡名 | 在机载计算机上 `ChannelFactoryInitialize(0, "eth0")` | `states.py:9` | 说明 domain id = 0，机载侧网卡是 `eth0` |
| `rt/state_estimator/odom_torso` | `nav_msgs::msg::dds_::Odometry_`，约 51 Hz | `states.py:12,19-20`；`docs/early-experiments.md:25` | 官方 SDK 源码里没有这个话题名（见 4.1 节），属于固件侧话题 |
| `rt/state_estimator/odom_pelvis` | `nav_msgs::msg::dds_::Odometry_`，约 51 Hz | `states.py:13`；同上 | 同上 |
| `rt/state_estimator/fusion_odom`、`fusion_odom_torso` | 约 5 s 内 **0 条** | `states.py:14-15`；`docs/early-experiments.md:25` | 话题名存在于脚本，但当时没有发布者（原厂雷达驱动/SLAM 处于关闭状态） |
| `rt/secondary_imu` | `unitree_hg::msg::dds_::IMUState_`，回调约 1044 Hz | `states.py:16,19`；`docs/early-experiments.md:25` | 躯干 IMU |
| `rt/odommodestate` | `unitree_go::msg::dds_::SportModeState_`，脚本订阅过 | `states.py:17,19` | 频率没有写进公开记录，**待实机核实** |
| MID-360 原始 UDP | 30.47 s 内 63,483 包 × 96 点 = 6,094,368 点（≈ 200,012 点/s，≈ 2,083 包/s） | `docs/early-experiments.md:13,21` | 单包 1,380 字节 = 36 字节头 + 96 × 14 字节（`pack.py:26-27`），即 Livox-SDK2 高精度笛卡尔包 |
| MID-360 内置 IMU | 6,094 条 / 30.47 s ≈ 200 Hz；单包 60 字节 = 36 + 6×float32（先陀螺 rad/s 后加计 g） | `docs/early-experiments.md:23`；`pack.py:13-14` | |
| MID-360 原厂 DDS 点云 | `frame_id = livox_frame`，PointCloud2，`point_step = 22`，字段 x,y,z,intensity(float32)、ring(uint16)、time(float32，帧内偏移，**单位 ns**) | `fusion/lidar/capture.py:12,41-70`；`fusion/lidar/README.md:27` | 每帧约 100 ms（代码取 +50 ms 为帧中点），4,996 帧 |
| MID-360 原厂 DDS IMU | `sensor_msgs::Imu` CDR 共 324 字节，`frame_id = livox_frame`，角速度 rad/s，加速度单位 **g**（需乘 9.80665） | `fusion/lidar/capture.py:80-88,143,156` | `docs` 示例用 `--imu-delay-ms 5`（离线标定得到的 +5 ms 时差） |
| 雷达安装 | **倒装** MID-360 | `fusion/lidar/README.md:27` | 与官方 URDF 一致，见 3.2 节 |
| 雷达离地高度 | 站立行走录制起始 **1.235 m**；静态坐姿/低位扫描 0.433 m | `fusion/results/README.md:26`；`docs/early-experiments.md:36-40` | 与 URDF 推算值相差 7 mm，见 3.4 节 |
| 头部相机 | RealSense **D435i**，RGB 可取；深度 640×480@30 实测约 29.1 Hz，末帧非零深度 79.7 % | `docs/early-experiments.md:24`；`depth.py` | 用 `pyrealsense2` 直连（USB），不是走 DDS |
| 雷达独占问题 | 采样时把原厂雷达驱动和 SLAM 服务关掉，用 Livox SDK 单独收原始包，结束后**恢复了雷达的接收地址** | `docs/early-experiments.md:27` | 直接证明 MID-360 的点云目的 IP 是单播配置，用户程序与原厂服务会抢同一个目的地址 |

## 2. 高层运动接口 LocoClient（源码确认）

源码版本：`unitree_sdk2` 30c53f3（2026-12-23）、`unitree_sdk2_python` 814556d（2026-09-21）、`unitree_ros2` 668d1ec（2026-07-02）。下文路径省略仓库根目录：
`SDK2/` = `/home/user/ref/unitreerobotics/unitree_sdk2/`，`PY/` = `.../unitree_sdk2_python/`，`ROS2/` = `.../unitree_ros2/`，`MJ/` = `.../unitree_mujoco/`。

### 2.1 传输层

- 服务名 **`sport`**，API 版本 `1.0.0.0`（`SDK2/include/unitree/robot/g1/loco/g1_loco_api.hpp:11,14`；`PY/unitree_sdk2py/g1/loco/g1_loco_api.py:6,12`）。
- 旧固件（ai_sport < 8.2.0.0）的服务名是 `loco` [文档镜像·二手]。所有调用都返回 3102 时先查固件版本。
- 不是 ROS service，而是两个普通 DDS 话题：请求 `rt/api/sport/request`（`unitree_api::msg::dds_::Request_`），应答 `rt/api/sport/response`（`Response_`）（`SDK2/include/unitree/robot/channel/channel_namer.hpp:10-12`；`PY/unitree_sdk2py/core/channel_name.py:13-34`；ROS2 侧同名去掉 `rt/`：`ROS2/example/src/include/g1/g1_loco_client.hpp:47`）。**任何能进同一 DDS 域的进程都能发**，应答对所有客户端广播，靠 `header.identity.id` 匹配。
- Lease 关闭（`Client(LOCO_SERVICE_NAME, false)`，`g1_loco_client.hpp:14`），所以**没有控制权仲裁**：遥控器、App、多个程序都可以同时下发速度，后到的覆盖先到的 [推断，仲裁逻辑在机器人固件内，源码不可见]。
- 请求体 `parameter` 是 JSON 字符串。速度：`{"velocity":[vx,vy,omega],"duration":1.0}`（`g1_loco_api.hpp:57-74`）；其余标量：`{"data": x}`。
- 客户端默认超时 **1 s**（C++ `client_base.hpp:14` `ROBOT_CLIENT_TIMEOUT = 1000000` us；Python `rpc/client_base.py:20`）。官方示例设 10 s（`example/g1/high_level/g1_loco_client_example.cpp:54`、`g1_loco_client_example.py:75`）。ROS2 版写死 5 s（`ROS2/example/src/include/common/base_client.hpp:47`）。`Call` 是**阻塞**的，做 10–20 Hz 速度环时必须单独线程，或自己构造 `policy.noreply = true` 的请求。

### 2.2 API 表

| API ID | C++ 方法 | Python 方法 | 参数 / 单位 | 说明 |
| ---: | --- | --- | --- | --- |
| 7001 | `GetFsmId(int&)` | `GetFsmId() -> (code, id)` | — | 当前 FSM |
| 7002 | `GetFsmMode(int&)` | 注册了但**没有封装方法** | — | |
| 7003 | `GetBalanceMode(int&)` | 同上 | — | |
| 7004 | `GetSwingHeight(float&)` | 同上 | m [推断] | |
| 7005 | `GetStandHeight(float&)` | 同上 | m [推断] | |
| 7006 | `GetPhase(vector<float>&)` | 同上 | — | 源码注明 deprecated |
| 7100 | `_fsm_api(json, out)`；`GetMimicMotion` 用 `{"fsm_id":550,"api_id":1}` | **无** | JSON | 新增；播放动作用 `SetFsmId(550xxx)` |
| 7101 | `SetFsmId(int)` | `SetFsmId(int) -> code` | FSM ID | 见 2.4 |
| 7102 | `SetBalanceMode(int)` | `SetBalanceMode(int) -> code` | 0 / 1 | 0 = BalanceStand，1 = ContinuousGait（原地持续踏步）（`g1_loco_client.hpp:238-240`） |
| 7103 | `SetSwingHeight(float)` | **无封装**（只注册） | m [推断] | |
| 7104 | `SetStandHeight(float)` | `SetStandHeight(float) -> code` | m [推断]；`HighStand` 传 UINT32_MAX、`LowStand` 传 0（`:228-230`），说明服务端会夹到内部上下限 | |
| 7105 | `SetVelocity(vx, vy, omega, duration=1.f)` | 同名，返回 code | m/s, m/s, rad/s, **s** | 见 2.3 |
| 7106 | `SetTaskId(int)` | 同名 | 0 挥手 / 1 转身挥手 / 2,3 握手 | 手臂动作 |
| 7107 | `SetSpeedMode(int)` | 同名 | 整数档位，含义源码无注释 → **待实机核实** | |
| 7110 | `SwitchToUserCtrl()` | 同名 | — | 切到用户低层控制，用户随后发布 `rt/user_lowcmd`（`g1_userctrl_dds_example.cpp:13,138`）。导航不需要，**不要调用** |
| 7111 | `SwitchToInternalCtrl(mode)` | 同名 | LAST 0 / PASSIVE 1 / WALKRUN 2（`g1_loco_api.hpp:39-41`） | 从用户控制切回 |

高层封装（`g1_loco_client.hpp:213-245`）：`ZeroTorque`=FSM 0，`Damp`=1，`Squat`=2，`Sit`=3，`StandUp`=4，`Start`=500，`StopMove`=`SetVelocity(0,0,0)`，`Move(vx,vy,vyaw[,continous_move])`。

### 2.3 速度指令的持续时间语义（最重要）

- `SetVelocity(..., duration=1.0)`：指令附带有效期，单位秒，默认 1 s。`Move(vx,vy,vyaw)` 默认 `continous_move=false` → duration = 1 s（`g1_loco_client.hpp:164,232-236`；`PY g1_loco_client.py:71,151-153`）。
- `continous_move=true` → duration = **864000 s（10 天）**（`:233`；Python `:152`）。这等于关掉唯一可见的看门狗，**适配层必须禁止**。
- 到期后机器人自动停：接口形态（带 duration 参数）支持这一点，文档也写“速度指令默认生效 1 s，行为可由 ContinuousGait 改变”[文档镜像·二手]，但服务端实现不在 SDK 里 → **待实机核实**（第 9 节第 12、13 项）。
- 设计含义：适配层以 10–20 Hz 重发，`duration` 取 0.3–0.5 s，进程崩溃/断网时最多再走 `v × duration`。例如 0.5 m/s × 0.4 s = 0.2 m（外加制动距离）。端到端仿真里，客户端突然静默后共走 0.33–0.37 m（duration 0.4）、0.59 m（1.0），`continous_move` 则一直不停（8.5 节）。

### 2.4 FSM ID

| ID | 名称 | 来源 |
| ---: | --- | --- |
| 0 | ZeroTorque（全身失力） | `g1_loco_client.hpp:224` |
| 1 | Damp（阻尼）/ PASSIVE | `:214`；`g1_userctrl_dds_example.cpp:97-98` 里 `fsm_id != 1` 打印 “not PASSIVE” |
| 2 | Squat（位控下蹲） | `:218` |
| 3 | Sit（坐下） | `:220` |
| 4 | StandUp（锁定站立） | `:222` |
| 500 | Start：主运控（常规走路） | `:216` |
| 501 | 主运控，腰部 3 自由度版本（文档名 “Walk Motion-3Dof-waist”） | [文档镜像·二手]；源码只在手臂动作错误码注释里出现：`g1_arm_action_error.hpp:12` “only supported in fsm id {500, 501, 801}” |
| 801 | 走跑运控（文档名 “Run”） | [文档镜像·二手]；同上 `:12-14` “in the state 801 ... only supported in the fsm mode {0, 3}” |
| **802** | 29DoF 的 ai_sport 8.6.x 之后，走跑运控由 801 改为 802 | [文档镜像·二手]；**用户报告**：固件 1.5.3 上按 R2+A 进入 802，此时 `SetVelocity`、`SetFsmId(500)` 都返回 0 但机器人不动；另有人用 `SetFsmId(501)` 切出后 0.2 m/s 能走，过程中有踉跄（`unitree_sdk2_python` issue #170，宇树未回复）[二手] |
| 702 | Lie2StandUp（躺→站，脸朝上、硬地面） | `PY g1_loco_client.py:128-129`；示例注释 `g1_loco_client_example.py:115` |
| 706 | Squat2StandUp / StandUp2Squat（同一个 ID 互切） | `PY g1_loco_client.py:125-126,134-135` |
| 550 | 动作模仿（mimic），用 `SetFsmId(550<motion_api_id>)` 触发 | `g1_loco_client.hpp:293-296` |

**切到走路状态的官方顺序没有写在源码里**（只有示例：Damp → 等 0.5 s → 706）。导航程序不应负责起立，应由操作员用遥控器完成，程序只在 `fsm_id` 属于**可配置的白名单**（默认 {500, 501}）时才允许下发速度，并且必须用里程计确认机器人真的在动。

### 2.5 返回码

- 0 成功；客户端侧 3001 未知、3102 发送失败（Python：对端没匹配到时最多等满 timeout 再返回它）、3103 API 未注册、3104 超时、3105 api_id 不匹配、3106 数据错、3107 lease 失效；服务端 3201–3207（3203 未实现、3204 参数错、3205 被 lease 拒绝）（`SDK2/include/unitree/robot/internal/internal_error.hpp:10-25`）。
- Loco 专用：7301 LocoState 不可用、7302 非法 FSM ID、7303 非法 task ID（`g1_loco_error.hpp:9-12`）。R1 还有 7304，G1 没有。
- **返回 0 只代表服务端受理**，不代表机器人已经在走（802 的用户报告就是例子）。

### 2.6 C++ 与 Python 差异（会咬人的）

1. Python 的 `Damp/Start/StopMove/Move/ZeroTorque/...` **没有 return**，错误码被吞掉（`g1_loco_client.py:119-170`）。适配层应只用 `SetVelocity` / `SetFsmId`，自己检查 code。
2. Python 没有 `GetFsmMode/GetBalanceMode/GetSwingHeight/GetStandHeight/SetSwingHeight/SwitchMoveMode/ContinuousGait/GetMimicMotion`；`BalanceStand(balance_mode)` 需要参数而 C++ 不需要。
3. Python 用 706/702 起蹲，C++ 只有 2/3/4。
4. Python `RequestFutureQueue.Remove` 写成 `if id in self.__data`（内建函数 `id`，恒假），**超时请求永远不会被清理**，长时间断连重试会缓慢泄漏内存（`PY/unitree_sdk2py/rpc/request_future.py:43-46`）。
5. Python 写入前若无匹配订阅者会 `sleep(0.1)` 轮询直到 timeout（`PY/unitree_sdk2py/core/channel.py:130-141`），机器人掉线时每次调用阻塞约 1 个 timeout。
6. Python 端回调线程 + BQueue，C++ 端原生线程；高频订阅（500 Hz–1 kHz 的 `lowstate`）用 Python 会明显吃 CPU → 订阅 `rt/lf/lowstate`。

### 2.7 速度上限

- G1 的 `LocoClient` 源码和注释里**没有任何速度上限**（对照：同仓库轮式底盘 G1-D 的 `AgvClient` 明确写了 vx ±1.5 m/s、wz ±0.6 rad/s，`SDK2/include/unitree/robot/g1/agv/g1_agv_client.hpp:29-48`，那是**另一款机型**，不能套用）。
- 官方 Python 示例只用 0.3 m/s、0.3 rad/s（`g1_loco_client_example.py:92-97`）。
- 结论：上限、加速度限制、`SetSpeedMode` 档位对应关系 → **待实机核实**；宣传册写 2 m/s（6.1 节）。搜索引擎常把 Go2 的 `vx ∈ [-2.5, 3.8] m/s` 当成 G1 的，**不要用**。

### 2.8 MotionSwitcherClient

- 服务名 `motion_switcher`，API 版本 `1.0.0.1`；1001 CheckMode → `{"form","name"}`，1002 SelectMode(name)，1003 ReleaseMode，1004/1005 Silent（`SDK2/include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp:15-29`，C++ 类在 `b2` 命名空间下但 G1 共用；`PY/unitree_sdk2py/comm/motion_switcher/motion_switcher_client.py`；ROS2 `example/src/include/g1/g1_motion_switch_client.hpp`）。Python 版只封装了 1001–1003。
- 错误码 7001–7009（`motion_switcher_error.hpp:12-20`），与 LocoClient 的 API ID 数字撞车，别混淆。
- 用途：`ReleaseMode()` **释放主运控**，此后 `sport` 服务失效、机器人失去站立平衡，只有做低层 `rt/lowcmd` 控制时才用。**导航适配层只允许 `CheckMode()`，禁止 Select/Release。**

## 3. 坐标系与外参（官方 URDF，源码确认）

来源：`unitreerobotics/unitree_ros` 743b282（2026-12-21）`robots/g1_description/`，共 23 个 `.urdf`。提取脚本 `urdf_frames.py`、计算脚本 `extrinsics.py`（只用标准库），放在 `/tmp/claude-0/s/952302915169/scratchpad/g1if/scripts/`（临时目录，核心公式抄在 3.3）。

### 3.1 传感器安装原文（逐字）

| 关节（fixed） | 父 → 子 | 现行版本 xyz | 现行版本 rpy | 已弃用版本（mode_machine 1/2/3，以及 `g1_dual_arm`） |
| --- | --- | --- | --- | --- |
| `mid360_joint` | torso_link → mid360_link | `0.0002835 0.00003 0.428434` | `3.141592653589793 0.05112069379091391 0` | `0.0002835 0.00003 0.40618`，rpy `0 0.04014257279586953 0`（**没有倒装**） |
| `d435_joint` | torso_link → d435_link | `0.0576235 0.01753 0.42987` | `0 0.8307767239493009 0` | z 为 `0.41987`，rpy 相同 |
| `imu_in_torso_joint` | torso_link → imu_in_torso | `-0.03959 -0.00224 0.14792` | `0 0 0` | z 为 `0.13792` |
| `imu_in_pelvis_joint` | pelvis → imu_in_pelvis | `0.04525 0 -0.08339` | `0 0 0` | 相同 |
| `head_joint` | torso_link → head_link | `0.0039635 0 -0.044` | `0 0 0` | z 为 `-0.054` |
| `waist_yaw_joint`（29DoF） | pelvis → waist_yaw_link | `0 0 0`，±2.618 rad | — | 相同 |
| `waist_roll_joint` | waist_yaw_link → waist_roll_link | `-0.0039635 0 0.044`，±0.52 rad | — | z 为 0.035 |
| `waist_pitch_joint` | waist_roll_link → torso_link | `0 0 0`，±0.52 rad | — | z 为 0.019 |

“现行版本”= `g1_23dof_rev_1_0`(mode_machine 4)、`g1_29dof_rev_1_0`(5)、`g1_29dof_lock_waist_rev_1_0`(6)、`*_with_hand_rev_1_0`、inspire 两款、`mode_10/11/12/13/14/15/16/18`、`g1_comp`：**传感器外参完全相同**。逐文件统计：23 个 `.urdf` 中 17 个倒装且 `mid360_joint` 数值一字不差，5 个旧版正装（`g1_23dof`、`g1_29dof`、`g1_29dof_lock_waist`、`g1_29dof_with_hand`、`g1_dual_arm`），`g1_pl` 用另一套命名（`lidar_reference_joint`）。

### 3.2 必须知道的几件事

1. **倒装体现在 rpy 的 roll = π**，与本仓库实测“倒装”一致。用了旧 `g1_29dof.urdf` 会得到正装外参，点云上下颠倒 → **不要用 mode_machine 1/2/3 的旧 URDF**。`unitree_rl_gym` 自带的 `g1_12dof` 等模型是另一份拷贝，不能当外参来源（见第 8 节）。
2. **雷达、D435、躯干 IMU、头壳全部固定在 `torso_link` 上**，头部没有关节（23 个文件里除 `g1_pl`、`g1_comp` 外都没有 neck/head 活动关节）。因此雷达-相机外参是**常量**，不随腰和腿变化；腰关节只影响 `T_pelvis_torso`。
3. 例外：`g1_pl`（“G1+ 31DoF”，mode_machine 23，README 注明 2026-09-23 的上身）有 `neck_pitch_joint`（-0.436…0.628 rad）和 `neck_yaw_joint`（±2.007 rad），雷达与相机挂在活动的 `head_link` 上；`g1_comp` 有头部舵机 + D455。**本项目的机器型号需读 `rt/lowstate.mode_machine` 确认**（App 里：Device → Data → Robot → Machine Type，出处 README）。
4. 腰的影响：雷达在腰轴上方约 0.43 m，腰 pitch/roll 每转 1° 雷达水平移动约 7.5 mm。以 **torso_link 作为融合与定位的主坐标系**（不是 pelvis），行走导航时再用腰关节角换到 pelvis。23DoF 或锁腰版只有 yaw（±2.618 rad）。
5. D435 光轴向下俯 47.6°。`d435_link` 是机体约定（x 前 y 左 z 上），用到像素投影前要乘光学系旋转 `rpy = (-π/2, 0, -π/2)`。

### 3.3 T_mid360_d435 推算值（名义值，未标定）

`T_a_b` 表示把 b 系的点变到 a 系；`T_mid360_d435 = inv(T_torso_mid360) · T_torso_d435`，URDF `R = Rz(yaw)·Ry(pitch)·Rx(roll)`。

```
T_torso_mid360 : t=(0.000284, 0.000030, 0.428434)  q_xyzw=(0.999673, 0, -0.025558, 0)
T_torso_d435   : t=(0.057624, 0.017530, 0.429870)  q_xyzw=(0, 0.403545, 0, 0.914960)
T_mid360_d435(link)          : t=(0.057192, -0.017500, -0.004364)  q_xyzw=(0.924974, 0, 0.380029, 0)
T_mid360_d435(depth optical) =
   [ 0.0000000 -0.7030348  0.7111554  0.0571917]
   [ 1.0000000  0.0000000  0.0000000 -0.0175000]
   [ 0.0000000  0.7111554  0.7030348 -0.0043641]
T_d435(depth optical)_mid360 =   # p_cam = T · p_lidar，直接用于投影
   [ 0.0000000  1.0000000  0.0000000  0.0175000]
   [-0.7030348  0.0000000  0.7111554  0.0433113]
   [ 0.7111554  0.0000000  0.7030348 -0.0376041]
T_imu_in_torso_mid360 : t=(0.039873, 0.002270, 0.280514)  q_xyzw=(0.999673, 0, -0.025558, 0)
T_pelvis_mid360（腰角=0） : t=(-0.003680, 0.000030, 0.472434)，旋转同 T_torso_mid360
基线 |lidar - camera| = 0.060 m
```

- `d435_link` 对应左 IR（深度原点）还是外壳中心，URDF 没说明 → 待核实。y=+0.0175 m 与 RealSense 官方 URDF 的 `d435_cam_depth_py = 0.0175` 相同（`realsense-ros` `realsense2_description/urdf/_d435.urdf.xacro:55`），**[推断] 它就是深度/左 IR 原点**。同一文件 `:36,152` 给出彩色相机再偏 +15 mm(y)，但应以 `pyrealsense2` 读出的 `depth→color` 外参为准，不要用名义值。
- 名义值误差量级：装配公差若为 0.5°，在 3 m 处约 26 mm，1920 px 级分辨率下约 10 px 量级 → 必须做一次在线/离线外参标定，名义值只作初值。
- `T_imu_in_torso_mid360` 是 URDF 的躯干 IMU（`rt/secondary_imu`），**不是** MID-360 内置 IMU。MID-360 内置 IMU 的外参见第 4.4 节。

### 3.4 视场重合：原厂头部相机几乎只能看地面（几何计算，影响重大）

计算脚本 `fov_overlap.py`：URDF 安装位姿 + 厂家标称视场（D435i 彩色 69°×42°、深度 87°×58°，realsenseai.com；MID-360 垂直 -7°…+52°，https://www.livoxtech.com/mid-360/specs），躯干直立、平地。相机高 1.244 m，雷达高 1.242 m（骨盆 0.77 m 取自第 8.1 节仿真行走高度；**与本仓库实测站立雷达高 1.235 m 相差 7 mm，互相印证**）。

| 传感器 | 俯仰覆盖（相对水平） | 地面可见范围（正前方） | 看墙的最高点：距离 1 / 1.5 / 2 / 3 m |
| --- | --- | --- | --- |
| D435i 彩色（原厂 47.6° 俯角） | -26.6° … -68.6° | 0.49 – 2.48 m | 0.74 / 0.49 / 0.24 / 0 m |
| D435i 深度 | -18.6° … -76.6° | 0.30 – 3.70 m | 0.91 / 0.74 / 0.57 / 0.23 m |
| MID-360（倒装，含 2.9° 前倾） | 正前 +4.1° … -54.9°；正后 +9.9° … -49.1° | 前方 **0.87 m 以内是盲区**，后方 1.08 m | — |

单帧投影统计（按立体角均匀的雷达射线，忽略自身遮挡）：10×8×3 m 大厅里只有 **11.2%** 的雷达点落进彩色图像，其中 **100% 是地面**，距离中位数 1.95 m、p95 2.8 m；2 m 宽走廊里也是 11.2%，86% 是地面，着色最高点 0.55 m。

含义：
1. **只靠原厂头部相机，无论融合算法多好，墙面、桌面以上、远处物体都不会有颜色。** 第三阶段“颜色覆盖率”指标首先受安装角限制，不是算法问题。
2. RGB 语义导航（找椅子、找门）在这个俯角下看不到 2.5 m 以外的目标，LingBot-Navi 类模型假设的平视视角不成立。
3. 可行办法：重装相机或加第二台相机。CMU MRSD 2026 A 队报告用 3D 打印支架把 D435i 从 47.6° 抬到 22.3° 俯角（同时倒装、下移 21.7 mm）[二手，学生项目网页 https://mrsdprojects.ri.cmu.edu/2026teama/?p=160]，这也独立印证了 URDF 的 47.6°。按同样算法，22.3° 时大厅内 13.8% 的点可着色、最高到 1.13 m；抬到 10° 俯角时最高到 1.71 m。
4. 近场（<0.87 m）落脚区和负障碍雷达看不到，要靠 D435i 深度图或局部地图的短时记忆。

### 3.5 雷达和相机被自身遮挡多少（网格光线投射，仿真几何）

脚本 `self_occlusion.py`，官方 `g1_29dof_rev_1_0.xml` 的外观网格，忽略头壳（传感器装在头壳里，**头壳支柱造成的真实遮挡待实机核实**）。

| 手臂姿态 | 雷达射线打到自身 | 距离范围 | 打到的部位 | D435i 彩色打到自身 |
| --- | --- | --- | --- | --- |
| 自然下垂 / 略外张 / 迈步 | 1.8% | 0.18 – 0.24 m | 肩部 | 0% |
| 双前臂水平前伸 | 2.8% | 0.18 – 0.56 m | 肩部 + 手腕（0.9%） | 8.8%（0.40 – 0.53 m） |

含义：只行走时，`min_range = 0.30 m` 就能滤掉自身点；手臂抬起作业时必须用 `rt/lowstate` 的关节角做胶囊体过滤。雷达**看不到自己的腿和脚**。

## 4. DDS 话题、消息定义与雷达数据面

> 官网相关页面（只看到搜索摘要）：`https://support.unitree.com/home/en/G1_developer/` 下的 `slam_navigation_services_interface`、`lidar_Instructions`、`quick_start`、`robot_state_client_interface`。

### 4.1 话题总表

“官方源码”指 `unitree_sdk2 / unitree_sdk2_python / unitree_ros2 / unitree_mujoco / unitree_ros / unitree_rl_gym` 六个仓库里**针对 G1** 的代码。

| 话题 | 类型 | 频率 | 证据 | 用途与注意 |
| --- | --- | --- | --- | --- |
| `rt/lowstate` | `unitree_hg LowState_` | 待实机核实（官方控制例程周期 2 ms） | [源码] `SDK2/example/g1/low_level/g1_ankle_swing_example.cpp:20,175`；`dds_wrapper/robots/g1/g1_sub.h:49` | 关节角、骨盆 IMU、遥控器 40 字节、`mode_machine` |
| `rt/lf/lowstate` | 同上 | 低频版，待实机核实 | [源码] `PY/example/wireless_controller/wireless_controller.py:107` | **Python 适配层应订这个** |
| `rt/secondary_imu` | `unitree_hg IMUState_` | 约 1044 Hz [仓库实测] | [源码] `g1_ankle_swing_example.cpp:19` | 躯干 IMU，**消息里没有时间戳** |
| `rt/sportmodestate` | G1 上是 `unitree_hg SportModeState_`{fsm_id, fsm_mode, task_id, task_time} | 待实机核实 | [源码] 注释 “You can subscribe the topic rt/sportmodestate to check the fsm id”（`SDK2/include/unitree/robot/g1/arm/g1_arm_action_error.hpp:13`）；类型 `idl/hg/SportModeState_.hpp:23-26` | 订阅它就能零成本得到 FSM，不必轮询 RPC。**Python SDK 与 unitree_ros2 都没带这个 hg 类型**，要自己写 IdlStruct。与 Go2 的 `unitree_go SportModeState_` 同名不同构，别用错 |
| `rt/state_estimator/odom_torso`、`odom_pelvis` | `nav_msgs Odometry_` | 约 51 Hz | **[仓库实测]**，官方源码 0 处 | 固件自带里程计；坐标系、漂移、是否融合雷达均待实机核实 |
| `rt/odommodestate`、`rt/lf/odommodestate` | 仓库脚本按 `unitree_go SportModeState_` 订阅 | 500 Hz / 20 Hz [文档镜像·二手，G1 的 odometer 页；官网能搜到的是 B2 页，数值相同] | 官方源码 0 处 | A2 机型的文档表格把它写成 `IMUState_`，说法冲突 → 类型待实机核实 |
| `rt/utlidar/cloud_livox_mid360` | `sensor_msgs PointCloud2_` | 10 Hz [文档镜像·二手]；仓库实测每帧约 100 ms | 话题名 [官方文档·二手]（SLAM 服务页）；官方源码 0 处 | 帧格式以第 1 节实测为准（`point_step=22`）。需要 `lidar_driver` 服务开启，版本 ≥ 1.0.0.5 [文档镜像·二手] |
| `rt/utlidar/imu_livox_mid360` | `sensor_msgs Imu_` | 200 Hz（仓库实测原始流约 200 Hz） | 同上 | 加速度单位 **g**。Python SDK 没有 `Imu_` 类型，需自定义（C++ 在 `idl/ros2/Imu_.hpp`） |
| `rt/unitree/slam_mapping/points`、`/odom`，`rt/unitree/slam_relocation/points` | PointCloud2 / Odometry | 待实机核实 | [官方文档·二手] | 官方 `unitree_slam` 服务的输出，见 7.6 |
| `rt/arm_sdk` | `unitree_hg LowCmd_` | 用户发布 | [源码] `g1_arm5_sdk_dds_example.cpp:11`；权重在 `motor_cmd[29].q`（0–1，`g1_pub.h:77-80`） | 手臂叠加控制；导航不用 |
| `rt/lowcmd`、`rt/user_lowcmd` | `unitree_hg LowCmd_` | — | [源码] | **低层电机指令，导航程序禁止发布** |
| `rt/wirelesscontroller` | `unitree_go WirelessController_` | — | [源码] 只有通用示例 `SDK2/example/wireless_controller/main.cpp:10`，没有任何 G1 专用代码用它 | G1 是否发布待实机核实；G1 应解析 `LowState_.wireless_remote` |
| `rt/lf/bmsstate` | `unitree_hg BmsState_` | — | [源码] `MJ/simulate/src/unitree_sdk2_bridge.h:272` | 电量 |
| `rt/dex3/{left,right}[/state]`、`rt/inspire/state` | HandCmd/HandState 等 | — | [源码] `g1_dex3_example.cpp:252-257`；`g1_sub.h:89-105` | 灵巧手 |

**头部相机没有官方 DDS 接口（针对 G1）。** 官方源码里 `videohub` 只在 `go2/`（`go2/video/video_api.hpp:13`），`front_videohub/back_videohub` 只在 `b2/`。第三方称 G1 上 Go2 的 `VideoClient` 也能取到 JPEG [二手，dev.classmethod.jp]，另有论文列出 `rt/frontvideostream`（arXiv 2509.14139）。**推荐做法**：在 PC2（Orin NX）上用 `pyrealsense2`/librealsense 直接读 USB 相机（仓库已实测 RGB 和 29 Hz 深度可用），这样能拿到硬件时间戳、内参和深度，JPEG 接口拿不到这些。

### 4.2 消息字段、单位、坐标系

- `IMUState_`：`quaternion[4]` 顺序 **w, x, y, z**（[源码] `SDK2/include/unitree/robot/g1/common/terminations.hpp:21-26` 直接传给 `Eigen::Quaternionf(w,x,y,z)`；`MJ .../unitree_sdk2_bridge.h:198-210`），本仓库约定 xyzw，**进适配层第一步就要换序**；`gyroscope[3]` rad/s、`accelerometer[3]` m/s²（单位依据：官方仿真桥直接填 MuJoCo 加速度计值，`unitree_sdk2_bridge.h:220`；与 MID-360 的 g 不同，真机上静止时读一次模长即可核实）、`rpy[3]` rad、`temperature` int16。**没有时间戳**。
- `LowState_`：`version[2], mode_pr, mode_machine, tick, imu_state, motor_state[35], wireless_remote[40], reserve[4], crc`（`idl/hg/LowState_.hpp:28-36`）。`tick` 在官方仿真桥里是毫秒（`unitree_sdk2_bridge.h:225`）。
- `MotorState_`：`mode, q, dq, ddq, tau_est, temperature[2]（[0]=外壳,[1]=绕组）, vol, sensor[2], motorstate, reserve[4]`。
- 电机编号：左腿 0–5、右腿 6–11、腰 yaw/roll/pitch 12–14、左臂 15–21、右臂 22–28、29 = `arm_sdk` 权重（`SDK2/include/unitree/dds_wrapper/robots/g1/defines.h`；`MJ/unitree_robots/g1/g1_joint_index_dds.md`）。`mode_pr` 0 = 踝关节按 pitch/roll，1 = 按并联电机 A/B。
- **时间同步的后果**：骨盆/躯干 IMU 没有时间戳，只能用到达时间；`LowState_.tick` 可以用来做“机器人毫秒时钟 ↔ 本机时钟”的线性拟合，从而去掉网络抖动。MID-360 自带 IMU 与点云由同一设备打时间戳（两种 UDP 包共用同一包头，[源码] `livox-sdk2/include/livox_lidar_def.h`；经原厂 DDS 服务转发后是否保留该时钟待核实，第 9 节第 4 项），所以**雷达惯性里程计应首选 MID-360 内置 IMU**，躯干 IMU 只作冗余和丢帧检测。

### 4.3 MID-360 数据面与独占问题

- 端口 [源码] `livox_ros_driver2/config/MID360_config.json:7-23`：雷达侧 56100 指令 / 56200 推送 / 56300 点云 / 56400 IMU / 56500 日志；主机侧 56101 / 56201 / 56301 / 56401 / 56501。示例文件里的 IP（192.168.1.x）不是 G1 的。
- 雷达 IP：**`192.168.123.120`** [官方文档·二手，两个 G1 页面一致；第三方 G1 仓库 https://gitee.com/unity-robotics/fastliohumanoid 的配置也是它]。个别社区页面写 `.20`，那是 Go2 的值 → 上机先 `ping` 确认。
- 点云和 IMU 的目的地址是雷达内部的**单一**主机配置（`livox-sdk2/include/livox_lidar_def.h:461-462`，键 0x0006 / 0x0007）。启动用户驱动会改写它，**原厂 `lidar_driver` 随即收不到数据**；仓库当时的做法（停原厂服务 → 采集 → 恢复接收地址）与此吻合。
- 可以并行的途径，按推荐顺序：
  1. **只订阅原厂 DDS 话题** `rt/utlidar/cloud_livox_mid360` + `imu_livox_mid360`，不碰雷达配置，任意多个订阅者。代价：每点 22 字节 float32，10 Hz 整帧（多约 100 ms 帧积累延迟）。
  2. 用户驱动独占（停 `lidar_driver`），能拿到 480 µs 粒度的小包，延迟最低，但 App 与官方 SLAM 同时失效，退出时必须恢复配置。
  3. 组播：SDK2 支持 `host_net_info.multicast_ip`（`livox-sdk2/sdk_core/command_handler/build_request.cpp:120-127`，样例 224.1.1.5），理论上多个进程可同时收；但原厂服务是否会加入该组播组不知道 → 待实机核实。
- 两种点格式不能混用：原厂 22 字节（x,y,z,intensity f32；ring u16；time f32 **ns**）；`livox_ros_driver2` 26 字节（…；tag u8@16；line u8@17；timestamp **f64**@18，结构体 `src/comm/comm.h:150-158`）。IMU 加速度两者都是 g（`src/lddc.cpp:493-495` 原样转发）。

### 4.4 MID-360 内置 IMU 的外参

- IMU 原点在雷达坐标系中的位置 `(0.011, 0.02329, -0.04412)` m，无旋转 [文档镜像·二手]；FAST-LIO2 官方配置给出的反向量 `extrinsic_T: [-0.011, -0.02329, 0.04412]`（`hku-mars/FAST_LIO/config/mid360.yaml:21`）与之一致 → 可信。
- 换算到 G1（`imu_ext.py`）：`T_torso_midimu: t = (0.013524, -0.023260, 0.471934)`，旋转同 `T_torso_mid360`；相对躯干 IMU `t = (0.053114, -0.021020, 0.324014)`，距离 0.329 m。
- 自检用：机器人直立静止时，该 IMU 加速度计理论读数约 `(-0.051, 0, -0.999) g`（z 为负就是倒装）。读数差很多说明外参文件或机型版本用错了。

## 5. 人工接管与急停

### 5.1 遥控器组合键

主要来源：宇树官方 PDF《G1遥控操作 - 格斗公版》（文件创建日期 2026-04-27，`https://oss-global-cdn.unitree.com/static/c3528aa1c357498a8589d7198890f9ae.pdf`，图标为肉眼识读）。**组合键随固件版本变化**，以机器人随附说明为准。

| 动作 | 组合键 | 来源 | 安全含义 |
| --- | --- | --- | --- |
| **阻尼（急停）** | **L2 + B** | 官方 PDF；quick_start [官方文档·二手]：“When G1 is in an unexpected state, press L2 + B … losing balance and falling down” | 关节变阻尼，**机器人会倒**。这是唯一公开的软件急停 |
| 零力矩 | L2 + Y | 官方 PDF | 全身失力，更危险 |
| 锁定站立 | L2 + ↑ | 官方 PDF、quick_start | 上电后：先 L2+B 解锁，再 L2+↑；PDF 注明需人工扶持 |
| 常规运控（走路） | R1 + Y | 官方 PDF | 对应 FSM 500/501 [推断] |
| 走跑运控 | R2 + A | 官方 PDF | 用户报告对应 FSM 802（固件 1.5.3）[二手] |
| 蹲 ↔ 站 | L2 + A | 官方 PDF | |
| 低速 / 高速 | 双击 L2 / 双击 L1 | 官方 PDF | 可能对应 `SetSpeedMode` [推断] |
| 调试模式 | L2 + R2（吊起、零力矩或阻尼状态下） | `unitree_rl_gym/deploy/deploy_real/README.md:27` | 主运控退出，`sport` 服务失效；**导航时不得进入** |

两点必须写进操作手册：
1. 官方 PDF 原文：“运控状态下长按5秒①，设备进入阻尼保护状态”。也就是说**走路过程中按 L2+B 可能要按住 5 秒才生效** → 待实机核实；在核实之前不能把遥控器当成瞬时急停。
2. 旧固件用 L1+A 进阻尼、L1+B 进零力矩，START 键切换站立/走路 [二手]。操作员必须在每台机器上先吊着试一遍。

### 5.2 `wireless_remote` 40 字节布局

[源码] `SDK2/include/unitree/dds_wrapper/common/unitree_joystick.hpp:17-54`，与 `unitree_rl_gym/deploy/deploy_real/common/remote_controller.py:4-39` 一致。小端。

| 偏移 | 类型 | 内容 |
| ---: | --- | --- |
| 0 | u8×2 | 帧头 |
| 2 | u16 | 按键位：bit0 R1、1 L1、2 Start、3 Select、4 R2、5 L2、6 F1、7 F2(F3)、8 A、9 B、10 X、11 Y、12 ↑、13 →、14 ↓、15 ← |
| 4 / 8 / 12 / 20 | f32 | lx / rx / ry / ly（-1…1；**顺序是 lx, rx, ry, L2, ly**） |
| 16 | f32 | L2 模拟量 |
| 24–39 | — | 源码未使用 |

40 字节全为 0 持续 3000 ms 判定遥控器失联（`g1_sub.h:54-79`，官方逻辑）。

### 5.3 官方给出的低层保护阈值

`SDK2/include/unitree/robot/g1/common/terminations.hpp`（官方注释：触发后建议把电机切到阻尼）。可直接用作适配层监视器的初值：

| 检查 | 阈值 | 行号 |
| --- | --- | --- |
| 躯体倾角 | > 1.0 rad | 18 |
| 任一关节速度 | > 10 rad/s | 32 |
| 角速度 | > 6 rad/s | 41 |
| 绕组温度 `temperature[1]` | > 120 °C | 50 |
| 外壳温度 `temperature[0]` | > 85 °C | 59 |
| 电量 | < 20% | 68 |
| `lowstate` 断流 | > 1000 ms | 73-86 |

**电机侧看门狗：未找到官方数值。** 源码只在 `motorstate` 非零时把它当错误码打印（`SDK2/example/g1/low_level/g1_ankle_swing_example.cpp:225-226`），没有含义表；`rt/lowcmd` 断流后电机是保持还是变阻尼，公开资料没有说明 → 待实机核实。导航层不发低层指令，不受此影响，但应把 `motorstate != 0` 记为告警。

仿真里正常走路角速度峰值不到 1 rad/s、横滚峰峰值 7°（8.1 节），所以导航层应更早反应，例如倾角 > 0.35 rad 或角速度 > 2 rad/s 就把速度指令清零 [设计建议，阈值待实机标定]。

### 5.4 指令中断后机器人怎么办

- 源码能看到的只有请求里带 `duration`（2.3 节）。文档称速度指令“默认持续 1 s”，长期行为受 ContinuousGait 影响 [文档镜像·二手]。固件到期后是减速站定还是原地踏步，**源码看不出，必须实测**。
- 没有任何公开接口提供“心跳”或“客户端掉线自动停”。因此 `duration` 就是唯一的机载看门狗。
- 没有完成反馈：论坛答复建议轮询 `/lowstate` 判断是否停稳 [二手，https://forum.mybotshop.de 主题 “How to detect motion command completion with G1 LocoClient APIs?”]。

### 5.5 适配层的接管设计（供实现）

1. 订阅 `rt/lf/lowstate`，解析 `wireless_remote`。任一摇杆绝对值 > 0.1 或任一按键按下 → 立刻停止下发并闭锁，需操作员显式重新使能。
2. 遥控器失联、`lowstate` 断流 > 200 ms、定位失效、地图过期 → 以 20 Hz 连发 3 次 `SetVelocity(0,0,0)`（单条请求可能丢，见 7.2 节）后**静默**，让 `duration` 兜底。静默是为了不和遥控器抢控制权：谁优先还不知道（第 9 节第 14 项）。
3. **软件自动动作只做“速度清零”，不自动调用 `Damp()`**：阻尼会让站着的机器人摔倒。阻尼只留给人。
4. 所有下发都记录“指令速度 vs 里程计速度”，连续 1 s 不符（指令 > 0.2 m/s 而实测 < 0.05 m/s）就报错停用：返回码 0 不等于在走（2.4、2.5 节）。

## 6. 身体包络与运动性能

### 6.1 官方参数与模型推算

官方来源：产品页 `https://www.unitree.com/g1/`（2026-12-23 抓取）；《G1宣传册中文》（文件创建 2025-04-02，世界机器人大会网站托管 `https://www.worldrobotconference.com/profile/robot/download/2025/07/08/杭州宇树-G1宣传册_20250708194541A200.pdf`）。模型推算：`envelope.py` 读取官方 `g1_29dof_rev_1_0.xml` 的外观网格，默认站姿。

| 项目 | 官方值 | 模型推算 |
| --- | --- | --- |
| 站立 高×宽×厚 | 1320 × 450 × 200 mm | 高 1.315 m；手臂下垂时宽 0.40、厚 0.21；**手臂略外张时宽 0.55**、厚 0.26；前臂前伸时厚 0.47 m |
| 折叠 | 690 × 450 × 300 mm | — |
| 质量 | 约 35 kg（EDU “35 kg+”） | 33.3 kg（29DoF）、32.1 kg（23DoF）、35.1 kg（`unitree_mujoco` 29DoF） |
| 以骨盆为中心的外接圆半径 | — | 下垂 0.20 m / 略外张 **0.30 m** / 前臂前伸 **0.39 m** |
| 肩部外宽 | — | 0.36 m |
| 脚 | — | 长 0.208 m × 宽 0.076 m；踝轴到脚跟 0.066、到脚尖 0.142 m；两踝间距 0.237 m，两脚外缘宽 0.313 m |
| 自由度 | G1 23；EDU 23–43；腰 1（EDU 可加 2） | URDF 腰 roll/pitch ±0.52 rad（±29.8°） |
| 膝关节最大扭矩 | 90 N·m（EDU 120 N·m） | — |
| **移动速度** | **2 m/s**（仅见于 2025 年宣传册；产品页和 2026 年全系列彩页的 G1 一栏都没有速度） | — |
| **爬坡角度 / 台阶高度** | **未找到任何官方数值** | 待实机核实 |
| 续航 | 约 2 h（9000 mAh，421 Wh） | — |
| 算力 | 8 核 CPU；EDU 另配 NVIDIA Jetson Orin | 本项目机器为 Orin NX 16 GB [仓库实测] |

2 m/s 是宣传值，没有说明是哪种运控模式、是否可由 `SetVelocity` 达到，**不能当作指令上限**。第三方 ROS 2 包 `hucebot/g1pilot`（5346e52）给导航限速 vx/vy 0.6 m/s、wz 0.5 rad/s（`config/config.yaml:125-127`），摇杆限 0.5 m/s。

### 6.2 给规划器的建议初值（设计建议，不是实测）

| 参数 | 建议 | 依据 |
| --- | --- | --- |
| 最大前进速度 | 首次上机 0.3 m/s，验证后不超过 0.6 m/s | 官方例程 0.3；第三方 0.6 |
| 最小有效速度 | 0.2 m/s 以下可能不迈步；到点判据不要依赖蠕行 | 用户报告固件 1.5.3 上 0.1 m/s × 2 s 不走、0.2 m/s 能走 [二手，SDK issue #170] |
| 最大转速 | 0.3–0.5 rad/s | 官方例程 0.3；第三方 0.5 |
| 侧移 | 尽量不用，≤ 0.2 m/s | 仿真里侧移跟踪最差（8.1 节） |
| 轮廓 | 矩形 x ∈ [-0.15, +0.25] m、y ∈ [-0.30, +0.30] m，或 `robot_radius = 0.35 m`；外加膨胀 0.10–0.15 m | 6.1 节包络 + 摆动 |
| 横向摆动余量 | 骨盆峰峰 26 mm、**头部（雷达处）峰峰 80–96 mm**，步频 1.25 Hz | `sway.py`，**仿真演示策略** |
| 停车距离 | 0.5 m/s 时至少预留 0.24 m（制动）+ v×duration（0.4 s → 0.20 m）+ v×感知延迟 | 8.1 节仿真；真机待测 |

0.8 m 门洞：手臂略外张时（宽 0.55 m）每侧余量 0.125 m。最宽处是手，高度接近骨盆，摆动约 ±13 mm；若再给定位与控制留 ±50 mm（假设值），只剩约 6 cm → **过门必须对中，并要求手臂下垂（宽 0.40 m，每侧余量变为 0.20 m）**。

## 7. CycloneDDS、ROS 2、网络与开发权限

### 7.1 版本兼容矩阵

| 环境 | CycloneDDS 版本 | 能否进机器人 DDS 域 | 来源 |
| --- | --- | --- | --- |
| 机器人固件 | **0.10.2** | — | [源码] `unitree_ros2/README.md:48` |
| PC1 运控机（RK3588，Ubuntu 20.04，ROS 2 Foxy） | 0.10.2 | — | [论文] arXiv 2509.14096 |
| PC2（Orin NX，Ubuntu 20.04.6，JetPack 5.1.1，**Python 3.8.10**） | 随镜像 | 是 | [二手] dev.classmethod.jp/articles/unitree-g1-basic/；本项目机器待核实 |
| ROS 2 Foxy 自带 | 0.7.x | 否，需按 README 编译 0.10.x | [源码] `ros2/ros2` 各分支 `ros2.repos` |
| ROS 2 **Humble / Jazzy / Kilted** 自带 | 0.10.x | 是（同一系列；README 推荐 Humble）。本机只验证了 C/Python 层 0.10.5 ↔ 0.10.2 互通，rmw 层未测 | 同上；`unitree_ros2/README.md:15-16` |
| ROS 2 **Lyrical（11.0.x）/ Rolling（11.1.x）** 自带 | **11.x** | **不要**：8.2 节实测 11.x 与 0.10.2 同话题会使 0.10.2 进程段错误。rmw 层是否同样触发未测，按危险处理 | 同上 |
| pip `cyclonedds` 11.x | 11.x | **不要** | 8.2 节 |

`unitree_ros2` 官方只支持 Foxy 与 Humble（`README.md:15-16`，CI 也只编译这两个）。社区在 Jazzy 上的做法是源码编译 `cyclonedds releases/0.10.x` + `rmw_cyclonedds`（`hucebot/g1pilot/docker/Dockerfile:216-219`；CMU MRSD 2026 A 队也用 Jazzy [二手]）。**建议：Humble 或 Jazzy，避开 Lyrical。**

消息包：G1 用 `unitree_hg`（LowState/LowCmd/IMUState/MotorState/BmsState/HandState…）+ `unitree_api`（RPC）；`unitree_go` 是 Go2/B2/H1 的，G1 只在少数话题上借用。`unitree_ros2` 的 `unitree_hg` 里**没有** hg 版 `SportModeState`。

### 7.2 QoS（实验确认）

在隔离网络里读取 DDS 内建话题，得到官方 SDK 端点实际声明的 QoS（`qos_probe.py`）：

| 端点 | Reliability | History | Durability |
| --- | --- | --- | --- |
| C++ / Python SDK 的 **Publisher** | RELIABLE（max_blocking 100 ms） | KEEP_LAST 1 | VOLATILE |
| C++ / Python SDK 的 **Subscriber** | **BEST_EFFORT** | KEEP_LAST 1 | VOLATILE |
| `rt/api/sport/request`、`response` | 写端 RELIABLE，**读端 BEST_EFFORT** | KEEP_LAST 1 | VOLATILE |

- 机器人固件若用同一 SDK（[推断]），那么 ROS 2 侧用 `rclcpp::QoS(1)`（reliable）或 `SensorDataQoS`（best effort）订阅都能匹配。**高频传感器用 best effort + depth 1–5**，避免慢订阅者触发重传。
- **RPC 请求会静默丢失**（读端 best effort、深度 1）。实测（`burst.py`，官方 Python 客户端 `_CallNoReply` 对官方 `Server` 类，本机回环，200 条一批）：无间隔连发只收到 **100/200**（0.10.2，最后收到的是第 160 条，**最新指令也丢了**）和 70/200（0.10.5）；间隔 ≥ 1 ms 时 200/200。所以速度指令要周期重发，状态切换类请求必须逐条等应答，不能连发。
- 网卡：SDK 用 `ChannelFactoryInitialize(domain, "<网卡名>")` 写进 `<NetworkInterface name=…>`（`PY/unitree_sdk2py/core/channel_config.py`）；ROS 2 用 `CYCLONEDDS_URI`（`unitree_ros2/setup.sh`）。多网卡机器必须写死网卡名。

### 7.3 网络

| 设备 | IP | 来源 |
| --- | --- | --- |
| PC1 运控机 | 192.168.123.161，不对用户开放 | [官方文档·二手]；[论文] arXiv 2509.14096 |
| PC2 开发机（Orin NX） | **192.168.123.164** | [官方文档·二手]；westonrobot、LeRobot 文档一致 |
| MID-360 | **192.168.123.120** | [官方文档·二手]；`g1pilot/config/livox_mid.json` 与 gitee fastliohumanoid 一致 |
| 外接 PC | 同网段空闲地址，官方示例 192.168.123.99/24 | [源码] `unitree_ros2/README.md:86` |

DDS domain **0**，机载网卡 `eth0`（`states.py:9` [仓库实测]）。

带宽预算（按第 1 节实测速率计算）：雷达原始 UDP 约 2,083 包/s × 1,380 B ≈ 2.9 MB/s（23 Mbit/s）；原厂 DDS 点云约 200,000 点/s × 22 B ≈ 4.4 MB/s（35 Mbit/s）；1280×720 RGB 30 Hz 不压缩约 83 MB/s（660 Mbit/s），**千兆网一路就快占满 → 相机必须在 PC2 上采集并就地着色或压缩后再传**。

### 7.4 接入 Nav2 / TF2 的做法

**TF 树**（一个子坐标系只能有一个父节点）：

```
map ──(回环/重定位, 低频)──> odom ──(LIO + IMU 外推, ≥50 Hz)──> pelvis ──(腰关节 12–14, lowstate)──> torso_link ──(静态)──> mid360_link / d435_link / imu_in_torso
                                                                └─(取 yaw, 投影到地面)──> base_footprint   ← Nav2 的 robot_base_frame
```

LIO 直接估计的是 `T_odom_torso`（雷达与躯干刚性连接）。发布 TF 前换算 `T_odom_pelvis = T_odom_torso · inv(T_pelvis_torso(q_waist))`；**不要**同时发布 `odom→torso_link` 和 URDF 的 `pelvis→torso_link`，否则 torso_link 有两个父节点。

**`cmd_vel` → LocoClient 桥**（默认 Shadow，只打印不下发）：

```python
# 20 Hz 定时器；cmd_vel 回调只更新 last_cmd / last_cmd_time
def tick(now):
    ok = (armed and not estop_latched and remote_idle and fsm_id in ALLOWED_FSM      # {500, 501}，机型/固件可配置
          and lowstate_age < 0.2 and localization_ok and now - last_cmd_time < 0.2)
    v = rate_limit(clamp(last_cmd)) if ok else (0.0, 0.0, 0.0)
    log(now, v, ok, shadow)
    if shadow: return
    if ok or zeros_sent < 3:                      # 停用后连发 3 次零速，然后静默（不和遥控器抢）
        code = loco.SetVelocity(*v, 0.4)          # 20 Hz 重发，0.4 s 可容忍连丢 7 次；禁止 continous_move=True
        zeros_sent = 0 if ok else zeros_sent + 1
        fails = fails + 1 if code else 0          # 应答也可能丢（读端 best effort），连续 3 次失败才报错停用
        if fails >= 3: trip("rpc", code)
```

`SetVelocity` 是阻塞调用，要放在独立线程，客户端超时设 0.1–0.2 s。

**反面例子**：`g1pilot/navigation/loco_client.py:60-62` 节点一启动就 `SetFsmId(4)` 再 `Damp()`（机器人会失去支撑），`:253` 用 `continous_move=True`（有效期 10 天，进程崩溃后没有看门狗）。不要照抄。

### 7.5 开发权限与雷达并行使用

- **二次开发只有 EDU 有**：官方产品页与宣传册“二次开发”一栏，G1 为 “/”，EDU 为 “有/YES”；高算力模组也只有 EDU 配。igus 的数据表（2026-09-22）同样写 Basic “SDK/API access is not assured”。本项目机器是 EDU [仓库实测]，满足条件。
- SDK 的头文件和 Python 源码里没有许可证或激活校验（C++ 预编译库内部看不到），EDU 上是否还需要在 App 里打开开发者选项 → 待实机核实。
- `robot_state` 服务可以查询和开关机载服务：API 1001 `ServiceSwitch{name, switch}`、1003 `ServiceList`（`SDK2/include/unitree/robot/go2/robot_state/robot_state_api.hpp:15-27`；类在 go2/b2 命名空间，官方 G1 文档也有这一页 [官方文档·二手]，列出 `ai_sport` 为主运控、`unitree_slam` 为导航服务）。第三方项目用它开关 `lidar_driver` / `unitree_slam`（https://github.com/bwscampus/g1-lab/pull/22 [二手]）。**`ServiceSwitch("ai_sport", 0)` 等于拔掉站立控制**，适配层只允许 `ServiceList`，开关必须人工执行。
- 雷达能否与原厂服务并行：能并行订阅 **DDS 话题**；不能并行用 Livox SDK **直连**（见 4.3）。

### 7.6 官方自带的建图与导航服务（`unitree_slam`）能不能直接用

全部来自官方 SLAM 服务页的搜索摘要 [官方文档·二手]：RPC 服务名 `slam_operate`（1.0.0.1），API 1801 开始建图、1802 结束建图（存 PCD）、1804 初始化位姿、1102 位姿导航、1201 暂停、1202 恢复、1901 关闭；点云与位姿以 Mid360-IMU 为原点、X 前 Z 上。限制：目标点距当前位置 **≤ 10 m 且走直线**，障碍物高度需 **≥ 50 cm**，仅限静态、平坦、特征丰富的室内，X/Y 均 < 45 m，不能与 App 导航同时用。

判断 [推断]：它要先建图，官方把适用范围限定为静态场景和 ≥ 50 cm 的障碍，**不能满足本项目“无先验地图 + 动态避障 + 彩色语义”的目标**，但适合作真机对照基线和里程计交叉验证。开启时它会占用 `lidar_driver`，不影响我们订阅 DDS 点云。

## 8. 没有真机时怎么验证适配层

### 8.1 G1 预训练行走策略 + MuJoCo（实验确认，可直接用于闭环仿真）

**结论：能跑，稳，而且很快。** 单核约 40–49 倍实时（本机 4 核 CPU、无 GPU，同时有其他任务）；机器较空闲时测到约 100 倍。下面所有数字都是**仿真**，不是真机。

| 项目 | 内容 | 依据 |
| --- | --- | --- |
| 仓库 / 版本 | `unitreerobotics/unitree_rl_gym` 276801e（2025-07-25），BSD-3-Clause | `LICENSE` |
| 策略文件 | `deploy/pre_train/g1/motion.pt`，145,745 B，sha256 `cf668f75…1759d`，**在仓库里**（非 LFS） | 实测 |
| 网络 | LSTM(47→64) + Linear(64→32) + ELU + Linear(32→12)，31,404 参数，TorchScript，隐状态存在模块 buffer 里，复位调用 `reset_memory()` | 解包 `motion.pt` |
| 模型 | `resources/robots/g1_description/scene.xml` → `g1_12dof.xml`：12 个腿关节，**躯干、手臂与骨盆焊死**，32.1 kg，力矩电机 | 实测 |
| 官方脚本 | `deploy/deploy_mujoco/deploy_mujoco.py g1.yaml`，需要显示器（`mujoco.viewer`） | 源码 |
| 官方依赖 | `mujoco==3.2.3`、`numpy==1.20`、`isaacgym`（训练才需要）（`setup.py`）；实测 **mujoco 4.2.0 + numpy 2.5.5 + Python 3.12 可用** | 实测 |

**torch 版本坑**：torch 2.16.0（当前最新 CPU 轮子）的 `torch.jit` 里已经没有 `load`，`torch.jit.load(motion.pt)` 直接 `AttributeError`；torch 2.9.1 可以加载。更好的办法是**不装 torch**：`motion.pt` 是 zip，里面 10 个 float32 张量，用标准库 `zipfile` + 受限 `pickle` 读出，再用 numpy 写 LSTM。实测 3000 步随机输入与 torch 最大差 2.1e-5，单次推理约 24–48 us（torch 约 93 us）。

**加载配方**（与 `deploy_mujoco.py`、`configs/g1.yaml` 一致）：

- 物理步长 0.002 s，每 10 步（50 Hz）推理一次。
- 关节顺序（qpos[7:]、qvel[6:]、ctrl、动作共用）：左 `hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll`，然后右腿同序。与真机电机号 0–11 一致（`deploy_real/configs/g1.yaml` `leg_joint2motor_idx`）。
- 默认角 `[-0.1, 0, 0, 0.3, -0.2, 0] × 2`；kp `[100,100,100,150,40,40] × 2`；kd `[2,2,2,4,2,2] × 2`；`tau = (q_des - q)*kp - dq*kd`，`q_des = 0.25*action + 默认角`。
- 观测 47 维，依次拼接：
  1. `[0:3]` 骨盆角速度（机体系，`qvel[3:6]`）× 0.25
  2. `[3:6]` 重力方向在机体系的投影：`[2(wy - zx), -2(zy + wx), 1 - 2(w²+z²)]`，直立时 (0,0,-1)
  3. `[6:9]` 指令 `(vx, vy, wz)` × `(2.0, 2.0, 0.25)`
  4. `[9:21]` 关节角 − 默认角；`[21:33]` 关节速度 × 0.05；`[33:45]` 上一次动作
  5. `[45:47]` `sin, cos(2π·t/0.8)`，步态周期固定 0.8 s（**时钟一直走，所以零速时会原地踏步，不会站定**）
- 真机部署版把摇杆乘 `max_cmd = [0.8, 0.5, 1.57]`（m/s, m/s, rad/s）（`deploy_real/configs/g1.yaml`），这是**该演示策略**的范围，不是原厂运控的上限。

加传感器不必改文件：用 `mujoco.MjSpec.from_file(xml)` 打开，在 `pelvis` 上 `add_site`，再 `add_sensor` 后 `compile()`。12DoF 模型里 torso 固定在 pelvis 上，site 位置要加 `(-0.0039635, 0, 0.044)`，即雷达在 pelvis 系的 `(-0.00368, 0.00003, 0.472434)`。

**等价性检查**：原封不动运行官方 `deploy_mujoco.py`（只用替身 viewer 去掉窗口），与自写循环对比，5000 步（10 s）后 qpos 最大差 1.9e-7。

**行走结果**（10 s，统计取 t>2 s；躯干处 = MID-360 安装点；命令 `run_walk.py … "0.5,0,0;0,0,0.5;0,0,0" 10`）：

| 指令 | 实际 vx / vy (m/s) | 实际 wz (rad/s) | 跌倒 | 角速度 RMS / 峰值 (rad/s) | 线加速度 RMS / p99 / 峰值 (m/s²) | 主频 | 躯干横滚 / 俯仰峰峰值 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| vx=0.5 | 0.476 / 0.001 | -0.013 | 否 | 0.39 / 0.96 | 4.0 / 13.9 / 14.3 | 横滚 1.25 Hz，俯仰 2.5 Hz，竖直加速度 5 Hz | 6.7° / 1.2° |
| wz=0.5 | 0.009 / -0.029 | 0.468 | 否 | 0.59 / 0.98（含 0.47 的转向） | 3.3 / 12.1 / 12.5 | 横滚 1.25 Hz | 6.4° / 1.0° |
| 0（踏步） | 0.013 / -0.020 | -0.009 | 否 | 0.33 / 0.86 | 3.5 / 11.5 / 14.6 | 横滚 1.25 Hz | 6.0° / 1.1° |

**雷达在一段时间内的运动量**（决定去畸变和延迟补偿必要性，p50 / p95 / 最大）：

| 时间窗 | vx=0.5：转角 (°) | vx=0.5：平移 (mm) | wz=0.5：转角 (°) | wz=0.5：平移 (mm) |
| --- | --- | --- | --- | --- |
| 10 ms（曝光量级） | 0.16 / 0.48 / 0.55 | 5 / 7 / 8 | 0.30 / 0.47 / 0.54 | 2 / 5 / 5 |
| 50 ms | 0.78 / 2.1 / 2.4 | 25 / 35 / 36 | 1.5 / 2.2 / 2.4 | 9 / 21 / 24 |
| 100 ms（一帧雷达） | 1.5 / 3.6 / 3.8 | 51 / 67 / 69 | 3.1 / 4.1 / 4.2 | 18 / 40 / 42 |
| 200 ms | 3.3 / 5.6 / 5.7 | 102 / 124 / 126 | 6.4 / 7.5 / 7.6 | 38 / 65 / 67 |
| 700 ms（LingBot 推理量级） | 1.7 / 3.8 / 4.0 | 333 / 339 / 340 | 18.7 / 19.7 / 19.8 | 26 / 52 / 54 |

含义：一帧内不去畸变，5 m 处最多错 5 m × 3.8° ≈ 33 cm；相机与雷达时间差 10 ms，边缘错位就可达约 0.5°。

**速度跟踪与起停**（`sweep.py`，仿真）：前进 0.1–1.5 m/s 全部不跌倒（指令 0.5→0.476，0.8→0.757，1.0→0.915，1.5→1.289）；侧移偏慢（0.3→0.217）；转向 0.5→0.469，1.0→0.919，1.57→1.333。零指令后继续前移：0.3 m/s 平均 0.14 m（最大 0.17），0.5 m/s 0.20 m（0.24），0.8 m/s 0.32 m（0.37），1.0 m/s 0.39 m（0.43）。起步到 90% 稳态约 0.7–0.9 s，转向约 0.35 s。

**局限**：
1. 这是 `unitree_rl_gym` 的演示策略，**不是** LocoClient 背后的原厂运控。步频、滞后、制动距离不能当真机参数，只能用来检验算法和安全逻辑。
2. 加速度统计强依赖接触模型和躯干刚性（见下），不能当真机 IMU 噪声。
3. 官方 29DoF 模型**不能直接套**这个策略：按 `deploy_real` 的腰/臂增益（kp 300 等）保持上身，`unitree_ros` 的 `g1_29dof_rev_1_0.xml` 0.34 s 就倒，`unitree_mujoco` 的 `g1_29dof.xml` 6.5 s 倒，并有约 25 Hz 的躯干振荡。前者把步长缩到 0.5 ms 就不倒（XML 没写 armature，显式 PD 数值不稳）；后者步长缩到 0.5 ms 后不倒但 25 Hz 振荡仍在（25 Hz 恰是 50 Hz 策略的一半，[推断] 是策略与腰部柔性耦合）。把所有关节 armature 提到 ≥0.03 后两者都能走完 10 s，但那是仿真技巧，没有标定依据。**主线闭环仿真请用 12DoF 模型。**

可复用脚本（临时目录，会被清理；核心代码见附录 A）：`/tmp/claude-0/s/952302915169/scratchpad/g1if/scripts/{g1_policy_np.py,g1_sim.py,run_walk.py,sweep.py}`。

### 8.2 CycloneDDS 与 unitree_sdk2_python 在本机的安装与回环（实验确认）

**安全结论先行：不要让 CycloneDDS 11.x 的进程进入机器人的 DDS 域。** 在本机隔离网络里，`cyclonedds` 11.1.1（Python 3.12 默认会装到的版本）的端点一出现，使用 0.10.2 的对端进程**段错误退出**，包括链接宇树官方预编译库的 C++ 程序。机器人固件用的正是 0.10.2（`unitree_ros2/README.md`、`unitree_sdk2/README.md`），[推断] 机器人上的服务进程也可能被弄崩，后果可能是失去平衡。**本实验只在本机 lo 上做，没有接触真机，也不要拿真机去验证。**

| 0.10.2 一侧 | 另一侧 | 话题 / 类型 | 0.10.2 进程退出码 | 收到数据 |
| --- | --- | --- | --- | --- |
| C++ 官方 SDK 发布 | py 11.1.1 订阅 | 同一话题 `hg LowState_` | **139（段错误），3/3 次** | 否 |
| py 0.10.2 订阅 | py 11.1.1 发布 | 同一话题 `hg LowState_` | **139，2/2 次** | 否 |
| C++ 官方 SDK 订阅 | py 11.1.1 发布 | 同一话题 `hg LowState_` | 0，2/2 次 | 否（匹配不上） |
| C++ 官方 SDK 发布 `LowState_` | py 11.1.1 收/发不相关话题 `String_` | 不同话题 | 0，2/2 次 | — |
| py 0.10.2 收/发 | py 11.1.1 | 同一话题 `String_`（简单类型） | 0 | 是 |
| C++ 官方 SDK 收/发 | py **0.10.2** | `hg LowState_` | 0 | 是（300/298） |
| C++ 官方 SDK 收/发 | py **0.10.5** | `hg LowState_` | 0 | 是 |

- 触发条件：同一话题 + 复杂嵌套类型。日志特征：`ddsi_xt_type_init_impl with invalid type object`，即两代 CycloneDDS 的 XTypes 类型信息不兼容。11.x 有 `Compatibility/IgnoreTypeInformation` 可以忽略收到的类型信息，但它自己仍会把类型信息发出去，挡不住 0.10.2 一侧的崩溃，所以不能当解决办法。
- 复现脚本：`scratchpad/g1if/scripts/netns_crash.sh`（在 `unshare -n` 私有网络命名空间里，把 lo 打开 MULTICAST 标志模拟真实网卡）。

**Python 版本与轮子**（pypi.org JSON，2026-12-23）：

| cyclonedds | Linux x86_64 轮子 | Linux aarch64 轮子 |
| --- | --- | --- |
| 0.10.2（官方要求，`setup.py` 写死 `==0.10.2`）、0.10.5 | cp37–cp310 | **没有**，Orin 上必须源码编译 |
| 11.0.1 / 11.1.x | cp310–cp314 | 没有 |

因此：**Python 3.11/3.12 没有 0.10.x 轮子**。`uv pip install unitree_sdk2_python` 在 3.10 上可直接装；在 3.12 上若放宽版本就会拿到 11.x，能 import、同版本之间能通信，但对真机危险。

**`lo` 回环实测**（Python 3.10 + cyclonedds 0.10.2，合成 `LowState_`，两个进程）：

- 同机 500 Hz × 5 s：可以通，`lo` 默认没有 MULTICAST 标志时 CycloneDDS 自动改单播，提示 `disabling multicast`，**同版本之间无需额外配置**。100 Hz 时延迟 p50/p95/p99/max = 0.72/0.80/1.1/5.4 ms，CPU 约 7%。500 Hz 那次测试时机器负载高（load≈6），p50 4.4 ms、p95 150 ms、丢 51/2500 帧 → Python 回调不适合做 500 Hz 以上的实时链路；3.12 + 11.1.1 自回环同样条件 0 丢帧、p50 1.1 ms。
- `ChannelFactoryInitialize(domain, "lo")`：真机用 domain 0；仿真请用 **domain 1**（`unitree_mujoco` 默认值），避免误发到真机。

### 8.3 用官方 `Server` 类假扮 `sport` 服务（实验确认，推荐做法）

`unitree_sdk2py/rpc/server.py` 自带服务端基类，几十行就能造一个假的 `sport` 服务，**官方 Python 客户端和官方 C++ 示例程序 `g1_loco_client` 都能连上**，因此适配层的编码、超时、错误处理可以完全离线测试：

```python
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.g1.loco import g1_loco_api as A
class MockSport(Server):
    def __init__(self): super().__init__(A.LOCO_SERVICE_NAME)          # "sport"
    def Init(self):
        self._SetApiVersion(A.LOCO_API_VERSION)
        self._RegistHandler(A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.set_vel, False)
    def set_vel(self, p):                                              # p 是 JSON 字符串
        q = json.loads(p); ...; return 0, ""                           # (code, data)
s = MockSport(); s.Init(); s.Start(False)
```

实测（`mock_sport.py` + `loco_cli.py`，lo，Python 3.10 / 0.10.2）：

| 场景 | 结果 |
| --- | --- |
| `SetVelocity` × 100 往返 | code 全 0，RTT p50/p95/max = 1.3/3.7/5.8 ms（本机回环，不含网线和机器人处理时间） |
| 假服务按 duration 到期清零 | 客户端静默后 0.40 s 速度归零（**这是我们对固件行为的假设，写在假服务里的，不是真机结论**） |
| 没有服务端 | 每次调用阻塞满 timeout，返回 **3102**（0.3 s 超时 → 0.30 s） |
| 服务端处理 600 ms、客户端超时 0.2 s | 返回 **3104**，阻塞 0.20 s；**指令可能仍会被迟到执行** |
| 超时后的 future | 5/5（无服务）、6/8（慢服务）仍留在字典里，证实第 2.6 节第 4 条的泄漏 |
| 官方 C++ 示例、无服务端 | 约 11 s 后打印 `current fsm_id: 0`：示例没检查返回码，**把“没连上”显示成了 0（零力矩）** → 适配层必须先看 code 再看值 |

### 8.4 Python 3.12 怎么安全地用 0.10.x（实验确认）

0.10.x 没有 3.12 轮子，但**源码能编译**：先编 C 库（`git clone -b releases/0.10.x`，当前该分支版本号为 0.10.5，commit abb064e，3 线程 84 s），再从 sdist 编 Python 绑定：

```bash
cmake <src> -DCMAKE_INSTALL_PREFIX=$P -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DENABLE_SSL=OFF && cmake --build . --target install
export CYCLONEDDS_HOME=$P
uv pip install --no-binary cyclonedds "cyclonedds==0.10.5" numpy      # 0.10.2 的 sdist 同样能在 3.12 上编译成功
uv pip install --no-deps <unitree_sdk2_python>                         # setup.py 写死 ==0.10.2，用 --no-deps 绕过
```

验证（私有网络命名空间）：与官方 C++ 0.10.2 预编译库互通，`LowState_` 双向各 3/3 次正常、双方退出码 0；500 Hz 自回环 2500/2500 帧，延迟 p50/p95/p99/max = 1.1/5.4/11/21 ms（load≈10）；官方 C++ `g1_loco_client` 能调用 3.12 上的假 `sport` 服务。中途 C++ 示例有 1 次在指令生效之后以 134（abort）退出，随后对 0.10.2 和 0.10.5 的假服务各重跑 12 次均为 0，未复现，原因未知。

**给主会话的选择**：
- 方案一（推荐）：G1 适配层独立成一个进程，用 Python 3.10 + `cyclonedds==0.10.2` 官方轮子（x86_64），与 3.12 主程序之间走本地 IPC（UDP/共享内存/ZeroMQ）。进程隔离顺带把阻塞 RPC 和看门狗隔开。
- 方案二：3.12 里源码编译 0.10.5。Orin（aarch64）无论哪个 Python 版本都要走源码编译。
- 启动时必须断言 `importlib.metadata.version("cyclonedds").startswith("0.10.")`，否则拒绝加入 domain 0。

### 8.5 端到端仿真机器人：官方客户端 → DDS → 假 `sport` 服务 → 行走策略（实验确认，推荐主会话直接采用）

把 8.1 与 8.3 拼起来：`sim_robot.py` 用官方 `Server` 类提供 `sport` 服务，MuJoCo 里跑预训练策略，并按真机话题名回发 `rt/lf/lowstate`（hg `LowState_`）与 `rt/state_estimator/odom_pelvis`（`Odometry_`），各 50 Hz；`sim_client.py` 用**原封不动的官方 `LocoClient`**。环境：Python 3.12 + 源码编译 cyclonedds 0.10.5 + mujoco 4.2.0，domain 1，隔离网络命名空间，实时运行。

| 客户端设置（0.5 m/s，10 Hz 重发 4 s，然后**突然静默**模拟崩溃） | 返回码 | RPC 往返 p50 / max | 稳态速度 | 静默后又走了 | 何时停下 |
| --- | --- | --- | --- | --- | --- |
| `duration = 0.4` | 全 0（40/40） | 0.8 / 5.9 ms | 0.475 m/s | **0.33 – 0.37 m**（3 次：0.326 / 0.341 / 0.366，取决于静默时的步态相位） | 0.67 – 0.75 s |
| `duration = 1.0`（SDK 默认） | 全 0 | 0.9 / 4.3 ms | 0.474 m/s | **0.59 m**（1 次） | 1.19 s |
| `continous_move=True` 等价（864000 s） | 全 0 | 1.1 / 6.0 ms | 0.474 m/s | **1.90 m / 4 s，不停** | 不停 |

这是**仿真**，而且“到期清零”是写在假服务里的假设。它证明的是：适配层的整条链路（编码、频率、超时、话题解析、急停逻辑）不需要真机就能测；并且定量说明了为什么 `duration` 要短、为什么禁止 `continous_move`。

### 8.6 `unitree_mujoco` 能做什么

- 官方仿真器（1eb6642，BSD-3-Clause），C++ `simulate/` 与 Python `simulate_python/` 两套。README 第 14 行写明 “**Current version only supports low-level development**”。
- G1 支持 23/29DoF 场景；订阅 `rt/lowcmd`，发布 `rt/lowstate`、`rt/secondary_imu`、`rt/lf/bmsstate`、`rt/wirelesscontroller`、`rt/sportmodestate`。注意最后一个用的是 **Go2 的** `SportModeState_`（`simulate/src/unitree_sdk2_bridge.h:154,163`），与真机 G1 的 hg 类型冲突，不能拿来测 FSM 解析。
- **没有 `sport` RPC，没有雷达和相机** → 单独用它验证不了导航适配层；导航请用 8.5 的方案。它默认 domain 1、网卡 `lo`（`simulate_python/config.py:3-4`），这个习惯值得沿用。

## 9. 待实机核实清单

**规则**：标“只读”的可以直接做；标“吊架”“地面”的会让机器人动或失去支撑，**每次都要用户明确授权**，并有人手持遥控器。所有 DDS 程序先断言 `cyclonedds` 版本以 `0.10.` 开头（8.2 节）。

| # | 要核实什么 | 怎么做 | 类别 | 影响 |
| ---: | --- | --- | --- | --- |
| 1 | 机型版本、固件号 | 读 `rt/lf/lowstate.mode_machine`（5 = 29DoF rev1.0，4 = 23DoF，6 = 锁腰，23 = G1+）；App：Device → Data → Robot → Machine Type；记下 ai_sport 版本 | 只读 | 选 URDF、外参、允许的 FSM |
| 2 | 话题清单、类型、频率 | 在 PC2 上用 `cyclonedds ls`（0.10.x）或 Humble 的 `ros2 topic list -t / hz`，逐条对照 4.1 表。重点：`rt/odommodestate` 的类型、`rt/sportmodestate` 是否发布、`rt/lf/lowstate` 频率 | 只读 | 适配层订阅表 |
| 3 | IP 与网卡名 | `ip addr`；`ping` .161 / .164 / .120 | 只读 | 启动配置 |
| 4 | 原厂点云的时间戳时钟 | 对比 `header.stamp`、到达时间、MID-360 IMU 的 stamp；看是否与 PC2 系统时间同源，抖动多大 | 只读 | 时间同步方案 |
| 5 | 外参符号与单位 | 直立静止：MID-360 IMU 应读约 (-0.051, 0, -0.999) g；`rt/secondary_imu` 加速度模长应约 9.8 | 只读 | 防止点云颠倒、单位错 |
| 6 | `odom_torso` / `odom_pelvis` 的坐标系、漂移、是否依赖雷达 | 与自研 LIO 同录对比（只读）；再关掉 `lidar_driver` 看是否还在发（改服务状态，需授权） | 只读 + 改服务 | 能否作冗余定位 |
| 7 | D435i 内外参、USB 带宽、时间戳域 | `rs-enumerate-devices -c`；彩色 + 深度 + IMU 同开 10 分钟看丢帧 | 只读 | 融合精度 |
| 8 | 头壳遮挡 | 空旷处静止录 30 s，统计各方向 < 0.3 m 的固定回波 | 只读 | 自身过滤掩码 |
| 9 | 各遥控组合键 → `fsm_id` 对照表 | 吊架上逐个按，记录 `GetFsmId` | 吊架 | `ALLOWED_FSM` |
| 10 | **走路时 L2+B 是否要按住 5 s** | 吊架上原地踏步时短按、长按各测 | 吊架 | 急停反应时间 |
| 11 | 当前 FSM 下 `SetVelocity` 是否真的生效 | 0.2 m/s、duration 0.4 s，比对里程计 | 吊架 → 地面 | issue #170 的坑 |
| 12 | **duration 到期后的行为** | 单发 0.3 m/s、0.4 s 后静默；测停车时间、距离、是否继续踏步 | 地面 | 看门狗是否成立 |
| 13 | 进程被杀 / 拔网线 | 10 Hz 重发时 `kill -9` 与断网各一次 | 地面 | 同上 |
| 14 | 遥控器与 SDK 同时下发时谁优先 | SDK 发 0.2 m/s 时推摇杆 | 地面 | 人工接管 |
| 15 | 最小有效速度、上限、`SetSpeedMode` 档位 | 0.05 → 0.6 m/s 逐级；**不超过 0.6** | 地面 | 规划器参数 |
| 16 | 停车距离、转向响应、步态振动谱 | 复测 8.1 节各表，替换仿真值 | 地面 | 去畸变、延迟补偿 |
| 17 | MID-360 组播能否与原厂服务并存 | 先导出原配置，改 `multicast_ip`，测完恢复 | 改设备配置 | 低延迟小包直连 |
| 18 | 坡度、台阶、门槛能力 | 没有官方数值，**先向宇树确认，不要自行试** | — | 可通行性阈值 |

## 附录 A：可直接复用的仿真行走器（自写代码，已验证）

与 8.1 节的实现逐步对比 5000 步，`qpos` 最大差为 0；空载时约 100 倍实时。只依赖 numpy 与 mujoco，不需要 torch。模型与策略文件从官方仓库读取，**不要把 `motion.pt` 提交进本仓库**。用法：`w = G1Walker('<unitree_rl_gym>/resources/robots/g1_description/scene.xml', '<unitree_rl_gym>/deploy/pre_train/g1/motion.pt')`，循环 `w.substep((vx, vy, wz))`；传感器位姿读 `w.d.site('lidar').xpos / .xmat`，角速度与加速度读 `w.d.sensor('lidar_gyro').data`、`'lidar_acc'`。

```python
"""Headless G1 walker: official unitree_rl_gym policy + MJCF, no torch. Simulation only. deps: numpy, mujoco"""
import io, math, pickle, zipfile
import numpy as np, mujoco

class _Obj:                                              # inert container: nothing from the pickle is executed
    def __init__(self, *a): self.state = {}
    def __setstate__(self, s): self.state = s
class _Unpickler(pickle.Unpickler):
    def __init__(self, f, blobs): super().__init__(f); self.blobs = blobs
    def persistent_load(self, pid): return self.blobs[pid[2]]
    def find_class(self, module, name):
        if name == "_rebuild_tensor_v2": return lambda st, off, size, stride, *_: st[off:off + int(np.prod(size))].reshape(size)
        if name == "_rebuild_parameter": return lambda d, *_: d
        if module == "torch" and name.endswith("Storage"): return name
        return dict if name == "OrderedDict" else _Obj

def load_weights(path):
    z = zipfile.ZipFile(path); root = z.namelist()[0].split("/")[0]; out = {}
    blobs = {n.rsplit("/", 1)[1]: np.frombuffer(z.read(n), "<f4") for n in z.namelist() if n.startswith(root + "/data/")}
    def walk(o, prefix):
        for k, v in (o.state.items() if isinstance(o, _Obj) else ()):
            if isinstance(v, np.ndarray): out[prefix + k] = np.array(v, np.float32)
            elif isinstance(v, _Obj): walk(v, prefix + k + ".")
    walk(_Unpickler(io.BytesIO(z.read(root + "/data.pkl")), blobs).load(), ""); return out

class G1Policy:                                          # LSTM(47->64) -> Linear(32) -> ELU -> Linear(12)
    def __init__(self, path):
        w = self.w = load_weights(path); self.b = w["memory.bias_ih_l0"] + w["memory.bias_hh_l0"]; self.reset()
    def reset(self): self.h = np.zeros(64, np.float32); self.c = np.zeros(64, np.float32)
    def __call__(self, x):
        w = self.w; g = w["memory.weight_ih_l0"] @ x + w["memory.weight_hh_l0"] @ self.h + self.b
        i, f, o = (1 / (1 + np.exp(-g[s:s + 64])) for s in (0, 64, 192))
        self.c = f * self.c + i * np.tanh(g[128:192]); self.h = o * np.tanh(self.c)
        y = w["actor.0.weight"] @ self.h + w["actor.0.bias"]; y = np.where(y > 0, y, np.expm1(np.minimum(y, 0)))
        return w["actor.2.weight"] @ y + w["actor.2.bias"]

class G1Walker:
    Q0 = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2); KP = np.array([100, 100, 100, 150, 40, 40] * 2, float); KD = np.array([2, 2, 2, 4, 2, 2] * 2, float)
    # pelvis -> sensor in the 12-DoF model (torso welded to pelvis, waist offset (-0.0039635, 0, 0.044)); quaternions wxyz
    SITES = {"lidar": ((-0.0036800, 0.00003, 0.472434), (0.0, 0.999673, 0.0, -0.025558)), "camera": ((0.05366, 0.01753, 0.47387), (0.914960, 0.0, 0.403545, 0.0))}
    def __init__(self, scene_xml, motion_pt):
        s = mujoco.MjSpec.from_file(scene_xml)
        for n, (p, q) in self.SITES.items():
            s.body("pelvis").add_site(name=n, pos=p, quat=q)
            for t, k in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "acc")): s.add_sensor(name=f"{n}_{k}", type=t, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=n)
        s.option.timestep = 0.002; self.m = s.compile(); self.d = mujoco.MjData(self.m); self.pi = G1Policy(motion_pt); self.reset()
    def reset(self):
        mujoco.mj_resetData(self.m, self.d); self.d.qpos[7:19] = self.Q0; self.act = np.zeros(12, np.float32); self.target = self.Q0.copy(); self.n = 0; self.pi.reset(); mujoco.mj_forward(self.m, self.d)
    def substep(self, cmd):                              # 2 ms physics; policy every 10th step (50 Hz). cmd = (vx, vy, wz) m/s, rad/s
        d = self.d; q, v = d.qpos[7:19], d.qvel[6:18]
        d.ctrl[:12] = (self.target - q) * self.KP - v * self.KD; mujoco.mj_step(self.m, d); self.n += 1
        if self.n % 10: return
        w, x, y, z = d.qpos[3:7]; ph = 2 * math.pi * (self.n * 0.002 % 0.8) / 0.8
        obs = np.concatenate([d.qvel[3:6] * 0.25, [2*(w*y - z*x), -2*(z*y + w*x), 1 - 2*(w*w + z*z)], np.multiply(cmd, [2.0, 2.0, 0.25]),
                              q - self.Q0, v * 0.05, self.act, [math.sin(ph), math.cos(ph)]]).astype(np.float32)
        self.act = self.pi(obs); self.target = self.act * 0.25 + self.Q0
```

## 附录 B：端到端仿真机器人（8.5 节，自写代码，已验证）

把附录 A 存成 `g1_walker_min.py`、下面存成 `sim_robot.py`，放同一目录。真机话题名与类型不变，所以同一套适配层代码换 domain 和网卡名就能连真机（真机仍默认 Shadow）。

```python
"""Simulated G1 behind the real Unitree DDS interfaces (official Server class). usage: sim_robot.py <domain != 0> <iface> <seconds> <unitree_rl_gym dir>
deps: numpy, mujoco, unitree_sdk2py, cyclonedds 0.10.x (never 11.x).  ASSUMPTION: velocity drops to zero when `duration` expires."""
import json, os, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.g1.loco import g1_loco_api as A
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_ as new_lowstate
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from unitree_sdk2py.idl.builtin_interfaces.msg.dds_ import Time_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseWithCovariance_, TwistWithCovariance_, Pose_, Twist_, Point_, Quaternion_, Vector3_
from g1_walker_min import G1Walker                       # appendix A

class Sport(Server):
    def __init__(self): super().__init__(A.LOCO_SERVICE_NAME); self.fsm = 500; self.v = (0., 0., 0.); self.until = 0.
    def Init(self):
        self._SetApiVersion(A.LOCO_API_VERSION)
        for api, fn in ((A.ROBOT_API_ID_LOCO_GET_FSM_ID, self.get), (A.ROBOT_API_ID_LOCO_SET_FSM_ID, self.set), (A.ROBOT_API_ID_LOCO_SET_VELOCITY, self.vel)): self._RegistHandler(api, fn, False)
    def get(self, p): return 0, json.dumps({"data": self.fsm})
    def set(self, p): self.fsm = json.loads(p)["data"]; return 0, ""
    def vel(self, p):
        if self.fsm not in (500, 501): return 7301, ""   # to test the "accepted but not executed" trap, return 0 here instead
        q = json.loads(p); self.v = tuple(q["velocity"]); self.until = time.monotonic() + q["duration"]; return 0, ""
    def cmd(self): return self.v if time.monotonic() < self.until else (0., 0., 0.)

dom, iface, sec, gym = int(sys.argv[1]), sys.argv[2], float(sys.argv[3]), sys.argv[4]; assert dom != 0, "domain 0 is the real robot"
ChannelFactoryInitialize(dom, iface); s = Sport(); s.Init(); s.Start(False)
pub_ls, pub_od = ChannelPublisher("rt/lf/lowstate", LowState_), ChannelPublisher("rt/state_estimator/odom_pelvis", Odometry_); pub_ls.Init(); pub_od.Init()
w = G1Walker(gym + "/resources/robots/g1_description/scene.xml", gym + "/deploy/pre_train/g1/motion.pt"); ls = new_lowstate(); ls.mode_machine = 5
t0, k = time.monotonic(), 0
while k * .02 < sec:
    c = s.cmd(); [w.substep(c) for _ in range(10)]; k += 1; d = w.d; f = lambda a: [float(x) for x in a]      # 20 ms of physics
    ls.tick = round(d.time * 1000); ls.imu_state.quaternion = f(d.qpos[3:7]); ls.imu_state.gyroscope = f(d.qvel[3:6])      # wxyz, body rates
    for i in range(12): ls.motor_state[i].q, ls.motor_state[i].dq = float(d.qpos[7 + i]), float(d.qvel[6 + i])
    pub_ls.Write(ls)
    W, X, Y, Z = f(d.qpos[3:7]); R = d.body("pelvis").xmat.reshape(3, 3); now = time.time()
    pub_od.Write(Odometry_(Header_(Time_(int(now), int(now % 1 * 1e9)), "odom"), "pelvis", PoseWithCovariance_(Pose_(Point_(*f(d.qpos[:3])), Quaternion_(X, Y, Z, W)), [0.] * 36),
                           TwistWithCovariance_(Twist_(Vector3_(*f(R.T @ d.qvel[:3])), Vector3_(*f(d.qvel[3:6]))), [0.] * 36)))
    time.sleep(max(0., t0 + k * .02 - time.monotonic()))
print(f"[sim] final x={d.qpos[0]:.3f} y={d.qpos[1]:.3f} z={d.qpos[2]:.3f}", flush=True); os._exit(0)
```

客户端对照：官方 `LocoClient().SetVelocity(0.5, 0, 0, 0.4)` 以 10 Hz 重发，同时订阅 `rt/state_estimator/odom_pelvis`。
