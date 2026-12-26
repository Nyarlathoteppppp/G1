中文 | [English](README.en.md) | [系统架构](ARCHITECTURE.md) | [测试数据](BENCHMARKS.md) | [真机部署手册](docs/realtime/deployment.md) | [离线融合](docs/offline-fusion.md)

# 宇树 G1 实时导航与离线建图

- **[看办公室实测](#office-demo)**　我们用 G1 EDU 扫描办公室，再用手机拍视频。蚂蚁灵波的 [LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2) 从视频重建场景，[离线工具](fusion/) 把画面中的物体标到雷达地图上。
- **[跑导航仿真](#在自己的电脑上跑)**　[实时系统](realtime/) 在陌生环境中边建图边找路。定位、建图和避障可在 4 核 x86 CPU 上实时运行，无需 GPU。相机提供彩色画面，识别模型可单独部署。

> 办公室数据来自真机采集。实时导航的结果来自公开录制回放和仿真，尚未在实体 G1 上自主行走，也未在 Orin NX 上测速。真机接口默认只检查指令，不下发运动命令。

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/map-growth-still.webp">
  <img src="docs/images/realtime/map-growth.webp" width="100%" alt="动图：彩色三维地图随着机器人行走逐渐铺满汽车博物馆的展厅，青色线是走过的路线，右下角是机器人的相机画面">
</picture>

**这是真实录制，按时间先后逐帧处理。** 四足机器人带着与 G1 同型号、同样倒装的 MID-360 雷达，在汽车博物馆里走了约 160 米。青线是系统自己算出的路线，白点是机器人，右下角是它的相机画面，有人入镜时停在上一张。地图的小方格（体素）边长 3 厘米，系统默认是 5 厘米。画面在建图后渲染，约 36 倍速，离地约 2.5 米以上不画。

## 现在做到了什么

| 能力 | 结果 | 数据来源 |
| --- | --- | --- |
| 只用雷达和 IMU 定位 | 六段 49–219 米的路线，均方根误差 1.1–9.1 厘米 | 真实录制，四足机器人 |
| 走远再回来 | 走 426 米回到起点，首尾差 1.3 米，认出起点后差 0.9 厘米 | 真实录制，G1 |
| 传感器断了再接上 | 雷达和 IMU 断 2 秒，68 次全部恢复定位 | 真实录制，G1 |
| 相机自动标定 | 走 20 秒，不用标定板，与数据集标定差 0.1–0.2° | 真实录制，四足机器人 |
| 没有地图时走到指定坐标 | 40 个新起点全部到达，没有碰撞 | 仿真办公室 |
| 在走动的行人中间走到指定坐标 | 40 个新起点到达 37 个，7 次被行人碰到，其中 3 次摔倒 | 仿真大厅，三个行人，两个从不让路 |
| 没有地图时按名字找东西 | 从同一起点找灭火器，10 次在 240 秒内找到 9 次 | 仿真办公室，识别由程序模拟 |
| 从一帧雷达扫完，到得出指令 | 中位 90 毫秒，99% 在 150 毫秒以内 | 仿真机器人，4 核 CPU 实际计时 |

测试条件、失败的次数和复现命令见[测试数据](BENCHMARKS.md)。

## 雷达给形状，相机给颜色

![左上：机器人拍到的红色赛车照片。左下：同一视角的雷达点云，只有形状。右：同一视角的彩色地图，车号 6、车轮和墙上的胶片图案都在正确的位置](docs/images/realtime/fusion.zh.webp)

左上是机器人拍的照片，左下只有雷达量到的形状，右边是融合后的地图。车号、车轮和墙上的胶片图案都落在正确的位置，而这张照片**没有参与融合**。

整段录制留出 334 张这样的照片来检验，只比较地图上有颜色的点，并先校正每张照片的亮度。颜色相差 2%（中位），峰值信噪比 23.8 dB。检验用 3 厘米的体素，这张图和下一张图为了看清细节用了 2 厘米。

形状只来自雷达。颜色按拍照那一刻的机器人位姿直接投影上去，被挡住的部分不上色，多次看到的取加权平均，差得多的几乎不算。整个过程不用神经网络，也不需要逐帧配准。[做法](ARCHITECTURE.md#53-彩色地图cppsrccolor_mapcpp)

### 相机装歪了，走 20 秒就能重新标定

![左：相机标定错 2 度直接融合，车身的橙色沾到轮胎上，旁边的墙面有杂色斑点。右：自动标定后再融合，轮胎边缘和墙面干净了](docs/images/realtime/calibration.zh.webp)

左图故意把相机的标定改错 2°，车身的橙色沾到轮胎上，旁边的墙面多出橙色和灰色斑点。右图先用 20 秒行走数据自动标定，剩余误差 0.13°，再重新融合。留出照片的峰值信噪比从 22.1 dB 回到 25.1 dB，直接用数据集的标定是 25.2 dB。这几个数只用了前 70 秒的录制和 2 厘米的体素，不能和上面的 23.8 dB 直接比。

初始误差要在 3° 以内。运行中也会一直检查相机有没有被碰歪，默认只报警。[标定方法与适用条件](docs/realtime/calibration.md)

## 没有地图，也能找路、找东西

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/realtime/closed-loop-still.webp">
  <img src="docs/images/realtime/closed-loop.webp" width="100%" alt="动图：仿真中的 G1 在自己逐步建成的彩色地图里走动，查看各个房间，最后走到灭火器前确认">
</picture>

**仿真里的 G1 第一次走进这间办公室，任务是找灭火器。** 它加装了一台朝前的相机，一边建图，一边去看还没拍到过的墙面。开始寻找 163 秒后，它停在灭火器前 1.5 米处确认，报出的位置差 0.1 米，途中没有碰撞。青线是走过的路，白线是当前路线，橙圈是目标，暗蓝色是相机还没拍到的地方。约 15 倍速，时钟从开机算起，墙只画到 0.4 米高。

这里的识别由程序模拟，约半秒给出结果。真实的识别模型 OWLv2 在这台 CPU 上看一张图约要 4 秒。在上面的博物馆录制里问 10 样东西，它有 7 样第一个答案就对。

下面三项也都是仿真：

- **办公室**，四个房间，有门洞和家具，布局和目标点固定。40 个从没用过的起点全部到达，没有碰撞，路程中位 13 米。
- **有人走动**，三个行人在大厅里来回走，其中两个从不让路。40 个新起点到达 37 个。有 7 次行人撞上了机器人，当时机器人都站着或正在让开，其中 3 次它被撞倒。
- **脚前的矮物**。头部雷达看不到脚前约 0.9 米以内的地面。在脚前放 8–20 厘米高的东西再起步，只用雷达时 10 次碰到 8 次，摔倒 7 次。加上原厂深度相机后，10 次都没有碰到。

## 从看到障碍到发出指令，要多久

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/latency.zh.dark.svg">
  <img src="docs/images/realtime/latency.zh.light.svg" width="100%" alt="延迟图。里程计中位 2.5 毫秒，局部规划 12，局部地图 18，一帧扫完到地图可用 42，一帧扫完到得出指令 90；最后一项 P95 为 138，P99 为 150，最大 190 毫秒">
</picture>

仿真机器人加真实的多进程程序，按实际时间运行，4 核 x86 CPU。跑三次，每次约 50 秒，每个数取三次里最差的。雷达每 100 毫秒出一帧，两帧之间沿用上一帧的结果，所以最后一行有一半左右是等待。一帧里最早的点还要再早 100 毫秒。Orin NX 上还没有测过。

## 模型算得慢，也不耽误走路

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/model-delay.zh.dark.svg">
  <img src="docs/images/realtime/model-delay.zh.light.svg" width="100%" alt="折线图。答案晚到 0.2、0.7、1.2 秒时，只作参考的用法 10 次都无接触到达；其余四种用法在 1.2 秒时降到 8、4、0、0 次">
</picture>

蚂蚁灵波的 [LingBot-Navi](https://github.com/Robbyant/lingbot-navi) 能从图像预测接下来的路线。它的局部规划器在同一台 CPU 上一步要 0.9 秒以上。在四足机器人的真实录制里试了 44 处，给它的路线被堵住时，56% 的预测仍然撞过去。所以这里比较了五种用法，就是图中的五条线。**只有把它的答案当参考、由雷达规划器决定怎么走，才在晚到 1.2 秒时仍然全部到达。** 不用模型时也是 10 次全部到达，用时几乎相同，所以模型目前还没有带来好处。

图中是仿真办公室，没有行人，每种情况 10 次，用知道路线的理想预测器代替模型，起点与调试时相同。系统默认只显示模型建议的路线，不影响行走。灵波公开的权重里哪些能用在 G1 上、还缺什么，见[适配分析](docs/realtime/lingbot-analysis.md)。

## 传感器断了，再接上

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/dropout.zh.dark.svg">
  <img src="docs/images/realtime/dropout.zh.light.svg" width="100%" alt="断流 0.2、0.6、1.0、2.0 秒时，早先的版本恢复 61、11、6、4 次，现在都是 68 次，共 68 次">
</picture>

在真实的 G1 录制里选 68 个位置，把雷达和 IMU 同时切断。恢复 3 秒后，与没有断流的结果相差不到 10 厘米和 3° 才算恢复。灰点是本系统早先的版本。断得更久就不再猜位置，机器人停下，等认出旧地图后由操作员重新放行。

## 系统怎么分工

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/realtime/overview.zh.dark.svg">
  <img src="docs/images/realtime/overview.zh.light.svg" width="100%" alt="结构图。雷达、IMU、关节数据进入定位与避障进程，指令经适配层送往 G1；相机进入建图进程，建图进程提供路线；远程 GPU 上的模型可选">
</picture>

行走、避障和停车只需要雷达、IMU 和关节数据。彩色相机坏了，地图不再上色，找东西会中断。没有深度相机，就看不到脚前新出现的矮物。建图进程卡死，机器人沿已有路线再走最多 5 秒后停下。远程模型断线，行走不受影响。急停、人工接管、指令超时、定位失效和通信中断各有保护，逐条列在[架构说明](ARCHITECTURE.md#7-失效行为)里。

## 在自己的电脑上跑

不需要机器人，也不需要 GPU。准备好 Linux、git、[uv](https://docs.astral.sh/uv/)、CMake、make、C++17 编译器和 Eigen（Ubuntu 上是 `apt install git cmake make g++ libeigen3-dev`）。编译约 3 分钟，全部文件约占 700 MB。

```bash
git clone https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation.git
cd unitree-g1-mapping-and-navigation
bash realtime/run.sh setup         # Python 3.12 环境
bash realtime/run.sh build         # C++ 核心
bash realtime/run.sh sim-assets    # 宇树公开的 G1 模型与行走策略，仅仿真用
bash realtime/run.sh sim office --detector color --find extinguisher
```

最后一条命令运行时，用浏览器打开 `http://127.0.0.1:8765`，就能看到地图随机器人行走长出来。机器人找到灭火器后，程序自己结束，约需 2–3 分钟。`--detector color` 按颜色认灭火器，代替真正的识别模型。更多场景、录制回放和公开数据集的用法见 [realtime/README.md](realtime/README.md)。

<a name="office-demo"></a>

## 办公室实测 · 手机视频与 G1 雷达融合

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/office-fusion-still.webp">
  <img src="docs/images/office-fusion.webp" width="100%" alt="同一视角下的办公室。青色雷达点云、手机重建、保留雷达坐标的彩色点云依次切换">
</picture>

看右侧的弧形前台。第一幅是 **G1 雷达**量出的轮廓，第二幅是 **LingBot-Map 2.0** 从手机视频主段恢复的外观。选取两边都看得见的固定地标后，程序把两批视频对齐到雷达坐标系。第三幅保留雷达坐标，只给有多帧支持的点着色，其余点仍为青色。这个过程无需部署 LingBot-Navi。

动图展示抽样点云，隐藏了地面和天花板。完整底图有 **2,048,386 个雷达点**，其中 **486,630 个（23.8%）** 获得至少两帧支持的颜色。[查看全图覆盖](docs/images/office-coverage.png) · [核对两批视频的贡献](fusion/results/README.md)

### 在电脑上查看三维样本

仓库提供[另一次单站扫描的公开样本](examples/office.npz)，覆盖玻璃隔断附近。完整办公室的原始录制和点云留在本地。准备好 Bash 和 [uv](https://docs.astral.sh/uv/) 后，在仓库根目录运行以下命令。

```bash
cd fusion
bash run.sh setup
bash run.sh demo
```

用浏览器打开生成的 `fusion/field/office.html`，切换“雷达”“视频”“叠合”，点选橙色 6 号点查看配准误差。[查看器截图](docs/images/office-viewer.png)

[离线融合步骤](docs/offline-fusion.md) · [换场地复用](fusion/docs/跨场地融合.md) · [为什么实时导航不能直接加载 fused.ply](docs/offline-fusion.md#navigation)

## 还没做到的

- **实时导航没有上过真机**，也没有在 Orin NX 或 GPU 上测过速度。仿真的 IMU 噪声比真机小，行人也不像真人。[实机核实清单](docs/realtime/deployment.md#11-实机核实清单)
- **实时彩色建图需要合适的前视画面。** 原厂相机朝下看，拍不到 1 米以上的墙面。公开的 G1 录制里没有相机数据，所以实时彩色建图只在四足机器人的录制和仿真里试过。[选型](docs/realtime/hardware.md)
- **玻璃和镜面**会让雷达穿透或看到虚像。目前没有专门处理，也还不能在软件里标出禁行区，只能避开这些地方。
- **细绳和栏杆**容易漏看。真实数据里，5 毫米粗的围栏绳在 2–2.5 米处只有 27% 的帧被当成障碍。
- **空白长走廊**里沿走廊方向会漂。系统会上报误差并减速，太大就停下。仿真里 10 个新起点到达 8 个，位置最多差 0.9 米，另外 2 个半路停下。
- **两间摆设完全相同的房间**分不出来，可能认错地图。

## 文档

| 想了解 | 看这里 |
| --- | --- |
| 为什么这样设计，各部分怎么配合 | [系统架构](ARCHITECTURE.md) |
| 每个数字的条件、表格和复现命令 | [测试数据](BENCHMARKS.md) |
| 灵波导航模型能做什么、不能做什么 | [LingBot 适配分析](docs/realtime/lingbot-analysis.md) |
| 接传感器、标定相机 | [标定手册](docs/realtime/calibration.md) |
| G1 运动接口和安全限制 | [G1 适配层](docs/realtime/g1-adapter.md) |
| 上真机的步骤 | [部署手册](docs/realtime/deployment.md) |
| 选电脑、相机和网络 | [硬件与资源预算](docs/realtime/hardware.md) |
| 下载测试用的公开数据 | [公开数据集](docs/realtime/datasets.md) |
| 原有离线系统的问题分析 | [审查报告](SYSTEM_AUDIT.md) |

每天的实验记录、失败的尝试和接下来的计划在[研究分支](https://github.com/Nyarlathoteppppp/unitree-g1-mapping-and-navigation/tree/claude/g1-realtime-navigation)。

## 许可与署名

自研代码采用 [Apache-2.0](LICENSE)，范围见 [NOTICE](NOTICE)。博物馆的图片由 [GrandTour](https://grand-tour.leggedrobotics.com/) 数据集（Frey、Tuna 等，苏黎世联邦理工学院，[arXiv:2602.18164](https://arxiv.org/abs/2602.18164)）的雷达和相机数据处理后渲染，沿用 [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)。仿真里的 G1 模型来自宇树公开的 [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym)，BSD-3-Clause。LingBot-Map 2.0 和 LingBot-Navi 各有自己的许可。仓库不提供模型权重、原始视频和完整雷达录制。
